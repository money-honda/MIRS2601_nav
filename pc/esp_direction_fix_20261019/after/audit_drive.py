"""Compile the exact drive functions with captured pin I/O; never touch hardware."""
from pathlib import Path
import re,subprocess,hashlib,json
HERE=Path(__file__).resolve().parent
source=(HERE/'main.cpp').read_text(encoding='utf-8')
header=(HERE/'hardware_config.hpp').read_text(encoding='utf-8')
def function(name):
 start=source.index('static void '+name+'(');brace=source.index('{',start);depth=1;i=brace+1
 while depth:
  if source[i]=='{':depth+=1
  elif source[i]=='}':depth-=1
  i+=1
 return source[start:i]
pins={name:int(value) for name,value in re.findall(r'^#define\s+(PIN_(?:DIR|PWM)_[LR]|ENABLE_RC_RECEIVER)\s+(\d+)',header,re.M)}
assert pins['ENABLE_RC_RECEIVER']==0
assert len({pins[k] for k in ('PIN_DIR_L','PIN_DIR_R','PIN_PWM_L','PIN_PWM_R')})==4
assert '"/cmd_vel_safe"' in source
assert 'diag_attach_r = ledcAttach(PIN_PWM_R, 20000, 8)' in source
assert 'diag_attach_l = ledcAttach(PIN_PWM_L, 20000, 8)' in source
prefix='''
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <map>
using std::abs;
constexpr int HIGH=1,LOW=0,MODE_ROS2=1;
double RKP=40,RKI=15,RKD=0,LKP=40,LKI=15,LKD=0;
double WHEEL_BASE=.397,r_vel=0,l_vel=0,r_vel_cmd=0,l_vel_cmd=0;
double diag_pwm_l=0,diag_pwm_r=0;
float linear_x=0,angular_z=0,r_err_sum=0,l_err_sum=0,prev_r_err=0,prev_l_err=0;
bool g_estop_active=false;int control_mode=MODE_ROS2;
std::map<int,int> duty,dir;
void calculate_vel() {} // Inject measured velocities; no encoder or motor I/O.
double constrain(double x,double lo,double hi){return std::clamp(x,lo,hi);}
void digitalWrite(int pin,int value){dir[pin]=value;}
void ledcWrite(int pin,unsigned char value){duty[pin]=value;}
void check(bool value,const char* label){if(!value)throw std::runtime_error(label);}
void reset(){r_err_sum=l_err_sum=prev_r_err=prev_l_err=0;r_vel=l_vel=0;g_estop_active=false;duty.clear();dir.clear();}
'''
defines='\n'.join('#define '+k+' '+str(v) for k,v in pins.items())
tests=r'''
int main(){
 reset();linear_x=.1;angular_z=0;update_rc_command();pid_control();
 check(std::abs(l_vel_cmd-.1)<1e-6 && std::abs(r_vel_cmd-.1)<1e-6,"forward targets");
 check(duty[PIN_PWM_L]>0 && duty[PIN_PWM_R]>0,"both forward PWM");
 check(dir[PIN_DIR_L]==HIGH && dir[PIN_DIR_R]==HIGH,"directions after confirmed left lead reversal");
 std::cout<<"PASS forward: both distinct PWM pins\n";
 reset();linear_x=-.1;angular_z=0;update_rc_command();pid_control();
 check(duty[PIN_PWM_L]>0 && duty[PIN_PWM_R]>0,"both reverse PWM");
 check(dir[PIN_DIR_L]==LOW && dir[PIN_DIR_R]==LOW,"reverse directions after left lead reversal");
 std::cout<<"PASS reverse: both outputs and reverse directions\n";
 reset();linear_x=0;angular_z=.25;update_rc_command();pid_control();
 check(l_vel_cmd<0 && r_vel_cmd>0 && duty[PIN_PWM_L]>0 && duty[PIN_PWM_R]>0,"turn");
 std::cout<<"PASS in-place turn: opposite wheel targets\n";
 reset();linear_x=.1;angular_z=.25;update_rc_command();pid_control();
 check(l_vel_cmd>0 && r_vel_cmd>l_vel_cmd && duty[PIN_PWM_R]>duty[PIN_PWM_L],"arc");
 std::cout<<"PASS forward correction: both targets, different outputs\n";
 reset();linear_x=.1;angular_z=0;update_rc_command();l_vel=.1;
 for(int i=0;i<300;++i)pid_control();
 check(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==255,"independent feedback");
 std::cout<<"PASS feedback is independent; a single zero output can be intentional\n";
 g_estop_active=true;pid_control();check(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==0,"estop both");
 check(r_err_sum==0 && l_err_sum==0,"estop integrators");
 std::cout<<"PASS stop latch clears both outputs and accumulated error\n";
 reset();linear_x=0;angular_z=0;update_rc_command();pid_control();
 check(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==0,"zero both");
 std::cout<<"PASS zero command stops both\n";
}
'''
harness=HERE/'drive_logic_check.cpp'
harness.write_text(prefix+defines+'\n'+function('update_rc_command')+'\n'+function('pid_control')+'\n'+tests,encoding='utf-8')
subprocess.run(['g++','-std=c++17','-Wall','-Wextra',str(harness),'-o',str(HERE/'drive_logic_check')],check=True)
result=subprocess.run([str(HERE/'drive_logic_check')],check=True,text=True,capture_output=True)
(HERE/'drive_logic_result.json').write_text(json.dumps({'source_sha256':hashlib.sha256((HERE/'main.cpp').read_bytes()).hexdigest(),'pins':pins,'results':result.stdout.splitlines(),'scope':'Host logic checks with mocked I/O; not proof of pin voltage or physical rotation.'},indent=2))
print(result.stdout,end='')
