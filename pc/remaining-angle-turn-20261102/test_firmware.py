from pathlib import Path
import re,subprocess
ROOT=Path(__file__).resolve().parent
FW=ROOT/'candidate/firmware/mirs_esp_pio'
source=(FW/'src/main.cpp').read_text(encoding='utf-8')
def function(name):
    start=source.index('static void '+name+'(');brace=source.index('{',start);depth=1;i=brace+1
    while depth:
        if source[i]=='{':depth+=1
        elif source[i]=='}':depth-=1
        i+=1
    return source[start:i]
header=(FW/'include/hardware_config.hpp').read_text(encoding='utf-8')
defines='\n'.join('#define '+k+' '+v for k,v in re.findall(r'^#define\s+(PIN_(?:DIR|PWM)_[LR]|USE_ENCODER_FEEDBACK|ENABLE_RC_RECEIVER)\s+(\d+)',header,re.M))
assert '#define USE_ENCODER_FEEDBACK 0' in defines
assert '(USE_ENCODER_FEEDBACK ? 1000 : 300)' in source
assert '#if USE_ENCODER_FEEDBACK\n' in source
prefix=r'''
#include <cmath>
#include <cstdint>
#include <map>
#include <cassert>
#include <iostream>
#include "open_loop_control.hpp"
constexpr int HIGH=1,LOW=0,MODE_ROS2=1;
double WHEEL_BASE=.397,r_vel=0,l_vel=0,r_vel_cmd=0,l_vel_cmd=0,diag_pwm_l=0,diag_pwm_r=0;
float linear_x=0,angular_z=0,r_err_sum=0,l_err_sum=0,prev_r_err=0,prev_l_err=0;
bool g_estop_active=false;int control_mode=MODE_ROS2;
std::map<int,int> duty,dir;
void digitalWrite(int pin,int value){dir[pin]=value;}
void ledcWrite(int pin,unsigned char value){duty[pin]=value;}
'''
tests=r'''
int main(){
 linear_x=.1;update_rc_command();pid_control();assert(diag_pwm_l==2 && diag_pwm_r==2);
 for(int i=0;i<100;i++){l_vel=-1e10;r_vel=1e10;pid_control();}
 assert(diag_pwm_l>29.9 && diag_pwm_l<30.1 && diag_pwm_r>29.9 && diag_pwm_r<30.1);
 assert(duty[PIN_PWM_L]==30 && duty[PIN_PWM_R]==30);
 assert(std::isnan(l_vel) && std::isnan(r_vel));assert(dir[PIN_DIR_L]==HIGH && dir[PIN_DIR_R]==HIGH);
 linear_x=100;update_rc_command();for(int i=0;i<100;i++)pid_control();assert(diag_pwm_l==100 && diag_pwm_r==100);
 linear_x=-100;update_rc_command();pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 for(int i=0;i<100;i++)pid_control();assert(diag_pwm_l==-100 && diag_pwm_r==-100);
 assert(duty[PIN_PWM_L]==100 && duty[PIN_PWM_R]==100);
 g_estop_active=true;pid_control();assert(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==0);
 g_estop_active=false;linear_x=0;angular_z=.3;update_rc_command();for(int i=0;i<100;i++)pid_control();
 assert(diag_pwm_l<0 && diag_pwm_r>0);assert(dir[PIN_DIR_L]==LOW && dir[PIN_DIR_R]==HIGH);
 linear_x=0;angular_z=0;update_rc_command();pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 linear_x=.1;update_rc_command();pid_control();l_vel_cmd=NAN;pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 linear_x=0;angular_z=0;update_rc_command();pid_control();
 angular_z=.5;update_rc_command();pid_control();assert(diag_pwm_l==-35 && diag_pwm_r==35);
 assert(duty[PIN_PWM_L]==35 && duty[PIN_PWM_R]==35);
 angular_z=-.5;update_rc_command();pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 pid_control();assert(diag_pwm_l==35 && diag_pwm_r==-35);
 l_vel_cmd=r_vel_cmd=0;pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0); // watchdog decision
 linear_x=.2;angular_z=.1;update_rc_command();pid_control();assert(diag_pwm_l==2 && diag_pwm_r==2);
 assert(!open_loop_pure_turn(.1,.1));assert(!open_loop_pure_turn(0,.1));assert(!open_loop_pure_turn(-.1,.2));
 assert(!open_loop_pure_turn(NAN,.1));assert(open_loop_pure_turn(-.1,.1));
 assert(open_loop_target(0,300,60)==0);assert(open_loop_target(NAN,300,60)==0);
 assert(open_loop_target(1,300,60)==100);assert(open_loop_step(0,60,60)==0);
 assert(open_loop_step(-60,60,60)==0);assert(open_loop_step(60,0,60)==60);
 g_estop_active=true;linear_x=0;angular_z=.5;update_rc_command();pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 assert(open_loop_step(-10,10)==0);assert(open_loop_step(0,60)==0);assert(open_loop_step(5,60)==5);
 // Straight requests on both sides stay equal throughout startup and at rest.
 assert(OPEN_LOOP_GAIN_L==OPEN_LOOP_GAIN_R && OPEN_LOOP_GAIN_L==300.);
 for(float v: {.01f,.05f,.1f,.2f,.3f,1.f,-.1f}) {
   linear_x=0;angular_z=0;update_rc_command();pid_control();g_estop_active=false;
   linear_x=v;update_rc_command();
   for(int i=0;i<100;i++) {
     pid_control();assert(diag_pwm_l==diag_pwm_r);
     assert(duty[PIN_PWM_L]==duty[PIN_PWM_R]);
   }
 }
 // Retain differential output for a real steering request.
 linear_x=0;angular_z=0;update_rc_command();pid_control();
 linear_x=.1;angular_z=.1;update_rc_command();for(int i=0;i<100;i++)pid_control();
 assert(diag_pwm_l<diag_pwm_r && duty[PIN_PWM_L]<duty[PIN_PWM_R]);
 linear_x=0;angular_z=0;update_rc_command();pid_control();
 angular_z=1.;update_rc_command();pid_control();assert(diag_pwm_l==-60 && diag_pwm_r==60);
 // Speed-band transitions: lower output immediately in the same direction.
 angular_z=.4;update_rc_command();pid_control();assert(diag_pwm_l==-35 && diag_pwm_r==35);
 angular_z=1.;update_rc_command();pid_control();assert(diag_pwm_l==-60 && diag_pwm_r==60);
 angular_z=-.4;update_rc_command();pid_control();assert(diag_pwm_l==0 && diag_pwm_r==0);
 pid_control();assert(diag_pwm_l==35 && diag_pwm_r==-35);
 assert(open_loop_turn_minimum(-.149,.149,true)==35.);
 assert(open_loop_turn_minimum(-.150,.150,true)==60.);
 assert(open_loop_turn_minimum(.1,.1,true)==0.);
 assert(open_loop_turn_minimum(NAN,.1,false)==0.);
 linear_x=0;angular_z=0;update_rc_command();pid_control();assert(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==0);
 g_estop_active=true;pid_control();assert(duty[PIN_PWM_L]==0 && duty[PIN_PWM_R]==0);
 std::cout<<"PASS actual firmware: equal straight PWM, steering, pure turns, ramp, cap, zero, estop, invalid input\n";
}
'''
path=ROOT/'firmware_host_test.cpp';binary=ROOT/'firmware_host_test'
path.write_text(prefix+defines+'\n'+function('update_rc_command')+'\n'+function('pid_control')+'\n'+tests,encoding='utf-8')
subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-I'+str(FW/'include'),str(path),'-o',str(binary)],check=True)
subprocess.run([str(binary)],check=True)
