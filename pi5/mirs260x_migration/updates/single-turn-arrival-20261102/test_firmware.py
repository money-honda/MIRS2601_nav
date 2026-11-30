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
tests=(ROOT/'firmware_checks.cpp').read_text(encoding='utf-8')
path=ROOT/'firmware_host_test.cpp';binary=ROOT/'firmware_host_test'
path.write_text(prefix+defines+'\n'+function('update_rc_command')+'\n'+function('pid_control')+'\n'+tests,encoding='utf-8')
subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-I'+str(FW/'include'),str(path),'-o',str(binary)],check=True)
subprocess.run([str(binary)],check=True)
