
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
#define PIN_DIR_R 33
#define PIN_PWM_R 32
#define PIN_DIR_L 27
#define PIN_PWM_L 26
#define ENABLE_RC_RECEIVER 0
static void update_rc_command() {
#if !ENABLE_RC_RECEIVER
    control_mode = MODE_ROS2;
    r_vel_cmd = linear_x + WHEEL_BASE / 2.0 * angular_z;
    l_vel_cmd = linear_x - WHEEL_BASE / 2.0 * angular_z;
    return;
#else
    const bool valid =
        rc_receiver.isSignalValid(CH_LEFT,    RC_SIGNAL_TIMEOUT_MS) &&
        rc_receiver.isSignalValid(CH_MODE_SW, RC_SIGNAL_TIMEOUT_MS) &&
        rc_receiver.isSignalValid(CH_RIGHT,   RC_SIGNAL_TIMEOUT_MS);

    if (!valid) {
        r_vel_cmd = l_vel_cmd = 0;
        return;
    }

    // スイッチの立ち上がりエッジ (0 -> 1) でモードを反転トグル (MANUAL <-> ROS2)
    static bool prev_sw_high = false;
    bool current_sw_high = (RcReceiver::pulseToNormalized(rc_receiver.getPulseWidth(CH_MODE_SW)) > 0.2f);

    if (current_sw_high && !prev_sw_high) {
        // 0 -> 1 に切り替わった瞬間に現在のモードを反転
        control_mode = (control_mode == MODE_MANUAL) ? MODE_ROS2 : MODE_MANUAL;
    }
    prev_sw_high = current_sw_high;

    if (control_mode == MODE_ROS2) {
        r_vel_cmd = linear_x + WHEEL_BASE / 2.0 * angular_z;
        l_vel_cmd = linear_x - WHEEL_BASE / 2.0 * angular_z;
        return;
    }

    // 手動モード: 左右スティックで左右輪を個別操作 (左右割り当てを反転)
    float l_norm = RcReceiver::pulseToNormalized(rc_receiver.getPulseWidth(CH_LEFT));
    float r_norm = RcReceiver::pulseToNormalized(rc_receiver.getPulseWidth(CH_RIGHT));
    l_vel_cmd = r_norm * MAX_LINEAR_SPEED;
    r_vel_cmd = l_norm * MAX_LINEAR_SPEED;
#endif
}
static void pid_control() {
    // Track encoder deltas even while stopped, so resume has no stale velocity spike.
    calculate_vel();
    // Software stop latch; physical stop cuts motor-driver power.
    if (g_estop_active) {
        diag_pwm_l = diag_pwm_r = 0;
        ledcWrite(PIN_PWM_R, 0);
        ledcWrite(PIN_PWM_L, 0);
        r_err_sum = l_err_sum = 0;
        prev_r_err = prev_l_err = 0;
        return;
    }

    float r_err = r_vel_cmd - r_vel;
    float l_err = l_vel_cmd - l_vel;
    r_err_sum += r_err;
    l_err_sum += l_err;

    double r_pwm = RKP * r_err + RKI * r_err_sum + RKD * (r_err - prev_r_err);
    double l_pwm = LKP * l_err + LKI * l_err_sum + LKD * (l_err - prev_l_err);
    prev_r_err = r_err;
    prev_l_err = l_err;

    r_pwm = constrain(r_pwm, -255.0, 255.0);
    l_pwm = constrain(l_pwm, -255.0, 255.0);

    digitalWrite(PIN_DIR_R, r_pwm >= 0 ? HIGH : LOW);
    digitalWrite(PIN_DIR_L, l_pwm >= 0 ? HIGH : LOW); // Left motor leads reversed by operator on 2026-10-19; verify forward direction before driving.

    if (fabs(r_vel_cmd) < 1e-6) { r_pwm = 0; r_err_sum = 0; prev_r_err = 0; }
    if (fabs(l_vel_cmd) < 1e-6) { l_pwm = 0; l_err_sum = 0; prev_l_err = 0; }

    diag_pwm_l = l_pwm; diag_pwm_r = r_pwm;
    ledcWrite(PIN_PWM_R, (uint8_t)abs(r_pwm));
    ledcWrite(PIN_PWM_L, (uint8_t)abs(l_pwm));
}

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
