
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
#define PIN_DIR_R 33
#define PIN_PWM_R 32
#define PIN_DIR_L 27
#define PIN_PWM_L 26
#define ENABLE_RC_RECEIVER 0
#define USE_ENCODER_FEEDBACK 0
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
#if !USE_ENCODER_FEEDBACK
    // Encoder inputs are deliberately not read in this mode.
    l_vel = r_vel = NAN; // actual wheel velocity is unavailable, not zero
    r_err_sum = l_err_sum = prev_r_err = prev_l_err = 0;
    const bool stopped = g_estop_active || !std::isfinite(l_vel_cmd) || !std::isfinite(r_vel_cmd);
    const bool pure_turn = !stopped && open_loop_pure_turn(l_vel_cmd, r_vel_cmd);
    const bool forward = !stopped && l_vel_cmd>=1e-6 && r_vel_cmd>=1e-6;
    const double left_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,true) : (forward ? OPEN_LOOP_FORWARD_MIN_PWM_L : 0.);
    const double right_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,false) : (forward ? OPEN_LOOP_FORWARD_MIN_PWM_R : 0.);
    double left_target = stopped ? 0. : open_loop_target(l_vel_cmd, OPEN_LOOP_GAIN_L, pure_turn ? left_minimum : 0.);
    double right_target = stopped ? 0. : open_loop_target(r_vel_cmd, OPEN_LOOP_GAIN_R, pure_turn ? right_minimum : 0.);
    if (forward) open_loop_forward_boost(left_target,right_target);
    diag_pwm_l = open_loop_step(left_target, diag_pwm_l, left_minimum);
    diag_pwm_r = open_loop_step(right_target, diag_pwm_r, right_minimum);
    digitalWrite(PIN_DIR_R, diag_pwm_r >= 0 ? HIGH : LOW);
    digitalWrite(PIN_DIR_L, diag_pwm_l >= 0 ? HIGH : LOW);
    ledcWrite(PIN_PWM_R, (uint8_t)std::fabs(diag_pwm_r));
    ledcWrite(PIN_PWM_L, (uint8_t)std::fabs(diag_pwm_l));
#else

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
#endif
}
int main(){
 auto zero=[](){g_estop_active=false;linear_x=0;angular_z=0;update_rc_command();pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);};
 auto settle=[](){for(int i=0;i<100;i++)pid_control();};
 zero();
 for(float v:{.001f,.01f,.05f,.1f,.2f,.3f,1.f}){
  zero();linear_x=v;update_rc_command();
  for(int i=0;i<100;i++){pid_control();assert(diag_pwm_l>=40&&diag_pwm_r>=40);assert(diag_pwm_l==diag_pwm_r);assert(diag_pwm_l<=100);}
  if(v<=.1f){assert(diag_pwm_l==40);assert(duty[PIN_PWM_L]==40&&duty[PIN_PWM_R]==40);}
 }
 zero();linear_x=.1;angular_z=.1;update_rc_command();settle();
 assert(diag_pwm_l>=40&&diag_pwm_r>diag_pwm_l&&diag_pwm_r<=100);
 assert(std::fabs(diag_pwm_l/diag_pwm_r-l_vel_cmd/r_vel_cmd)<1e-6);
 assert(duty[PIN_PWM_L]!=duty[PIN_PWM_R]);
 zero();angular_z=1.;update_rc_command();pid_control();assert(diag_pwm_l==-60&&diag_pwm_r==60);
 angular_z=.4;update_rc_command();pid_control();assert(diag_pwm_l==-35&&diag_pwm_r==35);
 angular_z=-.4;update_rc_command();pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);
 pid_control();assert(diag_pwm_l==35&&diag_pwm_r==-35);
 zero();linear_x=.1;update_rc_command();pid_control();assert(diag_pwm_l==40&&diag_pwm_r==40);
 linear_x=-.1;update_rc_command();pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);
 zero();linear_x=.1;update_rc_command();pid_control();g_estop_active=true;pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);
 zero();linear_x=.1;update_rc_command();pid_control();l_vel_cmd=NAN;pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);
 zero();l_vel_cmd=0;r_vel_cmd=.1;pid_control();assert(diag_pwm_l==0);
 zero();l_vel_cmd=.001;r_vel_cmd=1.;settle();assert(diag_pwm_l>=40&&diag_pwm_r<=100);
 zero();linear_x=.1;update_rc_command();pid_control();l_vel_cmd=r_vel_cmd=0;pid_control();assert(diag_pwm_l==0&&diag_pwm_r==0);
 double l=0,r=50;open_loop_forward_boost(l,r);assert(l==0&&r==50);
 l=24;r=36;open_loop_forward_boost(l,r);assert(l==40&&r==60);
 l=70;r=80;open_loop_forward_boost(l,r);assert(l==70&&r==80);
 assert(OPEN_LOOP_GAIN_L==300&&OPEN_LOOP_GAIN_R==300&&OPEN_LOOP_MAX_PWM==100);
 std::cout<<"PASS actual firmware: forward floor40, steering ratio, turn35/60, zero, reverse-zero, estop, invalid input, cap100\n";
}
