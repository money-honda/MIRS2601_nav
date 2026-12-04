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
