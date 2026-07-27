#include <micro_ros_arduino.h>

#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <geometry_msgs/msg/vector3_stamped.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <tf2_msgs/msg/tf_message.h>

constexpr uint8_t LEFT_PWM_PIN = 33;
constexpr uint8_t LEFT_DIR_PIN = 32;
constexpr uint8_t RIGHT_PWM_PIN = 26;
constexpr uint8_t RIGHT_DIR_PIN = 27;
constexpr uint8_t LEFT_PWM_CHANNEL = 0;
constexpr uint8_t RIGHT_PWM_CHANNEL = 1;
constexpr uint32_t PWM_FREQUENCY_HZ = 5000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;
constexpr uint8_t LEFT_FORWARD_DIR_LEVEL = HIGH;
constexpr uint8_t RIGHT_FORWARD_DIR_LEVEL = HIGH;

constexpr uint8_t LEFT_ENCODER_A_PIN = 18;
constexpr uint8_t LEFT_ENCODER_B_PIN = 19;
constexpr uint8_t RIGHT_ENCODER_A_PIN = 16;
constexpr uint8_t RIGHT_ENCODER_B_PIN = 17;
constexpr int8_t LEFT_ENCODER_DIRECTION = 1;
constexpr int8_t RIGHT_ENCODER_DIRECTION = -1;

// Values proven on this chassis in 6kam/mirs260x-esp.
constexpr float WHEEL_RADIUS_M = 0.04f;
constexpr float WHEEL_SEPARATION_M = 0.390f;
constexpr int32_t ENCODER_TICKS_PER_REV = 4096;
constexpr float MAX_WHEEL_SPEED_RAD_S = 15.0f;
constexpr float CMD_VEL_TIMEOUT_MS = 1000.0f;

// Converted from the proven linear-speed gains in 6kam/mirs260x-esp.
// The controller below uses wheel rad/s and a time-based integral/derivative.
constexpr float LEFT_KP = 4.0f;
constexpr float RIGHT_KP = 3.2f;
constexpr float KI = 12.0f;
constexpr float KD = 0.032f;
constexpr float INTEGRAL_LIMIT = 18.0f;
constexpr int MAX_PWM = 220;
constexpr float STOP_TARGET_EPS_RAD_S = 0.02f;

constexpr uint32_t CONTROL_PERIOD_MS = 100;
constexpr uint32_t ODOM_PERIOD_MS = 100;
constexpr uint32_t ENCODER_RAW_PERIOD_MS = 250;
constexpr uint32_t RAW_PWM_TIMEOUT_MS = 1000;
constexpr float MIRS_TWO_PI = 6.28318530718f;

constexpr bool DEBUG_SERIAL = false;

rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_subscription_t cmd_vel_sub;
rcl_subscription_t motor_pwm_sub;
rcl_publisher_t odom_pub;
rcl_publisher_t tf_pub;
rcl_publisher_t wheel_ticks_pub;
rcl_publisher_t encoder_raw_pub;
rcl_publisher_t wheel_velocity_pub;
rcl_publisher_t motor_output_pub;
rclc_executor_t executor;

geometry_msgs__msg__Twist cmd_vel_msg;
geometry_msgs__msg__Vector3 motor_pwm_msg;
nav_msgs__msg__Odometry odom_msg;
tf2_msgs__msg__TFMessage tf_msg;
geometry_msgs__msg__TransformStamped tf_transform;
geometry_msgs__msg__Vector3Stamped wheel_ticks_msg;
geometry_msgs__msg__Vector3Stamped encoder_raw_msg;
geometry_msgs__msg__Vector3Stamped wheel_velocity_msg;
geometry_msgs__msg__Vector3 motor_output_msg;

struct WheelState {
  volatile int32_t ticks = 0;
  int32_t previous_ticks = 0;
  int32_t previous_odom_ticks = 0;
  float target_rad_s = 0.0f;
  float measured_rad_s = 0.0f;
  float integral = 0.0f;
  float previous_error = 0.0f;
};

WheelState left_wheel;
WheelState right_wheel;

float target_linear_m_s = 0.0f;
float target_angular_rad_s = 0.0f;
uint32_t last_cmd_vel_ms = 0;
uint32_t last_raw_pwm_ms = 0;
uint32_t last_control_ms = 0;
uint32_t last_odom_ms = 0;
uint32_t last_encoder_raw_ms = 0;
bool raw_pwm_active = false;
int raw_left_pwm = 0;
int raw_right_pwm = 0;
int applied_left_pwm = 0;
int applied_right_pwm = 0;
uint8_t control_mode = 0;

float robot_x_m = 0.0f;
float robot_y_m = 0.0f;
float robot_yaw_rad = 0.0f;

#define RCCHECK(fn)          \
  {                          \
    rcl_ret_t temp_rc = fn;  \
    if ((temp_rc) != RCL_RET_OK) { error_loop(); } \
  }

void error_loop()
{
  stopMotors();
  while (true) {
    delay(100);
  }
}

void setMotor(
  uint8_t pwm_channel,
  uint8_t dir_pin,
  uint8_t forward_direction_level,
  int pwm)
{
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  const uint8_t direction_level =
    pwm >= 0 ? forward_direction_level : !forward_direction_level;
  digitalWrite(dir_pin, direction_level);
  ledcWrite(pwm_channel, abs(pwm));
}

void stopMotors()
{
  ledcWrite(LEFT_PWM_CHANNEL, 0);
  ledcWrite(RIGHT_PWM_CHANNEL, 0);
  applied_left_pwm = 0;
  applied_right_pwm = 0;
  control_mode = 0;
}

void resetWheelController(WheelState &wheel)
{
  wheel.integral = 0.0f;
  wheel.previous_error = 0.0f;
}

uint8_t IRAM_ATTR readEncoderState(uint8_t pin_a, uint8_t pin_b)
{
  return (digitalRead(pin_a) << 1) | digitalRead(pin_b);
}

int8_t IRAM_ATTR encoderDeltaOnA(uint8_t pin_a, uint8_t pin_b, int8_t direction)
{
  const int8_t delta = digitalRead(pin_a) == digitalRead(pin_b) ? 1 : -1;
  return direction * delta;
}

void IRAM_ATTR handleLeftEncoder()
{
  left_wheel.ticks += encoderDeltaOnA(
    LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN, LEFT_ENCODER_DIRECTION);
}

void IRAM_ATTR handleRightEncoder()
{
  right_wheel.ticks += encoderDeltaOnA(
    RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN, RIGHT_ENCODER_DIRECTION);
}

void readEncoderSnapshot(int32_t &left_ticks, int32_t &right_ticks, uint8_t &left_state, uint8_t &right_state)
{
  noInterrupts();
  left_ticks = left_wheel.ticks;
  right_ticks = right_wheel.ticks;
  interrupts();
  left_state = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  right_state = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
}

void publishEncoderRaw()
{
  const uint32_t now_ms = millis();
  if (now_ms - last_encoder_raw_ms < ENCODER_RAW_PERIOD_MS) {
    return;
  }
  last_encoder_raw_ms = now_ms;

  int32_t left_ticks = 0;
  int32_t right_ticks = 0;
  uint8_t left_state = 0;
  uint8_t right_state = 0;
  readEncoderSnapshot(left_ticks, right_ticks, left_state, right_state);

  if (DEBUG_SERIAL) {
    Serial.printf("ENC Lstate=%u Rstate=%u Lticks=%d Rticks=%d\n", left_state, right_state, left_ticks, right_ticks);
  }

  const int64_t stamp_ms = rmw_uros_epoch_millis();
  encoder_raw_msg.header.stamp.sec = stamp_ms / 1000;
  encoder_raw_msg.header.stamp.nanosec = (stamp_ms % 1000) * 1000000;
  encoder_raw_msg.vector.x = (double)left_state;
  encoder_raw_msg.vector.y = (double)right_state;
  encoder_raw_msg.vector.z = (double)((left_ticks - right_ticks) & 0xffff);
  rcl_publish(&encoder_raw_pub, &encoder_raw_msg, NULL);
}

float clampFloat(float value, float min_value, float max_value)
{
  if (value < min_value) {
    return min_value;
  }
  if (value > max_value) {
    return max_value;
  }
  return value;
}

float yawToQuaternionZ(float yaw)
{
  return sinf(yaw * 0.5f);
}

float yawToQuaternionW(float yaw)
{
  return cosf(yaw * 0.5f);
}

void updateTargetsFromCmdVel()
{
  const float previous_left_target_rad_s = left_wheel.target_rad_s;
  const float previous_right_target_rad_s = right_wheel.target_rad_s;
  const float left_linear_m_s =
    target_linear_m_s - (target_angular_rad_s * WHEEL_SEPARATION_M * 0.5f);
  const float right_linear_m_s =
    target_linear_m_s + (target_angular_rad_s * WHEEL_SEPARATION_M * 0.5f);

  left_wheel.target_rad_s =
    clampFloat(left_linear_m_s / WHEEL_RADIUS_M, -MAX_WHEEL_SPEED_RAD_S, MAX_WHEEL_SPEED_RAD_S);
  right_wheel.target_rad_s =
    clampFloat(right_linear_m_s / WHEEL_RADIUS_M, -MAX_WHEEL_SPEED_RAD_S, MAX_WHEEL_SPEED_RAD_S);

  const bool left_direction_changed =
    (previous_left_target_rad_s > STOP_TARGET_EPS_RAD_S &&
     left_wheel.target_rad_s < -STOP_TARGET_EPS_RAD_S) ||
    (previous_left_target_rad_s < -STOP_TARGET_EPS_RAD_S &&
     left_wheel.target_rad_s > STOP_TARGET_EPS_RAD_S);
  const bool right_direction_changed =
    (previous_right_target_rad_s > STOP_TARGET_EPS_RAD_S &&
     right_wheel.target_rad_s < -STOP_TARGET_EPS_RAD_S) ||
    (previous_right_target_rad_s < -STOP_TARGET_EPS_RAD_S &&
     right_wheel.target_rad_s > STOP_TARGET_EPS_RAD_S);

  if (left_direction_changed) {
    resetWheelController(left_wheel);
  }
  if (right_direction_changed) {
    resetWheelController(right_wheel);
  }
}

int computePwm(WheelState &wheel, float dt_s, float kp)
{
  if (fabsf(wheel.target_rad_s) < STOP_TARGET_EPS_RAD_S) {
    resetWheelController(wheel);
    return 0;
  }

  const float error = wheel.target_rad_s - wheel.measured_rad_s;
  wheel.integral = clampFloat(wheel.integral + error * dt_s, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  const float derivative = (error - wheel.previous_error) / dt_s;
  wheel.previous_error = error;

  const float output = kp * error + KI * wheel.integral + KD * derivative;
  return static_cast<int>(clampFloat(output, -MAX_PWM, MAX_PWM));
}

void updateControl()
{
  const uint32_t now_ms = millis();
  if (now_ms - last_control_ms < CONTROL_PERIOD_MS) {
    return;
  }

  const float dt_s = (now_ms - last_control_ms) / 1000.0f;
  if (dt_s <= 0.0f) {
    return;
  }
  last_control_ms = now_ms;

  if (now_ms - last_cmd_vel_ms > CMD_VEL_TIMEOUT_MS) {
    target_linear_m_s = 0.0f;
    target_angular_rad_s = 0.0f;
    resetWheelController(left_wheel);
    resetWheelController(right_wheel);
  }

  updateTargetsFromCmdVel();

  int32_t left_ticks = 0;
  int32_t right_ticks = 0;
  uint8_t left_state = 0;
  uint8_t right_state = 0;
  readEncoderSnapshot(left_ticks, right_ticks, left_state, right_state);

  const int32_t left_delta_ticks = left_ticks - left_wheel.previous_ticks;
  const int32_t right_delta_ticks = right_ticks - right_wheel.previous_ticks;
  left_wheel.previous_ticks = left_ticks;
  right_wheel.previous_ticks = right_ticks;

  left_wheel.measured_rad_s =
    (left_delta_ticks * MIRS_TWO_PI) / (ENCODER_TICKS_PER_REV * dt_s);
  right_wheel.measured_rad_s =
    (right_delta_ticks * MIRS_TWO_PI) / (ENCODER_TICKS_PER_REV * dt_s);

  if (raw_pwm_active) {
    if (now_ms - last_raw_pwm_ms <= RAW_PWM_TIMEOUT_MS) {
      target_linear_m_s = 0.0f;
      target_angular_rad_s = 0.0f;
      resetWheelController(left_wheel);
      resetWheelController(right_wheel);
      setMotor(
        LEFT_PWM_CHANNEL, LEFT_DIR_PIN, LEFT_FORWARD_DIR_LEVEL, raw_left_pwm);
      setMotor(
        RIGHT_PWM_CHANNEL, RIGHT_DIR_PIN, RIGHT_FORWARD_DIR_LEVEL, raw_right_pwm);
      applied_left_pwm = constrain(raw_left_pwm, -MAX_PWM, MAX_PWM);
      applied_right_pwm = constrain(raw_right_pwm, -MAX_PWM, MAX_PWM);
      control_mode = 2;
      motor_output_msg.x = applied_left_pwm;
      motor_output_msg.y = applied_right_pwm;
      motor_output_msg.z = control_mode;
      rcl_publish(&motor_output_pub, &motor_output_msg, NULL);
      return;
    }
    raw_pwm_active = false;
    raw_left_pwm = 0;
    raw_right_pwm = 0;
  }

  const int left_pwm = computePwm(left_wheel, dt_s, LEFT_KP);
  const int right_pwm = computePwm(right_wheel, dt_s, RIGHT_KP);
  if (DEBUG_SERIAL) {
    Serial.printf("CTRL dt=%.3f Lmeas=%.3f Rmeas=%.3f Ltar=%.3f Rtar=%.3f Lpwm=%d Rpwm=%d\n",
                  dt_s, left_wheel.measured_rad_s, right_wheel.measured_rad_s,
                  left_wheel.target_rad_s, right_wheel.target_rad_s,
                  left_pwm, right_pwm);
  }
  setMotor(LEFT_PWM_CHANNEL, LEFT_DIR_PIN, LEFT_FORWARD_DIR_LEVEL, left_pwm);
  setMotor(RIGHT_PWM_CHANNEL, RIGHT_DIR_PIN, RIGHT_FORWARD_DIR_LEVEL, right_pwm);
  applied_left_pwm = left_pwm;
  applied_right_pwm = right_pwm;
  control_mode = (left_pwm != 0 || right_pwm != 0) ? 1 : 0;
  motor_output_msg.x = applied_left_pwm;
  motor_output_msg.y = applied_right_pwm;
  motor_output_msg.z = control_mode;
  rcl_publish(&motor_output_pub, &motor_output_msg, NULL);
}

void updateOdometry()
{
  const uint32_t now_ms = millis();
  if (now_ms - last_odom_ms < ODOM_PERIOD_MS) {
    return;
  }

  const float dt_s = (now_ms - last_odom_ms) / 1000.0f;
  last_odom_ms = now_ms;

  int32_t left_ticks = 0;
  int32_t right_ticks = 0;
  uint8_t left_state = 0;
  uint8_t right_state = 0;
  readEncoderSnapshot(left_ticks, right_ticks, left_state, right_state);

  const int32_t left_delta_ticks = left_ticks - left_wheel.previous_odom_ticks;
  const int32_t right_delta_ticks = right_ticks - right_wheel.previous_odom_ticks;
  left_wheel.previous_odom_ticks = left_ticks;
  right_wheel.previous_odom_ticks = right_ticks;

  const float left_distance_m =
    (left_delta_ticks * MIRS_TWO_PI * WHEEL_RADIUS_M) / ENCODER_TICKS_PER_REV;
  const float right_distance_m =
    (right_delta_ticks * MIRS_TWO_PI * WHEEL_RADIUS_M) / ENCODER_TICKS_PER_REV;
  const float linear_delta_m = (left_distance_m + right_distance_m) * 0.5f;
  const float angular_delta_rad = (right_distance_m - left_distance_m) / WHEEL_SEPARATION_M;
  const float left_v_m_s = left_distance_m / dt_s;
  const float right_v_m_s = right_distance_m / dt_s;
  const float linear_m_s = (left_v_m_s + right_v_m_s) * 0.5f;
  const float angular_rad_s = (right_v_m_s - left_v_m_s) / WHEEL_SEPARATION_M;

  const float mid_yaw_rad = robot_yaw_rad + angular_delta_rad * 0.5f;
  robot_x_m += linear_delta_m * cosf(mid_yaw_rad);
  robot_y_m += linear_delta_m * sinf(mid_yaw_rad);
  robot_yaw_rad += angular_delta_rad;

  const int64_t stamp_ms = rmw_uros_epoch_millis();
  odom_msg.header.stamp.sec = stamp_ms / 1000;
  odom_msg.header.stamp.nanosec = (stamp_ms % 1000) * 1000000;
  odom_msg.pose.pose.position.x = robot_x_m;
  odom_msg.pose.pose.position.y = robot_y_m;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation.x = 0.0;
  odom_msg.pose.pose.orientation.y = 0.0;
  odom_msg.pose.pose.orientation.z = yawToQuaternionZ(robot_yaw_rad);
  odom_msg.pose.pose.orientation.w = yawToQuaternionW(robot_yaw_rad);
  odom_msg.twist.twist.linear.x = linear_m_s;
  odom_msg.twist.twist.angular.z = angular_rad_s;

  rcl_publish(&odom_pub, &odom_msg, NULL);

  wheel_ticks_msg.header.stamp = odom_msg.header.stamp;
  wheel_ticks_msg.vector.x = static_cast<double>(left_ticks);
  wheel_ticks_msg.vector.y = static_cast<double>(right_ticks);
  wheel_ticks_msg.vector.z = 0.0;
  rcl_publish(&wheel_ticks_pub, &wheel_ticks_msg, NULL);

  wheel_velocity_msg.header.stamp = odom_msg.header.stamp;
  wheel_velocity_msg.vector.x = left_v_m_s;
  wheel_velocity_msg.vector.y = right_v_m_s;
  wheel_velocity_msg.vector.z = 0.0;
  rcl_publish(&wheel_velocity_pub, &wheel_velocity_msg, NULL);

  tf_transform.header.stamp = odom_msg.header.stamp;
  tf_transform.transform.translation.x = robot_x_m;
  tf_transform.transform.translation.y = robot_y_m;
  tf_transform.transform.translation.z = 0.0;
  tf_transform.transform.rotation = odom_msg.pose.pose.orientation;
  rcl_publish(&tf_pub, &tf_msg, NULL);
}

void cmdVelCallback(const void *msg_in)
{
  const geometry_msgs__msg__Twist *msg =
    static_cast<const geometry_msgs__msg__Twist *>(msg_in);
  target_linear_m_s = msg->linear.x;
  target_angular_rad_s = msg->angular.z;
  last_cmd_vel_ms = millis();
}

void motorPwmCallback(const void *msg_in)
{
  const geometry_msgs__msg__Vector3 *msg =
    static_cast<const geometry_msgs__msg__Vector3 *>(msg_in);
  raw_left_pwm = static_cast<int>(msg->x);
  raw_right_pwm = static_cast<int>(msg->y);
  raw_pwm_active = true;
  last_raw_pwm_ms = millis();

  if (DEBUG_SERIAL) {
    Serial.printf("RAW_PWM recv L=%d R=%d\n", raw_left_pwm, raw_right_pwm);
  }
}

void setup()
{
  // Debug serial for local logging
  Serial.begin(115200);
  delay(50);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(LEFT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B_PIN, INPUT_PULLUP);
  ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(LEFT_PWM_PIN, LEFT_PWM_CHANNEL);
  ledcAttachPin(RIGHT_PWM_PIN, RIGHT_PWM_CHANNEL);

  stopMotors();
  last_cmd_vel_ms = millis();
  last_control_ms = millis();
  last_odom_ms = millis();
  last_encoder_raw_ms = millis();

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A_PIN), handleLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A_PIN), handleRightEncoder, CHANGE);

  set_microros_transports();
  while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
    stopMotors();
    delay(100);
  }

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rmw_uros_sync_session(1000));
  RCCHECK(rclc_node_init_default(&node, "mirs_diff_drive_controller", "", &support));

  RCCHECK(rclc_subscription_init_default(
    &cmd_vel_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/cmd_vel"));

  RCCHECK(rclc_subscription_init_default(
    &motor_pwm_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "/motor_pwm"));

  RCCHECK(rclc_publisher_init_default(
    &odom_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "/odom"));

  RCCHECK(rclc_publisher_init_default(
    &tf_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage),
    "/tf"));

  RCCHECK(rclc_publisher_init_default(
    &wheel_ticks_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "/wheel_ticks"));

  RCCHECK(rclc_publisher_init_default(
    &encoder_raw_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "/encoder_raw"));

  RCCHECK(rclc_publisher_init_default(
    &wheel_velocity_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "/wheel_velocity"));

  RCCHECK(rclc_publisher_init_default(
    &motor_output_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "/motor_output"));

  rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_link");
  rosidl_runtime_c__String__assign(&wheel_ticks_msg.header.frame_id, "base_link");
  rosidl_runtime_c__String__assign(&encoder_raw_msg.header.frame_id, "base_link");
  rosidl_runtime_c__String__assign(&wheel_velocity_msg.header.frame_id, "base_link");
  rosidl_runtime_c__String__assign(&tf_transform.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&tf_transform.child_frame_id, "base_link");
  tf_msg.transforms.data = &tf_transform;
  tf_msg.transforms.size = 1;
  tf_msg.transforms.capacity = 1;

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor,
    &cmd_vel_sub,
    &cmd_vel_msg,
    &cmdVelCallback,
    ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor,
    &motor_pwm_sub,
    &motor_pwm_msg,
    &motorPwmCallback,
    ON_NEW_DATA));
}

void loop()
{
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
  updateControl();
  updateOdometry();
  publishEncoderRaw();
}
