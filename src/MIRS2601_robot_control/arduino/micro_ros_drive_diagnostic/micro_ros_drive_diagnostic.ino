#include <micro_ros_arduino.h>

#include <geometry_msgs/msg/vector3.h>
#include <geometry_msgs/msg/vector3_stamped.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

constexpr uint8_t LEFT_PWM_PIN = 33;
constexpr uint8_t LEFT_DIR_PIN = 32;
constexpr uint8_t RIGHT_PWM_PIN = 26;
constexpr uint8_t RIGHT_DIR_PIN = 27;
constexpr uint8_t LEFT_PWM_CHANNEL = 0;
constexpr uint8_t RIGHT_PWM_CHANNEL = 1;
constexpr uint32_t PWM_FREQUENCY_HZ = 5000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;
constexpr int MAX_PWM = 220;
constexpr uint8_t LEFT_FORWARD_DIR_LEVEL = HIGH;
constexpr uint8_t RIGHT_FORWARD_DIR_LEVEL = HIGH;

constexpr uint8_t LEFT_ENCODER_A_PIN = 18;
constexpr uint8_t LEFT_ENCODER_B_PIN = 19;
constexpr uint8_t RIGHT_ENCODER_A_PIN = 16;
constexpr uint8_t RIGHT_ENCODER_B_PIN = 17;

// The previous program proven on this chassis counted only A-channel edges.
constexpr int8_t LEFT_ENCODER_DIRECTION = 1;
constexpr int8_t RIGHT_ENCODER_DIRECTION = -1;

constexpr uint32_t COMMAND_TIMEOUT_MS = 500;
constexpr uint32_t OUTPUT_UPDATE_PERIOD_MS = 20;
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;

rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_subscription_t motor_pwm_sub;
rcl_publisher_t wheel_ticks_pub;
rcl_publisher_t wheel_cps_pub;
rcl_publisher_t motor_output_pub;
rclc_executor_t executor;

geometry_msgs__msg__Vector3 motor_pwm_msg;
geometry_msgs__msg__Vector3Stamped wheel_ticks_msg;
geometry_msgs__msg__Vector3Stamped wheel_cps_msg;
geometry_msgs__msg__Vector3 motor_output_msg;

volatile int32_t left_ticks = 0;
volatile int32_t right_ticks = 0;

int requested_left_pwm = 0;
int requested_right_pwm = 0;
int applied_left_pwm = 0;
int applied_right_pwm = 0;
uint32_t last_command_ms = 0;
uint32_t last_output_update_ms = 0;
uint32_t last_telemetry_ms = 0;
int32_t previous_left_ticks = 0;
int32_t previous_right_ticks = 0;

#define RCCHECK(fn)          \
  {                          \
    rcl_ret_t temp_rc = fn;  \
    if ((temp_rc) != RCL_RET_OK) { errorLoop(); } \
  }

void setMotor(
  uint8_t channel,
  uint8_t direction_pin,
  uint8_t forward_direction_level,
  int pwm)
{
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  if (pwm == 0) {
    ledcWrite(channel, 0);
    return;
  }

  const uint8_t direction_level =
    pwm > 0 ? forward_direction_level : !forward_direction_level;
  digitalWrite(direction_pin, direction_level);
  ledcWrite(channel, abs(pwm));
}

void stopMotors()
{
  applied_left_pwm = 0;
  applied_right_pwm = 0;
  ledcWrite(LEFT_PWM_CHANNEL, 0);
  ledcWrite(RIGHT_PWM_CHANNEL, 0);
}

void errorLoop()
{
  stopMotors();
  while (true) {
    delay(100);
  }
}

int8_t IRAM_ATTR encoderDeltaOnA(uint8_t pin_a, uint8_t pin_b, int8_t direction)
{
  const int8_t delta = digitalRead(pin_a) == digitalRead(pin_b) ? 1 : -1;
  return direction * delta;
}

void IRAM_ATTR handleLeftEncoder()
{
  left_ticks += encoderDeltaOnA(
    LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN, LEFT_ENCODER_DIRECTION);
}

void IRAM_ATTR handleRightEncoder()
{
  right_ticks += encoderDeltaOnA(
    RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN, RIGHT_ENCODER_DIRECTION);
}

void readEncoderSnapshot(int32_t &left, int32_t &right)
{
  noInterrupts();
  left = left_ticks;
  right = right_ticks;
  interrupts();
}

void motorPwmCallback(const void *msg_in)
{
  const geometry_msgs__msg__Vector3 *msg =
    static_cast<const geometry_msgs__msg__Vector3 *>(msg_in);
  requested_left_pwm = constrain(static_cast<int>(msg->x), -MAX_PWM, MAX_PWM);
  requested_right_pwm = constrain(static_cast<int>(msg->y), -MAX_PWM, MAX_PWM);
  last_command_ms = millis();
}

void updateMotorOutput()
{
  const uint32_t now_ms = millis();
  if (now_ms - last_output_update_ms < OUTPUT_UPDATE_PERIOD_MS) {
    return;
  }
  last_output_update_ms = now_ms;

  if (now_ms - last_command_ms > COMMAND_TIMEOUT_MS) {
    requested_left_pwm = 0;
    requested_right_pwm = 0;
  }

  applied_left_pwm = requested_left_pwm;
  applied_right_pwm = requested_right_pwm;
  setMotor(
    LEFT_PWM_CHANNEL, LEFT_DIR_PIN, LEFT_FORWARD_DIR_LEVEL, applied_left_pwm);
  setMotor(
    RIGHT_PWM_CHANNEL, RIGHT_DIR_PIN, RIGHT_FORWARD_DIR_LEVEL, applied_right_pwm);
}

void publishTelemetry()
{
  const uint32_t now_ms = millis();
  if (now_ms - last_telemetry_ms < TELEMETRY_PERIOD_MS) {
    return;
  }

  const float dt_s = (now_ms - last_telemetry_ms) / 1000.0f;
  last_telemetry_ms = now_ms;

  int32_t current_left_ticks = 0;
  int32_t current_right_ticks = 0;
  readEncoderSnapshot(current_left_ticks, current_right_ticks);

  const int32_t left_delta = current_left_ticks - previous_left_ticks;
  const int32_t right_delta = current_right_ticks - previous_right_ticks;
  previous_left_ticks = current_left_ticks;
  previous_right_ticks = current_right_ticks;

  const int64_t stamp_ms = rmw_uros_epoch_millis();
  wheel_ticks_msg.header.stamp.sec = stamp_ms / 1000;
  wheel_ticks_msg.header.stamp.nanosec = (stamp_ms % 1000) * 1000000;
  wheel_ticks_msg.vector.x = static_cast<double>(current_left_ticks);
  wheel_ticks_msg.vector.y = static_cast<double>(current_right_ticks);
  wheel_ticks_msg.vector.z = 0.0;

  wheel_cps_msg.header.stamp = wheel_ticks_msg.header.stamp;
  wheel_cps_msg.vector.x = left_delta / dt_s;
  wheel_cps_msg.vector.y = right_delta / dt_s;
  wheel_cps_msg.vector.z = 0.0;

  motor_output_msg.x = static_cast<double>(applied_left_pwm);
  motor_output_msg.y = static_cast<double>(applied_right_pwm);
  motor_output_msg.z =
    (now_ms - last_command_ms <= COMMAND_TIMEOUT_MS) ? 1.0 : 0.0;

  rcl_publish(&wheel_ticks_pub, &wheel_ticks_msg, NULL);
  rcl_publish(&wheel_cps_pub, &wheel_cps_msg, NULL);
  rcl_publish(&motor_output_pub, &motor_output_msg, NULL);
}

void setup()
{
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

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A_PIN), handleLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A_PIN), handleRightEncoder, CHANGE);

  last_command_ms = millis() - COMMAND_TIMEOUT_MS - 1;
  last_output_update_ms = millis();
  last_telemetry_ms = millis();

  set_microros_transports();
  while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
    stopMotors();
    delay(100);
  }

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "mirs_drive_diagnostic", "", &support));

  RCCHECK(rclc_subscription_init_default(
    &motor_pwm_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "/motor_pwm"));
  RCCHECK(rclc_publisher_init_default(
    &wheel_ticks_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "/wheel_ticks"));
  RCCHECK(rclc_publisher_init_default(
    &wheel_cps_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "/wheel_cps"));
  RCCHECK(rclc_publisher_init_default(
    &motor_output_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "/motor_output"));

  rosidl_runtime_c__String__assign(&wheel_ticks_msg.header.frame_id, "base_link");
  rosidl_runtime_c__String__assign(&wheel_cps_msg.header.frame_id, "base_link");

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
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
  updateMotorOutput();
  publishTelemetry();
}
