/*
 * mirs_esp_pio - micro-ROS ESP32 メインプログラム
 *
 * トピック:
 *   Subscribe: /cmd_vel  (geometry_msgs/Twist)
 *              /params   (mirs_msgs/BasicParam)
 *   Publish:  /encoder   (std_msgs/Int32MultiArray)  - エンコーダーカウント
 *             /vel       (std_msgs/Float64MultiArray) - 現在速度 [m/s]
 *             /vlt       (std_msgs/Float64MultiArray) - バッテリー電圧 [V]
 */

#include <micro_ros_platformio.h>
#include <Arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <mirs_msgs/msg/basic_param.h>

#include "hardware_config.hpp"
#include "open_loop_control.hpp"
#include "RcReceiver.hpp"
#include "VoltageSensor.hpp"
#include "SafetyEstop.hpp"

// ============================================================
// 設定
// ============================================================
#define ROS_DOMAIN_ID             90
#define WATCHDOG_TIMEOUT          (USE_ENCODER_FEEDBACK ? 1000 : 300)    // [ms] cmd_vel 無受信でWatchdog発火
#define TIMER_INTERVAL_MS         15      // [ms] 制御・パブリッシュ周期
#define PUBLISH_DIVIDER           4       // テレメトリはこの回数に1回パブリッシュ
#define ENABLE_VOLTAGE_CUTOFF     0       // 電圧カットオフ有効化 (配線確認後 1 に変更)
#define VOLTAGE_CUTOFF_THRESHOLD  20.0f   // [V]

// ============================================================
// PIDゲイン・車体パラメータ (/params トピックで動的更新可能)
// ============================================================
double RKP = 40.0, RKI = 15.0, RKD = 0.0;
double LKP = 40.0, LKI = 15.0, LKD = 0.0;
double WHEEL_RADIUS = 0.04;   // [m]
double WHEEL_BASE   = 0.397;   // [m]

// ============================================================
// グローバル変数
// ============================================================
volatile int32_t count_l = 0, count_r = 0;   // エンコーダーカウント (割り込みから更新)
double diag_pwm_l = 0, diag_pwm_r = 0;
bool diag_attach_l = false, diag_attach_r = false;
double r_vel = 0, l_vel = 0;                  // 現在速度 [m/s]
double r_vel_cmd = 0, l_vel_cmd = 0;          // 速度指令 [m/s]
float  linear_x = 0, angular_z = 0;           // /cmd_vel から受信した速度指令
int32_t prev_count_l = 0, prev_count_r = 0;
float r_err_sum = 0, l_err_sum = 0;           // PID 積分項
float prev_r_err = 0, prev_l_err = 0;         // PID 微分項

uint32_t lastCalledAt = 0;                    // ウォッチドッグ用タイムスタンプ

enum ControlMode : uint8_t { MODE_MANUAL, MODE_ROS2 };
volatile ControlMode control_mode = ENABLE_RC_RECEIVER ? MODE_MANUAL : MODE_ROS2;

RcReceiver    rc_receiver;
VoltageSensor voltage_sensor_1, voltage_sensor_2;
SafetyEstop   safety_estop;

// ============================================================
// micro-ROS オブジェクト
// ============================================================
rcl_allocator_t allocator;
rclc_support_t  support;
rcl_node_t      node;
rclc_executor_t executor;
rcl_timer_t     timer;

rcl_publisher_t    enc_pub, vel_pub, vlt_pub, rc_debug_pub;
rcl_subscription_t cmd_vel_sub, param_sub;

std_msgs__msg__Int32MultiArray   enc_msg;
std_msgs__msg__Float64MultiArray vel_msg, vlt_msg, rc_debug_msg;
geometry_msgs__msg__Twist        cmd_vel_msg;
mirs_msgs__msg__BasicParam       param_msg;

// ============================================================
// エンコーダー割り込みハンドラ
// ============================================================
// Preserve each physical input pair's verified forward-positive decoding.
static void IRAM_ATTR enc_change_l() {
    if (digitalRead(PIN_ENC_A_L) == digitalRead(PIN_ENC_B_L)) count_l = count_l + 1;
    else count_l = count_l - 1;
}
static void IRAM_ATTR enc_change_r() {
    if (digitalRead(PIN_ENC_A_R) == digitalRead(PIN_ENC_B_R)) count_r = count_r - 1;
    else count_r = count_r + 1;
}

// ============================================================
// 速度計算
// ============================================================
static void calculate_vel() {
    static uint32_t previous_sample_us = 0;
    static bool sample_initialized = false;
    const uint32_t sample_us = micros();
    const int32_t sample_l = count_l;
    const int32_t sample_r = count_r;
    if (!sample_initialized) {
        previous_sample_us = sample_us;
        prev_count_l = sample_l;
        prev_count_r = sample_r;
        sample_initialized = true;
        l_vel = r_vel = 0;
        return;
    }
    // Unsigned subtraction also handles micros() wraparound.
    const uint32_t elapsed_us = sample_us - previous_sample_us;
    if (elapsed_us == 0) return;
    const int32_t dl = sample_l - prev_count_l;
    const int32_t dr = sample_r - prev_count_r;
    prev_count_l = sample_l;
    prev_count_r = sample_r;
    previous_sample_us = sample_us;
    // Executor/serial work can delay callbacks; use actual sample time.
    const double dt = elapsed_us * 1e-6;
    l_vel = (dl / COUNTS_PER_REV) * 2.0 * PI * WHEEL_RADIUS / dt;
    r_vel = (dr / COUNTS_PER_REV) * 2.0 * PI * WHEEL_RADIUS / dt;
}

// ============================================================
// PID 制御 + モーター出力
// ============================================================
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

// ============================================================
// RC 入力から速度指令を更新
// ============================================================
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

// ============================================================
// micro-ROS コールバック
// ============================================================
void cmd_vel_callback(const void *msgin) {
    const auto *msg = (const geometry_msgs__msg__Twist *)msgin;
    linear_x  = msg->linear.x;
    angular_z = msg->angular.z;
    lastCalledAt = millis();
}

void param_callback(const void *msgin) {
    const auto *p = (const mirs_msgs__msg__BasicParam *)msgin;
    WHEEL_RADIUS = p->wheel_radius;
    WHEEL_BASE   = p->wheel_base;
    RKP = p->rkp; RKI = p->rki; RKD = p->rkd;
    LKP = p->lkp; LKI = p->lki; LKD = p->lkd;
}

void timer_callback(rcl_timer_t * /*timer*/, int64_t /*last_call_time*/) {
    update_rc_command();

    // ROS2 モード時のウォッチドッグ
    if (control_mode == MODE_ROS2 && (millis() - lastCalledAt) > WATCHDOG_TIMEOUT) {
        r_vel_cmd = l_vel_cmd = 0;
    }

    pid_control();

    // パブリッシュ (テレメトリは PUBLISH_DIVIDER 回に 1 回)
    enc_msg.data.data[0] = count_l;
    enc_msg.data.data[1] = count_r;
    vel_msg.data.data[0] = l_vel;
    vel_msg.data.data[1] = r_vel;

    static uint8_t div_cnt = 0;
    if (++div_cnt >= PUBLISH_DIVIDER) {
        div_cnt = 0;

        float v1 = voltage_sensor_1.readVoltage();
        float v2 = voltage_sensor_2.readVoltage();

#if ENABLE_VOLTAGE_CUTOFF
        if (v1 < VOLTAGE_CUTOFF_THRESHOLD || v2 < VOLTAGE_CUTOFF_THRESHOLD) {
            SafetyEstop::trigger();
        }
#endif

        vlt_msg.data.data[0] = v1;
        vlt_msg.data.data[1] = v2;

        // RC デバッグ情報: [0:ChLeft_us, 1:ChMode_us, 2:ChRight_us, 3:l_vel_cmd, 4:r_vel_cmd, 5:Mode(0:Manual,1:ROS2)]
        rc_debug_msg.data.data[0] = (double)rc_receiver.getPulseWidth(CH_LEFT);
        rc_debug_msg.data.data[1] = (double)rc_receiver.getPulseWidth(CH_MODE_SW);
        rc_debug_msg.data.data[2] = (double)rc_receiver.getPulseWidth(CH_RIGHT);
        rc_debug_msg.data.data[3] = l_vel_cmd;
        rc_debug_msg.data.data[4] = r_vel_cmd;
        rc_debug_msg.data.data[5] = (control_mode == MODE_ROS2) ? 1.0 : 0.0;
        rc_debug_msg.data.data[6] = diag_pwm_l;
        rc_debug_msg.data.data[7] = diag_pwm_r;
        rc_debug_msg.data.data[8] = ledcRead(PIN_PWM_L);
        rc_debug_msg.data.data[9] = ledcRead(PIN_PWM_R);
        rc_debug_msg.data.data[10] = diag_attach_l;
        rc_debug_msg.data.data[11] = diag_attach_r;
        rc_debug_msg.data.data[12] = USE_ENCODER_FEEDBACK ? 1.0 : 0.0;

        (void)rcl_publish(&enc_pub, &enc_msg, NULL);
        (void)rcl_publish(&vel_pub, &vel_msg, NULL);
        (void)rcl_publish(&vlt_pub, &vlt_msg, NULL);
        (void)rcl_publish(&rc_debug_pub, &rc_debug_msg, NULL);
    }
}

// ============================================================
// micro-ROS セットアップ
// ============================================================
static void ros_setup() {
    Serial.begin(115200);
    set_microros_serial_transports(Serial);
    delay(2000);

    allocator = rcl_get_default_allocator();

    // ROS_DOMAIN_ID 設定 (Jazzy 以降)
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    (void)rcl_init_options_init(&init_options, allocator);
    (void)rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID);
    rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);

    rcl_node_options_t node_ops = rcl_node_get_default_options();
    rclc_node_init_with_options(&node, "ESP32_node", "", &support, &node_ops);

    // パブリッシャー
    rclc_publisher_init_default(&enc_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "/encoder");
    rclc_publisher_init_default(&vel_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/vel");
    rclc_publisher_init_default(&vlt_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/vlt");
    rclc_publisher_init_default(&rc_debug_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/rc_debug");

    // サブスクライバー
    rclc_subscription_init_default(&cmd_vel_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel_safe");
    rclc_subscription_init_default(&param_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(mirs_msgs, msg, BasicParam), "/params");

    // タイマー
    rclc_timer_init_default2(&timer, &support,
        RCL_MS_TO_NS(TIMER_INTERVAL_MS), timer_callback, true);

    // エグゼキューター: subscriber×2 + timer×1 = 3 ハンドル
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &param_sub,   &param_msg,   &param_callback,   ON_NEW_DATA);
    rclc_executor_add_timer(&executor, &timer);
}

// ============================================================
// メッセージバッファ確保
// ============================================================
static void alloc_messages() {
    enc_msg.data.capacity = 2; enc_msg.data.size = 2;
    enc_msg.data.data = (int32_t *)malloc(2 * sizeof(int32_t));
    enc_msg.data.data[0] = enc_msg.data.data[1] = 0;

    vel_msg.data.capacity = 2; vel_msg.data.size = 2;
    vel_msg.data.data = (double *)malloc(2 * sizeof(double));
    vel_msg.data.data[0] = vel_msg.data.data[1] = 0.0;

    vlt_msg.data.capacity = 2; vlt_msg.data.size = 2;
    vlt_msg.data.data = (double *)malloc(2 * sizeof(double));
    vlt_msg.data.data[0] = vlt_msg.data.data[1] = 0.0;

    rc_debug_msg.data.capacity = 13; rc_debug_msg.data.size = 13;
    rc_debug_msg.data.data = (double *)malloc(13 * sizeof(double));
    for (int i = 0; i < 13; i++) rc_debug_msg.data.data[i] = 0.0;
}

// ============================================================
// setup / loop
// ============================================================
void setup() {
    // エンコーダー
    for (uint8_t pin : {PIN_ENC_A_L, PIN_ENC_B_L, PIN_ENC_A_R, PIN_ENC_B_R}) {
        pinMode(pin, INPUT_PULLUP);
    }
    #if USE_ENCODER_FEEDBACK
    attachInterrupt(PIN_ENC_A_L, enc_change_l, CHANGE);
    attachInterrupt(PIN_ENC_A_R, enc_change_r, CHANGE);
    #endif

    // モーター PWM
    pinMode(PIN_DIR_R, OUTPUT);
    pinMode(PIN_DIR_L, OUTPUT);
    diag_attach_r = ledcAttach(PIN_PWM_R, 20000, 8);
    diag_attach_l = ledcAttach(PIN_PWM_L, 20000, 8);

    // 電圧センサー
    voltage_sensor_1.begin(PIN_BATT_1, VOLTAGE_DIVIDER_RATIO);
    voltage_sensor_2.begin(PIN_BATT_2, VOLTAGE_DIVIDER_RATIO);

    // RC レシーバー
#if ENABLE_RC_RECEIVER
    const uint8_t rc_pins[RC_NUM_CHANNELS] = {RC_LEFT_PIN, RC_MODE_SW_PIN, RC_RIGHT_PIN};
    rc_receiver.begin(rc_pins, RC_NUM_CHANNELS);
#endif

    // Hardware emergency stop is external to the ESP32.
    // No ESP32 stop-input pin: physical switch cuts the driver supply.

    alloc_messages();
    ros_setup();
}

void loop() {
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
}
