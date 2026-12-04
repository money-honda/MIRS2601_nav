#pragma once

#include <Arduino.h>

// Hardware-only configuration. This header must not depend on micro-ROS.
// Physical sides viewed from behind looking forward; wiring table updated 2026-10-14.
// Verify encoder direction by hand before motor operation.
#define PIN_ENC_A_L 21
#define PIN_ENC_B_L 23
#define PIN_ENC_A_R 16
#define PIN_ENC_B_R 18
// Motor output sides matched to the physical encoder sides by isolated trials.
#define PIN_DIR_R 33
#define PIN_PWM_R 32
#define PIN_DIR_L 27
#define PIN_PWM_L 26
#define ENCODER_PPR 2048.0 // Legacy define.h: 2048 A-phase pulses, CHANGE counting x2
#define ENCODER_COUNT_MULTIPLIER 2.0 // A-phase CHANGE: rising + falling
#define COUNTS_PER_REV (ENCODER_PPR * ENCODER_COUNT_MULTIPLIER)
#define ENABLE_RC_RECEIVER 0
// ESTOP_PIN unassigned. Confirm stop wiring before enabling.

#define PIN_BATT_1 36
#define PIN_BATT_2 39
#define VOLTAGE_DIVIDER_RATIO 5.545f
#define ADC_REF_VOLTAGE 3.3f
#define ADC_RESOLUTION 4095.0f

#define RC_LEFT_PIN    21
#define RC_MODE_SW_PIN 22
#define RC_RIGHT_PIN   23
#define RC_NUM_CHANNELS 3
#define CH_LEFT     0
#define CH_MODE_SW  1
#define CH_RIGHT    2
#define RC_PULSE_MIN 1000
#define RC_PULSE_MID 1500
#define RC_PULSE_MAX 2000
#define RC_PULSE_DEADZONE 40
#define RC_SIGNAL_TIMEOUT_MS 100
#define MAX_LINEAR_SPEED 0.8f
#define MAX_ANGULAR_SPEED 1.5f

namespace CugoParams {
constexpr float ENCODER_RESOLUTION = 2048.0f;
constexpr float REDUCTION_RATIO = 1.0f;
constexpr float WHEEL_RADIUS_L = 0.04f;
constexpr float WHEEL_RADIUS_R = 0.04f;
constexpr float TREAD = 0.397f;
}

// GPIO21/23 are now encoder inputs; RC requires a separate verified pin map.
#if ENABLE_RC_RECEIVER
#error "RC pin map conflicts with encoder GPIO21/23; remap before enabling RC"
#endif

// Temporary mode; restore only with the matching Pi runtime profile.
#define USE_ENCODER_FEEDBACK 0
