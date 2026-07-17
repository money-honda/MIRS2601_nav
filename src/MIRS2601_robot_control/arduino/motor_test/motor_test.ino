#include <Arduino.h>

// Pins updated per user: MD10C + AMT103 mapping
constexpr uint8_t LEFT_PWM_PIN = 33;
constexpr uint8_t LEFT_DIR_PIN = 32;
constexpr uint8_t RIGHT_PWM_PIN = 26;
constexpr uint8_t RIGHT_DIR_PIN = 27;
constexpr uint8_t LEFT_PWM_CHANNEL = 0;
constexpr uint8_t RIGHT_PWM_CHANNEL = 1;
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

// Encoder pins (user-provided)
// Left encoder moved to pins 18 (A) and 19 (B)
constexpr uint8_t LEFT_ENCODER_A_PIN = 18;
constexpr uint8_t LEFT_ENCODER_B_PIN = 19;
constexpr uint8_t RIGHT_ENCODER_A_PIN = 16;
constexpr uint8_t RIGHT_ENCODER_B_PIN = 17;

int32_t left_ticks = 0;
int32_t right_ticks = 0;
uint8_t left_prev = 0;
uint8_t right_prev = 0;

uint8_t readEncoderState(uint8_t pin_a, uint8_t pin_b)
{
  return (digitalRead(pin_a) << 1) | digitalRead(pin_b);
}

int8_t quadratureDelta(uint8_t previous_state, uint8_t current_state)
{
  const int8_t transition = (previous_state << 2) | current_state;
  switch (transition) {
    case 0b0001:
    case 0b0111:
    case 0b1110:
    case 0b1000:
      return 1;
    case 0b0010:
    case 0b1011:
    case 0b1101:
    case 0b0100:
      return -1;
    default:
      return 0;
  }
}

void setMotorRaw(uint8_t pwm_channel, uint8_t dir_pin, int pwm)
{
  // pwm: -255 .. 255
  pwm = constrain(pwm, -255, 255);
  digitalWrite(dir_pin, pwm >= 0 ? HIGH : LOW);
  ledcWrite(pwm_channel, abs(pwm));
}

unsigned long last_print = 0;
int left_pwm_command = 0;
int right_pwm_command = 0;

void setup() {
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

  left_prev = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  right_prev = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
}

void loop() {
  if (Serial.available() > 0) {
    const char command = Serial.read();
    if (command == 'l') {
      left_pwm_command = 160;
      right_pwm_command = 0;
    } else if (command == 'r') {
      left_pwm_command = 0;
      right_pwm_command = 160;
    } else if (command == 'f') {
      left_pwm_command = 160;
      right_pwm_command = 160;
    } else if (command == 's') {
      left_pwm_command = 0;
      right_pwm_command = 0;
    }
  }

  setMotorRaw(LEFT_PWM_CHANNEL, LEFT_DIR_PIN, left_pwm_command);
  setMotorRaw(RIGHT_PWM_CHANNEL, RIGHT_DIR_PIN, right_pwm_command);

  uint8_t ls = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  uint8_t rs = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
  left_ticks += quadratureDelta(left_prev, ls);
  right_ticks += quadratureDelta(right_prev, rs);
  left_prev = ls;
  right_prev = rs;

  unsigned long now = millis();
  if (now - last_print >= 200) {
    last_print = now;
    Serial.printf("TEST ENC Lstate=%u Rstate=%u Lticks=%ld Rticks=%ld Lpwm=%d Rpwm=%d\n",
                  ls, rs, left_ticks, right_ticks, left_pwm_command, right_pwm_command);
  }

  delay(2);
}
