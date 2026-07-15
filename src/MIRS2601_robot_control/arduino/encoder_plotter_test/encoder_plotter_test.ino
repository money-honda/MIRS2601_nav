#include <Arduino.h>

constexpr uint8_t LEFT_ENCODER_A_PIN = 18;
constexpr uint8_t LEFT_ENCODER_B_PIN = 19;
constexpr uint8_t RIGHT_ENCODER_A_PIN = 16;
constexpr uint8_t RIGHT_ENCODER_B_PIN = 17;

constexpr uint32_t SERIAL_BAUDRATE = 115200;
constexpr uint32_t PLOT_PERIOD_MS = 50;

struct EncoderState {
  volatile int32_t ticks = 0;
  volatile uint8_t state = 0;
};

EncoderState left_encoder;
EncoderState right_encoder;

uint32_t last_plot_ms = 0;
int32_t last_left_ticks = 0;
int32_t last_right_ticks = 0;

uint8_t IRAM_ATTR readEncoderState(uint8_t pin_a, uint8_t pin_b)
{
  return (digitalRead(pin_a) << 1) | digitalRead(pin_b);
}

int8_t IRAM_ATTR quadratureDelta(uint8_t previous_state, uint8_t current_state)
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

void IRAM_ATTR handleLeftEncoder()
{
  const uint8_t state = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  left_encoder.ticks += quadratureDelta(left_encoder.state, state);
  left_encoder.state = state;
}

void IRAM_ATTR handleRightEncoder()
{
  const uint8_t state = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
  right_encoder.ticks += quadratureDelta(right_encoder.state, state);
  right_encoder.state = state;
}

void readSnapshot(
  int32_t &left_ticks,
  int32_t &right_ticks,
  uint8_t &left_state,
  uint8_t &right_state)
{
  noInterrupts();
  left_ticks = left_encoder.ticks;
  right_ticks = right_encoder.ticks;
  left_state = left_encoder.state;
  right_state = right_encoder.state;
  interrupts();
}

void resetCounts()
{
  noInterrupts();
  left_encoder.ticks = 0;
  right_encoder.ticks = 0;
  left_encoder.state = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  right_encoder.state = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);
  interrupts();
  last_left_ticks = 0;
  last_right_ticks = 0;
}

void setup()
{
  Serial.begin(SERIAL_BAUDRATE);
  delay(200);

  pinMode(LEFT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B_PIN, INPUT_PULLUP);

  left_encoder.state = readEncoderState(LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  right_encoder.state = readEncoderState(RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A_PIN), handleLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_B_PIN), handleLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A_PIN), handleRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_B_PIN), handleRightEncoder, CHANGE);

  last_plot_ms = millis();
}

void loop()
{
  if (Serial.available() > 0 && Serial.read() == 'r') {
    resetCounts();
  }

  const uint32_t now_ms = millis();
  if (now_ms - last_plot_ms < PLOT_PERIOD_MS) {
    return;
  }

  const float dt_s = (now_ms - last_plot_ms) / 1000.0f;
  last_plot_ms = now_ms;

  int32_t left_ticks = 0;
  int32_t right_ticks = 0;
  uint8_t left_state = 0;
  uint8_t right_state = 0;
  readSnapshot(left_ticks, right_ticks, left_state, right_state);

  const int32_t left_delta = left_ticks - last_left_ticks;
  const int32_t right_delta = right_ticks - last_right_ticks;
  last_left_ticks = left_ticks;
  last_right_ticks = right_ticks;

  const float left_cps = left_delta / dt_s;
  const float right_cps = right_delta / dt_s;

  const uint8_t left_a = (left_state >> 1) & 0x01;
  const uint8_t left_b = left_state & 0x01;
  const uint8_t right_a = (right_state >> 1) & 0x01;
  const uint8_t right_b = right_state & 0x01;

  Serial.printf(
    "left_ticks:%ld right_ticks:%ld left_cps:%.1f right_cps:%.1f "
    "left_A:%u left_B:%u right_A:%u right_B:%u left_state:%u right_state:%u\n",
    left_ticks,
    right_ticks,
    left_cps,
    right_cps,
    left_a,
    left_b,
    right_a,
    right_b,
    left_state,
    right_state);
}
