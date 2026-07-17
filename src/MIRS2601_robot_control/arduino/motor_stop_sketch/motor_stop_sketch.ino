#include <Arduino.h>

// Pins (match current test mapping)
constexpr uint8_t LEFT_PWM_PIN = 33;
constexpr uint8_t LEFT_DIR_PIN = 32;
constexpr uint8_t RIGHT_PWM_PIN = 26;
constexpr uint8_t RIGHT_DIR_PIN = 27;
constexpr uint8_t LEFT_PWM_CHANNEL = 0;
constexpr uint8_t RIGHT_PWM_CHANNEL = 1;
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

void setup() {
	Serial.begin(115200);
	delay(50);
	pinMode(LEFT_PWM_PIN, OUTPUT);
	pinMode(LEFT_DIR_PIN, OUTPUT);
	pinMode(RIGHT_PWM_PIN, OUTPUT);
	pinMode(RIGHT_DIR_PIN, OUTPUT);
	ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
	ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
	ledcAttachPin(LEFT_PWM_PIN, LEFT_PWM_CHANNEL);
	ledcAttachPin(RIGHT_PWM_PIN, RIGHT_PWM_CHANNEL);
	// Ensure DIR low
	digitalWrite(LEFT_DIR_PIN, LOW);
	digitalWrite(RIGHT_DIR_PIN, LOW);
	// Stop motors
	ledcWrite(LEFT_PWM_CHANNEL, 0);
	ledcWrite(RIGHT_PWM_CHANNEL, 0);
	Serial.println("MOTORS STOPPED");
}

void loop() {
	delay(1000);
}
