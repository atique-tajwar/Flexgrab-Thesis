/*
  servo_basic_test.ino  -  simplest possible servo check for the ESP32 DevKit v1
  No library needed. Moves the servo slowly between two positions forever
  and prints what it is sending.

  Wiring:  servo signal (yellow/orange) -> GPIO 25
           servo +  (red)               -> 6-6.6 V supply +
           servo -  (brown/black)       -> supply -  AND  ESP32 GND
*/

#include <Arduino.h>

const int SERVO_PIN = 25;
const int FREQ      = 50;     // Hz
const int RES       = 16;     // bits
const int CH        = 0;      // only for ESP32 core 2.x

// Two positions to move between. 500 = fully open on your gripper.
// Keep the second one BEFORE the fingers touch anything.
const int POS_A = 500;
const int POS_B = 700;

void writeUs(int us) {
  uint32_t duty = (uint32_t)((float)us / 20000.0f * 65535.0f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(CH, duty);
#endif
}

void setup() {
  Serial.begin(115200);
  delay(300);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool ok = ledcAttach(SERVO_PIN, FREQ, RES);
  Serial.printf("ledcAttach on GPIO %d: %s\n", SERVO_PIN, ok ? "OK" : "FAILED");
#else
  ledcSetup(CH, FREQ, RES);
  ledcAttachPin(SERVO_PIN, CH);
  Serial.println("ledc set up (core 2.x)");
#endif
}

void loop() {
  Serial.printf("-> %d us\n", POS_A);
  writeUs(POS_A);
  delay(2000);
  Serial.printf("-> %d us\n", POS_B);
  writeUs(POS_B);
  delay(2000);
}
