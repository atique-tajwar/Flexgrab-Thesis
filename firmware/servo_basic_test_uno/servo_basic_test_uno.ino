/*
  servo_basic_test_uno.ino  -  simplest servo check on an Arduino Uno / Nano
  Moves the servo between two positions every 2 s and prints what it sends.

  Wiring:  servo signal (yellow/orange) -> pin 9
           servo +  (red)               -> bench supply + (6-6.6 V), NOT the Uno 5V pin
           servo -  (brown/black)       -> bench supply -  AND  Uno GND
*/

#include <Servo.h>

const int SERVO_PIN = 9;
const int POS_A = 500;   // us, fully open on your gripper
const int POS_B = 700;   // us, keep this before the fingers touch anything

Servo servo;

void setup() {
  Serial.begin(115200);
  servo.attach(SERVO_PIN, 500, 2500);   // allow the full 500-2500 us range
  Serial.println("Servo test on pin 9");
}

void loop() {
  Serial.print("-> "); Serial.print(POS_A); Serial.println(" us");
  servo.writeMicroseconds(POS_A);
  delay(2000);
  Serial.print("-> "); Serial.print(POS_B); Serial.println(" us");
  servo.writeMicroseconds(POS_B);
  delay(2000);
}
