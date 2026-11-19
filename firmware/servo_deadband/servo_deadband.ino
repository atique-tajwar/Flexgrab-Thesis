/*
  servo_deadband.ino  -  servo deadband bench for FlexGrab (FT5330M)
  Board: classic ESP32 DevKit v1, Arduino core 2.x or 3.x, no extra library.

  Servo signal -> GPIO 25. Servo +/- -> 6-6.6 V supply. Supply GND -> ESP32 GND.
  Fit a light pointer (about 15 cm) to the horn, NOT the gripper.

  Pulse resolution: 18-bit LEDC at 50 Hz = 0.076 us per count, so 0.5 us steps are real.

  Serial: 115200 baud. Works in Arduino Serial Monitor (type key + Enter)
  or PuTTY (keys act instantly).

  Keys
    +   step pulse UP by the current step size
    -   step pulse DOWN
    m   MARK: "the pointer just moved" (logs the pulse and the direction of the last step)
    n   start a NEW trial (resets the trial's marks, numbers trials)
    h   go to 1500 us
    s   cycle the step size: 0.5 -> 1 -> 2 -> 5 -> 10 -> 0.5 us
    p   print the current pulse
    1200 + Enter   (any number 500-2500) jump straight to that pulse in us

  Every MARK prints a CSV line you can paste into a file:
    MARK,trial,mark_no,dir,pulse_us
  and after each pair of marks (one up, one down) it prints
    WIDTH,trial,up_us,down_us,width_us
*/

#include <Arduino.h>

const int   SERVO_PIN  = 25;
const int   SERVO_FREQ = 50;
const int   SERVO_RES  = 18;          // bits
const int   LEDC_CH    = 0;           // core 2.x only
const float PULSE_LO   = 500.0;
const float PULSE_HI   = 2500.0;

const float steps[] = {0.5, 1.0, 2.0, 5.0, 10.0};
int   stepIdx = 0;
float pulse   = 1500.0;
int   lastDir = 0;                    // +1 up, -1 down
int   trial   = 1;
int   markNo  = 0;
float upMark  = NAN, downMark = NAN;
String buf = "";

void writePulse(float us) {
  if (us < PULSE_LO) us = PULSE_LO;
  if (us > PULSE_HI) us = PULSE_HI;
  pulse = us;
  const float period = 1000000.0 / SERVO_FREQ;
  uint32_t duty = (uint32_t)(us / period * ((1UL << SERVO_RES) - 1) + 0.5);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(LEDC_CH, duty);
#endif
}

void show() {
  Serial.printf("pulse %.2f us   step %.1f us   trial %d\n", pulse, steps[stepIdx], trial);
}

void mark() {
  markNo++;
  const char *d = lastDir > 0 ? "up" : (lastDir < 0 ? "down" : "none");
  Serial.printf("MARK,%d,%d,%s,%.2f\n", trial, markNo, d, pulse);
  if (lastDir > 0) upMark = pulse;
  if (lastDir < 0) downMark = pulse;
  if (!isnan(upMark) && !isnan(downMark)) {
    Serial.printf("WIDTH,%d,%.2f,%.2f,%.2f\n", trial, upMark, downMark, fabs(upMark - downMark));
    upMark = downMark = NAN;
  }
}

void handleKey(char c) {
  switch (c) {
    case '+': lastDir = +1; writePulse(pulse + steps[stepIdx]); show(); break;
    case '-': lastDir = -1; writePulse(pulse - steps[stepIdx]); show(); break;
    case 'm': case 'M': mark(); break;
    case 'n': case 'N':
      trial++; markNo = 0; upMark = downMark = NAN;
      Serial.printf("--- trial %d ---\n", trial); break;
    case 'h': case 'H': lastDir = 0; writePulse(1500.0); show(); break;
    case 's': case 'S': stepIdx = (stepIdx + 1) % 5; show(); break;
    case 'p': case 'P': show(); break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(LEDC_CH, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(SERVO_PIN, LEDC_CH);
#endif
  writePulse(1500.0);
  Serial.println();
  Serial.println("Servo deadband bench. Keys: + - m n h s p, or type a pulse in us + Enter");
  Serial.println("CSV: MARK,trial,mark_no,dir,pulse_us  |  WIDTH,trial,up_us,down_us,width_us");
  show();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf.trim();
      if (buf.length() > 0) {
        float v = buf.toFloat();
        if (v >= PULSE_LO && v <= PULSE_HI) { lastDir = 0; writePulse(v); show(); }
        else Serial.println("  pulse must be 500-2500 us");
      }
      buf = "";
    } else if (isdigit(c) || c == '.') {
      if (buf.length() < 10) buf += c;
    } else {
      handleKey(c);
    }
  }
}
