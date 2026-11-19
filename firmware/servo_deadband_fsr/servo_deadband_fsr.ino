/*
  servo_deadband_fsr.ino  -  automatic servo deadband test, using the FSR as the detector
  Board: classic ESP32 DevKit v1 (Arduino core 2.x or 3.x, no extra library)

  Idea: the gripper lightly squeezes a rigid block. The firmware nudges the servo
  pulse up and down in 0.5 us steps (a triangle "staircase") and records the FSR
  after every step. After each change of direction the force stays flat for a few
  steps (the servo ignores them) before it moves again. The width of that flat
  part, in us, is the deadband. No judging by eye; the analysis is done afterwards.

  Wiring
    Servo signal -> GPIO 25        Servo power -> 6.6 V supply, supply GND -> ESP32 GND
    FSR divider  -> GPIO 34        (3.3V -> FSR -> GPIO34 -> 5050 ohm -> GND, 10 nF GPIO34 -> GND)

  Serial: 115200 baud, line ending "Newline"
    1500 + Enter   move to that pulse (us). Use this to find a LIGHT grip on the block.
    r              run the test from the current pulse
    x              abort a running test
    a<n>  e.g. a10 staircase amplitude in us (default 10)
    c<n>  e.g. c5  number of cycles (default 5)
    w<n>  e.g. w1000 dwell per step in ms (default 1000)
    f              print one FSR reading now

  Output, one line per step (copy everything into deadband_fsr.csv):
    STEP,cycle,step,dir,pulse_us,mv_mean,mv_sd,r_ohm
*/

#include <Arduino.h>
#include "driver/gpio.h"

// ---- pins and circuit ----
const int   SERVO_PIN = 25;
const int   FSR_PIN   = 34;
const float VCC_MV    = 3300.0;
const float R_FIXED   = 5050.0;

// ---- servo PWM ----
const int   SERVO_FREQ = 50;
const int   SERVO_RES  = 18;      // 0.076 us per count
const int   LEDC_CH    = 0;       // core 2.x only
const float PULSE_LO   = 500.0;    // fully open on your gripper
const float PULSE_HI   = 1500.0;   // fingers closed: never command past this (stall)
                                   // set it to the pulse where the empty fingers just touch
const float START_US   = 800.0;    // pulse sent at power-up: open, so nothing gets clamped

// ---- test settings ----
float    stepUs     = 0.5;
float    amplitude  = 10.0;       // us each side of the start pulse
int      cycles     = 5;
uint32_t dwellMs    = 1000;       // time at each step
uint32_t measureMs  = 400;        // averaged at the END of each dwell

float pulse = START_US;
String buf = "";

void writePulse(float us) {
  us = constrain(us, PULSE_LO, PULSE_HI);
  pulse = us;
  uint32_t duty = (uint32_t)(us / (1000000.0 / SERVO_FREQ) * ((1UL << SERVO_RES) - 1) + 0.5);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(LEDC_CH, duty);
#endif
}

float rFromMv(float mv) {
  if (mv < 5.0) return -1;                       // no force
  return R_FIXED * (VCC_MV - mv) / mv;
}

// read FSR for 'ms' milliseconds at ~1 kHz; return mean and sd in mV
void readFsr(uint32_t ms, float &mean, float &sd) {
  double s = 0, s2 = 0; uint32_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    float v = analogReadMilliVolts(FSR_PIN);
    s += v; s2 += v * v; n++;
    delayMicroseconds(1000);
  }
  mean = s / n;
  sd = sqrt(max(0.0, s2 / n - mean * mean));
}

bool abortRequested() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'x' || c == 'X') return true;
  }
  return false;
}

void runTest() {
  const float p0 = pulse;
  const int nHalf = (int)round(amplitude / stepUs);
  Serial.printf("# start pulse %.2f us, amplitude %.1f us, step %.1f us, %d cycles, dwell %lu ms\n",
                p0, amplitude, stepUs, cycles, (unsigned long)dwellMs);
  Serial.println("STEP,cycle,step,dir,pulse_us,mv_mean,mv_sd,r_ohm");
  int k = 0;
  for (int c = 1; c <= cycles; c++) {
    // one cycle: up nHalf, down 2*nHalf, up nHalf (back to start)
    int plan[3][2] = {{+1, nHalf}, {-1, 2 * nHalf}, {+1, nHalf}};
    for (int seg = 0; seg < 3; seg++) {
      int dir = plan[seg][0];
      for (int i = 0; i < plan[seg][1]; i++) {
        writePulse(pulse + dir * stepUs);
        delay(dwellMs - measureMs);
        float m, sd; readFsr(measureMs, m, sd);
        k++;
        Serial.printf("STEP,%d,%d,%s,%.2f,%.1f,%.2f,%.0f\n",
                      c, k, dir > 0 ? "up" : "down", pulse, m, sd, rFromMv(m));
        if (abortRequested()) { Serial.println("# aborted"); writePulse(p0); return; }
      }
    }
  }
  writePulse(p0);
  Serial.println("# done - copy all STEP lines into deadband_fsr.csv");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(FSR_PIN, ADC_11db);
  analogReadMilliVolts(FSR_PIN);                      // set the pin to analog mode first
  gpio_pullup_dis((gpio_num_t)FSR_PIN);               // make sure no internal pull-up/down
  gpio_pulldown_dis((gpio_num_t)FSR_PIN);             // is adding a voltage on the FSR pin
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(LEDC_CH, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(SERVO_PIN, LEDC_CH);
#endif
  writePulse(pulse);
  Serial.println();
  Serial.println("# Deadband test with FSR.");
  Serial.println("# Manual: Enter = +step, '-' = -step, e = mark last step, s<us> = step size (default 2)");
  Serial.println("# Go to:  type a pulse in us, e.g. 560      Auto test: r (a<us> amplitude, c<n> cycles)");
  Serial.println("# Lines:  MAN,idx,dir,pulse_us,mv_mean,mv_sd,r_ohm   EVENT,... same fields");
  Serial.println("# '---' = 3 steps down, '+++' = 3 up.  b = automatic reversal (deadband) test");
  Serial.println("# h60 = hold the current pulse for 60 s and log the FSR every 100 ms (x = abort)");
}

// ---- manual stepping: Enter = +step, "-" = -step, every step is logged ----
float manualStep = 2.0;   // us, change with s<n>
int   manualIdx  = 0;
int   lastDir    = 0;
float lastMv = NAN, lastSd = NAN;

const float FSR_LIMIT_MV = 2500.0;   // about 6 N in the finger: refuse to squeeze harder than this

void manualMove(int dir) {
  if (dir > 0 && !isnan(lastMv) && lastMv > FSR_LIMIT_MV) {
    Serial.printf("# FORCE LIMIT: FSR %.0f mV > %.0f mV, not closing further. Use '-' to back off.\n",
                  lastMv, FSR_LIMIT_MV);
    return;
  }
  writePulse(pulse + dir * manualStep);
  lastDir = dir;
  delay(dwellMs - measureMs);                  // let servo + FSR settle
  readFsr(measureMs, lastMv, lastSd);
  manualIdx++;
  Serial.printf("MAN,%d,%s,%.2f,%.1f,%.2f,%.0f\n", manualIdx, dir > 0 ? "up" : "down",
                pulse, lastMv, lastSd, rFromMv(lastMv));
}

// ---- automatic reversal test: measures the dead travel after each change of direction ----
// From the current grip: step DOWN 1 us at a time until the FSR drops by REV_THRESH_MV,
// then step UP until it rises by REV_THRESH_MV, and repeat. Never lets go of the object
// (stops loosening below REV_MIN_MV) and never squeezes past FSR_LIMIT_MV.
float REV_THRESH_MV = 60.0;   // change that counts as "it moved" (noise is ~8 mV)
float REV_MIN_MV    = 600.0;  // never loosen below this
int   REV_MAX_STEPS = 60;     // give up on a direction after this many steps
int   REV_CYCLES    = 5;

bool revLeg(int cycle, int dir) {
  float startMv = lastMv, startUs = pulse;
  for (int i = 1; i <= REV_MAX_STEPS; i++) {
    writePulse(pulse + dir * manualStep);
    delay(dwellMs - measureMs);
    readFsr(measureMs, lastMv, lastSd);
    manualIdx++;
    Serial.printf("MAN,%d,%s,%.2f,%.1f,%.2f,%.0f\n", manualIdx, dir > 0 ? "up" : "down",
                  pulse, lastMv, lastSd, rFromMv(lastMv));
    float change = (lastMv - startMv) * dir;           // positive = moved the expected way
    if (change > REV_THRESH_MV) {
      Serial.printf("DEAD,%d,%s,%.2f,%.2f,%.2f\n", cycle, dir > 0 ? "up" : "down",
                    startUs, pulse, fabs(pulse - startUs) - manualStep);
      return true;
    }
    if (abortRequested()) { Serial.println("# aborted"); return false; }
    if (dir < 0 && lastMv < REV_MIN_MV) { Serial.println("# too loose - reversing"); return true; }
    if (dir > 0 && lastMv > FSR_LIMIT_MV) { Serial.println("# force limit - reversing"); return true; }
  }
  Serial.printf("# no change after %d steps (%s)\n", REV_MAX_STEPS, dir > 0 ? "up" : "down");
  return true;
}

void runReversals() {
  if (isnan(lastMv)) { float sd; readFsr(measureMs, lastMv, sd); }
  Serial.printf("# reversal test: step %.1f us, threshold %.0f mV, %d cycles, start %.2f us / %.0f mV\n",
                manualStep, REV_THRESH_MV, REV_CYCLES, pulse, lastMv);
  for (int c = 1; c <= REV_CYCLES; c++) {
    if (!revLeg(c, -1)) return;
    if (!revLeg(c, +1)) return;
  }
  Serial.println("# reversal test done");
}

// ---- hold test: keep the current pulse and log the FSR every 100 ms ----
void runHold(float seconds) {
  Serial.printf("# HOLD test: %.0f s at %.2f us. Note the supply current at 0, 10, 30, 60 s.\n", seconds, pulse);
  Serial.println("HOLD,t_s,pulse_us,mv_mean,mv_sd,r_ohm");
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)(seconds * 1000)) {
    float m, sd; readFsr(100, m, sd);
    lastMv = m; lastSd = sd;
    Serial.printf("HOLD,%.1f,%.2f,%.1f,%.2f,%.0f\n", (millis() - t0) / 1000.0, pulse, m, sd, rFromMv(m));
    if (abortRequested()) { Serial.println("# aborted"); return; }
  }
  Serial.println("# HOLD test done");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;                     // ignore CR, act on LF only
    if (c != '\n') { if (buf.length() < 16) buf += c; continue; }
    buf.trim();
    if (buf.length() == 0) { manualMove(+1); continue; }     // empty Enter -> +step
    char k = buf.charAt(0);
    float v = buf.substring(1).toFloat();
    bool allMinus = true, allPlus = true;
    for (unsigned i = 0; i < buf.length(); i++) { if (buf[i] != '-') allMinus = false; if (buf[i] != '+') allPlus = false; }
    if (allMinus)     { for (unsigned i = 0; i < buf.length(); i++) manualMove(-1); }   // "---" -> 3 steps down
    else if (allPlus) { for (unsigned i = 0; i < buf.length(); i++) manualMove(+1); }   // "+++" -> 3 steps up
    else if (k == 'b' || k == 'B') runReversals();
    else if (k == 'h' || k == 'H') runHold(v > 0 ? v : 60);
    else if (k == 'e' || k == 'E')                             // mark the last step
      Serial.printf("EVENT,%d,%s,%.2f,%.1f,%.2f,%.0f\n", manualIdx,
                    lastDir > 0 ? "up" : (lastDir < 0 ? "down" : "none"),
                    pulse, lastMv, lastSd, rFromMv(lastMv));
    else if (k == 's' && v > 0) { manualStep = v; Serial.printf("# manual step %.2f us\n", manualStep); }
    else if (isdigit(k)) {
      float p = buf.toFloat();
      if (p >= PULSE_LO && p <= PULSE_HI) {
        writePulse(p); lastDir = 0; delay(500);
        float m, sd; readFsr(300, m, sd);
        lastMv = m; lastSd = sd;                 // keep the force limit up to date
        Serial.printf("GOTO,%.2f,%.1f,%.2f,%.0f\n", pulse, m, sd, rFromMv(m));
      } else Serial.printf("# pulse must be %.0f-%.0f us\n", PULSE_LO, PULSE_HI);
    }
    else if (k == 'r' || k == 'R') runTest();
    else if (k == 'a' && v > 0) { amplitude = v; Serial.printf("# amplitude %.1f us\n", amplitude); }
    else if (k == 'c' && v > 0) { cycles = (int)v; Serial.printf("# cycles %d\n", cycles); }
    else if (k == 'w' && v >= 500) { dwellMs = (uint32_t)v; Serial.printf("# dwell %lu ms\n", (unsigned long)dwellMs); }
    else if (k == 'f' || k == 'F') {
      float m, sd; readFsr(300, m, sd);
      lastMv = m; lastSd = sd;
      Serial.printf("FSR,%.2f,%.1f,%.2f,%.0f\n", pulse, m, sd, rFromMv(m));
    }
    buf = "";
  }
}
