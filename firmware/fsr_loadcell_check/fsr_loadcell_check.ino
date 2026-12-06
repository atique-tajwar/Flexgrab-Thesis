/*
  fsr_loadcell_check.ino  —  FlexGrab: FSR vs load-cell reference, gripped between the fingers
  ESP32 DevKit V1. Logs servo pulse, FSR, true force (load cell), servo current.

  Wiring (same as the rest of the project)
    Servo signal  -> D25          (servo power from the bench supply through the INA219)
    FSR divider   -> D34          (3V3 -> FSR -> D34 -> 5.1k -> GND, + filter cap)
    HX711 DT/SCK  -> D26 / D27    (VCC 3V3, GND)
    INA219 SDA/SCL-> D21 / D22    (VCC 3V3, GND; Vin+ supply +, Vin- servo +)

  Load-cell calibration: 1773.1852 counts/g built in (used unless this ESP32 has one saved by hx711_scale).
  Serial 115200, line ending "Newline". Logs CSV lines:
    L,t_ms,phase,pulse_us,fsr_mv,G_uS,F_fsr_fw_N,F_fsr_alt_N,F_cell_N,I_A,V_V     (10 Hz)
    STEP,dir,pulse_us,F_cell_N,F_cell_sd,fsr_mv,G_uS,F_fsr_fw_N,F_fsr_alt_N,I_A    (end of each step)

  Commands
    o            open the gripper (500 us)
    t            tare the load cell (fingers OPEN, rig resting in its test position)
    c [start]    find contact: fast to start pulse (default current), then +1 us steps until the
                 load cell sees > 0.15 N. Remembers the contact pulse.
    s [step] [hold] [maxrel]  staircase: contact -> contact+maxrel in 'step' us, holding 'hold' s
                 per step, then back down (hysteresis/backlash). Defaults 2 us, 3 s, 50 us.
    h <sec> [rel] hold test: (optionally go to contact+rel) and hold, logging at 10 Hz.
    g <us>       go to an absolute pulse           f <N>   force limit (default 8 N)
    l            toggle 10 Hz logging               p       print one status line
    x            abort a running test (opens the gripper)
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// ---------------- pins / constants ----------------
const int PIN_SERVO = 25, PIN_FSR = 34, PIN_DT = 26, PIN_SCK = 27, PIN_SDA = 21, PIN_SCL = 22;
const int SERVO_FREQ = 50, SERVO_RES = 18;
const float PULSE_OPEN = 500.0f;
const float PULSE_CAP  = 1200.0f;        // absolute safety cap on the command
const float R_DIV = 5050.0f;              // FSR divider resistor (ohm)
const float VCC_MV = 3300.0f;
const float G_TO_N = 0.00980665f;         // grams -> newtons
const uint8_t INA_ADDR = 0x40;
// Load-cell calibration measured 2026-12-04 with hx711_scale (639.8 g on the kitchen scale).
// It belongs to the load cell + HX711, not the ESP32, so it is the default on any board.
const double HX_CPG_DEFAULT = 1773.1852;   // counts per gram

// ---------------- state ----------------
Preferences prefs;
portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;
double hxOff = 0, hxCpg = 0;              // load cell: raw offset, counts per gram
float pulse = PULSE_OPEN, contactPulse = NAN;
float forceLimit = 8.0f;                  // N, load cell
float fsrMv = 0, inaA = NAN, inaV = NAN, cellN = NAN;
long hxRaw = 0;
bool logOn = false, aborted = false, busy = false;
const char *phase = "idle";
uint32_t tFsr = 0, tIna = 0;
String rxLine, pendingCmd;
bool cmdReady = false;

// step averaging (filled on every new load-cell sample while accOn)
bool accOn = false;
int accN = 0;
double aF = 0, aF2 = 0, aMv = 0, aI = 0;
int aIn = 0;

// ---------------- servo ----------------
void writePulse(float us) {
  us = constrain(us, PULSE_OPEN, PULSE_CAP);
  pulse = us;
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1UL << SERVO_RES) - 1) + 0.5f);
  ledcWrite(PIN_SERVO, duty);
}

// ---------------- FSR ----------------
float readFsrMv() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(PIN_FSR);
  return s / 16.0f;
}
float fsrG(float mv) {                    // conductance in microsiemens
  if (mv < 5 || mv >= VCC_MV - 5) return 0;
  float r = R_DIV * (VCC_MV - mv) / mv;
  return 1e6f / r;
}
float fsrFw(float g)  { return g > 0 ? powf(g / 22.25f, 1.0f / 1.858f) : 0; }   // firmware fit
float fsrAlt(float g) { return g > 0 ? powf(g / 48.5f, 1.0f / 1.255f) : 0; }    // later in-finger fit

// ---------------- HX711 ----------------
bool hxReady() { return digitalRead(PIN_DT) == LOW; }
long hxReadNow() {                        // call only when ready
  uint32_t v = 0;
  portENTER_CRITICAL(&hxMux);
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_SCK, HIGH); delayMicroseconds(1);
    v = (v << 1) | (uint32_t)digitalRead(PIN_DT);
    digitalWrite(PIN_SCK, LOW);  delayMicroseconds(1);
  }
  digitalWrite(PIN_SCK, HIGH); delayMicroseconds(1);
  digitalWrite(PIN_SCK, LOW);  delayMicroseconds(1);
  portEXIT_CRITICAL(&hxMux);
  if (v & 0x800000UL) v |= 0xFF000000UL;
  return (long)(int32_t)v;
}

// ---------------- INA219 ----------------
bool inaWrite(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg); Wire.write((uint8_t)(val >> 8)); Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}
bool inaRead(uint8_t reg, int16_t &out) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)INA_ADDR, 2) != 2) return false;
  uint8_t hi = Wire.read();                // separate reads: evaluation order matters
  uint8_t lo = Wire.read();
  out = (int16_t)((hi << 8) | lo);
  return true;
}
void readIna() {
  int16_t sh, bus;
  if (!inaRead(0x01, sh) || !inaRead(0x02, bus)) { inaA = NAN; inaV = NAN; return; }
  inaV = (((uint16_t)bus) >> 3) * 0.004f;  // 4 mV LSB
  inaA = (inaV < 1.0f) ? NAN : sh * 1e-4f; // 10 uV LSB / 0.1 ohm shunt
}

// ---------------- logging ----------------
void printL() {
  float g = fsrG(fsrMv);
  Serial.printf("L,%lu,%s,%.0f,%.0f,%.2f,%.3f,%.3f,%.3f,%.4f,%.3f\n", millis(), phase, pulse, fsrMv, g,
                fsrFw(g), fsrAlt(g), cellN, inaA, inaV);
}

void accStart() { accOn = true; accN = 0; aF = aF2 = aMv = aI = 0; aIn = 0; }
void accStop(const char *dir) {
  accOn = false;
  if (accN == 0) return;
  double m = aF / accN, sd = accN > 1 ? sqrt(fmax(0.0, (aF2 - aF * aF / accN) / (accN - 1))) : 0;
  float mv = aMv / accN, g = fsrG(mv);
  Serial.printf("STEP,%s,%.0f,%.3f,%.3f,%.0f,%.2f,%.3f,%.3f,%.4f\n", dir, pulse, m, sd, mv, g, fsrFw(g),
                fsrAlt(g), aIn ? aI / aIn : NAN);
}

// ---------------- background service ----------------
void pump() {
  uint32_t now = millis();
  if (now - tFsr >= 10) { tFsr = now; fsrMv = readFsrMv(); }
  if (now - tIna >= 50) { tIna = now; readIna(); }
  if (hxReady()) {
    hxRaw = hxReadNow();
    cellN = (hxCpg != 0) ? (float)((hxRaw - hxOff) / hxCpg * G_TO_N) : NAN;
    if (accOn) {
      accN++; aF += cellN; aF2 += (double)cellN * cellN; aMv += fsrMv;
      if (!isnan(inaA)) { aI += inaA; aIn++; }
    }
    if (logOn) printL();
    if (busy && !isnan(cellN) && cellN > forceLimit) {
      Serial.printf("!! force limit %.2f N exceeded (%.2f N) - aborting\n", forceLimit, cellN);
      aborted = true;
    }
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      rxLine.trim();
      if (rxLine.length()) {
        if (busy && rxLine == "x") aborted = true;
        else if (busy) Serial.println("busy - type x to abort");
        else { pendingCmd = rxLine; cmdReady = true; }
      }
      rxLine = "";
    } else rxLine += ch;
  }
}

bool waitMs(uint32_t ms) {               // returns false if aborted
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { pump(); if (aborted) return false; delay(1); }
  return true;
}

void finishTest(bool ok) {
  if (!ok) { writePulse(PULSE_OPEN); Serial.println("ABORTED - gripper opened"); }
  busy = false; aborted = false; phase = "idle";
}

// ---------------- tests ----------------
void cmdTare() {
  if (pulse > PULSE_OPEN + 1) Serial.println("Note: gripper not at open pulse - tare with the fingers OFF the rig.");
  double s = 0; int n = 0; uint32_t t0 = millis();
  while (n < 30 && millis() - t0 < 6000) { if (hxReady()) { s += hxReadNow(); n++; } delay(2); }
  if (n < 10) { Serial.println("ERROR: HX711 not responding"); return; }
  hxOff = s / n;
  Serial.printf("TARE raw=%.0f (n=%d)\n", hxOff, n);
}

void cmdContact(float start) {
  busy = true; phase = "contact"; logOn = true;
  contactPulse = NAN;
  if (!isnan(start)) { writePulse(start); if (!waitMs(800)) { finishTest(false); return; } }
  Serial.printf("Searching contact from %.0f us...\n", pulse);
  while (pulse < PULSE_CAP) {
    writePulse(pulse + 1);
    if (!waitMs(150)) { finishTest(false); return; }
    if (cellN > 0.15f) {
      contactPulse = pulse;
      Serial.printf("CONTACT at %.0f us (cell %.2f N, FSR %.0f mV)\n", contactPulse, cellN, fsrMv);
      break;
    }
  }
  if (isnan(contactPulse)) Serial.println("No contact found before the pulse cap");
  logOn = false; finishTest(true);
}

void cmdStair(float stepUs, float holdS, float maxRel) {
  if (isnan(contactPulse)) { Serial.println("Find contact first (c)"); return; }
  busy = true; logOn = true;
  uint32_t holdMs = (uint32_t)(holdS * 1000);
  uint32_t avgMs = min<uint32_t>(1000, holdMs / 2);
  Serial.printf("Staircase: %.0f -> %.0f us, %.0f us steps, %.1f s hold\n", contactPulse,
                contactPulse + maxRel, stepUs, holdS);
  Serial.println("STEP,dir,pulse_us,F_cell_N,F_cell_sd,fsr_mv,G_uS,F_fsr_fw_N,F_fsr_alt_N,I_A");
  phase = "pre";
  writePulse(contactPulse - 10);
  if (!waitMs(1500)) { finishTest(false); return; }
  float top = contactPulse;
  phase = "up";
  for (float p = contactPulse; p <= contactPulse + maxRel + 0.01f; p += stepUs) {
    writePulse(p);
    if (!waitMs(holdMs - avgMs)) { finishTest(false); return; }
    accStart();
    if (!waitMs(avgMs)) { accOn = false; finishTest(false); return; }
    accStop("up");
    top = p;
    if (cellN > forceLimit * 0.85f) { Serial.println("Near force limit - turning around"); break; }
  }
  phase = "down";
  for (float p = top - stepUs; p >= contactPulse - 10; p -= stepUs) {
    writePulse(p);
    if (!waitMs(holdMs - avgMs)) { finishTest(false); return; }
    accStart();
    if (!waitMs(avgMs)) { accOn = false; finishTest(false); return; }
    accStop("down");
  }
  writePulse(PULSE_OPEN);
  waitMs(500);
  logOn = false;
  Serial.println("Staircase done - gripper opened");
  finishTest(true);
}

void cmdHold(float sec, float rel) {
  busy = true; logOn = true; phase = "hold";
  if (!isnan(rel)) {
    if (isnan(contactPulse)) { Serial.println("Find contact first (c)"); finishTest(true); logOn = false; return; }
    writePulse(contactPulse + rel);
  }
  if (!waitMs(500)) { finishTest(false); return; }
  float c0 = cellN, f0 = fsrAlt(fsrG(fsrMv)), m0 = fsrMv;
  Serial.printf("Hold %.0f s at %.0f us: start cell %.3f N, FSR %.0f mV\n", sec, pulse, c0, m0);
  if (!waitMs((uint32_t)(sec * 1000))) { finishTest(false); return; }
  float c1 = cellN, f1 = fsrAlt(fsrG(fsrMv)), m1 = fsrMv;
  Serial.printf("HOLD,%.0f,%.0f,%.3f,%.3f,%.1f,%.0f,%.0f,%.1f\n", sec, pulse, c0, c1,
                c0 != 0 ? 100 * (c1 - c0) / c0 : 0, m0, m1, f0 != 0 ? 100 * (f1 - f0) / f0 : 0);
  Serial.printf("  cell %.3f -> %.3f N (%+.1f%%) | FSR %.0f -> %.0f mV (force %+.1f%%)\n", c0, c1,
                c0 != 0 ? 100 * (c1 - c0) / c0 : 0, m0, m1, f0 != 0 ? 100 * (f1 - f0) / f0 : 0);
  logOn = false; finishTest(true);
}

void status() {
  float g = fsrG(fsrMv);
  Serial.printf("pulse %.0f us | contact %.0f | cell %.3f N | FSR %.0f mV (fw %.2f N, alt %.2f N) | "
                "servo %.3f A @ %.2f V | limit %.1f N\n", pulse, contactPulse, cellN, fsrMv, fsrFw(g),
                fsrAlt(g), inaA, inaV, forceLimit);
}

void help() {
  Serial.println(F("\n--- FSR vs load cell (in-finger) ---"));
  Serial.println(F("o open | t tare (fingers open) | c [start_us] find contact"));
  Serial.println(F("s [step_us] [hold_s] [max_rel_us] staircase up+down (def 2 3 50)"));
  Serial.println(F("h <sec> [rel_us] hold test | g <us> goto | f <N> force limit"));
  Serial.println(F("l toggle 10 Hz log | p status | x abort | k [counts/g] show/set load-cell calibration"));
  Serial.println(F("L,t_ms,phase,pulse_us,fsr_mv,G_uS,F_fsr_fw_N,F_fsr_alt_N,F_cell_N,I_A,V_V"));
}

float argF(const String &s, int idx) {   // idx-th whitespace-separated number after the command
  int n = 0, i = 0, L = s.length();
  while (i < L) {
    while (i < L && s[i] == ' ') i++;
    int j = i; while (j < L && s[j] != ' ') j++;
    if (j > i) { if (n == idx) return s.substring(i, j).toFloat(); n++; }
    i = j;
  }
  return NAN;
}

void handle(const String &line) {
  char c = line[0];
  String a = line.substring(1);
  switch (c) {
    case 'o': writePulse(PULSE_OPEN); Serial.println("open"); break;
    case 't': cmdTare(); break;
    case 'c': cmdContact(argF(a, 0)); break;
    case 's': {
      float st = argF(a, 0), ho = argF(a, 1), mx = argF(a, 2);
      cmdStair(isnan(st) ? 2 : st, isnan(ho) ? 3 : ho, isnan(mx) ? 50 : mx);
    } break;
    case 'h': { float s = argF(a, 0); if (isnan(s) || s <= 0) Serial.println("usage: h <sec> [rel_us]");
                else cmdHold(s, argF(a, 1)); } break;
    case 'g': { float u = argF(a, 0); if (isnan(u)) Serial.println("usage: g <us>");
                else { writePulse(u); Serial.printf("pulse %.0f us\n", pulse); } } break;
    case 'f': { float f = argF(a, 0); if (f > 0 && f < 15) { forceLimit = f; Serial.printf("limit %.1f N\n", f); }
                else Serial.println("limit must be 0-15 N"); } break;
    case 'l': logOn = !logOn; Serial.println(logOn ? "log ON" : "log OFF"); break;
    case 'p': status(); break;
    case 'k': { float k = argF(a, 0); if (isnan(k) || fabs(k) < 1) Serial.printf("counts/g = %.4f  (usage: k <counts_per_g>)\n", hxCpg);
                else { hxCpg = k; Serial.printf("counts/g set to %.4f\n", hxCpg); } } break;
    case 'x': writePulse(PULSE_OPEN); Serial.println("open"); break;
    default: help();
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  ledcAttach(PIN_SERVO, SERVO_FREQ, SERVO_RES);
  writePulse(PULSE_OPEN);
  pinMode(PIN_SCK, OUTPUT); digitalWrite(PIN_SCK, LOW);
  pinMode(PIN_DT, INPUT);
  analogSetPinAttenuation(PIN_FSR, ADC_11db);
  Wire.begin(PIN_SDA, PIN_SCL);
  if (!inaWrite(0x00, 0x1FFF)) Serial.println("WARNING: INA219 not found at 0x40");
  prefs.begin("loadcell", true);
  hxOff = prefs.getDouble("off", 0);
  hxCpg = prefs.getDouble("cpg", 0);
  prefs.end();
  bool fromFlash = (hxCpg != 0);
  if (!fromFlash) hxCpg = HX_CPG_DEFAULT;
  delay(300);
  Serial.printf("\nLoad cell calibration: %.4f counts/g (%s)\n", hxCpg, fromFlash ? "from this ESP32's flash" : "built-in default");
  help();
  Serial.println("Start: o, wait ~5 min warm-up, t (tare with fingers open), then c.");
}

void loop() {
  pump();
  if (cmdReady) { cmdReady = false; handle(pendingCmd); }
  delay(1);
}
