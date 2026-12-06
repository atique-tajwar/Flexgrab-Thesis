/*
  system_check.ino  -  FlexGrab: checks that the FSR, slip sensor and servo all work together
  Board: classic ESP32 DevKit v1.   Serial: 115200 baud, line ending "Newline".

  Wiring (see checkpoints.md):
    Slip sensor: red SCLK -> D18, orange MOSI -> D23, yellow MISO -> D19,
                 green NCS -> D5, blue NRESET -> D4, VCC -> 3V3, GND -> GND
    FSR divider -> D34      Servo signal -> D25 (servo power from bench supply 6.6 V)

  Runs after reset. Before every step it waits for you to type f + Enter:
    1  Slip sensor: product ID + 5000 SPI reads (errors?) + SQUAL + stays still?
    2  FSR: idle reading and noise
    3  Servo: small open/close moves near fully open; checks that the servo does not
       disturb the FSR or the slip sensor while it moves (nothing touching the fingers)
    4  You press the FSR loader with a finger           (10 s to do it)
    5  You slide a surface (paper, finger) over the slip sensor window   (10 s)
  Then prints a PASS / FAIL summary.

  Commands afterwards:
    t        run the whole test again
    m        live monitor (10 lines/s: pulse, FSR mV, force N, dx, dy, SQUAL) - m again to stop
    g        grip check: closes slowly from G_START until the FSR detects contact, holds 3 s, opens
    s<us>    set G_START (pulse where the grip check starts closing), e.g. s550
    h<us>    set G_MAX  (grip check never goes past this), e.g. h650
*/

#include <Arduino.h>
#include "PAW3395.h"
#include "usr_spi.h"

const int SERVO_PIN = 25, FSR_PIN = 34, PIN_NRESET = 4;
const int SERVO_FREQ = 50, SERVO_RES = 18, LEDC_CH = 0;
const float PULSE_OPEN = 500;
const float VCC_MV = 3300.0, R_FIXED = 5050.0;
const float CAL_A = 22.25, CAL_N = 1.858;
const float FLOOR_MV = 160.0, CONTACT_MV = 300.0;

float G_START = 550, G_MAX = 650;
float pulse = PULSE_OPEN;
uint8_t idRef = 0;
bool monitorOn = false;

struct Result { const char *name; bool pass; String note; };
Result results[12]; int nRes = 0;
void addResult(const char *n, bool p, String note) {
  results[nRes++] = {n, p, note};
  Serial.printf("   -> %s  %s  (%s)\n", p ? "PASS" : "FAIL", n, note.c_str());
}

// ---------------- helpers ----------------
void writePulse(float us) {
  us = constrain(us, PULSE_OPEN, 2500.0f);
  pulse = us;
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1UL << SERVO_RES) - 1) + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(LEDC_CH, duty);
#endif
}

void readFsr(uint32_t ms, float &mean, float &sd) {
  double s = 0, s2 = 0; uint32_t n = 0; uint32_t t0 = millis();
  while (millis() - t0 < ms) { float v = analogReadMilliVolts(FSR_PIN); s += v; s2 += v * v; n++; delayMicroseconds(1000); }
  mean = s / n; sd = sqrt(max(0.0, s2 / n - mean * mean));
}

float forceN(float mv) {
  if (mv < FLOOR_MV) return 0;
  float r = R_FIXED * (VCC_MV - mv) / mv;
  return powf((1e6f / r) / CAL_A, 1.0f / CAL_N);
}

void motion(int16_t &dx, int16_t &dy, uint8_t &sq) { uint16_t sh; Motion_Burst_Ext(&dx, &dy, &sq, &sh); }

// wait until the user types f + Enter (x + Enter skips the rest of the test)
bool skipTest = false;
void waitForF(const char *what) {
  if (skipTest) return;
  Serial.printf("\n>>> %s\n>>> Type f + Enter when ready (x = skip the test).\n", what);
  while (Serial.available()) Serial.read();              // drop anything typed earlier
  String line = "";
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        line.trim();
        if (line == "f" || line == "F") break;
        if (line == "x" || line == "X") { skipTest = true; Serial.println("    test skipped - commands: t, m, g, s<us>, h<us>"); return; }
        line = "";
      }
      else line += c;
    }
    delay(5);
  }
  Serial.println("    ok, starting...");
}


// ---------------- the test ----------------
void runTests() {
  nRes = 0; skipTest = false;
  writePulse(PULSE_OPEN); delay(800);
  Serial.println("\n================ FlexGrab system check ================");

  // 1. slip sensor
  waitForF("[1] Slip sensor: point it at its surface (white tape/paper) and keep everything still.");
  if (skipTest) return;
  Serial.println("[1] Slip sensor");
  uint16_t hist[256] = {0};
  for (int i = 0; i < 200; i++) { hist[read_register(0x00)]++; delayMicroseconds(50); }
  idRef = 0; for (int v = 1; v < 256; v++) if (hist[v] > hist[idRef]) idRef = v;
  addResult("slip: product ID", idRef == 0x51, String("read 0x") + String(idRef, HEX) + ", expected 0x51");
  uint32_t err = 0;
  for (int i = 0; i < 5000; i++) if (read_register(0x00) != idRef) err++;
  addResult("slip: SPI reads", err == 0, String(err) + " errors in 5000 reads");
  int16_t dx, dy; uint8_t sq; uint32_t sqSum = 0, moving = 0, n = 0;
  for (uint32_t t0 = millis(); millis() - t0 < 2000; ) { motion(dx, dy, sq); sqSum += sq; n++; if (dx || dy) moving++; delay(2); }
  float sqMean = (float)sqSum / n;
  addResult("slip: SQUAL", sqMean >= 15, String("mean ") + String(sqMean, 1) + " (>= 15 means it sees a surface)");
  addResult("slip: still when still", moving <= n / 50, String(moving) + " of " + String(n) + " samples showed motion");

  // 2. FSR idle
  waitForF("[2] FSR: make sure nothing is touching the loader.");
  if (skipTest) return;
  Serial.println("[2] FSR");
  float mv, sd; readFsr(1000, mv, sd);
  addResult("fsr: idle reading", mv < 200, String(mv, 0) + " mV (expect ~140)");
  addResult("fsr: noise", sd < 15, String("sd ") + String(sd, 1) + " mV");

  // 3. servo moves, does it disturb the sensors?
  waitForF("[3] Servo: keep the fingers clear, the gripper will move a little near open.");
  if (skipTest) return;
  Serial.println("[3] Servo");
  float fsrMax = 0; uint32_t errMove = 0, reads = 0;
  for (int k = 0; k < 4; k++) {
    float target = (k % 2 == 0) ? PULSE_OPEN + 60 : PULSE_OPEN;
    writePulse(target);
    for (uint32_t t0 = millis(); millis() - t0 < 700; ) {
      float v = analogReadMilliVolts(FSR_PIN); if (v > fsrMax) fsrMax = v;
      for (int i = 0; i < 5; i++) { if (read_register(0x00) != idRef) errMove++; reads++; }
      delay(2);
    }
  }
  writePulse(PULSE_OPEN);
  Serial.println("   (did you see/hear the gripper move a little? if not: check servo power and D25)");
  addResult("servo: FSR undisturbed", fsrMax < 250, String("max ") + String(fsrMax, 0) + " mV while servo moved");
  addResult("servo: slip SPI undisturbed", errMove == 0, String(errMove) + " errors in " + String(reads) + " reads while servo moved");

  // 4. press the FSR
  waitForF("[4] FSR press: after typing f you have 10 s to PRESS the loader firmly with a finger.");
  if (skipTest) return;
  Serial.println("[4] PRESS the FSR loader now...");
  float peak = 0;
  for (uint32_t t0 = millis(); millis() - t0 < 10000 && peak < 1500; ) { float v = analogReadMilliVolts(FSR_PIN); if (v > peak) peak = v; delay(5); }
  addResult("fsr: responds to press", peak >= 1000, String("peak ") + String(peak, 0) + " mV (~" + String(forceN(peak), 1) + " N)");
  waitForF("    Now RELEASE the loader (take your finger off completely).");
  if (skipTest) return;
  delay(1000);
  readFsr(500, mv, sd);
  addResult("fsr: returns to zero", mv < 200, String(mv, 0) + " mV after release");

  // 5. slide something over the slip sensor
  waitForF("[5] Slip test: after typing f you have 10 s to SLIDE paper or a finger across the sensor window.");
  if (skipTest) return;
  Serial.println("[5] SLIDE now...");
  float dist = 0;
  for (uint32_t t0 = millis(); millis() - t0 < 10000 && dist < 5.0f; ) {
    motion(dx, dy, sq); dist += sqrtf((float)dx * dx + (float)dy * dy) / (12800 / 25.4f); delay(2);
  }
  addResult("slip: detects motion", dist >= 2.0f, String(dist, 1) + " mm measured");

  // summary
  int fails = 0; for (int i = 0; i < nRes; i++) if (!results[i].pass) fails++;
  Serial.println("\n---------------- SUMMARY ----------------");
  for (int i = 0; i < nRes; i++) Serial.printf("%s  %-28s %s\n", results[i].pass ? "PASS" : "FAIL", results[i].name, results[i].note.c_str());
  Serial.printf("%s: %d of %d checks passed\n", fails ? "PROBLEMS FOUND" : "ALL GOOD", nRes - fails, nRes);
  Serial.println("Commands: t = test again, m = live monitor, g = grip check (s<us> start, h<us> max)");
}

// ---------------- grip check ----------------
void gripCheck() {
  Serial.printf("# grip check: closing from %.0f us, max %.0f us\n", G_START, G_MAX);
  writePulse(G_START); delay(500);
  float mv = 0, sd;
  while (pulse < G_MAX) {
    writePulse(pulse + 1); delay(40);
    readFsr(20, mv, sd);
    if (mv > CONTACT_MV) break;
  }
  if (mv <= CONTACT_MV) { Serial.println("   -> no contact before G_MAX (object too small? raise h)"); writePulse(PULSE_OPEN); return; }
  Serial.printf("   contact at %.0f us, FSR %.0f mV (~%.1f N)\n", pulse, mv, forceN(mv));
  for (int i = 0; i < 3; i++) {
    int16_t dx, dy; uint8_t sq; motion(dx, dy, sq);
    readFsr(1000, mv, sd);
    Serial.printf("   holding: FSR %.0f mV (~%.1f N), SQUAL %u\n", mv, forceN(mv), sq);
  }
  writePulse(PULSE_OPEN);
  Serial.println("   released. (SQUAL >= 15 while holding = slip sensor can see the object)");
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);
  analogSetPinAttenuation(FSR_PIN, ADC_11db);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(LEDC_CH, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(SERVO_PIN, LEDC_CH);
#endif
  writePulse(PULSE_OPEN);
  pinMode(NCS, OUTPUT); digitalWrite(NCS, HIGH);
  pinMode(PIN_NRESET, OUTPUT);
  digitalWrite(PIN_NRESET, LOW);  delay(50);
  digitalWrite(PIN_NRESET, HIGH); delay(50);
  paw3395Init(); delay(10);
  DPI_Config(12800); delay(10);
  runTests();
}

void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n'); c.trim();
    if (c == "t") runTests();
    else if (c == "m") { monitorOn = !monitorOn; Serial.println(monitorOn ? "# monitor ON (m to stop)" : "# monitor OFF"); }
    else if (c == "g") gripCheck();
    else if (c.startsWith("s")) { G_START = c.substring(1).toFloat(); Serial.printf("# G_START %.0f us\n", G_START); }
    else if (c.startsWith("h")) { G_MAX = c.substring(1).toFloat(); Serial.printf("# G_MAX %.0f us\n", G_MAX); }
  }
  if (monitorOn) {
    static uint32_t last = 0;
    static int32_t sx = 0, sy = 0; static uint8_t lastSq = 0;
    int16_t dx, dy; uint8_t sq; motion(dx, dy, sq); sx += dx; sy += dy; lastSq = sq;
    delay(2);
    if (millis() - last >= 100) {
      last = millis();
      float mv = analogReadMilliVolts(FSR_PIN);
      Serial.printf("MON,pulse=%.0f,fsr=%.0fmV,F=%.2fN,dx=%ld,dy=%ld,squal=%u\n", pulse, mv, forceN(mv), (long)sx, (long)sy, lastSq);
      sx = sy = 0;
    }
  }
}
