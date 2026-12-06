/*
  flexgrab_controller.ino  -  FlexGrab closed-loop grasp controller, version 0 (untested)
  Board: classic ESP32 DevKit v1, 921600 baud.

  Hardware
    Servo signal  -> GPIO 25 (bench supply 6.6 V, star ground)
    FSR divider   -> GPIO 34 (3.3V -> FSR -> GPIO34 -> 5050 ohm -> GND, 10 nF GPIO34 -> GND)
    PAW3395       -> VSPI 18/19/23, NCS 5, NRESET 4, 3V3, GND
    On this gripper: 500 us = fully open, higher pulse = closing.

  Timing
    every 1 ms : one FSR sample (averaged over the control period)
    every 2 ms : one PAW3395 motion burst (dx, dy summed over the control period)
    every 20 ms: control step (50 Hz) + one log line

  Force estimate (in-finger calibration, 1 mm TPU, 17 Nov):  G[uS] = 22.25 * F[N]^1.858
    valid ~1.5-5 N; below ~1.3 N the FSR is in its dead zone and reads ~0.

  States
    OPEN      gripper open, waiting for 'g'
    CLOSING   closes slowly from the approach pulse until the FSR detects contact
    HOLD      force loop active, force target set by the chosen mode
    SETTLED   no slip for SETTLE_S and force on target -> servo pulse frozen
              (FSR drift can no longer change the grip); any slip -> back to HOLD
    DROPPED   force lost while holding -> opens

  Modes (force target F_ref)
    f  FIXED     F_ref = F_FIXED
    r  RATCHET   F_ref starts at F_INIT, rises by K_R * slip distance, never falls
    a  ADAPTIVE  (after Ding et al.)  W_hat rises by GAMMA * slip distance,
                 F_ref = (W_hat + K1 * v) / (2 * MU_HAT), at least F_INIT
                 (2 * MU_HAT: two contact faces share the load)

  Commands (line ending "Newline")
    c          find contact: closes slowly on the object, sets A = contact-20 and H = contact+50, opens
    p<us>      jog the servo to a pulse while open (check finger positions), e.g. p700; o returns to open
    O<us>      set the open/start position (default 500 us), e.g. O520
    g          grasp (start closing)          o   open / release
    mf mr ma   mode fixed / ratchet / adaptive
    F<N>  fixed force            I<N>  initial force (ratchet/adaptive)
    R<N/mm>  ratchet gain        K<N per mm/s>  k1     G<N/mm>  gamma     U<->  mu_hat
    P<us/(N s)>  force-loop integral gain     M<us>  max tightening step while slipping     V<mm/s>  slip threshold
    A<us>  approach start pulse  H<us>  max pulse (safety)                ?   print settings

  Log line (50 Hz)
    L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat,x_mm,y_mm
    (x_mm, y_mm: signed object position along the sensor axes since grasp start)
*/

#include <Arduino.h>
#include "PAW3395.h"
#include "usr_spi.h"

// ---------------- hardware ----------------
const int   SERVO_PIN = 25, FSR_PIN = 34, PIN_NRESET = 4;
const int   SERVO_FREQ = 50, SERVO_RES = 18, LEDC_CH = 0;
const float VCC_MV = 3300.0, R_FIXED = 5050.0;
const float CAL_A = 22.25, CAL_N = 1.858;      // G[uS] = CAL_A * F^CAL_N
const float FLOOR_MV = 160.0;                  // below this = no force
const float CONTACT_MV = 300.0;                // contact detected
const float LIMIT_MV = 2600.0;                 // ~6.5 N: back off above this
const uint16_t CPI = 12800;
const float COUNTS_PER_MM = CPI / 25.4f;       // 504

// ---------------- settings (changeable over serial) ----------------
float PULSE_OPEN = 500, APPROACH_US = 550, PULSE_HI = 800;
float CLOSE_RATE = 1.0;     // us per control step while closing (= 50 us/s)
float F_FIXED = 3.0, F_INIT = 1.5, F_MAX = 5.5;   // F_MAX kept below the ~6.5 N force limit
float K_R = 0.3;            // ratchet: N per mm of slip   (v0: 2.0 -> saturated after one pull)
float K1 = 0.02;            // adaptive: N per (mm/s)       (100 mm/s slip -> +2 N while slipping)
float GAMMA = 0.3;          // adaptive: N per mm of slip   (with MU_HAT 0.5: +0.3 N per mm, same as K_R)
float MU_HAT = 0.5;         // adaptive: friction estimate
float KI = 125.0;           // force loop: us per (N s)   (plant ~0.1 N/us -> ~2 Hz loop)
float MAX_STEP = 4.0;       // us per control step, rate limit when tightening
float MAX_STEP_SLIP = 10.0; // us per control step while SLIPPING (v0.3; gravity pilot 2: 4 us/step
                            // was too slow - objects slid 8-25 mm before the grip caught up)
float MAX_STEP_DOWN = 1.0;  // us per control step when loosening (slower: backlash)
float F_LOOSEN = 0.5;       // N: only loosen if force is this much ABOVE target
float V_TH = 0.5;           // mm/s, slip threshold
float SETTLE_S = 1.0;       // s without slip before freezing
float F_TOL = 0.3;          // N, "on target"
const float DT = 0.02;      // control period, s

// ---------------- state ----------------
enum State { OPEN, CLOSING, HOLD, SETTLED, DROPPED };
const char *stateName[] = {"OPEN", "CLOSING", "HOLD", "SETTLED", "DROPPED"};
State state = OPEN;
char mode = 'f';
float xMm = 0, yMm = 0;   // signed object position along sensor x / y since grasp start (mm)
uint32_t contactMs = 0, lastLimitMsg = 0, lastSlipMs = 0;
const uint32_t NO_LOOSEN_AFTER_SLIP_MS = 2000;  // gravity pilot 1: never loosen during/just after slip
const uint32_t CONTACT_IGNORE_MS = 500;
float contactPulse = 0;   // pulse where contact was detected; holding never opens below it
float pulse = 500, Fref = 0, What = 0, vFilt = 0, slipMm = 0, quietS = 0, lostS = 0;

// accumulators for one control period
double   mvSum = 0; uint32_t mvN = 0;
int32_t  sdx = 0, sdy = 0; uint32_t sqSum = 0, sqN = 0;
uint32_t tick = 0, nextUs = 0;

// ---------------- helpers ----------------
// v0.3: the servo PWM is written by its own task on core 0. Gravity pilot 2 showed that while
// the loop called ledcWrite every step (CLOSING / HOLD) the control period stretched from 20 ms
// to 40 ms. The control loop now only sets servoDuty and never waits on the PWM hardware.
volatile uint32_t servoDuty = 0;

void servoTask(void *) {
  uint32_t last = 0xFFFFFFFF;
  for (;;) {
    uint32_t d = servoDuty;
    if (d != last) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcWrite(SERVO_PIN, d);
#else
      ledcWrite(LEDC_CH, d);
#endif
      last = d;
    }
    vTaskDelay(1);
  }
}

void writePulse(float us) {
  us = constrain(us, PULSE_OPEN, PULSE_HI);
  pulse = us;
  servoDuty = (uint32_t)(us / 20000.0f * ((1UL << SERVO_RES) - 1) + 0.5f);
}

float forceFromMv(float mv) {
  if (mv < FLOOR_MV) return 0;
  float r = R_FIXED * (VCC_MV - mv) / mv;           // ohm
  float g = 1e6f / r;                               // uS
  return powf(g / CAL_A, 1.0f / CAL_N);
}

void printSettings() {
  Serial.printf("# mode=%c F_FIXED=%.2f F_INIT=%.2f K_R=%.2f K1=%.3f GAMMA=%.2f MU_HAT=%.2f "
                "KI=%.1f MSLIP=%.0f V_TH=%.2f OPEN=%.0f APPROACH=%.0f PULSE_HI=%.0f\n",
                mode, F_FIXED, F_INIT, K_R, K1, GAMMA, MU_HAT, KI, MAX_STEP_SLIP, V_TH, PULSE_OPEN, APPROACH_US, PULSE_HI);
}

void openGripper(const char *why) {
  state = OPEN; writePulse(PULSE_OPEN);
  Serial.printf("# OPEN (%s)\n", why);
}

void startGrasp() {
  Fref = (mode == 'f') ? F_FIXED : F_INIT;
  What = 0; vFilt = 0; slipMm = 0; quietS = 0; lostS = 0; xMm = 0; yMm = 0;
  writePulse(APPROACH_US);
  state = CLOSING;
  Serial.printf("# GRASP start, mode %c\n", mode);
  printSettings();
}

// ---------------- one control step (every 20 ms) ----------------
uint32_t lastCtrlUs = 0;

void controlStep() {
  // v0.3: use the real elapsed time (pilot 2: the period was 40 ms while the code assumed 20 ms,
  // so all logged slip speeds in HOLD were 2x too high)
  uint32_t nowUs = micros();
  float dt = lastCtrlUs ? (nowUs - lastCtrlUs) / 1e6f : DT;
  lastCtrlUs = nowUs;
  dt = constrain(dt, 0.005f, 0.1f);
  float mv = mvN ? mvSum / mvN : 0;
  float F = forceFromMv(mv);
  float d = sqrtf((float)sdx * sdx + (float)sdy * sdy) / COUNTS_PER_MM;   // mm this period
  float vRaw = d / dt;
  vFilt = 0.5f * vFilt + 0.5f * vRaw;
  // ignore slip for CONTACT_IGNORE_MS after contact: closing on the object shifts it a little
  bool afterContact = (state == HOLD || state == SETTLED) && (millis() - contactMs > CONTACT_IGNORE_MS);
  bool slipping = vFilt > V_TH && (state == CLOSING || afterContact);
  if (!afterContact && (state == HOLD || state == SETTLED)) slipping = false;
  float squal = sqN ? (float)sqSum / sqN : 0;
  if (state != OPEN) { xMm += sdx / COUNTS_PER_MM; yMm += sdy / COUNTS_PER_MM; }

  switch (state) {
    case OPEN: case DROPPED: break;

    case CLOSING:
      if (mv > CONTACT_MV) { state = HOLD; contactPulse = pulse; contactMs = millis(); Serial.printf("# CONTACT at %.2f us, regulating to %.2f N...\n", pulse, Fref); }
      else if (pulse >= PULSE_HI) openGripper("no contact before PULSE_HI");
      else writePulse(pulse + CLOSE_RATE);
      break;

    case HOLD: case SETTLED: {
      if (slipping) { slipMm += d; lastSlipMs = millis(); }
      // --- outer loop: force target from the mode ---
      if (mode == 'f') Fref = F_FIXED;
      else if (mode == 'r') { if (slipping) Fref = max(Fref, F) + K_R * d; }  // start from the force actually held (FSR creep can read above Fref)
      else if (mode == 'a') {
        // v0.3: when the object slips, friction is at its limit, so the load is at least
        // 2*mu_hat*F. Start W_hat there (pilot 2: W_hat started near 0, F_ref sat at 1.5 N below the
        // 3 N actually held, and tightening began only 110-150 ms after slip onset -> 1 drop).
        if (slipping) What = max(What, 2.0f * MU_HAT * F) + GAMMA * d;
        Fref = max(F_INIT, (What + K1 * vFilt) / (2.0f * MU_HAT));
      }
      Fref = min(Fref, F_MAX);

      // --- settle / unsettle ---
      quietS = slipping ? 0 : quietS + dt;
      // settle when no slip for SETTLE_S and the force is inside the band the inner loop leaves alone
      // (from F_TOL below target to F_LOOSEN above it; smoke test 2: contact alone often overshoots)
      bool inBand = (F > Fref - F_TOL) && (F < Fref + F_LOOSEN + F_TOL);
      bool pinned = (pulse <= contactPulse + 0.01f) && (F >= Fref - F_TOL);
      if (state == HOLD && quietS >= SETTLE_S && (inBand || pinned)) {
        state = SETTLED; Serial.printf("# SETTLED (servo frozen) at %.2f N  >>> you can now pull / test slip\n", F);
      } else if (state == SETTLED && slipping) {
        state = HOLD; Serial.println("# SLIP detected -> HOLD (controller reacting)");
      }

      // --- inner loop: integral force control on the servo pulse ---
      if (state == HOLD) {
        // Asymmetric integral action (smoke test 23 Nov showed a limit cycle):
        // tighten normally when below target; loosen only if clearly above target,
        // and slowly, because ~26 us of reverse travel does nothing and then the
        // force drops all at once.
        float e = Fref - F;
        float step = 0;
        if (e > 0)               step = min(KI * e * dt, slipping ? MAX_STEP_SLIP : MAX_STEP);
        else if (e < -F_LOOSEN && millis() - lastSlipMs > NO_LOOSEN_AFTER_SLIP_MS)
                                 step = max(KI * (e + F_LOOSEN) * dt, -MAX_STEP_DOWN);
        // gravity pilot 1 (24 Nov): FSR creep read 4.2 N vs 3 N target, so on slip onset the loop
        // LOOSENED by 6 us while the jar fell. Loosening is now blocked for 2 s after any slip.
        // Backlash guard: loosening on this drivetrain is all-or-nothing (~26 us of reverse
        // travel, then the grip releases abruptly). Never open below the contact pulse.
        writePulse(max(pulse + step, contactPulse));
      }
      // --- safety ---
      if (mv > LIMIT_MV) {
        writePulse(pulse - 3);
        if (millis() - lastLimitMsg > 1000) { lastLimitMsg = millis(); Serial.printf("# FORCE LIMIT (%.1f N) - backing off\n", F); }
      }
      lostS = (mv < FLOOR_MV) ? lostS + dt : 0;
      if (lostS > 0.5f) { state = DROPPED; writePulse(PULSE_OPEN); Serial.println("# DROPPED -> opened  >>> type g to grasp again"); }
      break;
    }
  }

  Serial.printf("L,%lu,%s,%c,%.2f,%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%.2f,%.3f,%.3f\n",
                (unsigned long)millis(), stateName[state], mode, pulse, mv, F, Fref,
                vFilt, slipMm, squal, What, xMm, yMm);

  mvSum = 0; mvN = 0; sdx = sdy = 0; sqSum = 0; sqN = 0;
}

// ---------------- find contact: closes slowly until the FSR feels the object, then sets A and H ----------------
const float SEARCH_MAX_US = 900;   // never search past this
void findContact() {
  if (state != OPEN) { Serial.println("# open the gripper first (o)"); return; }
  float savedHi = PULSE_HI; PULSE_HI = SEARCH_MAX_US;
  writePulse(PULSE_OPEN);
  Serial.println("# FIND CONTACT: gripper fully open. Put the object between the fingers now...");
  for (int k = 3; k > 0; k--) { Serial.printf("#   closing in %d...\n", k); delay(1000); }
  Serial.println("#   closing slowly (x = abort)");
  float mv = 0; bool found = false;
  while (pulse < SEARCH_MAX_US) {
    writePulse(pulse + 1);
    delay(30);
    double sum = 0; for (int i = 0; i < 10; i++) { sum += analogReadMilliVolts(FSR_PIN); delay(1); }
    mv = sum / 10;
    if (mv > CONTACT_MV) { found = true; break; }
    if (Serial.available() && Serial.peek() == 'x') { Serial.read(); break; }
  }
  float c = pulse;
  writePulse(PULSE_OPEN);
  if (!found) { PULSE_HI = savedHi; Serial.printf("# no contact found up to %.0f us - settings unchanged\n", c); return; }
  APPROACH_US = c - 20;
  PULSE_HI = c + 50;
  Serial.printf("# CONTACT FOUND at %.0f us  ->  A (approach) = %.0f us, H (max) = %.0f us. Gripper opened.\n",
                c, APPROACH_US, PULSE_HI);
  printSettings();
}

// ---------------- serial commands ----------------
void handleSerial() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (c.length() == 0) return;
  char k = c.charAt(0); float v = c.substring(1).toFloat();
  switch (k) {
    case 'g': startGrasp(); break;
    case 'o': openGripper("command"); break;
    case 'm': if (c.length() > 1 && strchr("fra", c.charAt(1))) { mode = c.charAt(1); printSettings(); } break;
    case 'F': F_FIXED = min(v, F_MAX); printSettings(); break;
    case 'I': F_INIT = v; printSettings(); break;
    case 'R': K_R = v; printSettings(); break;
    case 'K': K1 = v; printSettings(); break;
    case 'G': GAMMA = v; printSettings(); break;
    case 'U': if (v > 0.05) MU_HAT = v; printSettings(); break;
    case 'P': KI = v; printSettings(); break;
    case 'M': MAX_STEP_SLIP = constrain(v, 1, 30); printSettings(); break;
    case 'V': V_TH = v; printSettings(); break;
    case 'A': APPROACH_US = v; printSettings(); break;
    case 'H': PULSE_HI = v; printSettings(); break;
    case '?': printSettings(); break;
    case 'p':                                   // jog: move the servo to a pulse (only while open)
      if (state != OPEN) { Serial.println("# p only works while OPEN (type o first)"); break; }
      if (v < 500 || v > 2500) { Serial.println("# p needs 500-2500 us, e.g. p700"); break; }
      { float savedHi = PULSE_HI; float savedOpen = PULSE_OPEN; PULSE_HI = 2500; PULSE_OPEN = 500;
        writePulse(v); PULSE_HI = savedHi; PULSE_OPEN = savedOpen; }
      { float m = analogReadMilliVolts(FSR_PIN);
        Serial.printf("# servo at %.0f us, FSR %.0f mV (%.2f N). Type o to return to the open position (%.0f us).\n",
                      pulse, m, forceFromMv(m), PULSE_OPEN); }
      break;
    case 'O':                                   // set the open / start position
      if (v < 500 || v > 2500) { Serial.println("# O needs 500-2500 us, e.g. O520"); break; }
      PULSE_OPEN = v; if (PULSE_HI < PULSE_OPEN + 20) PULSE_HI = PULSE_OPEN + 20;
      if (state == OPEN) writePulse(PULSE_OPEN);
      Serial.printf("# open/start position set to %.0f us (contact search and o start here)\n", PULSE_OPEN);
      break;
    case 'c': findContact(); nextUs = micros(); mvSum = 0; mvN = 0; sdx = sdy = 0; sqSum = 0; sqN = 0; break;
    default: Serial.println("# unknown command");
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(921600);
  delay(200);
  analogReadResolution(12);
  analogSetPinAttenuation(FSR_PIN, ADC_11db);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(LEDC_CH, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(SERVO_PIN, LEDC_CH);
#endif
  writePulse(PULSE_OPEN);
  xTaskCreatePinnedToCore(servoTask, "servo", 2048, NULL, 2, NULL, 0);   // PWM writes on core 0

  pinMode(NCS, OUTPUT); digitalWrite(NCS, HIGH);
  pinMode(PIN_NRESET, OUTPUT);
  digitalWrite(PIN_NRESET, LOW);  delay(50);
  digitalWrite(PIN_NRESET, HIGH); delay(50);
  paw3395Init(); delay(10);
  DPI_Config(CPI); delay(10);

  Serial.println("# FlexGrab controller v0.3. c = find contact, g = grasp, o = open, mf/mr/ma = mode, ? = settings");
  Serial.println("L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat,x_mm,y_mm");
  printSettings();
  nextUs = micros();
}

void loop() {
  handleSerial();
  if ((int32_t)(micros() - nextUs) < 0) return;
  nextUs += 1000;                                 // 1 kHz tick
  tick++;

  mvSum += analogReadMilliVolts(FSR_PIN); mvN++;  // FSR every 1 ms

  if (tick % 2 == 0) {                            // slip sensor every 2 ms
    int16_t dx = 0, dy = 0; uint8_t sq = 0; uint16_t sh = 0;
    Motion_Burst_Ext(&dx, &dy, &sq, &sh);
    sdx += dx; sdy += dy; sqSum += sq; sqN++;
  }

  if (tick % 20 == 0) controlStep();              // 50 Hz control + log
}
