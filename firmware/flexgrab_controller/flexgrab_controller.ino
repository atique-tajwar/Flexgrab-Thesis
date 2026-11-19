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
    g          grasp (start closing)          o   open / release
    mf mr ma   mode fixed / ratchet / adaptive
    F<N>  fixed force            I<N>  initial force (ratchet/adaptive)
    R<N/mm>  ratchet gain        K<N per mm/s>  k1     G<N/mm>  gamma     U<->  mu_hat
    P<us/(N s)>  force-loop integral gain     V<mm/s>  slip threshold
    A<us>  approach start pulse  H<us>  max pulse (safety)                ?   print settings

  Log line (50 Hz)
    L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat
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
float F_FIXED = 5.0, F_INIT = 1.5, F_MAX = 6.0;
float K_R = 2.0;            // ratchet: N per mm of slip
float K1 = 0.1;             // adaptive: N per (mm/s)
float GAMMA = 1.0;          // adaptive: N per mm of slip
float MU_HAT = 0.5;         // adaptive: friction estimate
float KI = 125.0;           // force loop: us per (N s)   (plant ~0.1 N/us -> ~2 Hz loop)
float MAX_STEP = 4.0;       // us per control step, rate limit
float V_TH = 0.5;           // mm/s, slip threshold
float SETTLE_S = 1.0;       // s without slip before freezing
float F_TOL = 0.3;          // N, "on target"
const float DT = 0.02;      // control period, s

// ---------------- state ----------------
enum State { OPEN, CLOSING, HOLD, SETTLED, DROPPED };
const char *stateName[] = {"OPEN", "CLOSING", "HOLD", "SETTLED", "DROPPED"};
State state = OPEN;
char mode = 'f';
float contactPulse = 0;   // pulse where contact was detected; holding never opens below it
float pulse = 500, Fref = 0, What = 0, vFilt = 0, slipMm = 0, quietS = 0, lostS = 0;

// accumulators for one control period
double   mvSum = 0; uint32_t mvN = 0;
int32_t  sdx = 0, sdy = 0; uint32_t sqSum = 0, sqN = 0;
uint32_t tick = 0, nextUs = 0;

// ---------------- helpers ----------------
void writePulse(float us) {
  us = constrain(us, PULSE_OPEN, PULSE_HI);
  pulse = us;
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1UL << SERVO_RES) - 1) + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(LEDC_CH, duty);
#endif
}

float forceFromMv(float mv) {
  if (mv < FLOOR_MV) return 0;
  float r = R_FIXED * (VCC_MV - mv) / mv;           // ohm
  float g = 1e6f / r;                               // uS
  return powf(g / CAL_A, 1.0f / CAL_N);
}

void printSettings() {
  Serial.printf("# mode=%c F_FIXED=%.2f F_INIT=%.2f K_R=%.2f K1=%.3f GAMMA=%.2f MU_HAT=%.2f "
                "KI=%.1f V_TH=%.2f APPROACH=%.0f PULSE_HI=%.0f\n",
                mode, F_FIXED, F_INIT, K_R, K1, GAMMA, MU_HAT, KI, V_TH, APPROACH_US, PULSE_HI);
}

void openGripper(const char *why) {
  state = OPEN; writePulse(PULSE_OPEN);
  Serial.printf("# OPEN (%s)\n", why);
}

void startGrasp() {
  Fref = (mode == 'f') ? F_FIXED : F_INIT;
  What = 0; vFilt = 0; slipMm = 0; quietS = 0; lostS = 0;
  writePulse(APPROACH_US);
  state = CLOSING;
  Serial.printf("# GRASP start, mode %c\n", mode);
  printSettings();
}

// ---------------- one control step (every 20 ms) ----------------
void controlStep() {
  float mv = mvN ? mvSum / mvN : 0;
  float F = forceFromMv(mv);
  float d = sqrtf((float)sdx * sdx + (float)sdy * sdy) / COUNTS_PER_MM;   // mm this period
  float vRaw = d / DT;
  vFilt = 0.5f * vFilt + 0.5f * vRaw;
  bool slipping = vFilt > V_TH;
  float squal = sqN ? (float)sqSum / sqN : 0;

  switch (state) {
    case OPEN: case DROPPED: break;

    case CLOSING:
      if (mv > CONTACT_MV) { state = HOLD; contactPulse = pulse; Serial.printf("# CONTACT at %.2f us\n", pulse); }
      else if (pulse >= PULSE_HI) openGripper("no contact before PULSE_HI");
      else writePulse(pulse + CLOSE_RATE);
      break;

    case HOLD: case SETTLED: {
      if (slipping) slipMm += d;
      // --- outer loop: force target from the mode ---
      if (mode == 'f') Fref = F_FIXED;
      else if (mode == 'r') { if (slipping) Fref += K_R * d; }
      else if (mode == 'a') {
        if (slipping) What += GAMMA * d;
        Fref = max(F_INIT, (What + K1 * vFilt) / (2.0f * MU_HAT));
      }
      Fref = min(Fref, F_MAX);

      // --- settle / unsettle ---
      quietS = slipping ? 0 : quietS + DT;
      if (state == HOLD && quietS >= SETTLE_S && fabsf(Fref - F) < F_TOL) {
        state = SETTLED; Serial.println("# SETTLED (servo frozen)");
      } else if (state == SETTLED && slipping) {
        state = HOLD; Serial.println("# SLIP -> HOLD");
      }

      // --- inner loop: integral force control on the servo pulse ---
      if (state == HOLD) {
        float step = KI * (Fref - F) * DT;
        step = constrain(step, -MAX_STEP, MAX_STEP);
        // Backlash guard: loosening on this drivetrain is all-or-nothing (~26 us of reverse
        // travel, then the grip releases abruptly). Never open below the contact pulse.
        writePulse(max(pulse + step, contactPulse));
      }
      // --- safety ---
      if (mv > LIMIT_MV) { writePulse(pulse - 3); Serial.println("# FORCE LIMIT"); }
      lostS = (mv < FLOOR_MV) ? lostS + DT : 0;
      if (lostS > 0.5f) { state = DROPPED; writePulse(PULSE_OPEN); Serial.println("# DROPPED -> open"); }
      break;
    }
  }

  Serial.printf("L,%lu,%s,%c,%.2f,%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%.2f\n",
                (unsigned long)millis(), stateName[state], mode, pulse, mv, F, Fref,
                vFilt, slipMm, squal, What);

  mvSum = 0; mvN = 0; sdx = sdy = 0; sqSum = 0; sqN = 0;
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
    case 'V': V_TH = v; printSettings(); break;
    case 'A': APPROACH_US = v; printSettings(); break;
    case 'H': PULSE_HI = v; printSettings(); break;
    case '?': printSettings(); break;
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

  pinMode(NCS, OUTPUT); digitalWrite(NCS, HIGH);
  pinMode(PIN_NRESET, OUTPUT);
  digitalWrite(PIN_NRESET, LOW);  delay(50);
  digitalWrite(PIN_NRESET, HIGH); delay(50);
  paw3395Init(); delay(10);
  DPI_Config(CPI); delay(10);

  Serial.println("# FlexGrab controller v0. g = grasp, o = open, mf/mr/ma = mode, ? = settings");
  Serial.println("L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat");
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
