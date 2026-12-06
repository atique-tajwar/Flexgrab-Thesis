/*
  hx711_scale.ino  —  FlexGrab load-cell rig as a weight sensor (accuracy test)
  ESP32 DevKit V1 + HX711 (channel A, gain 128) + bar load cell
  No external library needed (HX711 is read directly).

  Wiring
    HX711 VCC -> 3V3      HX711 GND -> GND
    HX711 DT  -> D26      HX711 SCK -> D27
    Load cell: red E+, black E-, white A-, green A+   (check your cell's colours)

  Serial monitor: 115200 baud, line ending "Newline".

  Commands
    t          tare (empty rig, zero point)
    c <g>      calibrate with a known mass in grams, e.g.  c 500.0
    p          print one averaged reading (g, with spread)
    m <g>      accuracy point: place an item, type its kitchen-scale reading, e.g.  m 237
    d          dump all accuracy points + error statistics + linear fit
    x          clear accuracy points
    n <N>      samples averaged per reading (default 20, ~2 s at 10 Hz)
    r          toggle streaming: S,t_ms,raw,grams every sample (for creep / drift tests)
    s          save tare + calibration to flash (loaded at next boot)
    h          help
*/

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

const int PIN_DT  = 26;
const int PIN_SCK = 27;

Preferences prefs;
portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;

double offsetRaw = 0;     // raw counts at zero load
double countsPerG = 0;    // calibration slope (counts per gram); 0 = not calibrated
int    nAvg = 20;
bool   streaming = false;

struct Point { float ref, rig, sd; };
const int MAX_PTS = 64;
Point pts[MAX_PTS];
int nPts = 0;

// ---------------- HX711 low level ----------------
bool hxReady() { return digitalRead(PIN_DT) == LOW; }

// One conversion. Returns false on timeout (DT never went low).
bool hxRead(long &out) {
  uint32_t t0 = millis();
  while (!hxReady()) {
    if (millis() - t0 > 600) return false;   // 10 Hz mode needs <=100 ms
    delay(1);
  }
  uint32_t v = 0;
  portENTER_CRITICAL(&hxMux);                // SCK high > 60 us would power the HX711 down
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_SCK, HIGH); delayMicroseconds(1);
    v = (v << 1) | (uint32_t)digitalRead(PIN_DT);
    digitalWrite(PIN_SCK, LOW);  delayMicroseconds(1);
  }
  digitalWrite(PIN_SCK, HIGH); delayMicroseconds(1);   // 25th pulse -> next: channel A, gain 128
  digitalWrite(PIN_SCK, LOW);  delayMicroseconds(1);
  portEXIT_CRITICAL(&hxMux);
  if (v & 0x800000UL) v |= 0xFF000000UL;               // sign-extend 24-bit two's complement
  out = (long)(int32_t)v;
  return true;
}

// Average n conversions (Welford: numerically safe mean and standard deviation)
bool hxAverage(int n, double &mean, double &sd) {
  double m = 0, s = 0;
  for (int k = 1; k <= n; k++) {
    long r;
    if (!hxRead(r)) return false;
    double d = r - m;
    m += d / k;
    s += d * (r - m);
  }
  mean = m;
  sd = (n > 1) ? sqrt(s / (n - 1)) : 0;
  return true;
}

double toGrams(double raw) { return (countsPerG != 0) ? (raw - offsetRaw) / countsPerG : NAN; }

void notReady() { Serial.println("ERROR: HX711 not responding - check VCC/GND/DT/SCK wiring"); }

// ---------------- commands ----------------
void help() {
  Serial.println(F("\n--- FlexGrab load-cell scale ---"));
  Serial.println(F("t        tare (empty rig)"));
  Serial.println(F("c <g>    calibrate with known mass, e.g. c 500"));
  Serial.println(F("p        print averaged reading"));
  Serial.println(F("m <g>    accuracy point vs kitchen scale, e.g. m 237"));
  Serial.println(F("d        dump points + error stats + linear fit"));
  Serial.println(F("x        clear points"));
  Serial.printf("n <N>    samples per reading (now %d)\n", nAvg);
  Serial.println(F("r        toggle streaming S,t_ms,raw,g"));
  Serial.println(F("s        save tare + calibration to flash"));
  Serial.printf("Tare raw = %.0f, counts/g = %.3f%s\n\n", offsetRaw, countsPerG,
                countsPerG == 0 ? "  (NOT CALIBRATED)" : "");
}

void cmdTare() {
  double m, sd;
  Serial.println("Taring - keep the rig empty and still...");
  if (!hxAverage(max(nAvg, 30), m, sd)) { notReady(); return; }
  offsetRaw = m;
  Serial.printf("TARE raw=%.0f  noise sd=%.1f counts\n", m, sd);
}

void cmdCal(float g) {
  if (g <= 0) { Serial.println("Usage: c <grams>  (mass must be > 0)"); return; }
  double m, sd;
  Serial.printf("Calibrating with %.2f g - keep it still...\n", g);
  if (!hxAverage(max(nAvg, 30), m, sd)) { notReady(); return; }
  double k = (m - offsetRaw) / g;
  if (fabs(k) < 1.0) { Serial.println("Calibration rejected: almost no change from tare. Load on the rig? Tared first?"); return; }
  countsPerG = k;
  Serial.printf("CAL counts/g=%.4f  (negative is fine: reversed A+/A- wiring)\n", k);
  Serial.println("Type s to save it.");
}

void cmdPrint() {
  double m, sd;
  if (!hxAverage(nAvg, m, sd)) { notReady(); return; }
  if (countsPerG == 0) { Serial.printf("raw=%.0f sd=%.1f (not calibrated)\n", m, sd); return; }
  Serial.printf("W = %.2f g   (spread sd %.2f g, n=%d)\n", toGrams(m), fabs(sd / countsPerG), nAvg);
}

void cmdMeasure(float ref) {
  if (countsPerG == 0) { Serial.println("Calibrate first (t, then c <g>)"); return; }
  if (nPts >= MAX_PTS) { Serial.println("Point buffer full - d to dump, x to clear"); return; }
  double m, sd;
  if (!hxAverage(nAvg, m, sd)) { notReady(); return; }
  float rig = toGrams(m), sdg = fabs(sd / countsPerG);
  pts[nPts++] = {ref, rig, sdg};
  float err = rig - ref;
  Serial.printf("CMP,%d,%lu,%.1f,%.2f,%.2f,%.2f,%.2f\n", nPts, millis(), ref, rig, err,
                ref != 0 ? 100.0f * err / ref : 0.0f, sdg);
  Serial.printf("  point %d: kitchen %.1f g | rig %.2f g | error %+.2f g\n", nPts, ref, rig, err);
}

void cmdDump() {
  if (nPts == 0) { Serial.println("No points yet (use m <g>)"); return; }
  Serial.println("PT,#,ref_g,rig_g,err_g,err_pct,sd_g");
  double sx = 0, sy = 0, sxx = 0, sxy = 0, sabs = 0, smax = 0;
  for (int i = 0; i < nPts; i++) {
    float e = pts[i].rig - pts[i].ref;
    Serial.printf("PT,%d,%.1f,%.2f,%.2f,%.2f,%.2f\n", i + 1, pts[i].ref, pts[i].rig, e,
                  pts[i].ref != 0 ? 100.0f * e / pts[i].ref : 0.0f, pts[i].sd);
    sx += pts[i].ref; sy += pts[i].rig; sxx += pts[i].ref * pts[i].ref; sxy += pts[i].ref * pts[i].rig;
    sabs += fabs(e); if (fabs(e) > smax) smax = fabs(e);
  }
  Serial.printf("Mean |error| = %.2f g, max |error| = %.2f g over %d points\n", sabs / nPts, smax, nPts);
  if (nPts >= 2) {
    double den = nPts * sxx - sx * sx;
    if (den != 0) {
      double a = (nPts * sxy - sx * sy) / den, b = (sy - a * sx) / nPts;
      double ssr = 0, sst = 0, my = sy / nPts;
      for (int i = 0; i < nPts; i++) {
        double f = a * pts[i].ref + b;
        ssr += (pts[i].rig - f) * (pts[i].rig - f);
        sst += (pts[i].rig - my) * (pts[i].rig - my);
      }
      Serial.printf("Fit: rig = %.5f * kitchen %+.2f g   R^2 = %.6f\n", a, b, sst > 0 ? 1 - ssr / sst : 1.0);
      Serial.println("(slope ~1 and offset ~0 means calibration and zero are right)");
    }
  }
}

void cmdSave() {
  prefs.putDouble("off", offsetRaw);
  prefs.putDouble("cpg", countsPerG);
  Serial.println("Saved tare + calibration to flash.");
}

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char c = s.charAt(0);
  String arg = s.substring(1); arg.trim();
  switch (c) {
    case 't': cmdTare(); break;
    case 'c': cmdCal(arg.toFloat()); break;
    case 'p': cmdPrint(); break;
    case 'm': cmdMeasure(arg.toFloat()); break;
    case 'd': cmdDump(); break;
    case 'x': nPts = 0; Serial.println("Points cleared."); break;
    case 'n': { int n = arg.toInt(); if (n >= 1 && n <= 200) { nAvg = n; Serial.printf("n = %d\n", nAvg); }
                else Serial.println("n must be 1..200"); } break;
    case 'r': streaming = !streaming;
              Serial.println(streaming ? "Streaming ON  (S,t_ms,raw,g) - r to stop" : "Streaming OFF"); break;
    case 's': cmdSave(); break;
    case 'h': case '?': help(); break;
    default: Serial.println("Unknown command - h for help");
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_SCK, OUTPUT);
  digitalWrite(PIN_SCK, LOW);
  pinMode(PIN_DT, INPUT);
  delay(500);

  prefs.begin("loadcell", false);
  offsetRaw  = prefs.getDouble("off", 0);
  countsPerG = prefs.getDouble("cpg", 0);

  long r;
  if (!hxRead(r)) notReady();
  else Serial.printf("HX711 OK, first raw = %ld\n", r);
  help();
  Serial.println("Tip: let it warm up ~5 min, then t (tare) before testing.");
}

void loop() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; }
    else line += ch;
  }
  if (streaming) {
    long r;
    if (hxRead(r)) Serial.printf("S,%lu,%ld,%.2f\n", millis(), r, toGrams(r));
  }
}
