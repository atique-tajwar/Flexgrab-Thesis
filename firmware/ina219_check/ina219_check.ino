/*
  ina219_check.ino  -  compare INA219 current with the bench supply display
  Board: ESP32 DevKit v1. INA219 on I2C (SDA D21, SCL D22, address 0x40).
  Servo signal on D25 (same as the controller). FSR on D34 (shown for reference).
  Wiring: PSU+ -> INA219 Vin+ (screw terminal) ; Vin- -> servo red ; grounds common.

  Every second it prints the AVERAGE current over that second (plus min / max of the
  ~15 samples), so it can be compared with the supply's own averaged display:
    INA,t_s,pulse_us,I_mean_A,I_min_A,I_max_A,Vbus_V,Vshunt_mV,P_W,fsr_mV

  Commands (logger or Serial Monitor, 921600 baud, line ending Newline):
    p<us>   move the servo, e.g. p700  (limited to 500..PULSE_MAX)
    o       back to open (500 us)
    x<us>   change the safety limit PULSE_MAX (default 900)
  Log the supply display as a note in the logger, e.g.   # psu 0.31
*/
#include <Arduino.h>
#include <Wire.h>

#define SERVO_PIN 25
#define FSR_PIN   34
#define SERVO_RES 18
#define INA_ADDR  0x40
const float R_SHUNT = 0.100f;     // ohm (R100)

float pulse = 500, PULSE_MAX = 900;

void writePulse(float us) {
  us = constrain(us, 500.0f, PULSE_MAX);
  pulse = us;
  ledcWrite(SERVO_PIN, (uint32_t)(us / 20000.0f * ((1UL << SERVO_RES) - 1) + 0.5f));
}

bool inaWrite(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg); Wire.write(v >> 8); Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}
int16_t inaRead(uint8_t reg) {
  Wire.beginTransmission(INA_ADDR); Wire.write(reg); Wire.endTransmission(true);
  Wire.requestFrom((uint8_t)INA_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  // Read the two bytes into separate variables: in  (Wire.read() << 8) | Wire.read()
  // C++ does not fix which read happens first, and the compiler swapped them (v1 bug).
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void setup() {
  Serial.begin(921600);
  delay(200);
  ledcAttach(SERVO_PIN, 50, SERVO_RES);
  writePulse(500);
  analogReadResolution(12);
  Wire.begin(21, 22, 400000);

  Serial.println("# INA219 check v2 (byte-order fix). Scanning I2C...");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("#   device at 0x%02X\n", a); found++; }
  }
  if (!found) Serial.println("#   NOTHING FOUND - check Vcc->3V3, Gnd->GND, Sda->D21, Scl->D22");

  // 16 V bus range, PGA /8 (+-320 mV = +-3.2 A), 12-bit with 128-sample averaging
  // on both channels (68 ms per conversion), continuous shunt + bus.
  if (inaWrite(0x00, 0x1FFF)) Serial.println("# INA219 configured: +-3.2 A range, 128-sample averaging");
  else                        Serial.println("# INA219 NOT responding at 0x40");
  delay(5);
  uint16_t cfg = (uint16_t)inaRead(0x00);
  Serial.printf("# config read back = 0x%04X  (must be 0x1FFF; 0xFF1F = bytes swapped; other = I2C problem)\n", cfg);
  Serial.println("INA,t_s,pulse_us,I_mean_A,I_min_A,I_max_A,Vbus_V,Vshunt_mV,P_W,fsr_mV");
}

void handleSerial() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (!c.length()) return;
  float v = c.substring(1).toFloat();
  if (c[0] == 'p')      { writePulse(v); Serial.printf("# servo -> %.0f us\n", pulse); }
  else if (c[0] == 'o') { writePulse(500); Serial.println("# servo -> 500 us (open)"); }
  else if (c[0] == 'x') { PULSE_MAX = constrain(v, 500, 2500); Serial.printf("# PULSE_MAX = %.0f us\n", PULSE_MAX); }
  else Serial.println("# commands: p<us>, o, x<us>");
}

uint32_t nextSample = 0, nextPrint = 0;
double sumI = 0, sumV = 0, sumVs = 0; float minI = 1e9, maxI = -1e9; int n = 0;
uint16_t lastRawSh = 0, lastRawBus = 0;

void loop() {
  handleSerial();
  uint32_t now = millis();
  if ((int32_t)(now - nextSample) >= 0) {        // one sample per finished conversion
    nextSample = now + 70;
    int16_t rs = inaRead(0x01); uint16_t rb = (uint16_t)inaRead(0x02);
    lastRawSh = (uint16_t)rs; lastRawBus = rb;
    float vsh = rs * 0.01f;                       // mV (LSB 10 uV)
    float vb  = (rb >> 3) * 0.004f;               // V (LSB 4 mV)
    float I = vsh / 1000.0f / R_SHUNT;
    sumI += I; sumV += vb; sumVs += vsh; n++;
    minI = min(minI, I); maxI = max(maxI, I);
  }
  if ((int32_t)(now - nextPrint) >= 0) {
    nextPrint = now + 1000;
    if (n) {
      float I = sumI / n, V = sumV / n;
      Serial.printf("INA,%.1f,%.0f,%.4f,%.4f,%.4f,%.3f,%.2f,%.3f,%d,raw_sh=0x%04X,raw_bus=0x%04X\n",
                    now / 1000.0f, pulse, I, minI, maxI, V, sumVs / n, I * V,
                    analogReadMilliVolts(FSR_PIN), lastRawSh, lastRawBus);
    }
    sumI = sumV = sumVs = 0; n = 0; minI = 1e9; maxI = -1e9;
  }
}
