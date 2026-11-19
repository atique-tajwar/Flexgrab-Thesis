/*
  spi_link_test.ino  -  checks whether the PAW3395 cable is passing data cleanly
  Board: classic ESP32 DevKit v1 (VSPI 18/19/23/5, NRESET 4), 921600 baud.

  Every millisecond it:
    - reads the Product ID register 10 times and checks each answer against the
      reference value it learned at start-up  -> any mismatch = corrupted SPI data
    - does one motion burst (dx, dy, SQUAL)  -> with the sensor held still,
      dx/dy should be 0; random counts = noise getting in

  Once per second it prints:
    SEC,t_s,clk_mhz,id_reads,id_errors,motion_samples_nonzero,sum_abs_dx,sum_abs_dy,squal_min,squal_mean

  Commands (Serial Monitor, line ending "Newline"):
    k<n>   set the SPI clock in MHz, e.g. k5 or k2 (default 10)
    t      print running totals since start / last reset
    r      reset the totals (start a new test condition)
*/

#include <Arduino.h>
#include "PAW3395.h"
#include "usr_spi.h"

#define PIN_NRESET 4

uint8_t  idRef = 0;
float    clkMHz = 10.0;

// per-second counters
uint32_t secReads = 0, secErr = 0, secNz = 0, secSamples = 0;
uint32_t secAbsDx = 0, secAbsDy = 0, secSqSum = 0;
uint8_t  secSqMin = 255;
// running totals
uint64_t totReads = 0, totErr = 0, totNz = 0, totSamples = 0;
uint32_t totSeconds = 0;

uint32_t nextTick = 0, nextPrint = 0;

uint8_t learnId() {
  uint16_t hist[256] = {0};
  for (int i = 0; i < 200; i++) { hist[read_register(0x00)]++; delayMicroseconds(20); }
  uint8_t best = 0;
  for (int v = 1; v < 256; v++) if (hist[v] > hist[best]) best = v;
  Serial.printf("# Product ID reference = 0x%02X (%u of 200 reads agreed; PAW3395 normally 0x51)\n",
                best, hist[best]);
  return best;
}

void printTotals() {
  double ber = totReads ? (double)totErr / (double)totReads : 0;
  Serial.printf("TOTAL,seconds=%lu,clk_mhz=%.1f,id_reads=%llu,id_errors=%llu,error_rate=%.2e,"
                "motion_nonzero=%llu_of_%llu\n",
                (unsigned long)totSeconds, clkMHz, totReads, totErr, ber, totNz, totSamples);
}

void resetTotals() {
  totReads = totErr = totNz = totSamples = 0; totSeconds = 0;
  Serial.println("# totals reset");
}

void setup() {
  Serial.begin(921600);
  delay(100);
  pinMode(NCS, OUTPUT); digitalWrite(NCS, HIGH);
  pinMode(PIN_NRESET, OUTPUT);
  digitalWrite(PIN_NRESET, LOW);  delay(50);
  digitalWrite(PIN_NRESET, HIGH); delay(50);
  paw3395Init();
  delay(10);
  DPI_Config(12800);
  delay(10);
  Serial.println("# SPI link test. Keep the sensor STILL over its surface.");
  idRef = learnId();
  Serial.println("SEC,t_s,clk_mhz,id_reads,id_errors,motion_nonzero,sum_abs_dx,sum_abs_dy,squal_min,squal_mean");
  nextTick = micros();
  nextPrint = millis() + 1000;
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd.length() == 0) return;
  char c = cmd.charAt(0);
  if (c == 'k') {
    float m = cmd.substring(1).toFloat();
    if (m >= 0.5 && m <= 10) {
      clkMHz = m; SPI_SetClock((uint32_t)(m * 1e6));
      Serial.printf("# SPI clock %.1f MHz\n", clkMHz);
      resetTotals();
    } else Serial.println("# clock must be 0.5-10 MHz");
  } else if (c == 't') printTotals();
  else if (c == 'r') resetTotals();
}

void loop() {
  handleSerial();

  if ((int32_t)(micros() - nextTick) >= 0) {
    nextTick += 1000;
    for (int i = 0; i < 10; i++) {
      if (read_register(0x00) != idRef) secErr++;
      secReads++;
    }
    int16_t dx = 0, dy = 0; uint8_t sq = 0; uint16_t sh = 0;
    Motion_Burst_Ext(&dx, &dy, &sq, &sh);
    secSamples++;
    if (dx != 0 || dy != 0) secNz++;
    secAbsDx += abs(dx); secAbsDy += abs(dy);
    secSqSum += sq; if (sq < secSqMin) secSqMin = sq;
  }

  if ((int32_t)(millis() - nextPrint) >= 0) {
    nextPrint += 1000;
    totSeconds++;
    Serial.printf("SEC,%lu,%.1f,%lu,%lu,%lu,%lu,%lu,%u,%.1f\n",
                  (unsigned long)totSeconds, clkMHz, (unsigned long)secReads, (unsigned long)secErr,
                  (unsigned long)secNz, (unsigned long)secAbsDx, (unsigned long)secAbsDy,
                  secSqMin, secSamples ? (float)secSqSum / secSamples : 0.0f);
    totReads += secReads; totErr += secErr; totNz += secNz; totSamples += secSamples;
    secReads = secErr = secNz = secSamples = secAbsDx = secAbsDy = secSqSum = 0;
    secSqMin = 255;
  }
}
