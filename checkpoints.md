# FlexGrab — Checkpoints and findings

A running log of what was tested, what was found, and what was decided.
Newest entries at the top. Each entry lists the data files so figures and numbers can be regenerated for the report.

---

## 2026-11-18 — 60 s hold test (servo lock-up check)

**Setup:** FT5330M at 6.6 V; object with contact at ~570 µs, standing on the table; servo held at a fixed pulse for 60 s; FSR logged every 100 ms (`h60` command); supply current read from the bench supply display.

| Hold | Pulse | FSR at 0.5 s → 60 s | Force (calib.) | Change over 60 s | Largest step drop | Supply current |
|---|---|---|---|---|---|---|
| 1 | 584 µs | 2059 → 2140 mV | 4.3 → 4.5 N | +3.9 % | 2 mV | 0.056–0.057 A |
| 2 | 604 µs | 2532 → 2547 mV | 6.2 → 6.3 N | +0.6 % | 1 mV | 0.101–0.104 A |

**Findings**
- **No lock-up, no release:** force steady for the full 60 s at both levels; no sudden drops at ~8 s or later. The servo's stall protection is not triggered while holding a grip.
- **Holding current is tiny (0.06–0.10 A)** while squeezing 4–6 N. The motor is barely working — the drivetrain friction/backlash that makes loosening coarse also **locks the grip in place** (the drivetrain is effectively not back-drivable). Low current → no heating during long holds.
- **FSR drift while gripping is small:** +3.9 % and +0.6 % over 60 s, much less than the +14 to +34 % seen with dead weights on the test rig (here the grip is position-held, so any slight relaxation of the object/pad partly offsets FSR creep).

**Decision:** the controller's SETTLED state (freeze the servo pulse once slip stops) is safe to use.

**Data:** `servo_runs/hold_ft5330m_run1.csv`

**Firmware fix:** `servo_deadband_fsr.ino` — the force limit used a stale FSR value after a jump (`500`, `620`) and blocked closing; now every jump, `f` read and hold sample updates it.

---

## 2026-11-18 — Actuator reversal test, run 4 (box and cylinder)

**Setup:** as run 3; two new objects: a box (contact ~600 µs) and a cylinder (contact ~630 µs). Automatic `b` test, 5 cycles each, started at ~1800 mV (~3.6 N).

**Loosening dead travel (reverse command before the force drops)**

| Object | Start force | Dead travel |
|---|---|---|
| bottle (run 2, manual) | ~5.8 N | 26 µs |
| bottle (run 3) | ~3.6 N | 26 µs |
| box | ~3.6 N | 26 µs |
| cylinder | ~3.7 N | 25 µs |
| box, later cycles | 3.3 / 3.1 / 2.4 N | 24 / 21 / 12 µs |
| cylinder, later cycles | 2.7 / 2.4 / 2.2 N | 6 / 10 / 24 µs |

- **First loosening from a firm grip: 25–26 µs on all three objects and in all four runs** — object-independent and highly repeatable. At 0.1 N/µs this is a hysteresis band of roughly 2.5 N.
- Later reversals at lower force: 6–24 µs, scattered. A trend with grip force is plausible (correlation r ≈ 0.56) but **not confirmed**: force and "first reversal after a long closing stroke" are confounded in this data.

**Tightening dead travel after a reversal (contact kept)**
- Box: 6–19 µs (mostly 14–19 µs). Cylinder: 3–5 µs. → **Object-dependent; revises run 3's "~3 µs" estimate.** Up-legs that started from a full release were excluded.

**Summary for the report:** total reversal hysteresis of the drivetrain is ~20–45 µs of servo command (≈1.8–4° of servo rotation), dominated by a repeatable ~26 µs loosening dead travel from a firm grip; the servo's electronic deadband (≤ 4 µs) is a small part of it.

**Data:** `servo_runs/deadband_ft5330m_run4.csv`

---

## 2026-11-18 — Actuator reversal test, run 3 (automatic `b` test)

**Setup:** FT5330M at 6.6 V, rigid test object, 1 µs steps, 1 s per step, FSR in finger (GPIO 34). Grip started at 582 µs / ~1800 mV (~4 N).

**Results**
- **Loosening from a firm grip (~4 N): 26 µs of reverse command with no force change, then the grip released all at once** (582 → 556 µs flat at ~1810 mV; at 555 µs the reading fell straight to 142 mV = no contact). This **repeats run 2 exactly** (603 → 577 µs, also 26 µs). Two independent runs, same number → solid result.
- The release happened ~15 µs **below** the pulse where contact was first made (~570 µs), i.e. backlash acts on both sides.
- At lower grip force (~900–1000 mV, ~2 N) the loosening dead travel was smaller and variable (2, 11, 18 µs) → dead travel appears to grow with grip force (friction-dominated drivetrain hysteresis). Needs more data to confirm.
- Tightening after a reversal while still in contact: 0–9 µs (median ~3 µs), consistent with the datasheet electronic deadband (≤ 4 µs). Up-legs that started after a full release (16, 25 µs) include re-closing the gap and are not valid deadband values.
- Readings were noisier in the later cycles (object re-seating after the release).

**Interpretation**
- Tightening is fine-grained (a few µs); **loosening is coarse and abrupt**: the drivetrain (PLA rack/pinion, servo gearbox, spline, bearings) holds the force through ~26 µs of reverse command, then releases suddenly.
- **Consequence for control:** any controller that lowers force (inner loop overshoot correction, adaptive law's decaying k1·v term) risks dropping the object. The adaptive law's main advantage — backing off — cannot be realised finely on this hardware.

**Decision / action**
- Controller firmware: added a **backlash guard** — while holding, the servo is never commanded below the pulse at which contact was detected, so force corrections can't release the object.
- Report this as a measured actuator property; it is central to explaining the ratchet vs adaptive results.

**Data:** `servo_runs/deadband_ft5330m_run3.csv` (also run 2: `deadband_ft5330m_run2.csv`)

---

## 2026-11-18 — Controller firmware v0 written (not yet tested on hardware)

- `firmware/flexgrab_controller/flexgrab_controller.ino` — compiles for ESP32 DevKit v1 (core 3.3.13).
- 1 kHz FSR sampling, 500 Hz slip sensor reads, **50 Hz control loop** with one log line per step.
- States: OPEN → CLOSING → HOLD → SETTLED (servo frozen after 1 s without slip and force on target; slip returns to HOLD) → DROPPED.
- Modes: **fixed** (F_ref = constant), **ratchet** (F_ref += K_R × slip distance, never falls), **adaptive** (Ŵ += γ × slip distance, F_ref = (Ŵ + k1·v)/(2·μ̂)).
- Inner loop: integral force control on the servo pulse, KI = 125 µs/(N·s) (from ≈0.1 N/µs force gain), rate limit 4 µs per step; force limit ~6.5 N; slip threshold 0.5 mm/s.
- All gains are starting values — to be tuned, then frozen before the comparison experiment.

---

## 2026-11-18 — PAW3395 ribbon cable (SPI link) validation

**Goal:** check that the new soldered 7-wire ribbon cable carries the PAW3395 SPI signals reliably while the cable is flexed and the servo is running.

**Setup**
- ESP32 DevKit v1, VSPI at **10 MHz**, PAW3395 at 12800 CPI, sensor head taped over white tape (stationary).
- Firmware `firmware/spi_link_test/spi_link_test.ino`: reads the Product ID register (0x00) 10,000 times per second and counts wrong answers; one motion burst per ms (dx, dy, SQUAL).
- Product ID reference learned at start-up: **0x51** (200/200 reads agreed).
- Servo (C, D) driven by an Arduino Uno (`servo_basic_test_uno`), 500 ↔ 700 µs, bench supply.

**Results**

| Condition | ID reads | Read errors | Samples with motion | SQUAL (mean) |
|---|---|---|---|---|
| A: baseline, nothing moving | 620,000 | 0 | 0 | ~41 |
| B1: flexing the ribbon body | 860,000 | 0 | 0 | ~43 |
| B2: flexing near the solder joints | 640,000 | 0 | 58 | 44 → 23 (step changes) |
| C: servo running | 690,000 | 0 | 292 | ~25 |
| D: servo running + flexing | 630,000 | 0 | 0 | ~25 |

**Findings**
- **Zero SPI read errors in 3.6 million register reads** (4.2 million counting the warm-up period) at 10 MHz, in every condition. The ribbon cable and solder joints pass data reliably.
- The motion counts and the SQUAL drop were **mechanical, not electrical**: during B2 SQUAL fell in distinct steps (44 → 37 → 33 → 17 → 23), each with a short motion burst, i.e. the sensor head was nudged to new positions when the wires near the joints were bent. In C, servo vibration made the shifted head twitch. No read errors occurred at any point.

**Decision / action**
- Ribbon cable accepted for use.
- Add **strain relief at the sensor end** (hot glue or zip tie 1–2 cm from the sensor) so cable pull cannot move the sensor head; mount the head rigidly in the finger.

**Report sentence:** The 7-wire ribbon link was validated at 10 MHz SPI with zero read errors in 3.6 million register reads under cable flexing and servo operation.

**Data:** `servo_runs/spi_ribbon_test1.csv`

---

## 2026-11-18 — Actuator: force per µs and reversal dead travel (FT5330M, first runs)

**Run 1 (closing only, no reversals)** — `servo_runs/deadband_ft5330m_run1.csv`
- First contact at ~578 µs; force jumps to ~3 N within 2–4 µs of contact.
- From 582 to 628 µs the force rose from ~3.1 N to ~7.6 N: **≈ 0.1 N per µs** after contact (forces above ~5 N extrapolated beyond the calibration range).
- Squeezing ~126 µs past contact (to 704 µs) made the servo strain audibly; at 706 µs it released and re-gripped (servo overload protection or supply current limit). → Added a **force limit (2500 mV ≈ 6 N)** to the manual stepping firmware.

**Run 2 (loosening from 603 µs)** — `servo_runs/deadband_ft5330m_run2.csv`
- On reversal (loosening), the FSR reading stayed flat (~2465 mV) for **~26 µs of reverse command** (603 → 577 µs) before the force dropped, then dropped in jerks and released at ~570 µs.
- 26 µs ≈ 2.3° of servo rotation ≈ 0.7 mm of finger travel. This is **drivetrain backlash + friction** (PLA rack/pinion, servo gearbox, horn spline, bearings), much larger than the servo's electronic deadband (datasheet ≤ 4 µs).
- **Implication:** the gripper cannot reduce grip force in small steps; loosening needs ~26 µs of reverse travel first. Relevant to the ratchet vs adaptive comparison (backing off force is coarse and delayed on this hardware).

**Next:** automatic reversal test (`b` command) to measure dead travel in both directions over 5 cycles.

---

## 2026-11-16/17 — FSR in-finger fixture: problem found and fixed

**Problem (16 Nov):** in the finger, the FSR read 2–10× higher than on the test rig, saturated at ~160 g (~1.6 N), and the zero crept up (197 → 300 mV). A new FSR showed the same, so the FSR itself was not the cause.
- Data: `fsr_runs/infinger_tpu1mm_run1.csv`, `fsr_runs/infinger2_tpu1mm_run1.csv`; figure `fsr_analysis/infinger_vs_rig.png`.

**Fix (17 Nov):** stack rebuilt — FSR pad directly in the pocket, 1 mm TPU puck centred, PLA loader on top, **nothing stuck to the FSR's top face** (earlier build had clear tape over the puck onto the FSR face). Tape under the pad was later re-tested and did not cause the problem. Root cause not fully confirmed; most likely the tape on the top face or how the stack was seated.

**Results after fix** (all runs include a 26.7 g plate on the loader):
- Zero returns to 142 mV after every trial; no saturation up to 530 g total.
- In finger, 1 mm TPU: spread between repeats **2–7 %** above ~170 g; force error ~9 % (2–3.5 N), ~8 % (3.5–5 N).
- Dead zone below ~130 g total (~1.3 N).
- Calibration (in finger, 1 mm TPU): **G = 22.25 · F^1.86** (G in µS, F in N), valid ~1.5–5 N.
- 1 mm TPU better than 2 mm; finger pocket better than bare sensor on glass (pocket keeps the stack centred).
- Long holds still drift (+5 % and +29 % over 60 s).
- Bending the FSR tail mid-trial had no effect.

**Decisions:** freeze in-finger, 1 mm TPU, no adhesive on the FSR top face. Do a 1-minute check each session (plate + 146 g ≈ 1050 mV ± 15 %). Extend calibration to ~10 N.

**Data:** `fsr_runs/infinger_tpu1mm_run_v1.csv`, `infinger_tpu2mm_run_v1.csv`, `rig_tpu1mm_run_v1.csv`, `rig_tpu2mm_run_v1.csv`; figure `fsr_analysis/fsr_v1_comparison.png`.

---

## 2026-11-16 — Wiring and power lessons

- **FSR moved from GPIO 13 to GPIO 34** (ADC1, no internal pull resistors). On GPIO 13 the reading sat at ~630 mV with no force while the sketch ran; on GPIO 34 it reads the normal ~142 mV floor.
- **Star ground:** servo supply − goes straight to the servo; one separate wire from supply − to the ESP32 GND; FSR resistor, capacitor and sensor grounds connect at the ESP32 GND pin.
- **Never power servos from the Arduino/USB 5 V:** the Uno browned out and reset repeatedly with an MG996R; the FT5330M only ticked. Use the bench supply at 6.6 V, current limit ≥ 3 A.
- On this gripper, **500 µs = fully open, higher pulse = closing**. Sketches now start open and cap the maximum pulse.
- Clamping a rigid object at stall force can overload the FSR (well above its ~20 N range) — avoid; firmware force limit added.

---

## Earlier (before 16 Nov) — summary

- **FSR pad selection (test rig):** flat 1 mm TPU puck chosen over 2 mm PLA puck (better at light loads). Data: `fsr_runs/pla2mm_run1.csv`, `fsr_runs/tpu1mm_run1.csv`; analysis in `fsr_analysis/`.
- **FSR drift:** 60 s holds drift +14 to +34 % (TPU) — plan: freeze servo once grasp settles; MCP602 constant-voltage circuit to reduce drift.
- **Slip sensor (PAW3395):** best standoff ≈ 2.95 mm from lens bottom; SQUAL ~40–45 on white tape, poor on dark PEI. Read at 500 Hz (2 ms), 12800 CPI.
- **Servo:** MG995 broken; FT5330M (datasheet deadband ≤ 4 µs) in use.
