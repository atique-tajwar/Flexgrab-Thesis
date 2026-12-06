# FlexGrab: Project Knowledge Base

*Last updated: 6 December 2026. Covers the work from late October to 6 December 2026.*

**How to use this file.** Paste or attach this file at the start of a new chat. It is the handover record for the whole project: what was built, measured, decided and changed. The test log `checkpoints.md` in `D:\Atique_Tajwar_Noeticx\thesis_flexgrab\` (also copied into this Project) has the full raw detail and the data file names for every test. Section 13 lists the open items; section 14 explains how these files are kept up to date.

---

## 1. Project snapshot

- **Student:** Atique Tajwar, MSc in Robotics & Mechatronics Engineering, University of Dhaka.
- **Supervisor:** Dr. Md Mehedi Hasan. **Co-supervisor:** Dr. Mosaddek Hossain Kamal.
- **Thesis:** FlexGrab, a low-cost two-finger gripper with two sensors:
  - an FSR force sensor in one finger;
  - an optical slip sensor (PAW3395 navigation sensor) in the other.

  An embedded controller finds a grip force that is just enough to hold the object.
- **Application framing:** agro- and food-processing in Bangladesh. Products vary in weight, friction, shape and firmness; batches are short; fixtures are expensive. A camera can show where to grasp but not how hard, so grip force has to be found by touch.
- **Department calendar:**

  | Milestone | Dates |
  |---|---|
  | Pre-defence draft due | 28–31 Dec 2026 |
  | Pre-defence exam | 3–7 Jan 2027 |
  | Final draft due | 7–10 Feb 2027 |
  | Final defence | 21–25 Mar 2027 |

- **Mid-defence feedback:** progress was judged insufficient, and the novelty unclear. The panel also said the hypothesis needs grounding in literature, and the motivation and applications need work. In response, the optical slip sensor is **no longer claimed as novel** (the literature already covers it). The motivation is framed as complementing vision-based grasping.
- **Current stage (6 Dec):** hardware built and characterised; closed-loop pilots done; the **load-cell reference rig is built and validated**, and it has re-calibrated the FSR and confirmed the actuator limits with true force. Next: firmware v0.5 (new calibration), hardware validation, then the main controller comparison.

---

## 2. Hardware (current)

| Part | Details |
|---|---|
| MCU | ESP32 DevKit V1 (30-pin), Arduino core 3.3.x. Row spacing 25.4 mm (10 holes on perfboard). |
| Actuator | Feetech **FT5330M** servo, 6.6 V from a bench supply (current limit ≥ 3 A). 500 µs = fully open; a higher pulse closes. The MG995 servo is broken; the MG996R was used earlier. |
| Servo PWM | GPIO25, 18-bit LEDC at 50 Hz |
| Force sensor | FSR in the finger pocket with a centred 1 mm TPU puck and a PLA loader. Nothing is stuck to the FSR's top face. |
| FSR divider | 3V3 → FSR → **GPIO34** → 5.1 kΩ (measured 5050 Ω) → GND, plus a filter cap from GPIO34 to GND (see note) |
| Slip sensor | **PAW3395** on VSPI at 10 MHz, 12800 CPI, read at 500 Hz. Best standoff ≈ 2.95 mm from the lens bottom. Product ID 0x51. |
| Current sensor | **INA219** breakout (R100 shunt, ±3.2 A, I²C 0x40), high-side in the servo + line |
| Load-cell rig | 80 mm bar cell (≈ 1 kg rating, estimated) between two PLA plates + **HX711**, DT → GPIO26, SCK → GPIO27, 3V3. Calibration **1773.1852 counts/g** (belongs to the cell + HX711, not the ESP32). |

> **Cap value note.** `checkpoints.md` says the FSR filter cap is **10 nF**, but you call it a "104" (100 nF), and the PCB uses **100 nF**. Check which part is actually fitted.

### Pin map

| Signal | ESP32 pin | Slip ribbon wire colour |
|---|---|---|
| Slip SCLK | D18 | red |
| Slip MOSI | D23 | orange |
| Slip MISO | D19 | yellow |
| Slip NCS | D5 | green |
| Slip NRESET | D4 | blue |
| Slip VCC + VDDIO | 3V3 | — |
| Slip MOTION | not connected | — |
| FSR | D34 (ADC1; GPIO13 read wrong because of internal pulls) | — |
| Servo signal | D25 (D16 or D17 if it has to move; avoid D2, D15, TX/RX) | — |
| INA219 SDA / SCL | D21 / D22 | — |
| HX711 DT / SCK | D26 / D27 | — |

### Power and grounding rules

- **Star ground.** Servo supply − goes straight to the servo. A separate wire runs from supply − to the ESP32 GND. The sensor grounds join at the ESP32 GND.
- **Never power the servo from USB or Arduino 5 V.** It causes brownouts and resets.
- **INA219 wiring:** supply + → Vin+ → shunt → Vin− → servo V+.
- **Powering the ESP32 from the bench supply:**
  - It works: the DevKit's AMS1117 LDO accepts 6.6 V and dissipates about 0.3–0.7 W.
  - Take the feed **before** the shunt, or the INA219 also measures the ESP32's current.
  - The DevKit usually has a diode from USB 5 V to VIN. With USB connected and the bench supply off, USB can backfeed the servo rail. Either remove the jumper whenever USB is connected, or add a series Schottky diode (SS14) in the VIN feed.
- **Measured wiring resistance:** about 1.2 Ω in the + path. The bench supply's current display reads low (0.419 A shown against 0.461 A expected in the resistor check; an earlier comparison suggested up to about 17%). Trust the INA219, not the display.

---

## 3. Firmware and software

### Controller: `firmware/flexgrab_controller/flexgrab_controller.ino` (currently v0.4)

**Structure**
- FSR sampled at 1 kHz, slip sensor at 500 Hz, control loop at 50 Hz, with one log line per control step.
- States: OPEN → CLOSING → HOLD → SETTLED (servo frozen) → DROPPED.
- Inner loop: integral force control on the servo pulse.
  - KI = 125 µs/(N·s), based on about 0.1 N/µs after contact.
  - Asymmetric: tighten up to MAX_STEP (4 µs), or **10 µs while slipping** (`MAX_STEP_SLIP`, command `M<us>`).
  - Loosen only when the force is more than 0.5 N above target, and slowly.
  - **Backlash guard:** the pulse never goes below the pulse at which contact was made.
  - **No loosening for 2 s after any slip.**
- Settle rule (v0.2): no slip for 1 s **and** the force inside the band [F_ref − 0.3, F_ref + 0.8] N, or the pulse already at the contact floor.
- Slip is ignored for 0.5 s after contact.

**Outer law (three modes)**

| Mode | Law |
|---|---|
| Fixed | F_ref = constant (default 3 N; 2 N in pilot 2) |
| Ratchet | On slip: F_ref = max(F_ref, F) + K_R·d, with K_R = 0.3 N/mm. It never decreases. |
| Adaptive | Ŵ = max(Ŵ, 2μ̂F) + γ·d, then F_ref = (Ŵ + k1·v)/(2μ̂), with γ = 0.3 N/mm, k1 = 0.02 N/(mm/s), μ̂ = 0.5 (fixed, not learned). Based on Ding et al. |

- Limits: F_INIT = 1.5 N, F_MAX = 5.5 N, force-limit trip at about 6.5 N.
- Ratchet and adaptive both add 0.3 N per mm of slip on purpose, so they differ only by adaptive's speed term and its ability to back off.

**Version history**

| Version | Change |
|---|---|
| v0 | First closed-loop version |
| v0.1 | Asymmetric inner loop; signed slip position (x_mm, y_mm) in the log |
| v0.2 | New settle rule; slip ignored after contact; retuned gains (earlier gains were 10× too high); F_MAX 5.5 N |
| Pilot-1 fixes | No loosening after slip; ratchet starts from the measured force |
| v0.3 | PWM writes moved to a FreeRTOS **servoTask on core 0** (blocking `ledcWrite` had made HOLD run at 25 Hz); controller uses the **measured dt**; adaptive initialises Ŵ from 2μ̂F at slip; `MAX_STEP_SLIP` = 10 µs |
| v0.4 | INA219 task on core 0 every 20 ms (config 0x1E67); log adds `I_A`, `Vservo_V`; `nan` when V < 1 V |

**Status:** v0.3/v0.4 compile but have **not yet been validated on hardware**. The first check is that log lines arrive 20 ms apart in HOLD.

**Planned v0.5:** replace the FSR calibration with **F = (G/85.1)^1.035** (from the 5 Dec load-cell test) and add a median filter on the FSR to remove single-sample spikes. Also revisit the inner-loop gain: KI was based on 0.1 N/µs, but the true slope on a stiff object is about 0.24 N/µs.

**Log format:** `L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat,x_mm,y_mm,I_A,Vservo_V`

### Logger: `servo_console_logger.py`

- Logs to `servo_runs/*.csv`. `--quiet` shows events plus a status line every 0.5 s; the status line includes servo current and voltage.
- **Increment mode** for gravity tests:
  - `inc` toggles it; `inc 25` sets the step size and turns it on.
  - Pressing **Enter** with nothing typed logs one pour (`NOTE +13.2 g | water X g (step n) | load Y g`).
  - `jar <g>` sets the empty-object mass; `undo` removes the last pour.

### Test sketches

| Sketch | Purpose |
|---|---|
| `system_check` | All three subsystems together; passed 11/11 |
| `spi_link_test` | Ribbon cable SPI link |
| `servo_deadband_fsr` | Actuator stepping; `b` runs the automatic reversal test, `h60` a 60 s hold |
| `ina219_check` (v2) | I²C scan, 128-sample averaging (0x1FFF), raw registers; commands `p<us>`, `o`, `x<us>` |
| `hx711_scale` | Load-cell rig as a scale, no library. `t` tare, `c <g>` calibrate, `m <g>` accuracy point vs kitchen scale, `d` stats, `r` stream, `s` save to flash |
| `fsr_loadcell_check` | Rig between the fingers: `t` tare (fingers open), `c <start>` find contact (load cell > 0.15 N), `s` staircase up/down (2 µs, 3 s, +50 µs), `h <s> <rel>` hold, `k` show/set counts/g, `x` abort. Logs servo pulse, FSR, true force, current at 10 Hz. Open (`o`) before every `c`. |
| `rig_logger.py` | Saves everything the ESP32 prints to a file while you type commands: `python rig_logger.py COM11 servo_runs\<name>.txt` |

**Compile check:** sketches are compiled in the cloud workspace with arduino-cli and the ESP32 core (board `esp32doit-devkit-v1`) before being delivered.

**I²C reads:** read the two register bytes into **separate variables**. `(Wire.read()<<8)|Wire.read()` has undefined evaluation order in C++.

**IDE:** Arduino IDE auto-save is **off**, because it overwrote sketches that had been updated on disk.

---

## 4. Characterisation results

### FSR (in finger, 1 mm TPU)

- **Current calibration (5 Dec, against the load-cell rig, 0.3–7 N): G = 85.1·F^0.966**, i.e. **F = (G/85.1)^1.035** (G in µS, F in N). Almost proportional in conductance. RMS error **0.53 N (≈17%)**.
- The old fits were wrong: the firmware's 22.25·F^1.86 reads +1.1 N high at 0.3–2 N and −0.8 N low at 4–7 N (RMS 0.96 N); the earlier in-finger 48.5·F^1.255 has RMS 0.73 N.
- Per-run fits vary (exponent 0.69–1.06), so seating matters. The loosening branch reads about 0.2 N higher (hysteresis).
- **Dead zone up to about 0.5 N** in the gripper; **slow recovery** after a squeeze (still 900+ mV at 0.3–0.6 N right after a staircase); single-sample **spikes of about +1 N** (use a median filter).
- Earlier dead-weight results (Nov): repeatability 2–7%, dead zone below about 1.3 N on the test rig.
- Zero returns to 142 mV, which is the ADC floor.
- **Creep.** Readings drift +5% to +34% over 60 s under dead weight. With the servo frozen in pilot 1, the reading rose **+33% over 2.5 min** although the real force was constant. The FSR is unreliable for absolute force during long holds, which is why the controller freezes the servo when SETTLED.
- **During 120 s holds against true force:** the FSR (new fit) read −24% to +40% off, rising +45% in one hold while the true force stayed within ±0.3 N.
- **Verdict:** keep the FSR. Its 0.5 N error is smaller than the actuator's 1 N force step, and the slip sensor decides the needed force. Report absolute forces from the load cell, not the FSR.
- **Earlier fixture bug:** in the finger the FSR read 2–10× high and saturated. The fix was rebuilding the stack with nothing taped to the FSR's top face.
- **Session check:** plate + 146 g should read about 1050 mV ± 15%.

### Slip sensor (PAW3395)

- **0 SPI errors in 3.6 million reads** at 10 MHz, with the cable flexed and the servo running.
- **0 false counts in 48,003 still samples**; 0/1000 in the system check.
- **About 2 µm per count** at 12800 CPI.
- SQUAL is about 40–52 on white tape and poor on dark PEI. It reads about 50 when still and about 150 when moving, which may be rest mode lowering the frame rate. **Open check:** disable rest mode and compare the slip-onset delay.
- Mechanical nudges to the sensor head show up as motion, so the sensor end needs strain relief.

### Actuator (FT5330M plus gripper drivetrain)

- After contact, force rises at about **0.24 N per µs** on a stiff object (load-cell measurement, 5 Dec; the earlier 0.1 N/µs came from the wrong FSR calibration).
- **The servo moves in about 4 µs steps** (its datasheet deadband), so on a stiff object the smallest force change is about **1 N**. Compliant fingers would make each step a smaller force change.
- **Loosening dead travel from a firm grip is 25–26 µs, confirmed with the load cell at 26–28 µs** (force held at 6–7 N, then a 2–4 N drop). This held across 4 runs and 3 objects and is highly repeatable. It's a hysteresis band of about 2.5 N; after it, the grip releases suddenly.
- Tightening after a reversal: about 3–19 µs, depending on the object.
- The servo itself accounts for at most about 10 µs (datasheet deadband ≤ 4 µs, gear backlash ≤ 0.5°). **The other ~16 µs comes from the gripper drivetrain**: PLA rack and pinion, spline, bearings.
- **Consequence:** tightening is fine-grained, but loosening is coarse and abrupt. That works directly against any controller that tries to back off force.
- **60 s holds at 4–6 N:** no lock-up, current only 0.06–0.10 A. The drivetrain is not back-drivable, so freezing the servo once SETTLED is safe.
- **But a fixed command isn't fixed force:** in 120 s load-cell holds the true force wandered ±0.3 N, and once jumped about 1 N (one 4 µs step) when the servo corrected itself.
- **Servo current tracks force only while tightening** (about 8 mA per N, R² = 0.83). After a reversal it drops to 10–35 mA while the grip stays at 6–7 N, so current can't estimate static grip force.
- **The servo is not the main problem:** it behaves to spec. Most backlash is the gripper drivetrain, and the 1 N steps come from contact stiffness. Keep the FT5330M for the thesis; a smart bus servo (Feetech STS/SCS, Dynamixel XL330/XM430) is an option for a later paper.

### INA219

- **False 1.8 A reading with the supply off:** caused by **flux residue**. Fixed by cleaning with IPA and a toothbrush; it then read 0 ± 0.4 mA.
- **Garbage readings with the supply off** are expected, so the firmware marks the reading invalid when V < 1 V.
- **Accuracy:** checked against a 14.3 Ω resistor load at 6.6 V (computing V/R). The INA219 was within **1–2%**.

### Load-cell rig (3–5 Dec)

- As a scale: noise about **0.03 g**; against a kitchen scale over 2–502 g, **mean error 0.18 g, max 0.38 g**, R² ≈ 0.99998. Agreement is limited by the kitchen scale.
- Between the fingers it works as a true-force reference. Moment from the two finger forces is rejected by the bar cell's design; keep the finger contact on the cell's centreline and tare with the rig in its test orientation.
- Still to do: off-centre test, creep test, loads above 640 g, up/down hysteresis pass, and a repeat that reseats the rig between staircases.

---

## 5. Closed-loop experiments

### Smoke tests 1–3 (hand pulls)

- The first closed-loop grasp settled at 5.28 ± 0.07 N against a 5 N target.
- Backlash was visible in closed loop.
- The v0.1 gains were 10× too high; they were retuned in v0.2.
- **Minimum achievable grip on rigid objects is about 2–3 N.** That is set by contact stiffness: closing onto the object overshoots.
- **Adaptive's target dropped after slip, but the measured force stayed 0.6–1.2 N above it,** because the 26 µs dead travel blocks fine loosening. This is the hardware limit seen in closed loop.
- Hand pulls are too large and fast to compare controllers, so the tests moved to gravity loading.

### Gravity pilot 1 (fixed, 3 N, 64 mm cylinder, poured water)

- Small step pours did not slip at all. **Continuous pouring led to sudden gross slip:** 0 → 60 mm in about 220 ms, nearly free fall. **No incipient slip was detectable.**
- **Bug found:** FSR creep made the controller loosen 6 µs while the cylinder was falling. Fixed with no loosening after slip.

### Gravity pilot 2 (3 modes × 3 trials)

Empty jar 32.25 g, pours of about 12.3–13 g, full jar about 474 g.

| Mode | Held | Notes |
|---|---|---|
| Fixed, 2 N | **0/3** | Dropped at 178–271 g |
| Ratchet | **3/3** | 2 held to the full jar; R1 ended early at 178 g |
| Adaptive | **2/3** | Both held to the full jar; A1 dropped because of the Ŵ initialisation bug |

- **Rescues cost 8–25 mm of slip.** Drops happened **190–270 ms** after slip onset; rescues completed 250–300 ms after onset.
- **Forces in the pilot 2 log use the old (wrong) FSR calibration.** Converted with the new fit: fixed mode held about **2.1–2.6 N** (logged as 3.0–3.4 N); F_MAX (logged 5.5 N) was about **6.6 N**; friction from the drops is **μ ≈ 0.35–0.54** (logged estimate 0.26–0.39). That resolves the earlier contradiction where the full jar seemed too heavy to hold. Recompute exactly from the logged `fsr_mv`. Caveat: calibrated on a flat plate, not the curved jar.
- **Still valid unchanged:** hold/drop outcomes, poured masses, slip distances, timing. The gravity-loading method stays the main protocol.
- **Ratchet and adaptive behaved identically.** One big slip saturates both at F_MAX.
- The HOLD loop ran at 25 Hz (fixed in v0.3).
- Some trials showed **sub-mm creep 70–500 ms before gross slip**. That could serve as an early-warning signal.

**Next run:** repeat this protocol with v0.5. Use **slip distance at arrest** as the main metric, not only held/dropped.

### Review of the plan (2 Dec, from a second-opinion review)

Agreed changes:
- Add a **fixed-high baseline** set high enough to hold everything, and score its over-squeeze. That makes the trade-off (safety vs gentleness) visible.
- The title says "compliant" while Fin Ray is future work: change the title or include at least a preliminary Fin Ray test.
- **Don't tune away saturation.** Reaction speed is set by `MAX_STEP_SLIP`, not by K_R; K_R only sets the final force. Report the K_R trade-off (less force vs more slip) as a result.
- **Check the sub-mm creep before gross slip** in the existing pilot 2 logs (seen in 2 of 9 trials). Cheap and possibly valuable.
- **Scope:** December = load-cell rig and FSR refit (done), validate firmware, check the slip-race model and creep on pilot 2 data, run the main comparison, write the draft. Slip-threshold controller and servo rate sweep move to January–February.
- Five trials per cell is thin for drop rate; fine for continuous metrics. Do 10 for the key ratchet-vs-fixed comparison if time allows.
- Order the PCB now (shipping 1–2 weeks) but keep using the perfboard.

---

## 6. Controller analysis and ideas

### Comparison summary

| | Fixed | Ratchet | Adaptive |
|---|---|---|---|
| Safety | Poor | Best | Good once initialised correctly |
| Gentleness | Depends on the preset | Worst (stays at max force) | Best in theory; backlash limits it |
| Needs object knowledge | Yes | No | Only μ̂ |
| Main risk | Drops | Over-squeezing soft products | Wrong μ̂, or loosening too far |

**μ̂** is the assumed friction coefficient, from the hold condition **2μF ≥ W**. With the v0.3 initialisation, μ̂ cancels at slip onset. It sets the tightening rate per mm of slip, γ/(2μ̂). The value 0.5 was chosen so that rate is 0.3 N/mm, matching the ratchet. If μ̂ is too high, the gripper under-grips and slip feedback corrects it; if too low, it over-grips. The true μ is about 0.35–0.54 after correcting the FSR calibration (was estimated 0.26–0.39).

### The "slip race" finding (proposed core contribution)

Whether a slipping object is held or dropped depends on the **actuator's tightening rate against the time the object takes to fall**, not on the control law. That's why ratchet and adaptive behaved the same.

**Proposed model:**
- During slip, the object accelerates at a = g − 2μ_k·F(t)/m.
- The force only starts rising after a delay t_d (detection + loop period + deadband), then rises at rate r.
- The object drops if the slip distance reaches the available contact length L before the velocity returns to zero.
- Solving this gives a **design rule:** the minimum tightening rate r_min(W, μ, L, t_d) that any slip-reactive gripper needs. It applies whatever the control law.

**Validation plan:** sweep the tightening rate with `M` (2, 4, 6, 10 µs per step) and the loop period, on both the MG996R and the FT5330M. Compare predicted slip distance and drop/hold against measured. **First step:** check whether the model predicts the pilot 2 outcomes.

### "Best of both worlds" controller (ABS-like slip-threshold control)

- **Idea:** the force at slip onset is the friction limit, F_slip = W/(2μ). So hold at **SF × F_slip** (SF ≈ 1.3–1.5) without needing W or μ.
  - React like the ratchet on slip.
  - After a quiet period (no slip for about 2 s), back off once to the margin.
  - Re-learn F_slip when the load changes.
- **Hardware adaptations:**
  - remember the **servo pulse at slip onset** rather than the FSR value, because the servo position doesn't creep;
  - back off in one planned move of (26 µs + Δ), approaching the target from the tightening side;
  - derive SF from the slip race, not by hand;
  - optional micro-slip probing, using the sensor's 2 µm resolution.
- **Deadband compensation options:**
  1. deadband inverse (add 26 µs on every reversal);
  2. always approach the target from the tightening side;
  3. **measure the deadband live from servo current with the INA219**;
  4. mechanical preload (a return spring).
- **Plan:** test it as a 4th mode in the main experiment. The headline result to aim for is holding as reliably as ratchet at 30–50% less force.

### Literature check on this idea (30 Nov)

**Already published, so these are not novel:**
- ratchet-style tightening on slip;
- a safety margin above the slip threshold (Johansson & Westling; Popken et al., Humanoids 2023; Vitrani et al.);
- **the ABS cycle itself:** relax until slip, re-grip, and use the last stable opening as the reference. This is **Funk et al., *Evetac*, IEEE T-RO 2024**, the closest prior art. It used a precise industrial gripper.

**Gap still open:**
- No paper treats **release-side deadband** as the central problem in slip-threshold control.
- The only low-cost gripper paper that compensates deadband (Kang et al., 2026) does it offline and for force control, not slip control.
- No paper derives the safety margin from the actuator's slip race.

**Claim wording:**
> "A slip-threshold grip controller for low-cost servo grippers with release-side deadband: online deadband compensation from servo current, and a safety margin derived from the measured slip race."

- Use Evetac as the baseline and show that applied naively on a hobby servo, it fails.
- Still to check: Stachowsky et al., IEEE/ASME TMech (about 2016); then a proper search in IEEE Xplore and Scopus.

**Other references:**
- Wong & Zhu, Frontiers 2026
- Ayral et al., arXiv 2026: about 185 ms reaction time
- Shang et al., FORTE
- Tremblay & Cutkosky, ICRA 1993: friction from incipient slip

### Other directions discussed

- **Ratchet** is not novel (Roberts, Romano, Berman). The contribution is a **same-hardware comparison plus the actuator-lag analysis**.
- **Reinforcement learning:** prior work exists (e.g. Kuo et al. 2025, dexterous sim-to-real). Low-cost hardware is the open niche, but RL is not planned for the thesis.
- **MCU:** the ESP32 is adequate. The actuator limits the reaction, not the processor, so a Teensy 4.1 isn't needed.
- **TIM paper idea:** translational and **rotational** slip measured from the PAW3395's raw 36×36 frames (`Pixel_Burst_Read`). It needs a go/no-go test first, then a turntable rig to check measured rotation against the turntable angle. Estimated at about 2–2.5 months.
- **Ranked paper directions:**
  1. slip-race model + design rule (best fit, cheap);
  2. compensated slip-threshold controller, as the application of (1);
  3. optical slip sensing on agro and food surfaces (TIM);
  4. FSR + current + position fusion to correct creep (a thesis chapter).
- **Defence framing:** "a **finding** (actuator speed limits slip-reactive grasping), a **model** (predicts rescue or drop), and a **controller** (minimum force without drops)."
- **The 5 Dec findings support this story:** with 1 N force steps and 26–28 µs of release backlash, adaptive control can't show its advantage on this hardware, and compliance is the measured reason for the Fin Ray fingers (finer force per step).

---

## 7. Load-cell work

### A. Reference object in the finger (concept)

- **Your idea:** a cantilever load cell inside a grasp object.
  - The free end of the load cell touches the FSR.
  - The PLA side faces the slip sensor.
  - One grasp then gives the **FSR, load cell and servo current readings at the same time**.
- Also discussed: the current reading as a secondary force indicator, to show FSR drift during a fixed-position hold.
- Open questions you raised:
  - the cell's dependence on where the load lands (torque);
  - the object touching both plates when it's gripped from both sides.
- Status: concept only. Needs the load cell's capacity and the HX711 on D26/D27.

### B. Load-cell rig (two discs; designed 1–2 Dec, built and validated 3–5 Dec)

- **First print:** ABS, Ø95 mm. **The STL was actually a 2.5 mm plate with a 2.5 mm pad**, not 5 + 5 mm as you thought. It was too thin, and ABS warped it.
- **Final design:**
  - **10 mm plate + 5 mm pad**, 15 mm total;
  - pads at **opposite ends** of the cell;
  - about 5 mm clearance around the flexure;
  - Ø8 mm × 4–5 mm **counterbores** on the outer faces;
  - curved fillets around the pads;
  - M4 holes 15 mm apart.
- **Print settings:** **PLA** (stiffer than ABS and doesn't warp), 5 walls, 5–6 top/bottom layers, 30% gyroid, flat outer face on the bed.
- **Bolts:** M4 × 16 mm.
- **Assembly checks:**
  - the pad must end before the cell's flexure section (about 25–27 mm from each end on an 80 mm cell);
  - the load arrow points down at the top-plate end;
  - the cable leaves at the fixed (bottom-plate) end;
  - place loads near the centre.
- **Ribs** (3 mm wide, 4 mm tall, kept out of the strip under the cell) were explained but aren't needed at 10 mm.
- **Status:** built and validated (see section 4). Calibration **1773.1852 counts/g**; tare every session.

### C. Rig as the instrumented test object (planned for the main experiment)

- The rig is gripped with plates vertical; a water container hangs from **both plates by two vertical strings joined by a spreader bar**, and water is poured in steps as in pilot 2. The load cell then logs **true grip force on every trial**.
- Never fix the plates together with a rigid hanger (it would carry force around the cell). Keep the strings vertical so they don't add squeeze.
- Capacity: about 7 N grip and μ ≈ 0.4 hold roughly 570 g in total, so about 400 g of water on top of the rig.
- Before committing: check slip-sensor SQUAL on the rig's PLA face (add white tape if needed), and that rig + water stays in the cell's range.
- It's a flat contact, unlike the curved jar, so use it as one object in the set.

### HX711 and load cell wiring

| Load cell wire | HX711 pin |
|---|---|
| Red | E+ |
| Black | E− |
| White | A− |
| Green | A+ |

HX711 runs at 3V3. If the reading falls when weight is added, swap A+ and A−.

---

## 8. PCB

### A. Claude-generated KiCad boards (1 Dec), in `thesis_flexgrab\pcb\`

- **v1:** 66 × 60 mm, vertical headers, M3 mounting holes.
- **v2 (current):** **62 × 34 mm**, made for ESP32 DevKit size + 20%.
  - The ESP32 lies lengthwise.
  - **Right-angle headers** at both short ends sit under the module's overhang.
  - Left end, J1 (12 pins): INA 3V3, INA GND, MOSI, SCL, SDA, MISO, SCLK, NCS, NRST, SLP VCC, SLP VIO, SLP GND. The order was chosen so traces don't cross.
  - Right end, J2 (8 pins): FSR 3V3, FSR, SRV GND, SRV SIG, HX GND, HX DT, HX SCK, HX 3V3.
  - R1 (5.1k) sits under the USB end; **C1 (100 nF)** sits right under the D34 pin.
  - GND pours on both layers.
  - DRC clean except silkscreen clipped where the headers overhang the board edge (intentional).
  - No mounting holes; labels printed on both sides.
- Files: `flexgrab_carrier_v2_kicad.zip`, `_gerbers.zip`, `_top.png`. Generator script: `build_small.py`.

### B. Your own EasyEDA Pro board (current main design)

**Schematic nets (final, reviewed 1 Dec)**

| Connector | Pins |
|---|---|
| SUPPLY (5.0 mm screw terminal) | VSUPPLY, GND |
| ESP_SUPPLY jumper | VIN, VSUPPLY |
| FSR | 3V3, D34; with **5.1k** and **C1 100 nF** from D34 to GND |
| SERVO | D25, VSERVO, GND; with **C2 470 µF** (≥16 V, polarised) from VSERVO to GND |
| INA219 (1×6) | 3V3, GND, D22 (SCL), D21 (SDA), VSERVO (Vin−), VSUPPLY (Vin+) |
| HX711 (1×4) | GND, D26, D27, 3V3 |
| SLIP_POWER | 3V3, 3V3, GND |
| SLIP_SPI | D18, D23, D19, D5, D4 |

**Fixes made during review**
- The HX711 header was added.
- The FSR resistor was changed back from 1k to 5.1k. With 1k the signal at light force would be about 0.15 V instead of about 0.66 V.
- The FSR is back on D34 (not D35).
- The servo got its own VSERVO rail.
- The ESP32 now taps the supply before the shunt.
- VN and VP were swapped and are now corrected.

**Jumper rule:** remove the ESP_SUPPLY jumper whenever USB is connected and the bench supply is off. Or add an SS14 diode in the VIN feed.

**Trace widths**

| Net | Width |
|---|---|
| VSUPPLY, VSERVO, servo GND return | 2.0 mm (2.5 mm used where there's room; 1.5 mm minimum) |
| VIN | 0.8 mm |
| 3V3 | 0.6 mm |
| Signals | 0.4 mm |

Other GND connections go through the pour.

**Clearances:** 0.3 mm, or 0.5 mm around power. Copper to edge 0.5 mm. Vias 0.4/0.8 mm. Silkscreen text ≥ 1.0 mm.

**JLCPCB minimums (2-layer):** trace and space 0.10 mm, via 0.15/0.25 mm, copper to edge 0.2 mm, silkscreen line 0.15 mm, text 1.0 mm. Fine holes (under about 0.3 mm) push the order off the cheapest pricing.

**Pours**
- GND on **both** layers, joined by stitching vias every 5–10 mm, beside the GND pins, and on both sides of bottom-layer traces.
- Remove isolated islands.
- **Direct (solid) connection** for the supply GND, servo GND and C2 − pads; thermal reliefs elsewhere.
- Keep the FSR trace away from the servo traces.

**DRC fix:** 198 "Via – Copper Area" errors appeared because the vias had no net or the pours hadn't been rebuilt. The fix: set the vias to net GND, then Shift+B to rebuild the pours.

**EasyEDA tips**
- Through-hole footprints:
  - resistor: `RES-TH_…-P10.16` (`AXIAL-0.4` in the Standard library);
  - ceramic disc cap: `CAP-TH_…-P2.54/5.08`;
  - electrolytic: `CAP-TH_BD8.0-P3.50` (polarised).
- Screw terminals: search `KF301-2P` (5.0 mm) or `KF128` (2.54 mm).
- To set the row spacing, put the two ESP32 headers at X and X + 25.4 mm (pin centre to centre), then lock them.

**JLCPCB order settings:**
- 1.6 mm, FR4, 1 oz, tented vias, 0.3 mm minimum via, ±0.2 mm outline;
- **HASL rather than OSP** for hand soldering;
- black solder mask is OK, but traces are hard to see through it;
- set "Specify location" for the order number;
- optionally confirm the production file.

**Parts:** 2 × 1×15 female headers, male headers, a KF301-2P terminal, 5.1k resistor, 100 nF ceramic, 470 µF 16 V electrolytic, and optionally an SS14 diode.

**Other capacitors:** none needed. The ESP32, INA219 and HX711 modules have their own. If the slip sensor is on a bare module, add 10 µF + 100 nF at the sensor end.

---

## 9. Documents produced

| Document | Location | Notes |
|---|---|---|
| **NST scholarship synopsis** | `nst_synopsis.tex` in OpenAI Prism project **Paid_Thesis_Masters**; backup in `D:\…\thesis_flexgrab\nst_synopsis\` | See below |
| **Interview prep sheet** | In chat, 30 Nov | See below |
| Mid-defence report | `main.tex` in Prism; PDF in this Project | — |
| Related work | `claude/related_work.tex` and `.bib` in this Project | Written Oct 2026; needs the new slip-threshold literature added |
| Test log | `checkpoints.md` | Update after every test session |
| Pilot 2 analysis | `analysis/pilot2.py`, `gravity_pilot2.png` | — |
| FSR vs load-cell analysis | `analysis/fsr_vs_loadcell_run1.png`; data `servo_runs/fsr_cell_run1.txt` | Calibration, backlash, holds, current |
| This knowledge base | `FlexGrab_Knowledge_Base.md` in the thesis folder and in this Project | Current state; rewritten each session |

**NST synopsis details**
- Five pages, IEEE Transactions-style references (15), pgfplots figures.
- Framing rules (your choice): **focus on agro- and food-processing only**; the underactuated Fin Ray fingers appear as future work; no phase names, no defence dates, no sensor-origin details, no italic highlights; grip force depends on weight, friction, geometry and composition; products "deformed, not crushed".
- Photo `nst_photo.jpg` was uploaded to Prism.

**Interview prep sheet details**
- Covers a 60 s pitch, key numbers, likely questions with model answers, technical questions and delivery tips.
- The interview was on 30 Nov 2026; the outcome isn't recorded here.

**Tooling notes**
- Prism editing is done through its Monaco editor.
- For VS Code, you'd need LaTeX Workshop **plus** a TeX distribution (e.g. MiKTeX).

---

## 10. Lessons learned and gotchas

- **Clean flux before powering analog parts.** Flux residue caused the INA219's false 1.8 A reading.
- **Read multi-byte I²C registers into separate variables.**
- **A blocking PWM write in the control loop halved the loop rate.** Use a separate task and the measured dt.
- **FSR creep means the FSR can't serve as absolute force in long holds.** Freeze the servo, and cross-check with the load cell and servo current.
- **The FSR divider resistor sets the calibration.** Don't change it without recalibrating.
- **GPIO13 has internal pulls;** use ADC1 input-only pins (34, 35).
- **The bench supply's current display reads about 17% low.**
- **Check what you actually printed.** The STL thickness didn't match the intended design.
- **Large flat ABS parts warp;** use PLA.
- **Hand pulls are too fast and large to compare controllers;** use gravity loading with logged pours.
- **Use objects with a constant cross-section,** because grip force depends on where the object sits.
- **Validate a sensor's calibration against an independent reference before trusting its absolute values.** The FSR fit was off by up to 1 N, and every force in the pilots inherited it.
- **HX711:** always tare before calibrating; a stuck value with zero spread means the chip isn't being read (check DT/SCK wiring).
- **Open the gripper before searching for contact,** or the search reports contact immediately.
- **A fixed servo command is not a fixed force,** and servo current says nothing about force once the drivetrain is holding.

---

## 11. Defence talking points

- **Problem:** the right grip force is unknown before contact. Too little and it slips; too much and it deforms the product.
- **Pilot result:** fixed force dropped the object in **3/3** trials; slip-reactive controllers held it in **5/6**, mostly to the full 474 g.
- **Why fixed fails:** once the load exceeds 2μF it falls within about 200 ms, and the fixed controller never reacts.
- **Why reactive control works but costs slip:** it's a race between the falling object and the servo's tightening rate, so faster actuation means less slip.
- **Why adaptive can't show its advantage on this hardware:** 26–28 µs of release dead travel and about 1 N per servo step, both confirmed against a load cell.
- **How the measurements are validated:** a load-cell reference (±0.4 g against a kitchen scale) re-calibrated the FSR (17% RMS) and checked the actuator.
- **Why the fingers are rigid for now:** validating on rigid fingers isolates the controller's behaviour. Compliant TPU Fin Ray fingers come next.
- **Limitations:**
  - optical sensing struggles on transparent surfaces;
  - the FSR has about 17% RMS error, a dead zone up to about 0.5 N, and creeps;
  - the servo can only loosen coarsely;
  - the pilot was small.

---

## 12. Working preferences

- When you ask a question about the schematic or PCB, **just answer it**. Don't modify the schematic, PCB or Gerber files unless you explicitly say so.
- You log findings in `checkpoints.md` to make the report easy to write.
- You want the colour-to-pin mapping for the slip sensor whenever wiring comes up.

---

## 13. Open items (in priority order, as of 6 Dec)

**Done since 2 Dec:** load-cell rig built and validated; FSR re-calibrated in the finger; backlash and servo step size confirmed with true force; servo current behaviour measured.

1. **Firmware v0.5:** new FSR calibration F = (G/85.1)^1.035, median filter, revisit KI for 0.24 N/µs. (Claude can write it.)
2. **Validate v0.5 on hardware:** 20 ms HOLD period, faster slip steps, INA219 logging; a short pilot-2-style run.
3. **Check the rig as the instrumented test object:** SQUAL on its PLA face; hang a container from both plates.
4. **Recompute pilot 2 forces and μ** with the new calibration from the logged `fsr_mv`; **test the slip-race model** and **scan for pre-slip creep** in the same logs. (Claude can do this from the thesis folder.)
5. **Main experiment:** objects including the instrumented rig × fixed, fixed-high, ratchet, adaptive × 5 trials (10 for ratchet vs fixed if time allows). Metrics: hold/drop, slip at arrest, true peak and final force, reaction time.
6. **Write the thesis draft** by 28–31 Dec 2026, for the pre-defence on 3–7 Jan 2027. Decide the "compliant" title question.
7. **PCB:** fix DRC, set HASL, order from JLCPCB; keep using the perfboard meanwhile.
8. **Load-cell rig extras:** off-centre test, creep test, loads above 640 g, up/down pass, reseat-between-staircases repeat.
9. **Related work:** add Evetac, Kang, Popken, Vitrani, Stachowsky; do the IEEE Xplore and Scopus check.
10. **January–February:** slip-threshold controller with deadband compensation (mode 3); servo rate sweep on both servos; optional rack-and-pinion backlash reduction.
11. **Optional:** TIM rotational-slip feasibility test; disabling PAW3395 rest mode; move servo power to the screw terminal with thick wire; confirm the FSR filter cap value (10 nF or 100 nF); record the NST interview outcome.

---

## 14. How these files are kept up to date

- **`checkpoints.md`** is the chronological lab notebook: every test with its date, data file, raw numbers and what changed. Entries are appended, newest at the top, never rewritten.
- **`FlexGrab_Knowledge_Base.md`** (this file) is the current state: what's true now, decisions, open items. It's rewritten as things change.
- Both live in the thesis folder on the PC **and** in this Project, so any new chat in the Flexgrab project can read them even without the PC linked.
- At the end of each work session, ask Claude to "update the knowledge base": it updates both files in both places.
- Claude's built-in memory holds only short facts (people, deadlines, preferences); the detail lives in these two files. Obsidian is optional: the thesis folder can be opened as a vault with no changes.
