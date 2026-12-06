# FlexGrab — Checkpoints and findings

A running log of what was tested, what was found, and what was decided.
Newest entries at the top. Each entry lists the data files so figures and numbers can be regenerated for the report.

---

## Reference — current wiring (updated 2026-12-06)

**PAW3395 slip sensor → ESP32 DevKit v1** (colour-coded ribbon)

| Wire colour | Sensor pin | ESP32 pin |
|---|---|---|
| **Red** | SCLK | **D18** |
| **Orange** | MOSI | **D23** |
| **Yellow** | MISO | **D19** |
| **Green** | NCS | **D5** |
| **Blue** | NRESET | **D4** |
| — | VCC | 3V3 |
| — | GND | GND (ESP32 GND pin) |
| — | MOTION | not connected |

**Other connections (updated 2026-12-06):**
- FSR divider → **D34** (3.3 V → FSR → D34 → 5050 Ω → GND, filter cap D34 → GND; logged here as 10 nF, but the part is referred to as a "104" (100 nF), so check which is fitted).
- Servo signal → **D25**; servo power from the bench supply at 6.6 V (≥ 3 A limit), star ground at the ESP32 GND pin. D16 or D17 are the clean alternatives if the servo pin has to move (avoid D2, D15, TX/RX).
- INA219 (installed): SDA → **D21**, SCL → **D22**; supply + → Vin+ → shunt → Vin− → servo + (high side).
- HX711 (load-cell rig): DT → **D26**, SCK → **D27**, VCC 3V3. Load cell: red E+, black E−, white A−, green A+.

---

## 2026-12-05 — FSR vs load-cell reference, rig gripped between the fingers

**Setup:** load-cell rig (two PLA plates + bar cell) held vertically between the fingers, resting on a support so only the squeeze is measured. FSR finger on the centre of one plate, on the cell's centreline. Sketch `firmware/fsr_loadcell_check/` (servo D25, FSR D34, HX711 D26/D27, INA219 D21/D22; load-cell calibration 1773.1852 counts/g built in). Logged with `rig_logger.py` at 10 Hz. Different ESP32 from the scale test, same HX711 and cell. Tare with the fingers open each run.
- First contact searches found 567, 751, 887 and 898 µs while the rig was being positioned; once seated consistently, contact repeated at **822–824 µs**.
- 5 staircases: 2 µs steps, 3 s hold, from contact up to about 7 N (stops at 85 % of the 8 N limit), then back down. Then two 120 s holds.

**Results**
1. **New FSR calibration** (64 up-steps, 0.3–7 N): **G = 85.1 · F^0.966** (G in µS, F in N), i.e. F = (G/85.1)^1.035. Almost proportional in conductance.
   | Fit | RMS error | 0.3–2 N | 4–7.5 N |
   |---|---|---|---|
   | Firmware 22.25·F^1.858 | 0.96 N | +1.09 N (reads high) | −0.77 N (reads low) |
   | Earlier in-finger 48.5·F^1.255 | 0.73 N | +0.69 N | +0.05 N |
   | **New 85.1·F^0.966** | **0.53 N (17 % rel.)** | +0.11 N | −0.25 N |
   Per-run fits vary (exponent 0.69–1.06, A 61–135): placement-sensitive. Loosening branch reads 0.22 N higher on average (hysteresis).
2. **FSR dead zone up to about 0.5 N:** FSR sat at its 142 mV floor at contact with 0.15–0.6 N on the cell. **Slow recovery:** right after a staircase the FSR still read 917–956 mV at only 0.3–0.6 N.
3. **Backlash confirmed with true force: 26–28 µs.** In all 5 runs the force stayed at 6.1–7.0 N for 26–28 µs of reverse command, then dropped 2–4 N in one jump. Matches the 25–26 µs found with the FSR on 18 Nov.
4. **Servo moves in about 4 µs steps:** force rises in pairs of 2 µs steps (one step +0.4–1.5 N, the next ≈ 0). Slope on this stiff rig **0.23–0.26 N/µs** (the earlier 0.1 N/µs came from the wrong calibration). So the smallest force change is about **1 N** on a stiff object.
5. **Holds with a fixed command are not constant force:**
   | Hold | Load cell | FSR (new fit) |
   |---|---|---|
   | 833 µs, 120 s (≈3 N) | 2.93 → 3.3 → 3.06 N, wandering ±0.3 N | 3.0 → 4.4 N (+45 % at 60 s), then erratic |
   | 843 µs, 120 s (≈5 N) | 5.10 N, **jumped to 6.2 N at 65 s** (servo self-correction, ≈ one 4 µs step), ended 6.05 N | 3.8 → 5.1 N |
   FSR/true ratio ranged 0.76–1.40 during holds. FSR also shows single-sample spikes of about +1 N (ADC/electrical noise).
6. **Servo current tracks force only while tightening:** I ≈ 0.048 A + 0.0079 A/N × F (R² = 0.83). After any reversal the current falls to 10–35 mA while the force stays at 6–7 N (non-back-drivable gearbox holds it). Current cannot estimate static grip force.
7. Two `h 120 30` attempts (852 µs) hit the 8 N limit (8.02 and 8.11 N) and aborted.

**Consequences for earlier results:** converting with the new fit, pilot 2's firmware F_MAX of 5.5 N was ≈ 6.6 N true; fixed mode's reported 3.0–3.4 N was ≈ 2.1–2.6 N; friction from the fixed-mode drops becomes **μ ≈ 0.35–0.54** (was 0.26–0.39). Holding the 474 g jar at ≈ 6.6 N needs μ ≥ 0.35, so the earlier contradiction is resolved. Caveat: calibrated on a flat plate; the curved jar may load the FSR pad differently. Recompute from the logged fsr_mv for exact values.

**Decisions:** keep the FSR (its 0.5 N error is below the actuator's 1 N step); put the new calibration and a median filter into the controller (v0.5); report absolute forces from the load-cell rig, not the FSR; use the rig as an instrumented test object in the main experiment (container hung from both plates by vertical strings via a spreader bar); keep the FT5330M for the thesis (most backlash is the gripper drivetrain, not the servo).

**Data:** `servo_runs/fsr_cell_run1.txt` (L, STEP, HOLD lines); figure `analysis/fsr_vs_loadcell_run1.png`.

---

## 2026-12-03/04 — Load-cell rig built and validated as a scale

**Rig:** two Ø95 mm PLA discs, **10 mm plate + 5 mm pad**, pads at opposite ends of an 80 mm bar cell (about 1 kg rating, estimated from sensitivity), Ø8 mm counterbores, M4 × 16 bolts. Printed in PLA, 5 walls, 5–6 top/bottom layers, 30 % gyroid. (First print was ABS and only 2.5 mm + 2.5 mm thick in the STL: warped. Reprinted.)

**Electronics:** HX711 at 3V3, DT D26 / SCK D27. Sketch `firmware/hx711_scale/` (no library; commands t, c, p, m, d, s, r). First attempt read a stuck 1,048,575 with sd 0 and 96k-count noise: a wiring fault; fixed by re-checking DT/SCK and connections.

**Results**
- Noise **44–48 counts (≈ 0.03 g)**; two tares agreed within 103 counts (0.06 g).
- Calibration (639.8 g reference, tared first): **1773.1852 counts/g**. Empty-rig raw ≈ 1,656,000. (Two earlier calibrations without a tare were invalid.)
- Against a kitchen scale, 11 points 2–502 g (one point discarded: taken while the item was still settling, sd 2.44 g): **mean |error| 0.18 g, max 0.38 g**, slope ≈ 1.001, R² ≈ 0.99998; about +0.2 g zero drift after taring. Agreement is limited by the kitchen scale.
- In force terms: 0.4 g ≈ 4 mN, about 1000× finer than the FSR's repeatability.

**Notes:** calibration belongs to the cell + HX711, not the ESP32 (it is also built into the in-finger sketch). Re-tare every session. Still to do: off-centre test, creep test, loads above 640 g, up/down hysteresis pass.

**Data:** console output only (not saved to a file).

---

## 2026-11-26 — INA219 accuracy check; controller firmware v0.3/v0.4 written

- **INA219 vs resistor load:** 14.3 Ω at 6.6 V. The INA219 agreed with V/R within **1–2 %**. The bench supply's current display reads low: 0.419 A shown against 0.461 A expected (about 9 % low here; an earlier comparison suggested up to about 17 %). Trust the INA219, not the display. About **1.2 Ω of wiring resistance** in the + path. Data: `servo_runs/ina_check8.csv`, `ina_check9.csv`.
- With the supply off, readings are garbage; firmware marks current invalid when V < 1 V.
- **Firmware v0.3:** PWM writes moved to a FreeRTOS servo task on core 0 (blocking `ledcWrite` had made HOLD run at 25 Hz); controller uses the measured dt; adaptive initialises Ŵ from 2μ̂F at slip; `MAX_STEP_SLIP` = 10 µs (command `M`).
- **Firmware v0.4:** INA219 task on core 0 every 20 ms (config 0x1E67); log adds `I_A`, `Vservo_V`.
- Both compile; **not yet validated on hardware.**

---

## 2026-11-25 — INA219 bring-up: flux residue gave a false 1.8 A

- Board: INA219 with an R100 shunt, at I²C 0x40 on SDA D21 / SCL D22. Test sketch `firmware/ina219_check/` prints the mean current over each second plus the raw registers.
- Symptom: about 1.8 A (shunt reading about 180 mV) with the supply OFF, and even with Vin+, Vin− and GND tied together. I²C was fine: the config register read back 0x1FFF.
- Cause: **flux paste residue** around the header pins and chip, leaking into the sensitive input pins.
- Fix: scrubbed with isopropyl alcohol and a toothbrush. With the inputs tied together it now reads 0.0000 A ± 0.4 mA (raw ±2 counts).
- Also fixed in the sketch: the two register bytes must be read into separate variables. `(Wire.read()<<8)|Wire.read()` has undefined evaluation order.
- Lesson: always clean flux near analog parts and let it dry before power-up. Arduino IDE auto-save was turned off because it overwrote sketches updated on disk.
- Next: compare against the supply display (ina_check5) across idle, moving and gripping.

## 2026-11-24 — Gravity pilot 2 (3 modes × 3 trials, 64 mm cylinder, water steps)

**Setup:** cylinder 32.25 g empty. Steps of ≈13.25 g, logged with the logger's increment mode. A full jar weighs ≈474.3 g, which is the test ceiling. F_fixed = 2 N; F_INIT = 1.5 N for ratchet and adaptive; F_MAX 5.5 N. Contact found at 837 µs, so A = 817 and H = 887. Firmware v0.2 plus the pilot-1 fixes (no loosening after slip; ratchet starts from the measured force). Log: `servo_runs/gravity_pilot2.csv`, figure `analysis/gravity_pilot2.png`, script `analysis/pilot2.py`.

| Trial | Pours | Load (32.25 + n×13.25) | Result | Critical slip | Notes |
|---|---|---|---|---|---|
| F1 | 11 (+1?) | 178 g (191?) | drop | 34 mm | one empty Enter before `inc` (20:27:53) was probably a pour; 4 pours within 1.5 s |
| F2 | 17 | 258 g | drop | 33 mm | |
| F3 | 18 | 271 g | drop | 43 mm | two small slips (0.04, 0.10 mm) recovered by themselves first |
| R1 | 11 | 178 g | held* | 22.5 mm | big slip at 20:38:12 **before** the first logged pour; trial ended at 178 g, below the fixed-mode drops, so not a full pass |
| R2 | 36 | full ≈474 g | held | 16 mm + 5 mm | |
| R3 | 35 | full ≈474 g | held | 8 mm | 0.2 mm creep over 0.5 s before the gross slip |
| A1 | 12 | 191 g | drop | 47 mm | tightening began 110 ms after onset (see bug 2) |
| A2 | 34 | full ≈474 g | held | 21 mm | |
| A3 | 34 | full ≈474 g | held | 25 mm | |

Full trials took 34–36 Enters to fill the same jar, so the real pour was ≈12.3–13.0 g, not exactly 13.25 g.

**Main result:** fixed 2 N dropped the cylinder in 3/3 trials, at 178–271 g. Ratchet held 3/3 (2 to the full jar). Adaptive held 2/3 (both to the full jar). Both slip-reactive modes **rescued** the grasp, but only after one large slip of **8–25 mm**. They did not prevent slip.

**Dynamics of the critical event** (first slip frame → FSR loses the object): in the fixed drops it took **190–270 ms**. In the rescues, the servo climbed 4 µs per step, and the object stopped once the force had risen ≈1–2 N, 250–300 ms after onset. So rescue versus drop is a race between the slip and the servo's tightening rate.

**Ratchet and adaptive behaved the same:** one big slip drives F_ref straight to F_MAX (5.5 N), where it stays. K_R 0.3 N/mm × 10 mm = +3 N, so the gains saturate. Adaptive's intended advantage (a lower force than needed) can't show at these gains.

**Friction from the fixed drops:** μ = W/(2F) with F ≈ 3.3–3.4 N (FSR reading at the drop) gives 0.26–0.39.
**Fixed mode really held 3.0–3.4 N, not 2 N:** overshoot at contact plus FSR creep, and the servo is frozen once SETTLED.

**Problems found → fixed in v0.3**
1. **The control loop ran at 25 Hz, not 50 Hz, whenever the servo was being written (CLOSING and HOLD).** The log shows 40 ms periods in HOLD and 20 ms in SETTLED/OPEN. The code assumed DT = 20 ms, so **all slip speeds logged in HOLD are 2× too high** (slip distances in mm are correct), V_TH was effectively 0.25 mm/s, and the tightening rate was half the intended one.
   **v0.3:** PWM writes moved to a separate task on core 0; the controller uses the measured dt.
   **Verify in the next log: L lines 20 ms apart in HOLD.**
2. **Adaptive started from Ŵ ≈ 0.** F_ref sat at 1.5 N while the gripper was holding 3.1 N, so tightening only began after F_ref climbed past F, 110–150 ms after onset. That explains the A1 drop.
   **v0.3:** on slip, Ŵ = max(Ŵ, 2·μ̂·F). Since friction is at its limit, the load is already at least that.
3. **The tightening rate was too slow for gross slip.**
   **v0.3:** MAX_STEP_SLIP = 10 µs per step while slipping (was 4), settable with `M<us>`. That is about 1 N per 20 ms step versus about 0.4 N per 40 ms before (~5× faster).

**Thesis points**
- With stiff contacts, slow load growth is "stuck → sudden gross slip". Fixed grip has no defence once the load exceeds 2μF.
- Slip reaction turns a drop into a recovered slip, but at 25 Hz with 4 µs steps it costs 1–2.5 cm of sliding.
- The next question: does faster reaction (v0.3) cut the slip distance to mm level?
- Some trials (R3, F3) show sub-mm creep 70–500 ms before gross slip. That is a usable precursor if the controller reacts to it.

**Next:** re-run the same protocol with v0.3. Check the 20 ms period. Pour only after pressing nothing else, and log every pour (R1 problem). Report slip distance at arrest as the main metric, not only pass/fail.

## 2026-11-24 — Gravity pilot 1 (fixed mode, 64 mm cylinder, water pouring)

**Setup:** 64 mm uniform cylinder, 35.25 g (with tape). Contact search `c` found contact at 841 µs, so A = 821 and H = 891. Fixed mode, F = 3 N. Water poured in ~13.2 g steps (9 `#13.2` notes, plus 2 sent without `#`), then poured continuously after the last note until the cylinder dropped. Log: `servo_runs/gravity_pilot1.csv`.

**What happened**
- Grasp: contact at 826 µs; settled at 3.24 N, pulse 849.2 µs, in 2.9 s.
- First pour (19:00:18): slip 0.5 mm, peak ~5 mm/s; it stopped by itself within ~0.5 s. The servo **did not move**: fixed mode never raises the target, and the measured force (3.1 N) was already above it. Re-settled at 19:00:23.
- Every later step pour: **no slip at all** (x/y unchanged to 0.01 mm for 2.5 min). The contact stayed stuck.
- Continuous pour → failure at 19:02:52. Slip went from 0.03 mm to 60 mm in ~220 ms: 25 mm/s after 20 ms, 155 mm/s after 100 ms, ~580 mm/s after 180 ms. That is an acceleration of ~3.6 m/s² (about 0.37 g), so almost a free fall. FSR lost contact 220 ms after onset, and DROPPED was declared 1.6 s later.
- **No detectable incipient slip before failure.** On this rigid–rigid contact, step loads stay stuck until the friction limit and then fail suddenly. The usable warning window is ~1–3 control periods (20–60 ms).

**Problems found**
1. **FSR creep with the servo frozen.** The pulse stayed fixed at 849.2 µs, yet the reading rose 3.16 → 4.21 N (+33%) over 2.5 min, in a log-like shape. A frozen servo on a rigid object cannot add real force, so this is sensor creep. That means the FSR is not reliable for absolute force during long holds.
2. **The controller loosened during the drop.** Because of the creep, F (4.2 N) > Fref + F_LOOSEN (3.5 N). On slip, SETTLED → HOLD, and the inner loop opened the gripper 6 µs (849 → 843) while the cylinder was falling.
   **Fixed (firmware):** no loosening for 2 s after any slip. Ratchet now starts from max(Fref, F_measured) on slip, so it always tightens.
3. SQUAL reads ~50 while the cylinder is still, ~150 while it moves. This is possibly the PAW3395 rest mode lowering its frame rate. If so, it could delay slip onset. **To check:** disable rest mode and compare the onset delay.
4. Not a fixed-mode bug: fixed mode is meant to hold its target. Only ratchet and adaptive raise the force on slip.

**Load at failure:** unknown, because pouring was continuous after the last note. After 9 notes the cylinder held ≈35.25 + 9×13.2 = 154 g (1.51 N). For the next trials, weigh the pouring bottle before the trial and again right at the drop; load = 35.25 g + (before − after). The water spills with the jar, so the jar can't be weighed after.
Friction estimate: μ ≥ W/(2F). With 154 g and the true normal force ≈3.2 N, μ ≥ 0.24.

**Thesis point:** with slowly increasing gravity load and stiff contacts, failure is sudden, so a purely reactive controller at 50 Hz has very little time. That argues for (a) a fast first reaction (big step on the first slip frame), (b) a higher servo update rate if the FT5330M accepts it, and (c) series compliance, which stretches the incipient-slip phase so there is something to detect.

## 2026-11-24 — Controller smoke test 3 (v0.2, all three modes, upward hand pulls)

**Setup:** approach 550 µs, max 620 µs, fixed target 3 N; same object (contact 575–582 µs); 12 grasps (4 fixed, 4 ratchet, 4 adaptive), 73 slip events from upward pulls on the zip tie.

**Results**
- **v0.2 fixes work:** every grasp settled 2–5 s after contact; every pull was detected (SLIP → HOLD) and the grasp re-settled a median **2.8–3.0 s** later; **no force-limit events** (v0.1: dozens).
- **Minimum achievable grip on this object ≈ 2.0–2.8 N** (force at first settle in ratchet/adaptive, target 1.5 N) — set by the contact stiffness, not the controller.
- **Ratchet:** the target steps up with each slip (0.3 N per mm) and never comes down; large hand pulls (17–34 mm) took it straight to the 5.5 N cap.
- **Adaptive — the key observation:** during each slip the target spikes (k1·v term) and then drops back once slip stops (e.g. 4.64 → 2.50 N, 4.85 → 2.93 N, 5.50 → 3.50 N). **The measured force does not follow it down:** it stays ~0.6–1.2 N above the lowered target (e.g. 3.60 N vs 2.50 N; 4.10 N vs 2.93 N), because loosening is blocked by the drivetrain's ~26 µs reversal dead travel (and the controller's deliberately cautious loosening). This is the hardware limitation predicted from the bench tests, now seen in closed loop.
- **Fixed mode:** force sometimes rose well above the 3 N target after large pulls (3.8 → 5.1 N) and stayed there; likely the object moved ~27 mm up to a part with a different width/shape (position-dependent grip). → Use objects with constant cross-section in the trials.
- **Hand pulls are too large and fast** for meaningful comparison (5–34 mm, up to ~300 mm/s); no controller can arrest a yank. → Gravity loading (hanging cup) for the real trials.

**Figure:** `fsr_analysis/smoke3_ratchet_vs_adaptive.png` (target vs measured force and object position, one ratchet and one adaptive grasp).

**Data:** `servo_runs/controller_smoke3.csv`

**Status:** controller v0.2 is ready for the comparison experiment; gains frozen unless gravity-loading pilots show a problem.

---

## 2026-11-24 — Controller smoke test 2 (v0.1, all three modes, upward pulls)

**Setup:** approach 540 µs, max 620 µs, fixed target 3 N; same object (contact ~575 µs); slip induced by pulling a zip tie **upwards** by hand. 9 grasps: 3 fixed, 3 ratchet, 3 adaptive.

**Results**
- **Signed slip position works:** all pulls appear along **+y** (y = vertical axis of the object, up = positive); x stays within ±1.4 mm. Each pull moved the object ~5–12 mm.
- **Contact overshoot / minimum force:** closing onto this object gives **~2–3.6 N at contact by itself**; targets below that (ratchet/adaptive start at 1.5 N, fixed 3 N) cannot be reached from above because loosening is blocked by the backlash guard and dead travel. Practical minimum grip on this rigid object ≈ 2–3 N.
- **Fixed mode:** force sat at 3.6–4.8 N (above the 3 N target); it **never reached SETTLED in 2 of 3 grasps** because the settle rule required |F − F_ref| < 0.3 N. Each upward pull raised the measured force a little (3.6 → 3.9 → 4.6 N). Slip was not stopped (expected: fixed mode ignores slip).
- **Ratchet and adaptive gains far too high:** one 5 mm pull raised the target by ~10 N (ratchet, K_R = 2 N/mm) or ~5 N (adaptive, γ = 1 N/mm), so the target hit the 6 N cap within seconds, the pulse ran to the 620 µs limit and the force limit (~6.5 N) fired repeatedly.
- **Contact transient counted as slip:** 0.3–5.5 mm of "slip" was recorded in the first second after contact (the object shifts as the fingers close), which already raised the ratchet/adaptive target before any pull.
- Hand pulls of 5–12 mm with an upward yank exceed what any grip ≤ 6 N can hold; hand pulls are fine for smoke tests but not for the comparison experiment.

**Changes (controller v0.2)**
- Settle rule: settle when no slip for 1 s and the force is inside the band the inner loop leaves alone (F_ref − 0.3 N … F_ref + 0.8 N), or the pulse is already at the contact floor.
- Slip ignored for **0.5 s after contact**.
- Gains: **K_R = 0.3 N/mm; γ = 0.3 N/mm, k1 = 0.02 N/(mm/s), μ̂ = 0.5** — ratchet and adaptive now raise the target by the **same 0.3 N per mm** of slip, so they differ only by the adaptive law's transient k1·v term (a fair comparison).
- F_MAX 5.5 N (margin below the ~6.5 N force limit); default fixed target 3 N; force-limit message at most once per second.

**Next:** smoke test 3 with v0.2; then switch to **gravity loading** (cup hung from the zip tie, add water/weights) for controlled slip.

**Data:** `servo_runs/controller_smoke2.csv`

---

## 2026-11-23 — Controller smoke test 1 (fixed mode, first closed-loop run)

**Setup:** `flexgrab_controller.ino` v0 with default settings (fixed mode, F_ref = 5 N, approach 550 µs, max 800 µs); object with contact at ~555–570 µs. Only fixed mode was run.

**Results**
- **First closed-loop grasp worked:** contact at 555 µs → force reached ~5 N within ~1 s (small overshoot to 5.2 N) → SETTLED (servo frozen) after ~3 s.
- **Settled force accuracy:** 5.28 ± 0.07 N against a 5 N target (within the 0.3 N "on target" band); steady while frozen.
- **Backlash seen in closed loop:** after the overshoot the controller wound the pulse down ~20 µs (601 → 581 µs) with **no change in force** — the same reversal dead travel measured in the bench tests.
- **Slip detection works:** pulling the object triggered SLIP → HOLD immediately; slip speeds up to ~300 mm/s were measured, then the grasp re-settled.
- **Force swings during HOLD while the object was being moved:** the pulse swung ~566–602 µs and the force 3–5.8 N. The object was being moved up and down by hand at the time, so the cause is mixed. Of 9 sudden force drops (> 0.8 N in 0.1 s), **7 happened during hand-induced slip** (slip speeds 80–260 mm/s), while **2 happened with almost no slip** after the controller had wound the pulse down 9–23 µs — those are controller-caused (loosening into the ~26 µs dead travel, then an abrupt drop). (Fixed mode does not raise the force target on slip, so a strong pull drags the object through, as expected for the baseline.)
- The v0 log recorded slip speed and total distance but **not direction**, so up vs down motion could not be separated. → v0.1 adds signed position **x_mm, y_mm** (object position along the sensor axes since grasp start).

**Changes made (controller v0.1)**
- **Asymmetric inner loop:** tighten as before (up to 4 µs per step); loosen only if the force is > 0.5 N above target, and at most 1 µs per step.
- Clearer event messages (CONTACT, SETTLED "you can now pull", SLIP, DROPPED).
- Logger: `--quiet` shows only events plus a readable status line every 0.5 s on screen (the file still gets every 50 Hz line).

**Data:** `servo_runs/controller_smoke1.csv`

---

## 2026-11-21 — Full system check (all three subsystems together): 11/11 PASS

`firmware/system_check/system_check.ino`, colour-coded ribbon wiring, bench supply 6.6 V.
- Slip sensor: ID 0x51, 0 errors in 5000 SPI reads, SQUAL mean 52 on white surface, 0/1000 false-motion samples when still, 5.0 mm detected when paper slid across.
- FSR: idle 142 mV (ADC floor, sd 0), finger press 1527 mV (~3 N), returns to 142 mV.
- Servo moving: FSR undisturbed (max 142 mV), slip SPI undisturbed (0 errors in 7000 reads).
- **Conclusion:** sensors and actuator work together without interfering. Ready for the controller smoke test.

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

**Breakdown against the FT5330M datasheet (added 2026-11-21):** 0.09°/µs (180° over 500–2500 µs); electronic deadband ≤ 4 µs (≤ 0.36°); gear backlash ≤ 0.5° (≈ 5.6 µs). The servo itself therefore explains at most ~10 µs of the measured ~26 µs loosening dead travel; the remaining **~16 µs (≈ 1.4°) comes from the gripper's own drivetrain** (PLA rack/pinion mesh, horn spline fit, bearing friction, structural compliance). Improving the rack/pinion (tighter mesh, stiffer material, anti-backlash) would reduce it; replacing the servo would not.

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
