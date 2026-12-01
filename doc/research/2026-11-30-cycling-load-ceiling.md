*this document is an LLM generated placeholder*

# Known issue 2: load steps exceed the cell ceiling between BMS cell frames (2026-11-30)

Scope: `doc/research/cv-hold-known-issues.md` section 2. The questions were whether the repro is realistic, a fix that
uses data available between cell frames, and the guard checklist. Work tree: `/tmp/cycload-wt` (off origin/main,
uncommitted). Patch: `/tmp/cycload-fix.patch`.

**Current design: section 8 (Revision 3) with the changes in section 9 (Revision 3.1).** The output-current cut from an ibat-frame cell prediction is a separate
transient cap (`_pLim`) that never touches the approach or hold limits. Sections 2–6 (Vout-based limits) and section 7
(revision 2, prediction through the approach/hold limits) are superseded and kept as the record. Section 1 still
holds.

## Summary (current, revision 3)

- **The repro is real** (section 1) **and is not improved by the fix.** rc w900 p30, tau=1: base and fix both peak at
  3.558 V with 1.80 s above the ceiling (1-s peak 3.555 V, pgx93). Reviewer's Mac run: base 3.5567 V / 1.64 s / 1-s
  3.5539 V, fix 3.5577 V / 1.80 s / 3.5549 V. The ohmic step lasts until the next BMS current frame, and no data
  between frames can prevent it.
- **What the fix does:** it cuts the output current on the first current frame after a load-off, so the cell comes
  back down sooner and latches drop. Load-drop map: latched runs tau1 10 → 0, x0.35 13 → 8, r065 5 → 0; seconds above
  the ceiling tau1 148.7 → 53.8, x0.35 199.3 → 157.4, r065 88.8 → 10.4.
- **No regressions** in 180 other scenarios (0 diffs), 16 cv-hold-* and 15 ripple runs (identical to base),
  host-tests 41/41. The reviewer's s5 grid (36 runs per r0) and s5t are not worse than base on peak; see section 8.
- **Residuals:** a few p30/p60 cases are slightly worse; over-cut with a true cell resistance below 1.5 mΩ (section
  8.5).

## Summary of the first design (superseded)

- **Real, not a plant artefact.** The overshoot happens with the field-fitted pack time constant (`SIM_PACK_TAU=1`),
  with the default x0.35 plant (worse), and with r0 scaled to the field-measured step resistance (x0.65). It needs a
  load of about 700 W or more (about 25 A or more at 27.8 V) that switches off while the charger is in or near the
  hold.
- **Cycling is not required.** One load-off after the hold has followed the load for about 60 s or more is enough.
- **Not seen in the field.** From 11-19 to 11-29 there was no load step of that size near the top, and no cell frame
  of 3.54 V or more apart from the 11-23 start-up event described below.
- **Fix: a relative Vout limit.** The fix caps Vout at the converter's own Vout from the last cell frame plus the
  cells' room to the ceiling. Every repro case then stays out of ceiling latches. At tau=1 the cell spends 0 s at or
  above the ceiling, except for single 20 ms ticks.
- **No regressions** in the 16 default cv-hold-* scenarios, all 180 other mppt-sim scenarios (byte-identical output)
  or the host test suite.
- **Residuals.** With the x0.35 plant, some cases still exceed the ceiling for 2–17 s, although none latch. One case
  that was clean before now exceeds it (details under Open risks).

## 1. Is the repro realistic?

### Mechanism

- **Supply with the load on.** The converters supply the hold target plus the load. In the sim the load sits on the
  converter side of the 20 mΩ cable.
- **Load-off.** The whole converter current goes into the pack at once. The cell takes an ohmic step of r0·I_load:
  65–73 mV at 32–35 A with the sim's r0 = 2.1 mΩ.
- **Slow shedding.** The CV hold sheds the excess only by gain G = 0.25 per ibat frame (about 4 s), and the approach
  cut acts only on the next cell frame.
- **Frames miss the peak.** Cell frames come every 3.9–12.5 s (cv-hold-recloud cycles 12.5/8.8/11.4/3.9/12.1 s), so
  the peak usually falls between two frames.

### Plant parameters

| knob | value | source |
|---|---|---|
| tauP | 410 s (`SIM_PACK_TAU=1`) | field fit; cv-hold-recloud defaults to x0.35 (the rebuild) unless set |
| r0 | 2.1 mΩ (sim) | field cell step 1–5 s after ibat steps ≥ 10 A: median 1.37 mΩ (up-steps 1.14), range 0.8–2.3, 18 steps 11-20..11-29 (batmon, `open_pe`), so x0.65 (`SIM_PACK_R0`, added) |
| pack current near the top | 37–42 A | field, 11-19 and 11-27 (mppt `ha_van`) |

### Field evidence

- **11-23 14:14 (older firmware).** flat started up and added 20 A on top of fry's 15.8 A. The cell went from 3.481
  to 3.562 V and stayed above 3.55 V for about 17 s; fry's Uo rose 0.3 V. This is the same class of event (a
  pack-current step between frames), but it was a source step, not a load drop.
- **No large load drops at the top.** The +20 A steps at hh:x4/hh:x9 on 11-27 are sweep returns, not loads. The
  -34 A spikes at hh:00:05 are artefacts.
- **Open question.** The van's real load sizes are not known from the data. A 700 W+ load (inverter, kettle,
  induction plate) switching off while the charger holds is plausible, but it has not been observed.

### Threshold map (pgx93, cv-hold-recloud, bat_c 280, base = origin/main)

Format: peak cell V / seconds at or above the 3.550 V ceiling. **L** = ceiling latch (charge stopped). rc = the
recloud scenario with the load from 800 s; nc = the same with the cloud at full light (`SIM_RECLOUD=300,200,1.0`), so the load-off hits a steady hold. Load: W, on/off period
p (s).

tauP fit (x1), r0 2.1 mΩ:

| load W | rc p30 | rc p60 | rc p300 | nc p30 | nc p300 |
|---|---|---|---|---|---|
| 500 | 3.535 / 0 | 3.526 / 0 | 3.541 / 0 | – | – |
| 600 | 3.536 / 0 | 3.544 / 0 | 3.547 / 0 | 3.537 / 0 | 3.550 / 0.14 |
| 700 | 3.550 / 0 | 3.564 / 6.1 **L** | 3.556 / 1.9 | – | – |
| 800 | 3.562 / 3.9 | 3.557 / 12.7 **L** | 3.563 / 4.6 | 3.535 / 0 | 3.568 / 9.5 **L** |
| 900 | 3.558 / 1.8 | 3.559 / 8.2 **L** | 3.571 / 17.5 | 3.535 / 0 | 3.576 / 9.4 **L** |
| 1000 | 3.551 / 0.02 | 3.532 / 0 | 3.580 / 21.3 **L** | 3.521 / 0 | 3.580 / 9.6 **L** |

tauP fit, r0 x0.65 (field):

| load W | rc p30 | rc p60 | rc p300 | nc p30 | nc p300 |
|---|---|---|---|---|---|
| 500 | 3.536 / 0 | 3.535 / 0 | 3.528 / 0 | – | – |
| 600 | 3.532 / 0 | 3.549 / 0 | 3.535 / 0 | 3.543 / 0 | 3.548 / 0 |
| 700 | 3.534 / 0 | 3.556 / 5.6 | 3.541 / 0 | – | – |
| 800 | 3.539 / 0 | 3.560 / 11.2 **L** | 3.542 / 0 | 3.556 / 4.3 | 3.561 / 13.8 **L** |
| 900 | 3.537 / 0 | 3.563 / 13.4 **L** | 3.552 / 0.46 | 3.547 / 0 | 3.574 / 18.8 **L** |
| 1000 | 3.554 / 1.1 | 3.519 / 0 | 3.551 / 1.3 | 3.510 / 0 | 3.577 / 18.9 **L** |

Default plant (tauP x0.35, r0 2.1 mΩ): every rc case from 500 W up exceeds the ceiling or fails the re-entry
criterion. Examples: w500 p30 3.577 / 3.6 s; w600 p60 3.585 / 12.5 s **L**; w900 p60 3.606 / 16.6 s **L**. Latches
appear from 600 W.

Cell frame interval (rc w900 p30, tauP fit):

| SIM_CELL_DT | peak / s ≥ ceiling |
|---|---|
| 4 | 3.525 / 0 |
| default (3.9–12.5 cycle) | 3.558 / 1.8 |
| 8 | 3.581 / 14.2 **L** |
| 12 | 3.582 / 14.2 **L** |
| 4,12 | 3.573 / 13.6 **L** |

bat_c 245 (w700/800/900 p30): 3.545 / 3.544 / 3.548, all below the ceiling.

**Smallest exceeding combinations.**

- tauP fit: 700 W with a 60 s or 300 s period. A single long load phase (nc p300, 600 W) touches the ceiling for
  0.14 s.
- Field r0: 700 W, p60 (5.6 s above the ceiling).
- Default x0.35 plant: 500 W.
- In every plant, frame intervals of 8 s or more turn 900 W p30 into a latch.

## 2. Fix: relative Vout limit (superseded)

### Data between frames

A pack-current step between cell frames shows at once in the converter's own Vout, because the bus is the pack EMF
plus R·I. While Vout stays at or below its value at the last cell frame plus n_cells times the cells' room to the
ceiling, the cell cannot rise by more than that room (minus the cable drop; see Open risks).

### Formula

On each new cell frame (`vcell_high_t` changed, or no limit yet), and never during a sweep:

    V_lim = min(Vout_now, Vout_prev_call) + n_cells · max(cv_ceiling − 10 mV − vcell_high, −APPROACH_V)

- **Vout_prev_call** is the Vout of the previous LF call, so a frame whose cell value predates a step anchors to the
  pre-step Vout.
- **The clamp at −30 mV/cell** lets a cell above ceiling − 10 mV pull the limit down instead of freezing it.
- **Application.** `Vout_max()` returns `min(baseline, V_lim)`, so the limit can only lower the output.

### When it is active

- **Active:** while the CV hold runs, or when `capOk` holds. `capOk` is the approach precondition (fresh BMS and ibat
  data, hold mode configured, not terminated, not psu, not a partial or cold hold) without the `ibat ≥ 0` term, so the
  limit also covers bulk and discharge.
- **Released:** set to NaN in psu mode and when neither condition holds.

### Cost

| item | change |
|---|---|
| members | 2 floats + 1 uint32 |
| `sizeof(BatteryCharger)` | 1512 → 1528 B (host) |
| code | +192 B host x86-64 `-Os` text for the TU; xtensa not measured |
| `src/charger.h` | 20 lines (+16/−2) |
| comments | 4 lines |

### Rejected and corrected variants

- **v1: limit only inside `_cvHoldStep`.** It missed a bulk load-off: at a cell of 3.447 V a 46 A jump peaked at
  3.542 V, because the approach cut came 11 s later.
- **Anchoring to the current Vout only.** A frame older than the step anchored to the post-step Vout, which gave a
  cell of 3.557 V.
- **Room clamped at 0.** In the x0.35 plant the cell crept above the ceiling at a fixed bus voltage.

### Unit test

`test_hold_load_drop_capped` (`charger-term-test.cpp`):

- **Setup:** two units at 30 A PV each, balParams, topOfCharge. The test reaches the hold, waits 300 s, applies a
  30 A load for 600 s, then drops it.
- **Requirement:** cell < 3.56 V and Iout < 32 A.
- **Result:** base 3.571 V / 36.6 A FAIL; fix 3.553 V / 29.5 A PASS.

This test's plant has the load on the pack side of a 20 mΩ cable, so the fix still lets the cell reach 3.553 V
(see Open risks). Two existing assertions that expected `Vout_max() == 29` in the hold now check
`Vout_max() > vbus + 0.1` (hold entry) and `> vbus + 1` (back to bulk).

## 3. Results (superseded)

All runs: pgx93, base = origin/main and fix built from the same tree, paired per comparison.

### Repro

`SIM_PACK_TAU=1 SIM_LOAD=900,30,30,800 SIM_CONF=charger.conf:bat_c=280 cv-hold-recloud`

| | peak | peak held 1 s | s ≥ ceiling | latches | Ah in |
|---|---|---|---|---|---|
| base | 3.558 | 3.555 | 1.80 | 0 | 2.0 |
| fix | 3.544 | 3.521 | 0 | 0 | 2.0 |

"fix" here is the dropped first Vout design. The current design (section 8) does not improve the repro: 3.558 V / 1.80 s.

On the Mac: base 3.5567, fix 3.542. The fix's peak is a single 20 ms tick at the 1490 s load-off.

### Threshold map with the fix

Rows where base exceeded the ceiling or latched. Format: base → fix, peak / s ≥ ceiling.

| case | tauP fit, r0 2.1 | tauP fit, r0 x0.65 |
|---|---|---|
| rc w700 p60 | 3.564 / 6.1 **L** → 3.541 / 0 | 3.556 / 5.6 → 3.539 / 0 |
| rc w800 p30 | 3.562 / 3.9 → 3.541 / 0 | – |
| rc w800 p60 | 3.557 / 12.7 **L** → 3.540 / 0 | 3.560 / 11.2 **L** → 3.540 / 0 |
| rc w900 p60 | 3.559 / 8.2 **L** → 3.537 / 0 | 3.563 / 13.4 **L** → 3.550 / 0 |
| rc w900 p300 | 3.571 / 17.5 → 3.551 / 0.02 | 3.552 / 0.46 → 3.532 / 0 |
| rc w1000 p300 | 3.580 / 21.3 **L** → 3.559 / 0.02 | 3.551 / 1.3 → 3.538 / 0 |
| rc w1000 p30 | 3.551 / 0.02 → 3.541 / 0 | 3.554 / 1.1 → 3.525 / 0 |
| nc w600 p300 | 3.550 / 0.14 → 3.532 / 0 | – |
| nc w800 p30 | – | 3.556 / 4.3 → 3.525 / 0 |
| nc w800 p300 | 3.568 / 9.5 **L** → 3.546 / 0 | 3.561 / 13.8 **L** → 3.534 / 0 |
| nc w900 p300 | 3.576 / 9.4 **L** → 3.554 / 0.02 | 3.574 / 18.8 **L** → 3.539 / 0 |
| nc w1000 p300 | 3.580 / 9.6 **L** → 3.564 / 0.02 | 3.577 / 18.9 **L** → 3.544 / 0 |
| dt8 / dt12 / dt4,12 (w900 p30) | 3.581 / 3.582 / 3.573 **L** → 3.532 / 3.539 / 3.537, 0 s | – |

- **Latches.** With the fix there are 0 ceiling latches in all 59 map runs at r0 2.1 (both tau plants) and all 26 at
  r0 x0.65. Base latched in 23 (10 tauP fit, 13 x0.35) and 5.
- **The 0.02 s rows.** They are the single load-off tick; the cell's 1-s held peak stays at 3.531 V or below.
- **Charge delivered.** In the nc p300 runs, base latched and stopped charging (1.8–1.9 Ah in), while the fix kept
  charging (3.4–3.9 Ah).
- **Still failing.** Several rows still fail the scenario's stricter re-entry criterion (peak ≤ ceiling − 10 mV),
  e.g. r0 x0.65 rc w900 p60 at 3.550.

Default x0.35 plant, base → fix:

- **No latches with the fix.** Base had 13 latching runs.
- **Still above the ceiling:**

  | case | base | fix |
  |---|---|---|
  | w800 p30 | 11.9 s **L** | 17.1 s |
  | w900 p300 | 13.0 s **L** | 8.3 s |
  | w800 p60 | 14.2 s **L** | 6.0 s |
  | w900 p60 | 16.6 s **L** | 3.5 s |
  | w1000 p60 | 22.8 s **L** | 3.1 s |
  | w1000 p300 | 10.1 s **L** | 2.0 s |

- **Regression:** nc w900 p30 went from 0 s to 7.2 s at 3.559 V.

### cv-hold-* scenarios (default plant, plus r0 x0.65)

Peak cell V, time to termination (first latch, s), latches, hold entry (s). Format: base / fix.

| scenario | peak | termination | latches (ceiling) | hold entry | r0 x0.65 peak | r0 x0.65 termination |
|---|---|---|---|---|---|---|
| day | 3.506 / 3.506 | 8754 / 8838 | 2 (0) / 2 (0) | 4915 / 4915 | 3.507 / 3.506 | 8874 / 8862 |
| gap | 3.507 / 3.508 | – | 0 / 0 | 210 / 198 | 3.507 / 3.506 | – |
| load | 3.506 / 3.508 | – | 0 / 0 | 210 / 198 | 3.506 / 3.506 | – |
| mask | 3.508 / 3.508 | – | 0 / 0 | 1063 / 1063 | 3.508 / 3.506 | – |
| offset | 3.507 / 3.507 | – | 0 / 0 | 198 / 198 | 3.505 / 3.506 | – |
| pair | 3.507 / 3.508 | – | 0 / 0 | 210 / 198 | 3.506 / 3.506 | – |
| pair-lag | 3.512 / 3.509 | – | 0 / 0 | 245 / 234 | 3.507 / 3.508 | – |
| pair-phase0 | 3.508 / 3.505 | – | 0 / 0 | 194 / 194 | 3.505 / 3.504 | – |
| reboot | 3.506 / 3.508 | – | 0 / 0 | 210 / 198 | 3.506 / 3.506 | – |
| reboot-full | 3.509 / 3.511 | 389 / 389 | 3 (0) / 3 (0) | 198 / 198 | 3.508 / 3.513 | 401 / 389 |
| reboot-late | 3.509 / 3.508 | 389 / 401 | 3 (0) / 3 (0) | 198 / 210 | 3.508 / 3.513 | 401 / 389 |
| recloud | 3.505 / 3.504 | – (back at cv_eoc 146 / 128) | 0 / 0 | 117 / 117 | 3.549 / 3.533 | – (150 / 143) |
| recloud-early | 3.514 / 3.514 | – (132 / 132) | 0 / 0 | 138 / 138 | 3.507 / 3.513 | – (138 / 131) |
| regap | 3.515 / 3.509 | – (84 / 84) | 0 / 0 | 117 / 117 | 3.549 / 3.533 | – (87 / 88) |
| restore-late | 3.398 / 3.398 | 30 / 30 | 1 (0) / 1 (0) | – | 3.385 / 3.385 | 30 / 30 |
| restore-race | 3.386 / 3.386 | 12 / 12 | 1 (0) / 1 (0) | – | 3.373 / 3.373 | 12 / 12 |

All 16 pass in base and fix, in both plants.

**Timing.**

- The cv-hold-day termination moves by +84 s (+1.0 %) in the default plant and −12 s at r0 x0.65.
- reboot-late moves by ±12 s, which is one LF frame.
- Hold entry stays within ±12 s.

Other var_* scenarios (issue-1 variants):

- **recloud_dark** (0 % cloud): base 3.553 FAIL → fix 3.529 PASS.
- **load_p300** (cv-hold-load with 300 s on/off): fails the cv_eoc + 15 mV criterion in both, 3.535 → 3.525.
- **The rest** are unchanged and pass.

### Other suites

- **Other mppt-sim scenarios.** All 180 non-cv-hold scenarios produce byte-identical output in base and fix, apart
  from ssh retry noise. wx-calfail exits 1 in both.
- **Host test suite** (`test/host-stub/host-tests.sh`, final tree, pgx93): 41 PASS, including charger-term-test and
  lfp-pack-test. bms-cutoff-test is XFAIL; that is pre-existing, since fb64bb1a.

## 4. Guard checklist (superseded)

1. **Unevaluable input.**
   - **Stale or missing cell frames:** no new frame arrives, so the limit is not re-anchored. In the hold it keeps the
     last value; outside the hold, `capOk` (fresh data) fails and the limit is released, which is baseline behaviour,
     while the existing stale-data and float fallbacks take over.
   - **NaN cell:** `fmaxf(NaN, −0.03)` gives the tightest room, −30 mV/cell.
   - **NaN Vout:** the limit is not re-anchored and keeps its last value. If Vout is NaN from the start, the limit
     never arms, so behaviour equals origin/main. A missing own-Vout reading is a sensor fault that the Vout
     protection handles; this limit does not claim to cover it.
   - **Sweep:** neither the anchor nor the previous Vout moves, so a sweep's low Vout cannot set a tight anchor.
2. **Monotonicity.**
   - The limit is non-increasing in `vcell_high`: slope −n_cells down to the −30 mV/cell clamp, then flat at the
     tightest value.
   - A worse cell never loosens it.
   - A larger load-off step cannot raise it, because the anchor is the lower of two Vout readings.
   - It only lowers `Vout_max()` (min with the baseline).
   - The outcome is not guaranteed monotonic in plant severity. In the x0.35 plant and 1000 W cases the cell still
     exceeds the ceiling; see Open risks.
3. **Preconditions.**
   - `Vout_max()` is the input the RT loop's VoutCTRL already applies every sample.
   - `_updatePackVoltagePinning` runs every LF call (3 s) and sees each new `vcell_high_t`.
   - Verified in the sim (closed loop through VoutCTRL) and in the unit test.
4. **Known-bad calibration.**
   - `test_hold_load_drop_capped` fails on origin/main (3.571 V, 36.6 A) and passes with the fix (3.553 V, 29.5 A).
   - The sim repro: base 1.8 s above the ceiling, fix 0 s.
   - The latch cases: 23 → 0 at r0 2.1 and 5 → 0 at r0 x0.65.
5. **Fix vs mute.** The limit changes the delivered current: in the unit test, Iout falls from 36.6 A to 29.5 A after
   the drop. It does not hide or relax any ceiling check; the frame-based ceiling latch is unchanged.

## 5. Open risks (superseded)

- **Load on the pack side of the cable.**
  - When the load hangs between the cable and the pack, a load-off lowers the cable drop. The pack can then rise by
    R_cable·ΔI on top of the limit.
  - In the unit test (20 mΩ) the cell still reaches 3.553 V.
  - A 1 mΩ-per-cell margin does not cover this. It would need either the cable drop modelled or a larger margin,
    which slows the approach.
- **The instantaneous tick.** The first RT samples after a load-off (about 20 ms in the sim) come before VoutCTRL
  responds. No LF-rate rule can limit them.
- **x0.35 plant residual.**
  - Fixed bus voltage plus polarization creep still exceeds the ceiling for 2–17 s in six rc cases, without latches.
  - nc w900 p30 regressed from 0 s to 7.2 s at 3.559 V.
  - The x0.35 plant overstates the build-up from bulk (known-issues note). At tauP fit and at field r0 there are no
    such cases.
- **Vout sensor offset.** flat's Vout reads 0.15–0.9 V low while converting. The limit is relative to the device's
  own reading at the frame, so a constant offset cancels. An offset that changes with operating point inside one
  frame (for example 0.3–0.9 V between light and heavy load) shifts the limit by up to that amount, roughly ±0.1 V/cell
  on 8 cells. In the bad direction this weakens the limit; in the other it tightens it until the next frame.
- **Slightly less charge under sustained cycling.**
  - Some cycling cases deliver 3–4 % less Ah: nc w900/w1000 p30 2.9 → 2.8 and 2.7 → 2.6 Ah.
  - "Back at cv_eoc" moves later where the fix keeps the cell below cv_eoc − 2 mV, e.g. rc w800 p30 261 → 315 s.
- **BMS-cutoff false backoffs.** Backoffs at load edges occur in base (5–8 per run) and fix (5–7 per run). They are
  pre-existing and were not investigated.
- **Not run:** the docs build (`cd website && npm run build`), the xtensa build and size, and anything on hardware.
  Field validation needs a real load-off near the top.

## 6. Revision after review (superseded)

### Findings and resolution

| # | finding | resolution |
|---|---|---|
| 1 | Ripple turns the limit into a CV regulator below cv_eoc. The limit was armed on `ewm.avg` (the lower of two samples), but VoutCTRL enforces `med3`, so it settled where n·room ≈ ripple. | The limit is now armed on the **peak of the VoutCTRL input** (`med3`, outside sweeps). The RT loop tracks it in `_voutPk`; `takeVoutPk()` reads and resets it each LF call. The anchor is the max over the 3 LF windows before the current one (9 s). The limit therefore starts at or above every value the loop enforced and binds only on a rise of more than n·room within one frame. |
| 2 | A cv_ceiling close to cv_eoc moves the hold (ceiling 3.505: hold entry 467 → 3575 s). | The reference is `max(cv_ceiling − 10 mV, cv_eoc + APPROACH_V)`. With the defaults it is unchanged (3.54 V); with a ceiling below cv_eoc + 40 mV it holds 30 mV/cell of room at cv_eoc. Reviewer's exp2: ceiling 3.505 → hold 467 s, latch 3299 s, the same as origin/main. With a 10 mV floor it was 3011 s. New test `test_hold_ceiling_near_eoc`. |
| 3 | Two asserts were loosened. | Restored. `pinMax()` (Vout_max without the limit, the old body) == 29 V at hold entry and > 28.9 V back in bulk, and `Vout_max() == min(pinMax(), voutCap())`. |
| 4 | Need a ripple test. | mppt-sim: `cv-hold-ripple` (pair) and `cv-hold-ripple-solo` (unit 2 down), with `SIM_RIPPLE` (p-p, default 0.8 V) and `SIM_RIPPLE_P` (period, default 1.3 s) as a sawtooth on unit 1's Vout reading. Checks: the pair checks (hold, entry ≤ cv_eoc + 15 mV, ±10 mV); for the pair also unit 1 ≥ 25 % of the hold current. Both are added to `mppt-sim.sh`. Host test `test_hold_vout_ripple`: 1 and 2 units at 0, 0.4, 0.8 and 1.5 V p-p, the pair with flat's operating-point offset. |
| 5 | The first arm (`isnan(_cvVcap)`) paired a cell up to 12 s old with the current Vout. | Removed. The frame stamp is tracked on every call and the limit arms only in the call that first sees a new frame. The newest LF window is excluded from the anchor, so a step inside it (after the cell sample) does not loosen the limit. Assumption: the cell value is at most about one LF period (3 s) older than the call. |
| 6 | Docs claimed the reading error cannot lower the cell voltage. | Rewritten. A steady offset cancels and ripple does not move the limit; a reading that rises by more than the room within one frame meets it until the next frame. When it is active (hold, or bulk with hold or balance enabled, fresh data, not terminated, not partial or cold, not psu) and the noise assumption (ripple period ≤ about 9 s) are now stated. Docs build passes. |
| 7 | With the limit binding, `ctrlState.mode == CV` sets `batteryFull` and may skip sweeps. | Measured; no code change. Unit 1 in CV on the limit per 2400–16000 s run: default cv-hold-*: 0–0.66 s, except recloud-early at 3.6 s. Load-cycling map cases: up to 49 s, which is the intended binding. Sweep counts change in both directions (e.g. repro 6 → 7, dt8 2 → 7), so no sweep starvation; a skipped periodic sweep is deferred, not dropped. |
| 8 | The new load-drop test accepts 3.553 V, above the ceiling. | Kept, and documented as the residual for a load on the pack side of the cable (`termination.md` limitations, Open risks). |

### Revised code

- `src/mppt.cpp`: `if (!_sweeping) _voutPk = fmaxf(_voutPk, sensors.Vout->med3.get());` in the RT update, before
  the controller table.
- `src/mppt.h`: `volatile float _voutPk`, `takeVoutPk()`.
- `src/main.cpp`: takes the peak in `loopLF` before the vout_max=auto detection and passes it to
  `charger.update()`.
- `src/charger.h`: `update(..., voutPk = NAN)`, where NAN falls back to `vout`. That fallback is used by the unit
  tests and by unit 2 in mppt-sim.
- `src/charger.h` anchor and limit:

      pk = max(_cvPk[0..2]);  _cvVcap = pk + n * max(ref - vcell_high, -30 mV)

  It is set on a new frame and never during a sweep; the history is shifted each call (NAN in a sweep).
- `pinMax()` and `voutCap()` getters.

**Size and race.**
- **Host `sizeof(BatteryCharger)`:** 1512 → 1536 B. Mppt gains one float. xtensa size was not measured.
- **Read-and-reset race:** the RT core writes while the LF core reads and resets. A lost reset only folds one
  window's peak into the next, and that window is excluded from the anchor next call.

### Ripple scenarios (pgx93, base = origin/main)

| scenario | ripple p-p / period | hold entry base / fix [s] | peak base / fix | Ah in base / fix | unit 1 / unit 2 hold current fix [A] | on the limit in CV, fix [s] | result base / fix |
|---|---|---|---|---|---|---|---|
| ripple (pair) | 0 | 210 / 198 | 3.507 / 3.507 | 6.7 / 6.7 | 3.85 / 4.11 | 0.12 | PASS / PASS |
| ripple | 0.4 V / 1.3 s | 198 / 198 | 3.509 / 3.506 | 6.7 / 6.7 | 3.20 / 4.77 | 0 | PASS / PASS |
| ripple | 0.8 V / 1.3 s | 198 / 198 | 3.510 / 3.507 | 6.7 / 6.7 | 3.50 / 4.47 | 0 | PASS / PASS |
| ripple | 1.5 V / 1.3 s | 186 / 186 | 3.506 / 3.506 | 6.7 / 6.7 | 3.29 / 4.68 | 0 | PASS / PASS |
| ripple | 0.8 V / 7 s | 198 / 210 | 3.507 / 3.508 | 6.7 / 6.7 | 3.28 / 4.69 | 0 | PASS / PASS |
| ripple | 1.5 V / 0.3 s | 198 / 198 | 3.512 / 3.512 | 6.7 / 6.7 | 2.92 / 5.05 | 0.02 | PASS / PASS |
| ripple-solo | 0 | 246 / 246 | 3.508 / 3.510 | 6.7 / 6.7 | 7.99 / – | 0.52 | PASS / PASS |
| ripple-solo | 0.4 V / 1.3 s | 246 / 246 | 3.510 / 3.511 | 6.7 / 6.7 | 7.99 / – | 0 | PASS / PASS |
| ripple-solo | 0.8 V / 1.3 s | 246 / 246 | 3.510 / 3.511 | 6.7 / 6.7 | 7.99 / – | 0 | PASS / PASS |
| ripple-solo | 1.5 V / 1.3 s | 246 / 246 | 3.508 / 3.508 | 6.7 / 6.7 | 7.98 / – | 0 | PASS / PASS |
| ripple-solo | 0.8 V / 7 s | 282 / 282 | 3.510 / 3.508 | 6.6 / 6.6 | 7.99 / – | 0 | PASS / PASS |
| ripple-solo | 1.5 V / 0.3 s | 258 / 258 | 3.508 / 3.508 | 6.7 / 6.7 | 7.98 / – | 0 | PASS / PASS |

**Intermediate design rejected.** An anchor taken as the lower of the newest two 3 s windows' peaks failed both 7 s
period cases:
- pair: unit 1 at 0.66 A in the hold, 102 s on the limit;
- solo: 86 s on the limit, 17 s of it below cv_eoc − 5 mV.

The 9 s history fixes both.

**Host test known-bad calibration** (`test_hold_vout_ripple`):
- With the plant passing no peak (NAN, so the limit falls back to the sampled `vout`, as in the first design), 6 of
  6 ripple cases FAIL:
  - 1 unit at 0.8 V: no hold in 3600 s, 714 s on the limit below cv_eoc;
  - 2 units at 0.8 V: the rippled unit at 0.0 A in the hold.
- With the peak, all 8 pass: hold entry unchanged from 0 V, 0 s on the limit below cv_eoc.
- `test_hold_ceiling_near_eoc` fails with a cv_eoc + 10 mV floor (hold after 3011 s against 467 s) and passes with
  cv_eoc + APPROACH_V.

### Load-drop repro and threshold map, revised design

Base = origin/main, fix = revised; pgx93 for every pair.

| set | runs | ceiling latches base → fix | runs above the ceiling base → fix | s above the ceiling, sum base → fix |
|---|---|---|---|---|
| tauP fit, r0 2.1 mΩ (incl. dt, bat_c 245) | 33 | 10 → 0 | 17 → 5 (single 20 ms ticks, 0.02 s each) | 148.7 → 0.1 |
| tauP fit, r0 x0.65 (field) | 26 | 5 → 0 | 10 → 0 | 88.8 → 0 |
| tauP x0.35 (default rebuild plant) | 26 | 13 → 3 | 19 → 10 | 199.3 → 60.3 |
| first design, tauP x0.35, for comparison | 26 | 13 → 0 | 19 → 9 | 199.3 → 47.1 |

- **Repro** (`SIM_PACK_TAU=1 SIM_LOAD=900,30,30,800`, bat_c 280):
  - base 3.558 V, 1.8 s above the ceiling;
  - fix peak 3.556 V for one 20 ms tick, 0.02 s above, held-1-s peak 3.519 V;
  - 0 latches in both.
- **Frame interval** (900 W p30): dt8 and dt12 latch in base (14.2 s each). The fix gives 3.537 V / 3.536 V,
  0 s, no latch. dt 4,12: base 3.573 V with a latch, fix 3.547 V, 0 s.
- **x0.35 plant:** the revised anchor is looser than the first design's trough-biased one by the reading's spread,
  and 3 x0.35 cases latch:

  | case | base | fix |
  |---|---|---|
  | rc w1000 p300 | 10.1 s, latch | 11.3 s, latch |
  | rc w700 p60 | 10.2 s, latch | 1.4 s, latch |
  | rc w800 p60 | 14.2 s, latch | 15.2 s, latch |

  The first design's regression nc w900 p30 (7.2 s) is gone: 3.522 V, 0 s.

### cv-hold-* scenarios, revised design (default plant; pgx93)

| scenario | peak base / fix | termination (first latch) base / fix [s] | latches (ceiling) | hold entry base / fix [s] | back at cv_eoc base / fix [s] | result |
|---|---|---|---|---|---|---|
| day | 3.506 / 3.506 | 8754 / 8898 (+1.6 %) | 2 (0) / 2 (0) | 4915 / 4915 | – | PASS / PASS |
| gap | 3.507 / 3.509 | – | 0 / 0 | 210 / 198 | – | PASS / PASS |
| load | 3.506 / 3.507 | – | 0 / 0 | 210 / 198 | – | PASS / PASS |
| mask | 3.508 / 3.506 | – | 0 / 0 | 1063 / 1063 | – | PASS / PASS |
| offset | 3.507 / 3.507 | – | 0 / 0 | 198 / 210 | – | PASS / PASS |
| pair | 3.507 / 3.507 | – | 0 / 0 | 210 / 198 | – | PASS / PASS |
| pair-lag | 3.512 / 3.508 | – | 0 / 0 | 245 / 234 | – | PASS / PASS |
| pair-phase0 | 3.508 / 3.508 | – | 0 / 0 | 194 / 194 | – | PASS / PASS |
| reboot | 3.506 / 3.507 | – | 0 / 0 | 210 / 198 | – | PASS / PASS |
| reboot-full | 3.509 / 3.511 | 389 / 389 | 3 (0) / 3 (0) | 198 / 198 | – | PASS / PASS |
| reboot-late | 3.509 / 3.508 | 389 / 401 | 3 (0) / 3 (0) | 198 / 210 | – | PASS / PASS |
| recloud | 3.505 / 3.508 | – | 0 / 0 | 117 / 117 | 146 / 138 | PASS / PASS |
| recloud-early | 3.514 / 3.510 | – | 0 / 0 | 138 / 177 | 132 / 134 | PASS / PASS |
| regap | 3.515 / 3.515 | – | 0 / 0 | 117 / 117 | 84 / 84 | PASS / PASS |
| restore-late | 3.398 / 3.398 | 30 / 30 | 1 (0) / 1 (0) | – | – | PASS / PASS |
| restore-race | 3.386 / 3.386 | 12 / 12 | 1 (0) / 1 (0) | – | – | PASS / PASS |

**Field r0 (x0.65).** All 16 pass in both.
- Terminations: day 8874 → 8862 s; reboot-full and reboot-late 401 → 401 s.
- Hold entry: equal or earlier, e.g. 165 → 153 s in every r0 x0.65 map run. recloud-early is 177 → 177 s.

**Approach cost: recloud-early, hold entry 138 → 177 s (+39 s).** The same start appears in var_recloud_tau1 and
var_regap_tau1. The cause:
1. At 38–45 s unit 1's boot-sweep return adds about 19 A of pack current with the cell at 3.46 V.
2. The limit clips that rise (unit 1: 20 → 12 A at 45 s).
3. The approach cut then takes the clipped output current as its reference (7.6 A instead of 12.9 A), so the rest of
   the approach runs at a lower current.

The entry peak is 3.509 V against 3.514 V in base; Ah in at the end is unchanged (4.6). This is the limit working on a
real between-frame pack-current step (a sweep return near the top, like the 11-27 hh:x4/x9 steps). It is still a
slower approach than the review's "a few %" for this one start condition. The day scenario's hold entry is
unchanged and its termination moves by +1.6 %.

**Other var_* scenarios.**
- recloud_dark: base 3.553 V FAIL → fix 3.527 V PASS.
- load_p300: fails the cv_eoc + 15 mV criterion in both, 3.535 → 3.525 V.
- The rest pass in both.

### Other suites, revised design

- **Other mppt-sim scenarios.** All 180 non-cv-hold scenarios (pgx93) give identical output in base and fix apart
  from ssh "Connection reset" lines. wx-calfail exits 1 in both.
- **Host tests** (`host-tests.sh`, final tree, pgx93): 41 PASS, plus 2 XFAIL that were already there:
  adc-stall-parent (a known-bad reference) and bms-cutoff-test. charger-term-test includes the new
  `test_hold_vout_ripple` and `test_hold_ceiling_near_eoc` and the restored asserts.
- **Docs:** `cd website && npm run build` passes in the worktree (node_modules cloned from the main checkout, then
  removed). `doc-polish` was not run.

### Guard checklist, revised design

1. **Unevaluable input.**
   - No RT samples outside a sweep in a window: that window's peak is NAN and `fmaxf` skips it.
   - All three windows NAN: the limit does not re-arm and keeps its last value, or stays off if it never armed
     (origin/main behaviour).
   - A NAN `voutPk` from the caller falls back to `vout`.
   - Stale or NaN cell data: as in section 4. A frame is used only once, in the call that first sees it.
2. **Monotonicity.**
   - The limit is non-increasing in `vcell_high` down to the −30 mV/cell clamp, and non-decreasing in the anchor.
   - A larger ripple raises the anchor, never lowers it.
   - A larger load step inside the newest window cannot raise the limit (excluded).
   - Far tail: a 1.5 V p-p ripple at 0.3 s and 7 s periods passes, and the x0.35 1000 W cases do not latch more than
     base (3 against 13).
3. **Preconditions.**
   - The peak is taken from the same input VoutCTRL enforces (`med3` outside sweeps).
   - `takeVoutPk()` runs every LF call, before the vout_max=auto return, so a pending detection does not pile up
     windows.
   - The mppt-sim unit 1 runs the real `mppt.update()`/`loopLF` path; the host test feeds the crest explicitly.
4. **Known-bad calibration.**
   - Ripple: 6 of 6 fail with the sampled reading, 8 of 8 pass with the peak.
   - Ceiling near cv_eoc: fails with a 10 mV floor (3011 s), passes with APPROACH_V (467 s).
   - Load drop: origin/main 3.571 V FAIL, fix 3.553 V PASS (unchanged).
5. **Fix vs mute.** The anchor change moves the quantity the limit is built from to the one the voltage loop
   enforces. It does not widen a tolerance, and the ripple runs show no binding: 0 s on the limit below cv_eoc in the
   host test, and 0–0.12 s in mppt-sim.

### Open risks, revised design

- **Ripple slower than about 9 s,** or an operating-point offset that moves the reading by more than n·room within
  one frame, can meet the limit until the next frame. The sim covers periods of 0.3, 1.3 and 7 s; the field ripple
  period is not known (telemetry is 5 s).
- **Cell-sample age.** The cell value is assumed to be at most about one LF period older than the call that sees
  it. A larger BMS latency pairs a pre-step cell with a post-step anchor for one frame.
- **Approach after a sweep return near the top** is slower (recloud-early +39 s), because the approach cut takes the
  clipped output current as its reference.
- **x0.35 plant:** 3 latches remain, against 0 with the first design and 13 in base.
- Unchanged from section 5:
  - pack-side load topology (3.553 V in the unit test);
  - the first-tick spike;
  - the pre-existing BMS-cutoff backoffs.
- **Not run:** the xtensa build and size, hardware, and `doc-polish` on `termination.md`.

## 7. Revision 2: ibat-frame prediction (superseded by section 8)

### 7.1 Why the Vout limit was dropped

A second review of the section-6 design found defects that a Vout-based cap cannot avoid. Fab chose to switch
signals.

- **Double count.** A cell frame that arrived after a load step already contained the step. The cap, anchored on the
  Vout peak before the step, then sat 0.2–0.5 V below the bus. One unit delivered 0 A for a whole frame, 4 times in
  the repro.
- **Drift slower than the 9 s history.** With a 1.5 V p-p sawtooth at 25 s or 60 s period on a single unit, the
  cv-hold-ripple-solo scenario failed (272.6 s on the cap, 5.57 vs 6.65 Ah). With a 0.8 V / 25 s sawtooth in the pair,
  unit 1 dropped to 0.56 A.
- **Bulk rate limit.** Near the top the cap also limited fast bulk rises.
- **Blind tests.** The tests did not exercise these cases, had no clamp test, and the restored
  test_hold_cloudy_exit assert was tautological.

The Vout cap and the RT-core peak tracking (mppt.cpp, mppt.h, main.cpp) are removed; those files equal origin/main.

### 7.2 Design

On each BMS current (ibat) frame that follows a cell frame, `_updatePackVoltagePinning` predicts the highest cell:

    v_pred = vcell_high + R_OHM * (ibat - ibat_cell)

If `v_pred > cv_eoc + PRED_V`, the current above that level is `ibat - iAllow` with
`iAllow = ibat_cell + (cv_eoc + PRED_V - vcell_high) / R_OHM`. The output-current limit drops at once to
`min(_cvIlim, iout) - (ibat - iAllow) * share`, `share = min(iout / ibat, 1)`.

- In the hold or an approach, the cut goes through `_cvHoldStep` (`lim = max(min(lim, pLim), IOUT_LIM_FLOOR)`).
- In bulk with the approach possible but no limit yet, it starts the approach limit through the existing cut block,
  with `_cvIbat = min(iAllow, hold target)`.
- **R_OHM = 1.5 mΩ.** Field steps (batmon, 18 ibat steps ≥ 10 A, 11-20..11-29, cell 1–5 s after): median 1.37 mΩ,
  up-steps 1.14, range 0.8–2.3 mΩ. 1.5 sits just above the median, so a typical step is not under-predicted. It
  under-predicts the sim's 2.1 mΩ, so the sim results are conservative for the fix. The existing look-ahead uses the
  same value, now a class constant.
- **PRED_V = 10 mV above cv_eoc.** It does not depend on cv_ceiling, so a ceiling close to cv_eoc changes nothing. The
  prediction never cuts the predicted cell below cv_eoc + 10 mV, so it cannot hold the cell below cv_eoc.
- **Pairing (no double count).** BMS cell and current frames arrive independently. ibat_cell is the ibat frame
  before the cell frame. When the first ibat frame after the cell frame shows a rise and the cell rose by at least
  `R_OHM / 2` times that rise since the previous paired cell frame, the step is taken as already in the cell and
  ibat_cell becomes the frame after. That pair frame never predicts. Frames are ordered by their wall-clock stamps
  (`vcell_high_t`, `ibat_t`, same clock), so arrival order does not matter.
- **Preconditions.** Hold running, or bulk with the approach possible (`apOk`: hold or balance enabled, fresh cell
  and ibat, not terminated, not partial or cold, not discharging). Not during a sweep or in PSU mode. A stale or NaN
  ibat gives no new frame or a NaN `iAllow`, so `ibat > iAllow` is false and nothing loosens: the prediction only
  ever lowers the limit.
- **Size.** 5 members (3 floats, 2 uint32: 20 bytes per charger), 36 added and 9 removed lines in charger.h
  including a 5-line comment. xtensa code size not measured.

A first prototype paired with the larger of the ibat frames before and after the cell frame. That absorbed a step
the cell did not show yet until the next cell frame. The cell-rise check replaced it (test below).

### 7.3 Findings resolved

| finding | resolution |
|---|---|
| 1 double count | no Vout anchor. Each cell frame pairs with one ibat frame; a step between the two counts as in the cell only when the cell shows it. Test `test_hold_step_in_cell_frame` |
| 2 slow drift / ripple | no Vout input; the ripple set (0–1.5 V, 7/25/60 s, solo and pair) matches base exactly in hold entry and Ah |
| 3 bulk rate limit | the prediction acts only above cv_eoc + 10 mV predicted; cv-hold-* and the 180 other scenarios are unchanged |
| 5 test blindness | cloudy-exit and entry asserts restored to origin; new known-bad tests below, each fails on origin/main or a mutation |
| no Vout dependence | the patch reads no Vout value |
| never below cv_eoc | limit only above cv_eoc + 10 mV predicted |
| stale/NaN ibat | no frame, no cut; the cut only lowers the limit |

### 7.4 Results (pgx93, paired, tag cycload; base = origin/main, fix = this patch)

**cv-hold-* (16 defaults).** All PASS in both. Hold entry, first latch, Ah and peaks identical; cv-hold-day
terminates at 8754 s in both. Only change: cv-hold-recloud-early back at cv_eoc 132 → 129 s.

**Ripple set (15).** All PASS in both, hold entry and Ah identical. This includes 1.5 V p-p solo at 25 s and 60 s
(the section-6 failures) and the pair at 0.8 V / 25 s.

**180 other mppt-sim scenarios.** Output identical apart from ssh noise and temp-dir names.

**host-tests (pgx93).** 41/41 PASS.

**Load-drop map** (2 units per run; "runs latched" = runs with a ceiling latch):

| plant | runs | runs latched base → fix | runs above ceiling | s above ceiling (sum) | max 1-s cell peak |
|---|---|---|---|---|---|
| tauP fit (x1) | 33 | 10 → 0 | 17 → 16 | 148.7 → 71.4 | 3.5791 → 3.5791 |
| default x0.35 | 26 | 13 → 2 | 19 → 18 | 199.3 → 137.5 | 3.6071 → 3.5957 |
| r0 x0.65 (field) | 42 | 5 → 0 | 10 → 6 | 88.8 → 14.6 | 3.5752 → 3.5613 |

Selected cases (tauP fit, peak / s at or above the ceiling):

| case | base | fix |
|---|---|---|
| rc w900 p30 (repro) | 3.558 / 1.8 | 3.558 / 1.8 |
| rc w900 p30, cell frames 8 s | 3.581 / 14.2 **L** | 3.556 / 3.8 |
| rc w900 p30, cell frames 12 s | 3.582 / 14.2 **L** | 3.569 / 6.8 |
| rc w900 p300 | 3.571 / 17.5 | 3.571 / 3.5 |
| nc w1000 p300 | 3.580 / 9.6 **L** | 3.586 / 12.3 |
| nc w600 p300 | 3.550 / 0.14 | 3.551 / 0.72 |
| rc w700 p300 | 3.556 / 1.9 | 3.558 / 2.2 |

Other variants: var_recloud_dark 3.553 / 2.2 s → 3.547 / 0 s (still FAIL on its other criterion);
var_load_p300 3.535 → 3.536 (FAIL in both). Noise runs (SIM_IBAT_NOISE): noise_pair_2 and noise_load_2 3.525 →
3.523, noise_rc 3.546 → 3.545 (FAIL in both, as on base); noise_day_2 PASS in both, termination 8838 → 8886 s
(+0.5 %).

**Unit tests (charger-term-test).**

| test | fix | origin/main | mutation |
|---|---|---|---|
| load drop 30 A in the hold, from the next ibat frame | cell ≤ 3.523 V, ibat ≤ 13.0 A: PASS | 3.543 V, 21.6 A: FAIL | – |
| +10 A step in the cell frame (cell +8 mV) | limit 23.4 → 17.9 A: PASS | 17.9 A | pair only with the frame before: 12.0 A, FAIL |
| +15 A step after the cell frame (cell +0 mV) vs in it (+12 mV) | 11.5 vs 15.1 A: PASS | 15.9 vs 15.1: FAIL | larger-of pairing: 15.9 vs 15.1, FAIL |
| ripple 0–1.5 V, 1 and 2 units | hold entry and unit current unchanged: PASS | PASS | – |
| cv_ceiling 3.505 vs 3.55 | entry and latch unchanged: PASS | PASS | – |

The ohmic peak itself (3.571 V in the load-drop test) is the same in both: nothing acts before the next ibat frame.

### 7.5 Guard checklist

1. **Unevaluable input.** No new ibat frame, a NaN ibat, a cell frame without a prior ibat (`_pI` NaN), or stale BMS
   data (`apOk` false outside the hold) give no prediction, which leaves the existing limit in place. The hold's own
   stale handling is unchanged. Not "OK": there is no state that loosens the limit.
2. **Monotonicity.** For a fixed pairing, a larger ibat or cell raises `v_pred` and the excess, so the cut grows. The
   far tail cuts to IOUT_LIM_FLOOR. Not monotone in the cell value at the pair frame: a cell that shows a step moves
   the pairing to the after frame, by design (counting the step once).
3. **Preconditions.** Runs inside `_updatePackVoltagePinning` on the LF tick, with frame stamps on the same clock;
   the unit tests drive real frame timing through `BatState`.
4. **Source of truth.** Uses the BMS frames directly; no cache.
5. **Persistence.** No persisted state; `_pI` etc. reset with the object.
6. **Provenance.** The cut is logged (`cv approach (ibat step)` in bulk; the hold path is silent, as the hold loop).
7. **Known-bad calibration.** Load drop fails on origin/main and passes with the fix; both pairing mutations fail
   the step tests.
8. **Fix vs mute.** The cut lowers the current, which lowers the cell: s above the ceiling and latches drop in all
   three plants.

### 7.6 Residual risks

- **The ohmic peak until the next ibat frame cannot be prevented.** The repro (rc w900 p30) peak is unchanged at
  3.558 V / 1.8 s.
- **Late step detection.** A step between a cell frame and the first ibat frame after it is predicted one ibat frame
  later (the pair frame does not predict). Predicting on the pair frame when the cell did not show the step would
  save one ibat interval; not tried.
- **Resistance mismatch.** True r0 below 1.5 mΩ over-cuts (bounded: never below cv_eoc + 10 mV predicted, and the
  hold loop restores the limit); r0 above it under-cuts. A cell that rose less than R_OHM / 2 per ampere at the pair
  frame keeps the before pairing, which can double-count up to that half.
- **Multi-unit share.** `iout / ibat` is an approximation; with a load on the bus each unit's share is overstated, so
  the pair cuts more than the excess.
- **Default x0.35 plant.** 2 runs still latch (rc w800 p30, rc w1000 p60, both latched on base too); 18 of 26 still touch the ceiling.
- **Some p300 cases** stay longer above the ceiling (nc w1000 p300 9.6 → 12.3 s, but no latch; nc w600 p300 0.14 →
  0.72 s; rc w700 p300 1.9 → 2.2 s).
- **No hardware test.** Simulation and host tests only; xtensa code size not measured.

## 8. Revision 3: separate prediction cap

A third review (artifacts `/tmp/cycrev3`) kept the hold-path prediction and found seven defects in revision 2. All
numbers below: reviewer tools rebuilt against the revision-3 tree on the Mac, compared with the reviewer's base
binaries; sim map and suites on pgx93 (fix11 vs base8, paired).

### 8.1 Design

- **Separate cap.** The cut goes to a new member `_pLim`, applied in `Iout_max()` as `lim = min(lim, _pLim)`. It
  never sets, arms, disarms or replaces `_cvIlim`, `_cvIbat`, the approach band cut or the hold-entry arm. The cut
  block and `_cvHoldStep` are identical to origin/main.
- **Prediction on every ibat frame**, including the frame that pairs with a cell frame.
- **Pairing.** A cell frame pairs with the ibat frame before it. It pairs with the first ibat frame after it instead if
  the cell rose since the previous cell frame by at least `R_OHM * (0.5 * (ibat_before + ibat_after) - ibat_prev)`,
  where `ibat_prev` is the ibat paired with the previous cell frame.
- **Measured rise per ampere.** If the paired ibat is ≥ 4 A (`STEP_A`) above `ibat_prev`, `r = clamp(dV / dI, 1.5,
  4.5 mΩ)` replaces `R_OHM` until the next cell frame.
- **Step bound.** The excess is at most `ibat - ibat_prev`: a cell that is high without a step is left to the hold and
  approach loops.
- **Cut.** `_pLim = min(_pLim, max(min(Iout_max, iout) - x * min(iout / ibat, 1), IOUT_LIM_FLOOR))`, gated by
  `x > 0 && iout > 0 && !sweep && !psu && (cvHold || apOk)`.
- **Relax and clear.** Each new cell frame raises `_pLim` by `max(cv_eoc + PRED_V - vcell, 0) / R_OHM` (10 mV of room
  ≈ 6.7 A). The cap ends in PSU mode, outside hold/approach, or once it is more than 2 A (`HEADROOM_A`) above iout.
- **Cost.** 6 floats + 2 `uint32_t` = 32 bytes per charger; xtensa code size not measured.

Rejected on the way:

- Freezing the hold loop while the cap binds: peaks +58 mV.
- No headroom clamp under the cap (NaN iout into `_cvHoldStep`): wind-up, 3.563 V and a latch.
- Bound from the ibat before the cell frame instead of the previous pairing: a same-tick ibat that arrived before the
  cell frame gave no cut, and r065 rc w700 p60 latched. Mutant M27 now guards this.
- Fixed `R_OHM` with a step bound only: finding-2 case still held at 675 s (mutant M19).

### 8.2 Findings and resolution

| # | Finding | Resolution |
|---|---|---|
| 1 | Bulk pCut set a loose finite `_cvIlim`, disabling the band cut and hold-entry arm. | Prediction moved to `_pLim`; approach/hold state untouched. s5t (60 A, 3.45, +3, x0.7): base 3.5312 V, rev2 3.5574 V, rev3 3.5302 V. s5 grid r0 x0.65 (36 runs): rev2 4 worse (up to +32.8 mV), rev3 0 worse, 5 better, dpeak −8.2..0 mV, hold delay ≤ +12 s, no Ah loss. r0 x1.0 (36 runs): rev3 0 worse, 1 better (−31.5 mV). Test `test_bulk_step_keeps_band_cut`: peak < 3.535 V (origin 3.5312, rev2 3.5574 fails, rev3 3.5302). |
| 2 | Fixed R_OHM harm: bat_c 100, r0 4 mΩ, 34 A load-off in bulk cut to 12.4 A, hold entry 15 → 927 s. | Step bound plus measured rise per ampere (r up to 4.5 mΩ) plus per-cell-frame relax. s4e r0 x1 load 34: hold at 15/12/21/18 s, identical to base; cell before hold 3.510–3.516 V instead of 3.549 V; Ah 8.61–8.64 vs 8.68–8.74 (about −1.4 %). r0 x0.55: equal or better. s4b identical to base. Test `test_bulk_step_high_r`: hold < 60 s (rev3 15 s, rev2 927 s fails). |
| 3 | Double count when the cell rose < R_OHM/2·ΔI. | Kept, bounded by the relax: each cell frame frees its room / R_OHM (a cell 10 mV below cv_eoc + 10 mV frees ≈ 13 A over the 20 mV room). Attack di 20 / rise 14 mV: cut −22.5 A vs −11.0 A on base on the frame; in the unit test the next cell frame relaxes a −14.6 A cut to −8.3 A (mutant M17). Sims: s2 (28 runs) latched 5 → 0, s < eoc − 5 mV 6334 → 3808 s total, 1 run 64 → 95 s; s2low (r0 0.2/0.3, 32 runs) latched 4 → 0, total 7115 → 6021 s, 8 runs worse by up to +134 s, minimum cell not lower. |
| 4 | termination.md overstated "does not hold the cell below cv_eoc". | Rewritten: the cap can hold the cell below cv_eoc (low R, half-shown step), frees ≈ 13 A per cell frame at 10 mV below eoc, the hold/approach limit follows it down, and in simulation 8 of 32 runs at 0.8–1.2 mΩ spent up to about 2 min longer below cv_eoc − 5 mV. Bulk behaviour (cap below the approach's allowance until the relax) described. Overshoot bullet: ≤ 3.525 V from the next current frame, peak unchanged. |
| 5 | Note §3 still showed the dropped design's 3.544 V / 0 s. | Summary replaced; it states the repro is not improved (pgx93 3.558 V / 1.80 s both; reviewer Mac base 3.5567 / 1.64 s, fix 3.5577 / 1.80 s). §3 table annotated; sections 2–7 labelled superseded. |
| 6 | Surviving mutants, missing known-bad tests, stale tests and comment. | Mutation run on rev3 (`/tmp/cycload-exp/mut3`): 21 of 23 killed, including the reviewer's load-bearing ones re-expressed for rev3: M7 (bulk path off), M3 (share 1), M9 (no iAfter), M11 (pairing always now), M13 (pair frame does not predict). Survivors: M24 (no 3·R_OHM cap on r) and M28 (no 4 A minimum step for r), robustness bounds without a test. Known-bad: revision 2 fails 12 checks of the new tests, origin/main fails 7. `test_hold_vout_ripple` and `test_hold_ceiling_near_eoc` dropped (they only guarded the Vout design); Plant ripple removed; stale comment gone. |
| 7 | Share with negative iout and tiny positive ibat went negative. | Cut gated on `iout > 0` (NaN fails the gate) and share `min(iout / ibat, 1)`. `test_bulk_ibat_step_share` covers iout 25, 50, 60, −5, NaN and a sweep (M14, M22, M23 killed). |

### 8.3 Reruns (pgx93, fix11 vs base8)

- **Load-drop map:**

  | set | runs latched | runs above ceiling | s above ceiling | max 1-s peak |
  |---|---|---|---|---|
  | tau1 | 10 → 0 | 17 → 16 | 148.7 → 53.8 | 3.5791 → 3.5736 |
  | x0.35 | 13 → 8 | 19 → 19 | 199.3 → 157.4 | 3.6071 → 3.5930 |
  | r065 | 5 → 0 | 10 → 6 | 88.8 → 10.4 | 3.5752 → 3.5557 |

  Passing runs: tau1 9 → 9, r065 26 → 28.
- **Better:** dt8 14.18 s with a latch → 3.34 s; dt12 14.24 s with a latch → 3.46 s; rc w900 p300 17.5 → 4.2 s;
  noise_rc FAIL → PASS; noise_day unchanged.
- **Worse:** nc t0.35 w1000 p300 1-s peak +7.6 mV (s above the ceiling 14.7 → 8.5); rc t0.35 w1000 p60 22.8 → 31.4 s;
  rc t0.35 w600 p60 12.5 → 17.4 s; rc t1 w1000 p30 0.02 → 1.12 s; nc t1 w900 p30 and r065 rc w700 p30 1-s peak
  +2–5 mV, still below the ceiling.
- **Repro rc t1 w900 p30:** unchanged, 3.558 V / 1.80 s / 1-s 3.555 V.
- **cv-hold-\* (16) and ripple (15):** identical to base, all pass. **180 other scenarios:** 0 diffs.
- **Host tests:** 41/41 pass, including the new `test_bulk_ibat_step_share`, `test_bulk_step_keeps_band_cut`,
  `test_bulk_step_high_r`, and `test_hold_load_drop_capped` (cell ≤ 3.525 V and ibat ≤ 13.0 A from the next ibat
  frame; origin 3.543 V / 21.6 A fails).

### 8.4 Guard checklist

1. **Unevaluable input.** NaN or non-positive iout, sweep, PSU, stale BMS data (apOk false) or no hold: no cut, and
   the cap clears. A NaN ibat makes `x` NaN, so `x > 0` fails. Missing data never loosens the existing limits: the cap
   only lowers the output.
2. **Monotonicity.** For a fixed pairing, a larger ibat raises the excess and the cut; the far tail cuts to
   IOUT_LIM_FLOOR. The step bound caps the excess at the ibat rise, so a high cell without a step is not cut further
   (left to the hold loop, by design). The pairing switch on a cell that already shows the step is a deliberate
   non-monotonicity (count the step once).
3. **Preconditions.** Runs in `_updatePackVoltagePinning` on the LF tick; frame stamps share the wallClock source.
   The tests drive real frame order through `BatState`, including same-tick and ibat-first orders.
4. **Source of truth.** BMS frames and the own iout; no cache, no Vout.
5. **Persistence.** RAM only; the cap clears on leaving hold/approach or when 2 A above iout.
6. **Provenance.** First cut logs `ibat step: vcHigh … ilim …` (warn).
7. **Known-bad calibration.** origin/main fails 7 checks, revision 2 fails 12; s5t and the finding-2 case are tests.
8. **Fix vs mute.** The cap lowers the current, which lowers the cell: latches and seconds above the ceiling drop in
   all three plants. It does not change any tolerance.

### 8.5 Residual risks

- **The ohmic peak until the next ibat frame cannot be prevented.** The repro is not improved (3.558 V / 1.80 s).
- **Over-cut** with a true cell resistance below 1.5 mΩ or a step the cell value shows by less than half: s2low 8 of
  32 runs up to +134 s below cv_eoc − 5 mV; bounded by the per-cell-frame relax.
- **Stacking with a stale or lagged ibat** frame: the step bound limits it to the ibat rise since the previous
  pairing, not to zero.
- **Drag:** under the cap the hold limit follows iout down through the headroom clamp, so after the cap ends the
  current returns at the hold loop's rate.
- **Default x0.35 plant:** 8 runs still latch (13 on base).
- **Slightly worse cases** at p60/p30 listed in 8.3.
- **Multi-unit share** `iout / ibat` overstates each unit's share with a bus load, so a pair cuts more than the excess.
- **M24 / M28** (r upper bound, 4 A minimum step) have no test.
- **No hardware test;** xtensa size not measured; 32 bytes RAM per charger.

## 9. Revision 3.1

A fourth review (`/tmp/cycrev4`) found nothing blocking. Changes:

- **Single cut per cell frame.** The cap was cut again on every fresh ibat frame until the next cell frame: the
  reference `min(Iout_max, iout)` already contained the cap, so the same excess was cut 2–3 times (and more with
  duplicated MQTT frames). A new member `_pX` (excess already cut, reset on each cell frame) makes a later ibat frame
  cut only the growth of the excess. Hold, 15 A step arriving with the cell frame, limit change after the 1st / 3rd
  ibat frame: revision 3 −8.3 / −18.3 A, revision 3.1 −8.3 / −8.3 A (origin/main 0 / 0). Bulk, +40 A at iout 25 A:
  revision 3 20.0 → 10.0 A after three frames, revision 3.1 stays at 20.0 A.
- **Unevaluable bound.** Before the second cell frame `_pI0` is NaN, and `fminf(a, NaN)` dropped the step bound
  (revision 3: bulk +40 A after the first cell frame cut 40 → 20 A). The excess is now NaN, so no cut.
- **`_pLim = lim`.** `lim <= _pLim` always (`Iout_max()` includes `_pLim`, `_pLim >= IOUT_LIM_FLOOR`), so the
  reviewer's M15 (`_pLim = lim`) was an equivalent mutant; the code now uses the plain assignment.
- **Tests.**
  - New: `test_bulk_step_first_cell_frame`, a repeated-frame check in `test_bulk_ibat_step_share`, and in
    `test_hold_step_in_cell_frame` a partial-relax check (fixed iout, cell frame 5 mV below cv_eoc + 10 mV: −8.3 →
    −5.0 A; a full release gives −0.2 A), a PSU-tick release check, a 1.13 mΩ rise check (−4.7 A at R_OHM, −6.2 A
    without the lower clamp) and a same-tick vs between-frames comparison for a 30 mV cell (−10.0 A both; this
    replaces `before.second > in.second − 1`, which base also passed).
  - Mutants (`/tmp/cycload-exp/mut31`): 26 of 29 killed, including the reviewer's M02 (full release), M04 (no reset
    in PSU or outside hold/approach) and M07 (no lower r clamp), plus `_pX` removed and the NaN guard removed.
    Survivors: M24 (r upper clamp), M28 (4 A step minimum) and R15 (equivalent, see above).
  - charger-term-test: revision 3.1 passes; origin/main fails 11 checks, revision 2 21, revision 3 4 (the three
    repeated-frame checks and the first-cell-frame check).
- **Ripple scenarios.** `cv-hold-ripple` and `cv-hold-ripple-solo` (mppt-sim) stay as regression guards from the
  dropped Vout design (sections 2–6); they go in a separate commit.
- **Docs:** termination.md describes the single cut per cell frame, the no-cut start, and that with a remaining bus
  load each unit's share is overstated (two units can cut up to twice the excess).

Reruns (pgx93, fix12 vs fix11 and base8):

- Host tests 41/41 pass.
- 16 cv-hold-* scenarios: identical to revision 3 (and base), all pass.
- Load-drop cases (s above the ceiling, base → rev 3 → rev 3.1): repro rc t1 w900 p30 1.80 → 1.80 → 1.80 (1-s
  3.5549 V); dt8 14.18 L → 3.34 → 3.34; dt12 14.24 L → 3.46 → 3.46; rc t1 w900 p300 17.50 → 4.20 → 4.20; rc t1 w1000
  p30 0.02 → 1.12 → 1.12; rc t0.35 w600 p60 12.48 → 17.38 → 17.38; rc t0.35 w1000 p60 22.76 → 31.38 → 31.52 (latched in
  all three); nc t0.35 w1000 p300 14.72 → 8.52 → 8.52; nc t1 w900 p30 and noise rc 0 s in all; r065 rc w700 p30 0 s,
  r065 rc w700 p60 5.58 → 0 → 0. Only rc t0.35 w1000 p60 (+0.14 s) and noise rc (1-s peak +0.5 mV) moved.
- Memory: 7 floats + 2 `uint32_t` = 36 bytes per charger.
