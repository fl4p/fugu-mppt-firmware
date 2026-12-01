*this document is an LLM generated placeholder*

# DCM/CCM limit cycle at the CV hold (unit 1, cv-hold-pair; fry 2026-11-25)

Sim only, no device commands. Worktree `/tmp/lcyc-wt` (origin/main 76800677), patch `/tmp/lcyc-fix.patch`,
logs `/tmp/lcyc/` (`rr/` = pgx93 runs, `runs/` = Mac exploration). All before/after tables come from pgx93 only.

## Mechanism

Two parts. The first is a plant step, the second a limiter gain that turned the step into a cycle.

1. **HS turn-on delay from the gate driver.** The CCM LS window was `pwmMax - D - 1`, a 1-count (6 ns) gap
   before the next HS edge. The board plant (UCC21330B, RDT 20k: 185 ns = 30 counts) delays the HS by the
   missing part of its dead time. While the LS fades into the last 30 counts, the effective duty falls by
   up to ~28 counts. When the LS is cut (DCM decision, `Set pwmLS`), the delay vanishes and the effective
   duty jumps back. Near Voc (Vin 79 V, steep PV curve) that is a current step at constant command:
   sim (pre-f0ebdf43, phase 0.3) D=1431, LS 2658/2672 (gap 94 ns): Iout 2.98 -> 5.66 A and Vin -0.47 V
   in one tick. The step sits at the CCM/DCM boundary (dI/2 = 3.0 A), because that is where the DCM
   decision toggles the LS window.
2. **Limiter gain normalised to Iout_max** (fixed on main by f0ebdf43, 11-27 17:00, not yet on fry/flat:
   fry runs 50bd2d9e). The error `1 - I/Iout_max` made the gain 8.7x the 40 A gain at a 4.6 A limit. The
   Kd term on a 2.7 A step gave cv ~ -230, a 74-count cut in 3 ticks (1431 -> 1357), into DCM at 2.4 A.
   The plant gain there is ~0.01 A/count, against ~0.15 A/count in CCM.
3. **P&O re-climb.** This is correct behaviour on the right side of the MPP. After a real limit, the
   hand-back sets the direction up. dP/dD > 0 near Voc, so P&O climbs at ~50 counts/s (~1.5 s) back to the
   step, which gives the ~1.6-1.9 s period. P&O is reset on every limited tick, so it is held during the
   limit. In the field it also climbs 12 counts *into* the sag (I 4.1 -> 3.0 A, Vin rising), because the
   1 s post-hand-back settle window ignores dP < 0 while Vin moves against the direction.

## Field, fry 2026-11-25 12:30-12:55 UTC (InfluxDB mppt, 20 ms)

The data show the same mechanism. There were 471 cuts of >= 25 counts in 0.2 s: period median 1.66 s
(p10 1.30, p90 2.67), depth median 29 counts (p90 41). Per-minute I sd was 0.43-0.57 A while cycling and
0.09-0.12 A in the quiet minutes (12:42-12:47). One cycle at 12:33:01.1:

- Limited at 4.15 A, D 1485, LS 2560-2591/2617.
- After the release, D climbs to 1497 while LS reaches 2601/2606 (gap 5+1 counts = 31 ns): I falls
  4.06 -> 2.99 A and Ui rises 76.8 -> 77.3 V.
- Then the step: 4.29 A, Ui -0.83 V. The cut goes to 1453 (44 counts) into DCM (2.71 A,
  LS 2477/2501, pwm_dcm=1), and the duty climbs again.

This differs from the sim in two ways. The cut is smaller (29 vs 74 counts), and the sag shows as a
reversed P(D) before the step (the LS fades in faster relative to the D step on fry). More fry episodes
with 5 min I sd > 0.3 A at 2-6 A and Vin 63-79 V occurred on 11-22..11-27 (64 windows).

## Residual on main (f0ebdf43 in, no LS margin)

With fry's live `rect_offset_ns=-1312`, phase 0.3, the cut is gone, but the HS-delay sag-and-step
remains: limited at 4.1 A, LS fades 2625 -> 2654/2682, I sags to 3.17 A, P&O adds +5 counts, the DCM
flag cuts LS to 2430, I steps to 4.2 A. Period ~1.7-2.2 s, 1 A dips, 3-10 dips/min. The CV band still
passes.

## Fix (patch)

`src/converter/buck.h` `computePwmRectMax()`, CCM branch: `pwmRectMax = max(0, pwmMax - D - 1 - pwmMax/128)`.
This is a 32-count (200 ns) gap at 4103 counts, so the LS never enters the driver's dead time. No new
state and no heap use; one subtract. The existing `max(pwmRectMin, .)` clamp is unchanged.
Also changed: the `dcd-hv-*` precondition compares with `getRectOnPwmMax()` (it hard-coded the
complementary window), and the diode-emulation.md CCM row.

The margin alone does not fix the old-gain cycle: "oldfix" = pre-f0ebdf43 + margin is worse, with
2 FAILs. Both parts are needed, and main already has the first.

Config alternative on MCPWM boards, no code: `board.conf pwm_deadtime_lh_ns=200` reserves the same gap
(the vconv sim driver does not model it, so it is untested here).

## Results (pgx93, 3600 s cv-hold-pair, window 600-3600 s)

Ripple = rms of Iout ewm about 2 s block means. Dips = events > 0.4 A below the block mean. R- = fry's
`rect_offset_ns=-1312`. Phases shift ibat by +1/+2/+3 s, PV by ±7 %.

| case | old (pre-f0eb) band, ripple, dips/min | main band, ripple, dips/min | main+patch band, ripple, dips/min |
|---|---|---|---|
| default | 3.498..3.502, 0.023, 0 | 3.498..3.509, 0.050, 3.3 | 3.497..3.502, 0.042, 0 |
| ibat +3 s | 3.492..3.508, 0.257, 23 (13 cuts/min) | 3.498..3.501, 0.046, 0 | 3.498..3.501, 0.051, 0.1 |
| PV -7 % | 3.494..3.505, 0.132, 19 | 3.498..3.503, 0.053, 4.5 | 3.498..3.501, 0.047, 0.1 |
| PV +7 % | 3.498..3.506, 0.106, 2.5 | 3.497..3.505, 0.055, 6.2 | 3.498..3.502, 0.051, 0 |
| R- default | 3.498..3.504, 0.003, 0 | 3.496..3.503, 0.063, 9.5 | 3.498..3.501, 0.025, 0 |
| R- ibat +3 s | 3.496..3.509, 0.224, 17 | 3.497..3.507, 0.059, 3.1 | 3.498..3.501, 0.046, 0 |

ibat +1/+2 s (unit 1 at 0.3-1.4 A, DCM) is quiet in every variant. Across all 12 perturbed runs,
main+patch stays within 3.497..3.502 V.

Default list (191 scenarios, base = main vs main+patch):

- 190 have the same verdict.
- wx-calfail changes FAIL (harvest 96.5 %, at its 96.5 % bound) -> PASS (96.8 %).
- Energy in the 49 wx scenarios with a PV-energy line: mean +0.04 %, worst -0.17 % (wx-sweep-rise-n1).
- wx-sun-fry/flat at 700 W and at 70 W: +-0.01 %. wx-ramp-fry: -0.1 %. wx-mp-ccm: +0.2 %.

cv-hold-* scenarios:

| scenario | main | main+patch |
|---|---|---|
| cv-hold-pair band | 3.498..3.509 | 3.497..3.502 |
| cv-hold-regap re-entry peak | +7.4 mV | +7.4 mV |
| cv-hold-recloud re-entry peak | +2.6 mV | +1.7 mV |
| cv-hold-recloud-early re-entry peak | +13.0 mV | +6.4 mV |
| cv-hold-recloud-early entry peak (not checked by the test) | 3.506 | 3.514 |

All other cv-hold-* scenarios pass in both. Host tests: 38 PASS, 1 existing XFAIL (bms-cutoff-test).
The ESP-IDF target build was not run.

## Risks

- Boards without an external LS->HS dead time get 200 ns of body-diode conduction per CCM period:
  ~0.7 V x I x 0.78 % (0.16 W at 30 A).
- Any code that assumes the CCM LS window equals the complementary window: only the dcd-hv check was
  found.
- The 1/128 margin is a period fraction (390 ns at 20 kHz).
- The vconv driver has no LH reservation, so a board that also sets `pwm_deadtime_lh_ns` gets both
  margins (harmless).

## Hardware validation on fry (not done)

1. Image: main (>= f0ebdf43) + patch, via `etc/fleet-build.sh` and `ota_mqtt.py -n` first.
   A/B option: main only for one hold day, then the patch. The config-only check
   `pwm_deadtime_lh_ns=200` on the main image tests the margin alone.
2. Condition: CV hold (`chg` 1/2) with a hold limit of 3-5 A and Vin within ~3 V of Voc (75-78 V), I near
   dI/2 ~3 A. This happens on clear late mornings with the pack at cv_eoc, as on 11-25 12:30-12:55 and
   11-23 11:00.
3. Log: binary telemetry at 20 ms (I, Ui, Uo, pwm_duty, pwm_ls_duty, pwm_ls_max, pwm_dcm, cv_lim_idx, chg,
   vcell), batmon ibat frames, and the console (`Set pwmLS`, `Limiting!`, ADC errors). Analyse with
   `/tmp/lcyc/bin/field.py`.
4. Pass criteria over >= 20 min in that condition:
   - cuts of >= 25 counts in 0.2 s < 1/min (was 29-37/min);
   - per-minute I sd < 0.15 A (was 0.43-0.57);
   - no Vin step > 0.4 V at constant duty;
   - CCM gap `4103 - D - LS` >= 32 counts;
   - BMS ibat frame sd < 0.2 A (was 0.56);
   - cell within cv_eoc +-10 mV;
   - no protection trip and no ADC error;
   - MPPT P at comparable light unchanged within noise.

## Field check 2026-11-29 (image 1278, main without the margin patch)

- CV hold 11:15-11:35 UTC on both units at 15-20 A, then termination to float (chg 5). Peak cell 3.512 V.
  The 3-5 A hold condition did not occur (current fell straight through it to termination).
- Hold window (30 min, 20 ms telemetry, `field.py`): fry 8 cuts, flat 9 cuts of >= 25 counts, i.e. < 0.3/min
  (was 29-37/min before f0ebdf43); most are the termination step itself.
- Float 13:00-15:30: flat sat at 2-5 A for 43 min (Vin 60-69 V, not near Voc): 6 cuts in 2.5 h, per-minute
  I sd median 0.02 A (p90 0.20). fry at 0-1 A with Vin near Voc: 14 cuts, all at < 0.3 A.
- BMS frame spacing (havan MQTT capture 10:40-16:47): cell max median 8.1 s, max 12.2 s; ibat 4.05 s,
  max 12.4 s; no gap > 20 s, so the sparse-frame case (known issue 3) did not occur.
- No ADC/INA/latency errors; the only `backoff` lines are boot-time `sweep-no-mpp` after OTA reboots
  10:25-10:50.
- Verdict: no residual limit cycle seen; the margin patch stays parked until a 3-5 A hold near Voc is logged.

## Field check 2026-12-01 (image 1357, main without the margin patch)

- CV hold 11:12:43-12:00:21 UTC on both units; BMS cell median 3.501 V, steady 3.502-3.505 V.
- fry sat in the target condition for 14 min (11:39-11:54): hold current 2.5-5.5 A, Vin 74.7-76.0 V (near Voc),
  CCM/DCM transitions logged at I ~3.1 A = dI/2. In that window: 1 cut of >= 25 counts, per-minute I sd median
  0.075 A (max 0.173), no Vin step > 0.4 V at constant duty. Whole hold: 3 cuts per unit (0.06/min), per-minute
  I sd median 0.09 A.
- BMS ibat frame-to-frame sd 0.30 A; cell frames median 4.1 s.
- No ADC/INA/latency errors.
- Verdict: the residual limit cycle does not appear in the boundary condition either. The margin patch is not
  needed; closed.
