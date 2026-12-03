*this document is an LLM generated placeholder*

# CV hold: stale pause for every hold (2026-12-02)

## Field evidence

- 2026-12-01 11:56-12:00 UTC: a ~4 min LAN/MQTT outage made the BMS data (highest cell, pack current) stale
  (> 180 s, `VCELL_EXPIRATION_TIME_SEC`) during a plain CV hold. `Li_ChgTerminationCondition::latchStale()` latched
  at once (`_latch()`); the units then floated for the rest of the day unless the `recharge_dod` release fired. Fresh
  data was back 24 s after the latch.
- Only a balance run had the stale pause (`STALE_PAUSE_S` = 600 s, `_staleT`, ec9c04ad).
- Two such outages in ~3.5 days of `bms_age` history (2026-11-30 05:00, 2026-12-01 12:00). An outage early in a hold
  cuts the day's top-up short.

## Design

`latchStale()` no longer branches on `balance`: any CV hold pauses when the cell or ibat data goes stale, resumes on
the next fresh cell frame (with fresh ibat) with the pause taken out of its clock, and latches (not marked full, as before) once stale
`STALE_PAUSE_S` longer. The rest of the pause machinery already existed for balance runs and is unchanged:

| Dependent | Behaviour during a pause | Change |
|---|---|---|
| Output cap (`_updatePackVoltagePinning`) | `nowTerm = termCond \|\| stalePaused()`: stale cells take the fallback glide to `Vbat_fallback` with no `_staleCap` ramp (it needs `!nowTerm`); fresh cells and stale ibat take the terminated float / EOC feedback at `cv_float`. Identical to the old stale latch. | none |
| Hold current limit `_cvIlim` | dropped at the hold exit (as a latch) | none |
| Approach | `apOk` needs `!nowTerm` and fresh data: off | none |
| ibat-step cap `_pLim` | `!(cvHold \|\| apOk)`: INFINITY (off) | none |
| Join limit `_joinIlim` | needs `batDataOk`; off with stale cells | none |
| Partial hold | needs fresh data: off | none |
| Balance accounting | `hold = cvHold \|\| stalePaused` keeps the session; `_balRun` is false while stale (deferral "BMS stale"), so no in-band or session time | none |
| `cvHoldS()` / `cv_hold_max_s` | the clock stops: on resume `_cvHoldTicks` moves forward by the pause length (`now - _staleT`), so `cv_hold_max_s` counts only time in the hold; `cvHoldS()` reports the frozen held time during the pause | changed (review 12-02, below); also for balance runs, whose resume log now reports held time (was wall time) |
| Tail timer | restarts on resume (`_tailOn = false`) | none |
| `chargeHold()` | true (sweeps deferred, authority kept) | none |
| Telemetry `chg` / mode time | was 0 ("charging") during a pause | now 1 (CV hold); `status` prints `CV HOLD paused, BMS stale (...)`. Mode time books a paused plain hold as `cv` (limiter 1 or 3 with chg 1). The dashboard's status parser (`etc/config-tool/dashboard.html`) drops the "paused, BMS stale" detail: cosmetic, not fixed |
| RTC / restore | a pause is not terminated: `termSum` is not set, so a reboot during a pause restarts like a reboot in a hold | none |

Two units: each unit pauses on its own data. With a shared broker outage both pause and both resume; with only one unit
stale, it sits at float (its pin is below the bus, ~0 A) while the other keeps the hold, as with the old latch.

Code size: `charger.h` 13 insertions, 15 deletions; no new members.

## Review fix (2026-12-02): pause time is not hold time

The first version kept the hold clock running through the pause. An independent review showed a resumed hold could
time out and mark the pack full with little real time at cv_eoc: hold 30 s, stale until 300 s into the pause,
`cv_hold_max_s` 600 -> resumed, "cv hold timeout" 107 s later, `lastFullUs` set after ~130 s at cv_eoc (origin/main
latched without the full mark there). Fix: `update()` adds the pause length to `_cvHoldTicks` on resume, `cvHoldS()`
reads `_staleT` as "now" during the pause. Test `test_hold_pause_not_held(600/300)` counts the seconds with
`cvHold()` true and requires a timeout latch only after `cv_hold_max_s - 2` of them: on the first version it fails
(timeout after 299 s at 600, 215 s at 300); with the fix the timeout comes after 611 s and 311 s. The held time
includes the blind seconds before the expiry (the hold still runs then).

## Tests

Host (`test/host-stub/charger-term-test.cpp`), local Mac build, also run on pgx93 in the full suite:

- New `test_hold_stale_pause(60, 200)`: plain hold, BMS frames stop 60 s into the hold for 200 s. Pauses at 178 s,
  pin <= 26.800 V and ibat <= 0 A during the pause, `cvHoldS()` frozen during it (kills the mutant that drops
  `|| _staleT` from `cvHoldS()`), resumes 3 s after the data returns with the held time kept and the pause left out,
  tail latch 3312 s later at 13.4 A, marked full, cell max 3.501 V.
- New `test_hold_stale_pause(60, 900)`: pauses at 178 s, latches at 778 s, not marked full, still terminated at float
  with fresh data.
- Changed to the new behaviour: `test_hold_stale_latches` (pause, `chg` = 1, latch only after 600 s more),
  `test_hold_stale_releases_limit` (paused, limit released), `test_bal_stale_gap(240, false)` (normal hold pauses),
  `test_hold_blind_decay(1, 240)` (the expiry pauses; then resumes from the decayed limit: cell back at cv_eoc after
  376 s, max 3.501 V).
- Balance runs unchanged: the printed results of `test_bal_stale_gap(240/1200)`, `test_bal_stale_resume_log`,
  `test_hold_reentry` and the other balance tests are identical to origin/main.

On origin/main charger.h with the new test file: 14 checks fail (all in the new/changed stale tests: "short gap:
paused, not latched (latched at 178 s)", "short gap: tail latch marks full", "stale cell data pauses the hold",
"normal hold: paused as a balance run (178 s)", "blind 1/240: expiry pauses (latched at 178 s)", ...); with the
change all pass.

ibat-step cap R estimate (`test_bulk_step_rise_estimate`, helper `riseStepLimit`): bulk, iout 30 A, cell 3.465 V
(below the approach band), ibat i0 -> i1 between two cell frames rising by dv, then a step to i2. Expected limit
`30 - max(i2 - i1 - (cv_eoc + 10 mV - 3.465) / r, 0) * min(30 / i2, 1)`:

| Case | r used | limit | mutant result |
|---|---|---|---|
| 5 A step, 3 mOhm/A, i2 35 A | 3 mOhm (in range) | 25.7 A | - |
| 5 A step, 9 mOhm/A, i2 30 A | 4.5 mOhm (clamp) | 25.0 A | no upper clamp: 20.0 A, FAIL |
| 4 A step, 4.5 mOhm/A, i2 29 A | 4.5 mOhm (measured at the threshold) | 25.0 A | - |
| 3 A step, 4.5 mOhm/A, i2 48 A | R_OHM 1.5 mOhm | 26.9 A | `>= STEP_A` -> `> 0`: 14.4 A, FAIL |

Mutants: (1) `fminf(fmaxf(dV/dI, R_OHM), 3 R_OHM)` -> `fmaxf(dV/dI, R_OHM)`: exactly 1 check fails ("rise 9 mOhm/A:
clamped to 4.5 mOhm"); (2) `_pI - _pI0 >= STEP_A` -> `> 0.f`: exactly 1 check fails ("3 A step: R_OHM").

Regression (pgx93, both trees on the same host, `offload hold --tag stalepause -n 4 --host pgx93`):

- `host-tests.sh`: base and new all PASS except the two known XFAILs. One run of `mqtt-service-test` on the new
  tree aborted (`test_retire_during_subscribe`, `MQTT.start() && g_live == 1`); that test does not include the
  charger, and 6/6 reruns of both binaries passed: a timing flake in the threaded test.
- All 21 `cv-hold-*` mppt-sim scenarios PASS on both trees, and their logs are byte-identical apart from the
  littlefs temp path (including `cv-hold-gap`, `cv-hold-regap` (balance pauses) and `cv-hold-day` (its 200 s gap is in
  bulk)).
- New `cv-hold-gap-plain` (no balance run, BMS frames stop 60 s after both units entered the hold, 200 s): both pause,
  both hold again at 474 s (gap end 470 s), both latch on the tail at 749/750 s and are marked full, 1.72 Ah in
  (Mac, first version). After the review fix, pgx93: gap 258..458 s, both back at 464 s, tail latches at 737/738 s,
  marked full, 1.71 Ah in, PASS. After the fix `cv-hold-gap`, `cv-hold-regap` and `cv-hold-day` are still identical
  to origin/main on pgx93, and the full host suite passes there (41 PASS, 2 known XFAIL).
  On origin/main (Mac): FAIL ("no stale pause, no resume within 60 s, no tail latch after the gap"), both latched at
  449/450 s (stale latch), 1.13 Ah in.

## Guard checklist

1. Unevaluable input: stale cells or ibat are the unevaluable case. The pause takes the same output as the stale
   latch did (float fallback, no hold limit, no approach or `_pLim` charging path), so no unevaluable state charges
   above float. Resume needs a fresh cell frame and fresh, warm ibat (`_updateTermination` only calls `update()` then).
   An ibat that never warms up keeps it paused, then latched.
2. Monotonicity: staleness only moves hold -> pause -> latch. A longer gap never returns to a hold without fresh data;
   past 780 s it latches as before (tested at 900 s and 1200 s).
3. Preconditions: `latchStale()` is called from the stale branch of `_updateTermination()` every charger update while
   cells or ibat are stale (unchanged call site); the tests drive it through `BatteryCharger::update()`, the sim through
   the firmware's `mppt.update()`.
4. Source of truth: the pause decision reads only `_cvHold`/`_staleT` and the coarse wall clock; no cached proxy.
5. Persistence: the pause is not persisted (the held time neither). A reboot during a pause boots unterminated with stale data, which caps the
   output at `Vbat_fallback` (stale-glide path, `_staleCap` NaN with no cell value); with fresh data the hold re-enters
   only through the line in the band, with a new clock. A latch after the pause is saved as before (`termSum`).
6. Provenance: the latch after a pause logs "cv hold ended: BMS data stale after N s (paused)" and does not mark full;
   only a tail/timeout/ceiling latch on fresh data marks full.
7. Known-bad calibration: the new host test and `cv-hold-gap-plain` fail on origin/main charger.h (above); the two
   R-estimate checks fail on their mutants.
8. Fix vs mute: the change alters the behaviour (hold resumes), not a log or a flag.

## Residual risks

- Hold time: `cv_hold_max_s` bounds the time held, not the wall time. Each fresh window with one cell frame (and
  fresh ibat) resumes the hold; a pattern of ~700 s stale / ~13 s fresh repeated 10 times gave `cvHoldS()` 7159 s
  in the first version with no timeout (safe: <= 3.1 A per resume, cell 3.501 V). With the fix the held time grows
  only by the fresh windows, so such a pattern can keep a hold open for hours of wall time. Retained MQTT topics
  republished on a reconnect plus a flapping link could produce the same fresh windows. The tail timer restarts on
  each resume.
- Resume below the band: during the pause at float the cell relaxes (3.435 V in `cv-hold-gap-plain`); the resumed
  hold ramps up from the output current. The re-entry overshoot documented for balance pauses (`cv-hold-regap`,
  field 11-25 +21 mV) now applies to plain holds too; it stays below the ceiling in the sims.
- A reboot during a pause re-enters the hold with a fresh clock, as a reboot in a hold does (hold may exceed
  `cv_hold_max_s` in total).
- Only host-tested and simulated; not yet on hardware. The firmware (`cli.cpp` status string) was not built here.
- `chg` now reports 1 during a pause (was 0), also for balance runs; mode time books that time by the limiter as
  for a hold.

## Field check 2026-12-03

Builds: 1444 (ecf98950, rebooted fry 10:30:13, flat 10:34:48) then 1448 (0ebdc464, fry 11:34:35, flat 11:39:11), both
OTA'd by other sessions. Both contain 1431df9b and bdb81214 with identical `src/charge/`; the later charger commits
(pack cap, atomics, `iout_max` rename) do not change the hold here (`Ibat_pack_max=off`, `bat_c=245` from conf).
Tail threshold: 0.05 x 245 Ah = 12.25 A of smoothed BMS pack current, 180 s, with the cell in the band.

- Entry: flat 10:54:58, fry 10:55:00, vcHigh 3.502 > 3.500 @ iBat 38.63 A (ilim flat 21.90 A, fry 18.92 A).
- Hold: max cell 3.502-3.507 V per 5 min; fry 3.512 V after its re-entry. Ceiling 3.550 V never reached
  (sampled at 4-12 s).
- flat: tail termination 11:32:57 (iBat 10.19 A), 38 min. From fry's `dc 0` at 11:25 flat carried the pack alone
  (fry ~0 A until its restart). The 1448 reboot restored the termination at 11:39:25 ("full 388s ago").
- fry: hold interrupted by another session's calibration (`dc 0` 11:25, `mppt` 11:30, `restart` 11:32:56, OTA
  reboot 11:34:35). Re-entered 11:37:49 @ iBat 13.18 A, tail termination 11:41:58 (iBat 9.21 A) after 4 min: by
  design, hold and tail clocks are not kept over a reboot, only a latched termination is.
- First field `ibat step:` cut, fry 11:38:40: vcHigh 3.511 @ iBat 12.36, now 12.36 A, ilim 13.88 A. The two printed
  currents are the current paired with the last cell frame and the current now; the cut is bounded by the rise
  since the previous cell frame (`_pI0`, not printed), so equal printed currents still allow a cut. The BMS current
  rose 11.51 -> 12.36 A between 11:38:33 and 11:38:37. The cut was small (cell 1 mV above the predictor threshold,
  <= 0.67 A at R_OHM 1.5 mOhm). The log line lacks `_pI0`, which makes such a cut hard to read.
- Stale pause not exercised: BMS cell frames at most 12.2 s apart over 10:55-11:42 (median 8.1 s within the active
  holds), ibat at most 12.1 s (median 4.0 s). bdb81214's pause/resume and stale latch stay field-unvalidated.
- No ADC stall, INA timeout, loop-latency or panic lines (10:30-11:45) on fry or flat; boot-time "temperature stale,
  converter held off" only. fry dropped 29 RT log lines at 11:33:16 (ring full, during the OTA), so that window is
  not complete.
- Review: an independent Codex review of the first version corrected the tail threshold (12.25 A, not 14 A), the
  reading of the `ibat step` line, the OTA reboot times and the frame-gap window; no firmware defect found.
