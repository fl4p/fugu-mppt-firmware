*this document is an LLM generated placeholder*

# Wrong-peak and off-MPP loss between global sweeps, fry + flat, 2026-12-01 .. 12-11

Read-only field-data analysis. No device was contacted. Scripts in `wrong-peak-1211/` (`fetch.py`, `analyze.py`,
`report.py`, `report.py x`, `top.py`), cache `/tmp/wp1211` (not kept).

## Data

- InfluxDB `ha_van/mppt`, 1-s means of P, Ui, Uo, min/max `mppt_state`, `cv_lim_idx` count, 06-18 UTC per day.
- InfluxDB `ha_van/sweep`: 169 fry and 174 flat sweep curves (binned P-V, ~0.8 V bins).
- havan console log, fry/flat `mppt:` lines 11-30 23:17 .. 12-11 16:35 (archive `fugu_console.log.2026-11-30_231733`,
  `.2026-12-01_163802`, then `.10` .. current): 252/244 `Start sweep`, 280/155 `scan: P`, 412/477 `scan near`.
- MPPT time = `mppt_state` 4 (forward-filled, it is sent every 20th point) and no `cv_lim_idx` in that second.

Yield (06-18 UTC telemetry): fry 19.25 kWh (16.05 kWh in MPPT time, 58.6 h), flat 26.02 kWh (19.87 kWh, 56.9 h).

## Method

The converter measures its own gap at every sweep and scan; the loss is spread over the interval before it.

Snapshot gap ratio g (1 = on the best known point):

- **Sweep:** g = mpp_P / Pc(V_pre). Pc is the sweep's own curve at the median Vin 12..2 s before `Start sweep`,
  so both numbers come from the same ~6-8 s sweep and a light change between the pre window and the landing
  does not enter. Required: the pre window all MPPT and the 60 s before it ≥ 95 % MPPT. A per-device curve bias
  is divided out: median g at |V_pre − mpp_V| < 1.5 V is 1.0014 (fry) and 1.0128 (flat). The calibration spread
  differs: fry 90th percentile 1.002, flat 1.048. On flat, same-hump gaps below ~5 % are therefore not resolvable
  from the curve.
- **Other hump:** V_pre and mpp_V lie in different segments between the curve's valleys (firmware maxima rule,
  8 % dips), or the path from V_pre towards mpp_V dips 8 % below its running maximum, or |ΔV| > 15 % of mpp_V with
  g > 1.1 (staircase plateaus where P&O does not climb).
- **Scan:** g = max(best candidate probe x, near-probe ratios without `drift`, 1).

An interval A → B (consecutive snapshots of one device) counts when it is ≥ 90 % MPPT time, ≤ 35 min, with no
reboot. Gap power at B = P0_B (g_B − 1). If A was on the right point (a sweep landing, a moving scan, g_A = 1):
estimate = gap × dt / 2 (gap growing linearly from 0), "bound" = gap × dt (a constant-gap scenario, not a true upper bound: it holds only if the gap never exceeded its endpoint value). If A also saw a gap and did not move,
the mean of both gaps times dt.

**Extended onset.** When the sweep at B found a hump that no scan since the previous sweep had probed (within
10 %), the scans in between say nothing about that hump. For those episodes the gap is spread from the previous
sweep instead (it had landed on the global MPP, so gap 0 there). This raised fry from 41.1 to 65.6 Wh (estimate)
and flat from 48.2 to 49.9 Wh. All totals below use it.

Coverage: valid intervals cover fry 46.6 of 58.6 MPPT hours (80 %) and flat 44.3 of 56.9 h (78 %). The rest
lacks a usable snapshot at its end (a sweep with no curve or no clean pre window), runs over 35 min, or spans a
reboot. Its loss is not computed and not extrapolated.

## Totals

| day | fry yield [Wh] | fry loss est (bound) [Wh] | % est (bound) | flat yield [Wh] | flat loss est (bound) [Wh] | % est (bound) |
|---|---|---|---|---|---|---|
| 12-01 | 1019 | 0.3 (0.6) | 0.03 (0.06) | 1541 | 0.2 (0.3) | 0.01 (0.02) |
| 12-02 | 2597 | 2.2 (4.0) | 0.09 (0.15) | 3224 | 20.4 (38.6) | 0.63 (1.20) |
| 12-03 | 1121 | 1.8 (3.4) | 0.16 (0.30) | 1496 | 3.0 (5.9) | 0.20 (0.40) |
| 12-04 | 2858 | 21.4 (42.6) | 0.75 (1.49) | 3717 | 8.5 (16.5) | 0.23 (0.44) |
| 12-05 | 2211 | 3.1 (4.5) | 0.14 (0.20) | 2850 | 3.4 (6.3) | 0.12 (0.22) |
| 12-06 | 1670 | 2.6 (5.1) | 0.15 (0.31) | 2340 | 2.5 (4.2) | 0.11 (0.18) |
| 12-07 | 896 | 14.5 (29.0) | 1.62 (3.23) | 2012 | 3.8 (7.4) | 0.19 (0.37) |
| 12-08 | 1720 | 11.1 (21.9) | 0.64 (1.27) | 2886 | 2.5 (4.3) | 0.09 (0.15) |
| 12-09 | 1775 | 2.0 (4.0) | 0.11 (0.22) | 2132 | 1.8 (3.1) | 0.08 (0.15) |
| 12-10 | 1594 | 5.3 (10.7) | 0.33 (0.67) | 2230 | 1.4 (2.7) | 0.06 (0.12) |
| 12-11 | 1784 | 1.4 (2.7) | 0.08 (0.15) | 1590 | 2.3 (4.2) | 0.15 (0.26) |
| **total** | 19246 | **65.6 (128.3)** | **0.34 (0.67)** | 26018 | **49.9 (93.5)** | **0.19 (0.36)** |

- fry: 6.0 Wh/day on average (bound 11.7), range 0.3-21.4. 41 Wh of the 66 fall in 08:18-09:30 UTC, which is
  2.9 % of the covered energy in that window (1418 Wh). Another 19 Wh fall after 14:30, almost all from 12-04.
  Midday (09:30-14:30): 3.9 Wh of 12.5 kWh.
- flat: 4.5 Wh/day (bound 8.5); 12-02 alone is 20.4 Wh. That day ran before 1f2b4fce (the Iout × slow-Vout P&O
  signal, on flat from 12-03 12:16). 12-04 .. 12-11: 26.3 Wh, i.e. 3.3 Wh/day or 0.13 % of yield. Most of flat's
  post-fix "same hump" share is at or below the curve's calibration spread. Dawn (before 08:18): 11.4 Wh of 231 Wh.
- Top 5 episodes: fry 62 % of its loss (bound 63 %), flat 45 % (bound 47 %).

By mechanism (estimate, bound):

| mechanism | fry | flat |
|---|---|---|
| other hump, scans never probed it (grid/floor gap) | 36.4 (72.8) | 3.2 (6.4) |
| other hump, found and left by a scan move (≤ 1 scan period) | 17.1 (31.8) | 4.6 (9.0) |
| other hump, probed earlier but not yet better (hump grew) | 6.2 (12.4) | 4.1 (8.1) |
| other hump, no scan since the last sweep | 1.3 (2.7) | 0.1 (0.1) |
| same hump, off the MPP (sweep gap) | 1.8 (3.5) | 22.9 (45.4), 17 Wh of it on 12-02 |
| same hump, near probe ratio > 1 (moved or not) | 2.2 (4.3) | 15.0 (24.5) |
| other hump, found by a scan (not moved) | 0.6 (0.9) | not computed |

Scan moves: fry 29 candidate moves and 16 near moves; flat 18 and 57. A scan-move interval has a median of
5.0 min and a median gain of ×1.09 (fry) and ×1.08 (flat).

## Sweep curves

- Two or more maxima of ≥ 30 % of mpp_P on bright curves (mpp_P ≥ 50 W): fry 29 of 107 (27 %), flat 7 of 119
  (6 %). By UTC hour, fry: 08 h 13/15, 09 h 4/21, 10-13 h 0/55, 14 h 4/6, 15 h 5/6, 16 h 3/4. flat: 08 h 4/23,
  16 h 2/8, otherwise 0 (plus one dim 07 h curve).
- Operating point before a bright sweep on another hump than the landed MPP: fry 9 of 70 sweeps with a usable
  pre reading (13 %), every one with a gain > 5 %; flat 4 of 68 (6 %), all > 5 %. On the same hump, a gain > 5 %
  occurred once on fry and twice on flat.
- Bright fry sweeps: g median 1.000, 75th percentile 1.001, 90th 1.11, 95th 2.0. flat: 1.003 / 1.015 / 1.031 / 1.17.

## Worst episodes

Vin and P are 3-min medians; flat's P is the light reference for fry (mostly unshaded).

1. **fry 12-04 15:53-16:23, est 16.8 Wh (bound 33.5).** Afternoon moving shade, firmware 1487 (before 7657c00b).
   The 15:53 sweep landed on 42.2 V (164 W). The 16:04 scan (x1.015 at 55 V, drift) and a 16:05 near move started
   a climb to 72 V. Scans at 16:07 and 16:11 probed only 43 and 54 V (x0.79, x0.86). Meanwhile the low hump moved to
   30.6 V. At 16:23 the sweep found 100.4 W at 30.6 V against 31 W at 72 V (×3.18). Vin 43 42 44 45 46 70 71 72 70
   72 72; P 165 149 157 140 134 83 60 64 45 34 31; flat 299 .. 205 W (clear, declining). The low hump was never
   probed: it lay below the scan floor (1.05 × input floor). The estimate taken from 16:11 alone is 6.9 Wh, the
   earlier hand estimate 10-15 Wh. Mechanism: below the scan grid, MPP walking down. Tracker part: the scan
   floor, changed by 7657c00b (12-06, sim `wx-scan-low`). That change is not field-validated: after 12-06, fry had
   no shaded afternoon in MPPT time (the afternoons were charge-limited).
2. **fry 12-07 08:20-08:47, est 9.1 Wh (bound 18.1).** Morning shade, image ≥ 1489 (with 7657c00b). fry sat on
   the plateau at 61→73 V while P crept 15→26 W. Scans at 08:29, 08:34 and 08:39 probed 41-42 and 51-53 V
   (m = 4, 5 on a share of ~10.9 V). The m = 3 candidate (~31.6 V) was not probed. At 08:47 a sweep found 69.1 W at
   33.9 V (×2.53) and landed there. flat rose 199→299 W (clear). Likely cause, inferred from the probe
   arithmetic (the log gives no skip reason): the m = 3 probe (0.97 · 3 · s ≈ 31.6 V) sat below the scan floor.
   That floor is `max(vf, min(1.05 · vf, _sweepVr · Vout))` (`src/control/mppt.cpp` ~418, `_sweepVr` = EWM Vin / EWM
   Vout at the sweep end, ~2171), so it lies between the input floor and 5 % above it; 31.62 V is the logged limiter
   target, not that value, and the exact floor is unknown. At these 18-25 W scans run as rising-light scans, which
   disable the current-bound pruning (`peak_scan.h` ~263), so the current bound is not an alternative. On 12-10 the floor was 30.7-30.9 V and the 31.7-31.9 V probe did run.
3. **fry 12-08 08:27-08:49, est 9.0 Wh (bound 17.9).** Same geometry. Plateau 63→70 V at 17→27 W. Probes at
   38-41 and 47-51 V; the m = 3 probe at ~30.8 V fell below the scan floor, which is at least the input floor (~30.9 V; the logged
   30.93 V is the limiter target, the exact floor is unknown). The
   08:49 sweep found 78.6 W at 33.9 V (×2.81). flat rose 222→288 W.
4. **flat 12-02 13:02-13:32, est 8.5 Wh (bound 17.0).** Parked 2-4 V below the MPP at ~600 W: Vin 51→49 V
   against mpp_V 53.2 V, ×1.06. Limiter 64 s of 30 min. This is the Vout-sawtooth park, fixed by 1f2b4fce
   (flat 12-03), with the near-move backstop eaf76961 (12-02 17:3x). The same pattern gave 12-02 14:02-14:32
   (4.9 Wh, ×1.04, 52 V vs 55.8 V) and 10:54-11:31 (4.0 Wh, ×1.02).
5. **fry 12-07 08:50-09:00, est 3.4 Wh (bound 6.8).** After landing on 33.9 V the high hump outgrew the low one
   (P 108→145 W at 32-33 V). The 08:50 scan saw nothing better (x0.70). The 08:55 scan `timed out at 31.7V in
   probe`. The 09:00 scan moved (×1.28 to 64 V), and a sweep at 09:01 landed at 71.4 V (202 W). Mechanism: a
   crossover between scans, plus a timed-out scan that waits a full period.
6. **flat 12-07 07:52-08:01, est 2.4 Wh (bound 4.8).** Dawn: plateau 62-66 V at 12-19 W, probes at 39 and 49 V.
   The power-doubled sweep found 54.6 W at 28.8 V (×2.49). flat's dawn low hump at 28.8-31 V near the floor also
   appears on 12-05, 12-06 and 12-11 (0.15-0.4 Wh each).
7. **fry 12-10 08:38-08:45, est 2.2 Wh (bound 4.3).** Same morning geometry. This time the 31.9 V probe ran at
   08:38 (x0.898, ~19 W). The 34 V hump then grew to 66.7 W by the 08:45 sweep (×2.72). The scan due at ~08:43:40
   did not run: below 50 W only a rising-light scan (+15 %) runs, and P went 21.2→23 W.
8. **fry 12-04 08:40-08:49, est 1.1 Wh (bound 2.2)**, counted from the 08:40 probe ("probed, grew"); spread
   from the 08:19 sweep it would be 3.5 Wh (bound 7.0). The 46.4 V hump grew from ~29 W (42.6 V probe at 08:40) to 51.7 W at 08:49 while fry
   held 72 V at 38 W.

## Implications for the tracker

- **Morning shade on fry (12-04, 12-07, 12-08, 12-10, all 08:38-08:49 UTC):** about 21 Wh of fry's 66 in these four episodes (41 Wh in the whole 08:18-09:30 window), ~9 Wh on
  each clear morning. The tracked plateau point does rise (15→27 W over ~25 min), but slower than 15 % per scan
  after the reference raise. The low hump at 33.9 V (≈ 3.1-3.2 shares, above m · s because weaker substrings
  conduct) grows 2.5-3.5× within 6-10 min. The 12-02 note found no morning "with the tracked power flat while
  the lower peak grows"; 12-07, 12-08 and 12-10 come close to that case.
  Parts to change (`src/control/peak_scan.h`):
  - Lower candidate at the floor: probe a candidate below the scan floor at the floor instead of skipping it. The
    eligibility rule (e.g. m · s ≥ floor) and how much it recovers are not established: the floor's exact value on
    12-07/12-08 is unknown (see episode 2), and the 12-08 m = 3 hump estimate (~31.8 V) is close to it. To be
    settled in the sim.
  - Scans below 5 % of `p_max`: F1 from the 12-02 study, a periodic scan counted as rising light while P ≥ the
    reference. It would have added the 08:43-08:44 scans on 12-07 and 12-10.
- **Afternoon shade with the MPP walking below the grid (12-04):** addressed by 7657c00b, not yet field-validated.
- **Crossovers found by a scan move:** 17 Wh on fry and 5 Wh on flat over 11 days, bounded by the 5-min
  `scan_interval`. The 12-02 study judged a shorter scan period break-even. A timed-out scan could be retried after
  60 s like a near-miss: 12-07 08:55 is the one case here; what a retry would recover is not measured (the
  high hump's lead at the retry time is unknown).
- **flat:** the only large item (12-02, 17 Wh) is the park fixed on 12-03. Since then flat loses ~3 Wh/day, below
  what the curve method resolves.
- **Limiter interaction:** no fry lossy interval had a limiter for more than 0.3 % of its time. On flat two
  near-probe intervals had 5-9 % (12-02 16:04, 12-09 09:47, both small), and the 12-02 park intervals had 1-5 %. Intervals need ≥ 90 % MPPT time, but the loss is integrated over the full interval, including the
  limiter, sweep and other non-MPPT seconds in it (up to 10 %); a wrong peak entered during or right after a limiter
  is only seen once tracking resumes.

## Simulation targets

- **fry morning:** 6-substring string, Voc ≈ 78 V, Vout ≈ 26.5 V, input floor ≈ 30.7-31.6 V, share s ≈ 10.6-10.9 V.
  Three substrings start in diffuse light: a plateau with steps at ~48/58/72 V, 20-38 W, tracked at 70-73 V. The
  other substrings brighten to full beam within 6-10 min at ~08:38-08:49 UTC, so the hump at 33.9 V (3.1 shares)
  reaches 67-79 W, while the plateau rises 15→27 W over 25 min and +15 % per scan is not reached. Prior sweep ends
  at the input floor (VinCTRL limit); the scan floor is then `max(vf, min(1.05 vf, Vin/Vout at the sweep end × Vout))`. Curves: `sweep` 12-07 08:47,
  12-08 08:49, 12-10 08:45 (fry).
- **fry afternoon (12-04 15:53-16:23):** 42 V hump 165 W, then the low hump drops to 30.6 V/100 W within 20 min,
  plateau 30-34 W from 38 to 73 V. Scan floor ≈ 1.05 × 1.2 × Vout. Existing sim `wx-scan-low`.
- **flat dawn (12-07 07:52-08:01):** plateau 55-66 V at 11-19 W, hump at 28.8 V rising to 55 W within 9 min.

## Caveats

- The onset of each gap is unknown. The estimate assumes linear growth from the previous good snapshot (or
  sweep); the "bound" is a constant gap at its endpoint value, a scenario rather than an upper bound (an unobserved
  earlier excursion is not excluded). Extended onset (fry 41 → 66 Wh) is model sensitivity, not more measured loss.
  Morning humps grow faster than linearly near the end, so the estimate probably overstates them.
- Bias calibration: the per-device factor is the median over sweeps where Vin was within 1.5 V of the MPP, which
  mixes capture bias with real off-MPP displacement and curvature. Sensitivity: factors from the curve at the
  reported `mpp_V` (1.00072 / 1.00689) give ~66 / 56 Wh; no correction gives ~67 / 66 Wh (fry / flat). flat's total
  depends materially on this calibration.
- Coverage is elapsed interval time: 46.65 / 44.32 h hold ~45.9 / 43.6 h of classified MPPT samples. Excluded
  intervals are not representative: flat 12-02 10:24-10:54 had g = 1.109 but only 88.8 % MPPT.
- 20-22 % of MPPT time is not covered and is not extrapolated. Charge-limited time is excluded, which removed most
  afternoons after 12-06 on fry, so the afternoon shade after 7657c00b is unobserved.
- Sweep curves are binned, filtered on the fly and captured while Vin moves. On flat the same-hump gap has a
  ±3-5 % spread at the MPP (instrument, Vout sensing), so flat's same-hump numbers after 12-03 are an upper bound
  near noise.
- Dim sweeps (mpp_P < 50 W) read 10-50 % high (known low-light capture bias). They add ~0.1-0.4 Wh per dawn here.
  The large fry morning gaps (×2.5-3.2) come from sweeps at 67-79 W, above that range.
- The scan floor value and why a candidate was skipped are not logged. The floor explanation for 12-07/12-08 is
  inferred from the probe voltages and the floor formula; its exact margin is unknown.
- Reviewed 2026-12-11 (independent Codex review): totals and the top 3 episodes reproduce from fresh Influx data
  (fry 65.6 (128.3) Wh, flat 49.9 (93.5) Wh); its corrections (floor signal, bound wording, limiter-time
  integration, calibration sensitivity, the missing mechanism row) are applied above.
- Not counted: P&O dither and threshold loss (~0.5 %, 11-14 study), the cost of sweeps and scans (~0.1-0.2 %),
  and wrong peaks that the tracker left by itself between two snapshots.
- Firmware changed during the window: 1f2b4fce (flat 12-03 12:16, fry with 1473 at 12-03 17:24), 7657c00b
  (1489, 12-06), 3afc334a slow-mode Vin band (1558, 12-08 18:55), images 1628/1629 on 12-10.

## Simulation of the morning case, 2026-12-12

Branch `scan-floor-clamp` (not on main, not on hardware). Sim only: host closed loop `mppt-sim`, all runs on pgx93
via `offload` unless noted (vup for the main-vs-(a) regression). Scripts in `wrong-peak-1211/sim-1212/`.

### Field log lines used for the scenario

From the havan console log (read-only): the dim sweep before each episode stopped on the Vin limiter, `Stop sweep
... mode=CV (lim=0 tgt=31.62 ...)` (12-07 08:20:40), `tgt=30.93` (12-08 08:27:55), `tgt=30.88` (12-10 08:23:51).
The scans' m = 4 probes put the share at s = 10.5-10.85 V (12-07) and 10.26-10.59 V (12-08), so the m = 3 candidate
was 30.7-31.6 V (12-07) and 29.9-30.8 V (12-08), just below the floor. Each episode ended with a scan whose start
Vin had crept up far enough (73.1 V, 71.4 V, 72.3 V) to lift the m = 3 probe over the floor: the scan `ended by sweep
... in probe`, because that probe on the hump doubled the power and started a `power-doubled sweep`. On 12-07 and
12-08 the floor and the m = 3 candidate were 0-1 V apart; the hump itself sat 2.3-3 V above the floor.

### Logging

`scan: floor <V>V, share <s>V, m0 <m0>, m1.. <codes>` at each scan start, one character per m: `+` probed, `o`
own peak, `f` below the floor, `F` probed at the floor (fix a), `v` above 0.95 Voc, `i` current bound. It runs in
`PeakScan::begin()` on the RT core (from `mppt.update()`), once per scan, like the existing `scan: P` line (deferred
formatting). Image +208 bytes; `etc/rt_callgraph.py check` unchanged against `main/rt_reach.baseline` (s3 build of
the main checkout's config with this `src/`).

### Scenarios `wx-morning-shade-a` / `-b`

Six substrings, Voc 73.8/73.9 V at the boot sweep rising to 78.5 V, Vout ~27.0/26.4 V so the Vin floor is 31.66 /
30.96 V (field 31.62 / 30.93). The boot sweep is dim and even (16.6 / 18.3 W MPP at 61 / 59 V) and ends on the Vin
limiter. Diffuse light on all substrings rises ~1.35x until tb1; three substrings brighten to 1.8x the others by
500 s (plateau Vin 60-68 V, field 68-73 V), then beam ramps them to gb between tb0 and tb1 (-a 1110-1590 s, -b
830-1290 s, like 08:39-08:47 and 08:41-08:49): a hump at 33.7-34.0 V of 68.9 / 78.4 W against a plateau of 27-30 W
at ~68 V. A higher Voc share of the beam substrings (0.187 vs 0.146) puts the hump at 3.1-3.2 shares as in the
field; the sim's plant has no other way to place it there. `SIM_MORNING`, `SIM_VBAT` vary it. pv_substrings=6.

Known bad on main (identical harvest to main, checked on 6 shade/scan scenarios; base = main + log line):

```
scan begin t=301.0 s floor 31.7V, share 10.17V, m0 6, m1.. fff++o
scan begin t=929.0 s floor 31.7V, share 10.49V, m0 6, m1.. fff++o
scan begin t=1324.7 s floor 31.7V, share 10.68V, m0 6, m1.. fff++o
wrong peak t=1151.8..1324.7 s: on the 67.3 V peak (25.7 W) while the 33.6 V peak gives 42.0 W, 0.41 Wh lost
wrong peak t=1327.8..1800.0 s: on the 68.4 V peak (27.3 W) while the 34.0 V peak gives 68.9 W, 4.56 Wh lost
```

m = 3 (0.97 x 3 x 10.68 = 31.1 V) is skipped below the 31.7 V floor in every scan; below 50 W no scan runs after
1325 s (no 15 % rise), and the converter stays on the plateau until the periodic sweep at 1800 s. Wrong-peak loss
4.97 Wh (-a) and 9.65 Wh (-b) against the field estimates 9.1 and 9.0 Wh (bound 18). The sim ends its episode by the
periodic sweep, the field by the scan whose m = 3 probe crept over the floor; the sim's plateau Vin stays ~4 V lower
than the field's, so that crossing does not happen there.

### Variants

- base: main + log line.
- a: a lower candidate below the floor is probed at the floor when the floor is below (m + 0.5) s (learn()'s
  window for a maximum of m substrings; only one m can qualify, with probeLow 0.97 and n <= 6 the next candidate's window starts at least 0.32 s above this cutoff). Its
  current bound uses max(probe V, m s).
- F1: the 12-02 patch rebased (a periodic scan below 5 % `p_max` counts as rising light while P >= the reference).
- a+F1.

Default cases (pgx93), harvest of GMPP from 30 s, energy lost vs GMPP, wrong-peak part, scans, energy lost while
scanning:

| case | variant | harvest | lost [Wh] | wrong peak [Wh] | scans (floor probes) | scan loss [Wh] |
|---|---|---|---|---|---|---|
| -a | base | 78.2 % | 5.18 | 4.97 | 4 | 0.077 |
| -a | a | 97.3 % | 0.64 | 0.40 | 5 (3) | 0.123 |
| -a | F1 | 92.1 % | 1.87 | 1.62 | 6 | 0.113 |
| -a | a+F1 | 98.4 % | 0.38 | 0.05 | 7 (4) | 0.140 |
| -b | base | 60.1 % | 9.82 | 9.65 | 3 | 0.055 |
| -b | a | 96.1 % | 0.96 | 0.69 | 5 (3) | 0.154 |
| -b | F1 | 91.2 % | 2.17 | 1.77 | 6 | 0.153 |
| -b | a+F1 | 98.6 % | 0.34 | 0.02 | 6 (3) | 0.152 |

Sensitivity grid: beam timing shifted -300..+300 s in 150 s steps x Vbat +-0.2 V (floor +-0.23 V), 15 cases per
scenario, plus the default case with `SIM_NOISE=fry`; means over the 16 (minimum harvest):

| scenario | base | a | F1 | a+F1 |
|---|---|---|---|---|
| -a harvest | 79.5 % (60.8) | 97.2 % (95.3) | 91.7 % (84.8) | 97.8 % (96.6) |
| -a lost [Wh] | 4.75 | 0.66 | 1.97 | 0.51 |
| -a scans / scan loss [Wh] | 3.9 / 0.074 | 4.8 / 0.116 | 6.1 / 0.114 | 6.6 / 0.132 |
| -b harvest | 72.0 % (53.7) | 97.0 % (94.2) | 87.4 % (78.0) | 97.9 % (96.7) |
| -b lost [Wh] | 6.93 | 0.72 | 3.15 | 0.52 |
| -b scans / scan loss [Wh] | 3.6 / 0.078 | 4.5 / 0.131 | 5.3 / 0.140 | 5.8 / 0.148 |

- (a) recovers 4.1 / 6.2 Wh on average (-a / -b) of the 5-7 Wh per morning, between 1.1 and 9.6 Wh per case; F1 alone helps only when the m = 4 probe happens
  to land on the hump's flank or the scan falls late (its minimum is 78 %). a+F1 adds 0.15-0.2 Wh over (a) on
  average; in 8 of 32 cases (a) alone was 0.2-1.8 points better (the extra F1 scans shift the timing).
- Cost: the floor probe adds ~0.04-0.06 Wh of scanning per morning here (one probe per scan at ~70 % of the
  operating power); F1 adds 1-2 scans.
- No probe at the floor timed out or was aborted by the Vin limiter (0 `timed out`/`aborted` in all 128 runs).

### Cost on strings without a low hump

The default scenario list has few scanning cases (most run without pv_substrings). The same scenarios with
`tracker.conf:pv_substrings=6` on a single-hump plant, main vs a vs a+F1 (pgx93), harvest of GMPP over the run:

| scenario | main | a | a+F1 |
|---|---|---|---|
| wx-cloud | 99.190 % | 99.087 % | 99.087 % |
| wx-dawn | 94.777 % | 94.724 % | 94.724 % |
| wx-low | 96.543 % | 96.682 % | 96.682 % |
| wx-low-slow | 98.731 % | 98.696 % | 98.696 % |
| wx-ramp-fry SIM_P=20 | 99.299 % | 99.137 % | 99.168 % |
| wx-ramp-fry SIM_P=40 | 99.476 % | 99.402 % | 99.266 % |
| wx-ramp-fry SIM_P=70 | 99.375 % | 99.328 % | 99.328 % |

Unchanged: wx-dusk, wx-edge-ramp, wx-mid, wx-shade2, wx-shade3, wx-sun-fry at 20/40/70 W. So on an unshaded
string a floor probe costs 0.05-0.16 points of harvest where it runs (rising light, clouds); F1 adds up to 0.14
points more (ramp 40 W). In Wh this is up to ~0.1 Wh per run: wx-cloud harvests 107.725 -> 107.613 Wh with (a) (-0.112 Wh), of which
the energy lost while scanning rises 0.073 -> 0.129 Wh (+0.056 Wh).

### Regression (full default list, 224 scenarios)

Same host per comparison; exit code, SUMMARY harvest, whole-run harvest (3 decimals) and PASS/FAIL counts compared.

- main vs a (vup): identical except the new `wx-morning-shade-a/-b` (unknown on main; a: 97.1 / 95.6 %, PASS).
- main vs a+F1 (pgx93): identical except `wx-morning-shade-a/-b` (98.4 / 98.6 %, PASS), the new
  `wx-shade-rise-dark` (98.6 %, PASS; F1's scenario from 12-02) and `wx-shade-rise` (whole-run harvest 98.884 ->
  98.912 %, same 98.9 % summary).
- Host tests (pgx93): all pass or expected XFAIL, including tracker-window-test; vfat-test/vfat-core-test did not build
  (the `components/` submodule was not synced to the host, unrelated).
- The scan count in `== SCAN` now counts verdict lines; main counted every `scan:` line (twice per scan), so scan
  counts are not comparable across that change. Harvest numbers are.

Image size (esp32s3, the main checkout's config): log +208 B, (a) +112 B, F1 +80 B.

### Limits

- The plateau Vin (60-68 V) is lower than fry's (68-73 V), and the hump's Voc share is a fit. The field's exit (the
  m = 3 probe creeping over the floor) is not reproduced, so the base loss depends on the periodic sweep (30 min).
- The floor is the sim's Vin limiter at Vout ~27 V; the field's `_sweepVr` term is reproduced only as far as the
  sim's sweep ends like fry's.
- Not run on hardware. The log line makes the field check possible: a morning with `f` at m = 3 and a hump above
  the floor should show `F` and a move instead.

Recommendation: ship (a) with the log line; F1 on top is a small further gain here (+0.6-0.9 points mean, 0.2 Wh)
at the cost of 1-2 more low-power scans per morning and up to 0.14 points on an unshaded ramp; ship it too only if
fry mornings keep showing the 08:44-type skipped scan after (a) is live.
F1 was kept off main (f569e555 on the local branch `scan-floor-clamp`, reverted before landing).

Review 12-12 (Codex): no firmware defect found in the log line or (a); log line behaviour-neutral, `s[7]` fits
n <= 6, no RT float formatting (deferred logger). Corrected here: the per-case range of (a)'s recovery, the Wh
cost on wx-cloud, the candidate spacing bound. Not verified: RT latency and stack high-water of the log line on
hardware.

## Daily morning check, from 2026-12-13

`wrong-peak-1211/daily.py --date D` applies the method above to one morning (06-11 UTC) and adds the 1672
`scan: floor` lines: per device the scans with an `F` probe, the best floor-probe ratio, scans that moved to it, the
other-hump episodes with their mechanism, and a verdict: WRONG-PEAK (other-hump loss ≥ 1 Wh, exit 1), FLOOR-MOVE
(fix acted), NO-TEST (morning did not exercise the fix), UNVERIFIED (no telemetry, sweep curve or scan, exit 2).
With fewer than 3 same-hump sweeps that day the curve bias of this study is used.

Calibration:

| day | fry | flat |
|---|---|---|
| 12-07 (pre-fix) | WRONG-PEAK, 7.2 Wh; 08:39 at 73.8 V vs MPP 33.9 V, never probed | WRONG-PEAK, 1.6 Wh; 07:57 at 65.9 V vs 28.8 V |
| 12-08 (pre-fix) | WRONG-PEAK, 4.0 Wh; 08:44 at 70.7 V vs 33.9 V, never probed | WRONG-PEAK, 1.3 Wh (scan found and moved) |
| 12-13 (1672) | NO-TEST: 18 `F` probes, best ×0.638, 0.1 Wh other hump | NO-TEST: 40 `F` probes, best ×0.868 |
| 12-13 + one injected moving floor scan | FLOOR-MOVE | NO-TEST |

12-13 was cloudy with no low hump: the high plateau was the MPP all morning, sweeps verified within −1/+8/+1 %.
A glob that skipped single-digit log rotations made the first 12-07 run report UNVERIFIED (0 log events), not OK.

## Morning check 2026-12-14

06:00–11:00 UTC, using stored Influx telemetry and sweep curves plus the rotated havan console logs. Both units
logged floor probes with the fix live. Neither logged a move to a floor probe. The `F` mask marks
a candidate admitted at scan start. Fry logged floor ratios for 7 of its 9 admissions and flat for 9
of its 10. Sweeps interrupted the other three scans before their verdicts.

| Date (UTC) | Device | Daily verdict | Floor lines | F admissions | Best F ratio | Floor moves | Estimated other-hump loss |
|---|---|---|---:|---:|---:|---:|---:|
| 2026-12-14 | fry | WRONG-PEAK | 39 | 9 | ×0.856 | 0 | 2.70 Wh |
| 2026-12-14 | flat | NO-TEST | 40 | 10 | ×1.140 | 0 | 0.55 Wh |
| 2026-12-15 | fry | WRONG-PEAK | 30 | 4 | ×0.629 | 0 | 3.78 Wh |
| 2026-12-15 | flat | NO-TEST | 36 | 12 | ×0.699 | 0 | 0.03 Wh |
| 2026-12-24 | fry | NO-TEST | 33 | 4 | ×0.618 | 0 | 0.89 Wh |
| 2026-12-24 | flat | WRONG-PEAK | 41 | 10 | ×0.807 | 0 | 1.92 Wh |
| 2026-12-26 | fry | WRONG-PEAK | 34 | 12 | ×1.328 | 2 | 1.40 Wh |
| 2026-12-26 | flat | NO-TEST | 42 | 7 | ×0.673 | 0 | 0.18 Wh |

**Fry, low hump at 08:38–08:43.** At 08:38:07 the mask was `ffF++o`: m = 3's nominal
probe was 0.97 × 3 × 10.74 = 31.25 V and the limiter floor was 31.3 V. The fix admitted the candidate.
The scan measured ×0.610 at 31.3 V, ×0.758 at 41.7 V and ×0.881 at 52.1 V, with 23.5–24.2 W at 69.8 V.
The scan logged a −2 V near-point move from 69.8 V. Its floor candidate lost.
The next scan started at 08:43:49 with `ff+++o`: m = 3 was nominally at 31.72 V, 0.32 V above the
31.4 V floor. The power-doubled trigger fired 0.376 s after scan start and interrupted it in the probe phase
before any probe verdict.
The 08:43:56 Influx curve (61 points) had its MPP at 35.5 V / 36.6 W versus about 28.3 W at the
pre-sweep 69.4 V, with a dip to 19.3 W in between. The classifier's 10% voltage window labels this a
grid/floor gap because 31.3 V is 11.8% below the later MPP. The curve gives about 34.4 W at that earlier
floor voltage, so the floor was on the productive flank by sweep time. The crossover time remains unknown.
The sweep landed at 35.5 V / 37.5 W without formal verification. At 08:49, the sweep on returning to MPPT
after the daily backflow self-test verified the low hump, landing at 33.6 V / 63.9 W, +1% versus the sweep MPP.
The estimated loss over the 337 s interval was 0.38 Wh assuming the deficit rose linearly from zero to
8.15 W. Holding that endpoint deficit throughout would give 0.76 Wh. Telemetry only measures the operating
point between scans and sweeps.

**Fry, remaining loss.** The daily total also includes 0.13 Wh in a dawn interval without a scan and
2.19 Wh inferred from later scan endpoints. At 08:58:59 and 09:02:09 scans moved toward 43.4 V and
63.5 V as the better operating point shifted upward. At 09:03–09:04 m = 3 and 4 were current-bound
(`ffii+o`). At 09:09–09:10 m = 3 was actually probed at 32.3–32.6 V and gave only ×0.782–0.788.
At 09:12 m = 3 was current-bound, while m = 5 at 54.0 V gave ×0.838. At 09:17 the m = 5 probe reached
×1.106 at 54.2 V and moved fry off 71.0 V. This interval accounts for 1.04 Wh of the estimate. The
09:19 Influx curve showed its MPP at 55.8 V / 274.6 W versus about 239 W at 71 V, and the sweep
verified the landing at +1%. The curve dipped to 215.5 W between the two operating voltages. The
classifier can count a distant sweep MPP or a winning scan candidate without establishing a separate
peak, so the dawn and scan-endpoint losses are estimates under that classification.

**Flat.** At 07:56 the 30.8 V floor probe gave ×0.662. At 08:01:16 another scan scheduled an
m = 3 floor probe at 30.5 V. The power-doubled trigger fired 0.297 s after scan start and interrupted it
in the probe phase with no probe verdict. The sweep landed at 31.2 V without formal verification. The
47-point curve put its MPP at 31.3 V / 23.3 W and its lowest sample at 31.08 V, so it leaves the 30.5 V
target unevaluated. This interval accounts for 0.47 Wh of the estimate. The next sweep at 08:05 was
flagged −41%. For both interrupted scans, the trigger uses internal smoothed power. The stored 1 s
telemetry cannot establish whether the scan contributed to the threshold crossing.
At 08:07 the floor probe gave ×1.140, but the scan selected 54.5 V at ×1.362.

**F1 decision.** Keep the floor fix and hold F1. The 08:38 scan already tried m = 3 with the current
bound cleared for that candidate. F1 could have admitted another scan around 08:43:07, about 42 s
before the sweep, if the power met its reference condition. There is no curve at that time to establish
that it would have caught the growing hump. The larger later fry interval started around 217 W,
above F1's 50 W threshold on fry, and the candidate that eventually won at 54.2 V was already being
probed. Continue the morning checks for a low hump recovered by a floor probe or a repeatable timing miss.

**2026-12-15, fry.** The 08:21 and 08:27 floor probes at 31.0 V gave ×0.629 and ×0.617.
Sweeps interrupted the other two `ffF++o` scans (08:16 and 08:32). At 08:42:52 a power-doubled
sweep interrupted `ff+++o` in probe. Its curve still favored 71.0 V / 29.5 W, with about 22 W
at 33.2 V. The next scan at 08:48:29 used the same mask and moved from 72.1 V to the ordinary
m = 3 probe at 33.2 V (×1.205), 2.2 V above the floor. Telemetry at 08:48:35 showed 33.4 V /
40.8 W. The 08:53 sweep landed at 33.4 V / 45.7 W against a curve MPP of 33.9 V / 45.6 W
without a formal verification line. Estimated loss before the move was 0.33 Wh.

**F1 timing, checked in independent review.** The sweep reset the 300 s timer around 08:42:53.
At 08:47:53, 36 s before the actual scan, telemetry showed 33.04 W. That exceeds the likely
29.5 W reference and falls below the usual 1.15 × 29.5 ≈ 33.9 W rising-light threshold.
F1 likely would have admitted a scan then. The filtered reference was unlogged and no curve
shows whether the low hump already led at that instant.

The two largest estimates (1.23 Wh each) came from changes between scans above fry’s 50 W
F1 threshold. The 09:00 sweep verified 46.5 V / 92 W (+1%). At 09:05 `ff+o++` moved from
44.8 V to 68.0 V (×1.267). At 09:14 `ffii+o` excluded m = 3 and 4 on current but tested
m = 5 at 55.5 V (×0.847). At 09:19 `ff+++o` moved from 71.8 V to 56.0 V (×1.121).
The 09:30 sweep verified 55.3 V / 288 W (rounded 0% deviation). The remaining estimates
were 0.16 Wh at dawn without a scan and 0.35 and 0.49 Wh for moves to 45.2 V at 08:58
and 68.1 V at 09:35. Totals use unrounded intervals. Scan endpoints do not establish how
long a second peak led. Keep the floor fix and hold F1. No floor probe won on either device.

**Flat, 2026-12-24 (UTC).** From 07:56 to 08:06 (estimated 1.07 Wh), the winning peak
changed. The 07:56 sweep found 57.4 V / 8.0 W and landed at 58.0 V / 7.9 W. The daily
script counts completed scans, so its “no scan” misses two starts. At 08:01:19
`ffF++o` admitted m = 3 at 30.2 V but timed out after 30 s in the near probes.
At 08:06:19 the same mask admitted 30.3 V. A power-doubled sweep started 0.31 s
later and interrupted the scan. Neither scan reported a floor ratio. The Influx curve
shows about 24 W near 30.3 V against 13 W near 63.5 V. The sweep found 31.9 V / 24.9 W
and landed at 31.5 V / 25.5 W. The 08:09 sweep was flagged for changing light (−40%).

From 08:12 to 08:17 (estimated 0.84 Wh), the better peak shifted higher. At 08:12
`ffo+++` tested 48.8 V at ×0.623. Telemetry stayed near 29 V until 08:16.
At 08:17 `ffFo++` moved from 37.5 V to the winning 48.1 V probe (×1.234).
The floor probe gave ×0.807 and 57.7 V gave ×0.876. The 08:24 sweep verified
61.3 V / 172.4 W (rounded 0% deviation). Neither interval establishes when the
other peak took the lead. Totals use unrounded estimates.

Keep the floor fix and hold F1. The floor admission worked, but neither unit moved
to a floor probe. F1 would not resolve the timeout or sweep interruption at the
existing five-minute scan opportunities. The later move came from a higher probe.

**2026-12-26, fry moved to the floor twice.** Both winning scans logged `ffF++o`.
At 09:02 the 32.2 V probe gave ×0.724. At 09:05:05 the nominal m = 3 probe
(32.04 V) was still below the floor. The clamped probe won at ×1.159 against
×0.999 and ×0.877. The nearby probes flagged reference drift (25.2→24.4 W),
then the scan reference rose to 25.1 W. The reversal time is uncertain.
Fry left 70.1 V and tracked near 34.4 V after an estimated
0.10 Wh loss. The next sweep did not confirm the low peak. At 09:07:28 the curve
gave 33.1 W at 34.2 V versus an MPP of 38.0 W at 57.6 V. Fry landed at 56.8 V
(38.4 W). The estimate adds 0.09 Wh for the reverse shift.

The 09:11 sweep measured an MPP of 72.9 V / 72.2 W and verified the landing
at 71.3 V / 71.9 W. At 09:16:42 `ffiiio`
excluded m = 3–5 on the current bound. Only the nearby probes ran (69.1 V ±2 V,
×0.997 and ×1.001, reference 78.2→78.3 W). Five minutes later, at 09:21:42,
m = 3 targeted 30.79 V before clamping. The 31.9 V probe won at ×1.328 from
68.9 V / 87.1 W, versus ×0.921 and ×0.876. Telemetry settled near 32.5 V
and 118 W. The next sweep verified the low peak at 09:41:53 (29.7 V, 209.2 W,
rounded 0% deviation). Its curve reported a 208.9 W MPP and 165.8 W at 57.3 V.

The five minutes before the second move account for an estimated 1.21 Wh.
No curve establishes when the low peak took the lead or whether it would have
won at 09:16. Keep the floor fix and hold F1. The main interval was above
fry’s 50 W threshold, and the two earlier intervals each ended before another
300 s periodic scan was due. Investigate the current bound if this recurs.
