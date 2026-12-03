*this document is an LLM generated placeholder*

# Partial peak scan: substring share and probe placement (2026-11-24)

Simulator only, no device contact. Worktree branch `worktree-agent-a925f52b7b4e70cac` on main 10637be2.

## Question

`PeakScan::update()` estimates one substring's voltage as `sh = 0.5 (Vin/m0 + vs0)` (`vs0 = kVmp Voc / n`,
`m0 = round(Vin / vs0)`) and probes each candidate at `0.97 m sh`. A docs model (fig_pv: 6 substrings, 2 at 40 %)
put the m = 4 probe from the m0 = n maximum 6 % above its target, reading about 3 % low; a probe must beat the
reference by 3 %. How far do probes land from their maxima across shading cases, what does it cost in moves and
harvest, and does a change help? Candidates: A (vs0 alone when m0 = n), B (lower 0.97 to 0.94 / 0.92), C (weight
0.25/0.75 towards vs0), plus others found on the way.

## Result

* The docs-model premise does not hold on the exact series-string plant. From the high-voltage maximum (m0 = n) the
  probe for a better lower maximum lands at a median +2.5 % (worst +8 %; read 0.95..1.0 of the true gain), because
  the lower maximum also sits above its m unshaded shares (strong substrings carry the weak current there too).
  A, B and C pull those probes low and lose hits.
* The real placement error is in the other direction: probes **above** the operating point (m > m0) land
  6-11 % **below** their maximum and read 5-10 % low. A maximum above ours always includes substrings weaker than
  any at the operating point; that lifts it above m shares, and below it the power falls about in proportion to the
  voltage (the weak substring limits the current), so a -10 % placement reads -10 %. Upward moves with a gain below
  about 10 % were missed until the next global sweep (wrong-peak 1360-1470 s of 1800 s in l1, l2, l4, l5).
* **Round 4 (below): the LS hold is in the firmware.** `PeakScan::update(..., hold)` restarts the settle time while
  `SynchronousConverter::lsFading()` (sync rect on, not forced PWM); 1.015 gains +0.68 points over the 28 cells
  (origin/main +0.48), every result line identical to the round 3 patch.
* **Round 3 (below, current firmware):** the 1.015 gain shrank from +0.71 to +0.48 points because ac7f3ffa drops the
  LS to its minimum during the scan's travel to probes above the operating point; those probes read ~0.8 % low.
  Holding the probe measurement until the LS fade-in is done restores +0.68 (sim experiment, not in firmware).
* **Superseded by round 2 (below): the firmware uses 1.015, not 1.03.** A review found 1.03 overshoots higher
  maxima after heating; round 2 re-ran everything with fixed tooling and picked 1.015.
* First round, adopted then (D6): probes above m0 at `1.03 m sh`, below m0 unchanged at `0.97 m sh`, share unchanged. Closed loop:
  +5.3 points harvest in l2/l4/l5, +2.0..+3.5 in l1/l3/l1d, +1.2 in l2k, no cell worse than -0.06 (a6, extra
  near-miss rescans), mean over 24 cells +1.04 points. A, B94, C75 lose -0.19..-0.34 points on average, up to
  -6.7 points in single runs (a5, a6, shade-walk), because a smaller share also shrinks the current bound
  `m sh iEnv` that decides whether a lower maximum is probed at all ("G not probed").

## Setup

* Plant: the sim's exact series string (`setPvExact`), fry6 geometry (2 modules x 3 substrings, bypass diode
  0.45 V, Voc 80 V, module Vmpp/Voc `k` 0.86 unless SIM_K), board plants `SIM_RING=fry|flat` with their measured
  sensor noise `SIM_NOISE=fry|flat`, offsets 0, 13, 29, 41, 57 s: 10 paired realisations per cell and variant.
* `pv_substrings=6` in tracker.conf for every run (scans need n).
* Host: **vup.fabi.me** for every closed-loop run (pgx93 was fully booked at the start; no mixing). Static check
  on the Mac (deterministic, no noise).
* Harvest: the TRACKER line (plant PV energy / reachable GMPP energy over the run, 2 decimals).
* Per-scan diagnostics (new `== PROBE` line): the plant's maxima at the scan start, each probe's basin, its offset
  from that basin's maximum and its static power ratio to the operating maximum; outcome ok (no move, gain <= 3 %),
  HIT (moved to the global), MISS-place (stayed, the best probe in the global basin read <= 3 % static: placement),
  MISS-noise (stayed though the static read was > 3 %), WRONG / PARTIAL (moved to a worse / better-but-not-global
  maximum), light (light-change abort).

### Variants

The study ran every variant closed loop through `SIM_SCAN_*` knobs in the sim stubs (share weight `W`/`WN`/`WHI`,
`m = n` probe `HI`/`HIVS`). When D6 landed, the firmware kept only the two probe factors as overridable statics
(`PeakScan::probeLow`/`probeHigh`), set by `SIM_SCAN_LOW` / `SIM_SCAN_UP` in `mppt-sim.cpp`; the share and `HI`
knobs were dropped, so A, A2, C75, r0, vs and D1-D4 now reproduce in `scan-static` only (it computes every variant
itself).

| Name | Rule | Env (closed loop, sim default is D6) |
|---|---|---|
| base | `sh` = mean, all probes `0.97 m sh` (firmware before this change) | `SIM_SCAN_UP=0.97` |
| A | `sh = vs0` when m0 = n | static only now |
| A2 | `sh = vs0` when Vin/m0 > vs0 | static only |
| B94 / B92 | all probes at 0.94 / 0.92 (B92 static only) | `SIM_SCAN_LOW=0.94 SIM_SCAN_UP=0.94` |
| C75 | `sh = 0.25 Vin/m0 + 0.75 vs0` | static only now |
| r0 / vs | `sh = Vin/m0` / `sh = vs0` | static only |
| D1 / D2 / D4 | m = n probe at `n vs0` / `n sh` / `1.03 n sh` | static only now |
| **D6** | probes with m > m0 at `1.03 m sh`, below at `0.97 m sh` | default |

### Scenario matrix (`wx-shade-gen`, 1800 s, 300 W clear-sky string)

`SIM_SHADE=k,s,mode[,k2,s0]`: the last k substrings at s, k2 more at (1+s)/2; `a` = shade comes in over
120..420 s after an unshaded boot sweep (operating point stays on the high-voltage maximum, m0 = n), `r` = ramps
from s0 to s (boot sweep shaded, operating point on a lower maximum, m0 < n), `l` = lifts to 1.

| Cell | Shade | Start | Final global vs operating maximum (static) |
|---|---|---|---|
| a1 | 1 at 0.70, a | m0 = 6 | lower max +6 % |
| a2 | 1 at 0.62, a | m0 = 6 | +18 % |
| a3 | 2 at 0.55, a | m0 = 6 | +8 % |
| a4 | 2 at 0.40, a (docs figure case) | m0 = 6 | +47 % |
| a5 | 3 at 0.40, a | m0 = 6 | +11 % (m = 3) |
| a6 | 2 at 0.45 + 1 at 0.725, a | m0 = 6 | +4.6 % (m = 4 with a weak substring) |
| l1 | 1: 0.60 -> 0.80 | m0 = 5 | full string +6 % |
| l2 | 2: 0.45 -> 0.65 | m0 = 4 | +8 % |
| l3 | 2: 0.45 -> 0.72 | m0 = 4 | about +19 % |
| l4 | 1: 0.35 -> 0.55, + 1 at (1+s)/2 | m0 = 4 | m = 5 max +7 % |
| l5 | 2: 0.30 -> 0.45, + 1 at (1+s)/2 | m0 = 3 | +8 % |
| l6 | 2 at 0.45, lifts to 1 | m0 = 4 | unshaded |
| l1d / a3d | l1 / a3 with Voc -6 % over the run (heating, `SIM_VOCDRIFT=-0.06`) | | |
| l2k / a3k | l2 / a3 with module Vmpp/Voc 0.80 (`SIM_K=0.80`) | | |

Plus the existing wx-shade2-move, wx-shade3-move, wx-shade-walk, wx-shade-cloud, wx-sweep-shade, wx-shade2, wx-shade3,
wx-cloud.

## Static placement (`mppt-sim scan-static`, no closed loop)

Grid: module k 0.80 / 0.86; Voc now vs at the sweep +2 / 0 / -4 / -8 %; k = 1..4 substrings at s = 0.30..0.95, with
and without one more at (1+s)/2; every reachable maximum as the operating point (1364 cases per variant); kVmp
learned from the unshaded sweep. Counts: moves to the global maximum / cases where the global is > 3 % better.

| Variant | m0 = n, gain 3-10 % | m0 = n, > 10 % | m0 < n, 3-10 % | m0 < n, > 10 % | wrong / partial (all cases) | global-probe dV median / worst, m0 = n | m0 < n | lowest read |
|---|---|---|---|---|---|---|---|---|
| base | 25/35 | 167/178 | 22/76 | 226/240 | 0/27 | +2.5 / -12.8 % | -6.5 / -12.0 % | 0.880 |
| A | 17/35 | 158/178 | 22/76 | 226/240 | 0/37 | -1.1 / -10.5 % | -6.5 / -12.0 % | 0.898 |
| A2 | 18/35 | 158/178 | 21/76 | 224/240 | 0/36 | -1.1 / -10.5 % | -6.8 / -12.1 % | 0.897 |
| B94 | 19/35 | 166/178 | 15/76 | 211/240 | 0/24 | -0.7 / -7.4 % | -9.3 / -13.8 % | 0.877 |
| B92 | 15/35 | 156/178 | 15/76 | 199/240 | 0/28 | -2.8 / -9.3 % | -11.1 / -15.7 % | 0.859 |
| C75 | 21/35 | 164/178 | 29/76 | 226/240 | 0/30 | +0.6 / +9.1 % | -6.2 / -12.1 % | 0.892 |
| r0 (Vin/m0) | 31/35 | 156/178 | 17/76 | 220/240 | 0/43 | +4.2 / -18.4 % | -7.2 / -12.3 % | 0.846 |
| vs (vs0) | 17/35 | 158/178 | 33/76 | 227/240 | 0/34 | -1.1 / -10.5 % | -5.9 / -12.1 % | 0.897 |
| D2 | 25/35 | 167/178 | 39/76 | 235/240 | 0/18 | +2.5 / -12.8 % | -3.9 / -10.0 % | 0.880 |
| D4 | 25/35 | 167/178 | 48/76 | 236/240 | 0/17 | +2.5 / -12.8 % | -1.1 / -10.0 % | 0.880 |
| **D6** | 25/35 | 167/178 | **61/76** | 234/240 | 0/20 | +2.5 / -12.8 % | -0.8 / +7.1 % | 0.880 |

By Voc drift (all should-move cases, base -> D6): +2 % 122 -> 137 of 150, 0 % 126 -> 140 of 149, -4 % 102 -> 114 of
120, -8 % 90 -> 96 of 110. With kVmp not learned (0.82 default, `SIM_STATIC_KDEF=1`): m0 < n 3-10 % 18 -> 55 of 72,
no column worse. D3/D5 (m = n probe at 1.03 n vs0 / 1.06 n sh) and D7 (up 1.0) were also tried: D3 and D5 fall to
70-89 of 110 at -8 % drift (steep side), D7 is between base and D6.

The remaining m0 = n misses (10 of 35, every variant) are global maxima within 3-5 % whose probe reads 0.4-1.8 %
low (threshold), or downward targets that themselves contain a weak substring (a6: m = 4 at 47.4 V, probe 5 % low).

## Closed loop (vup.fabi.me, 10 paired realisations per cell)

Harvest delta vs base in points of the reachable GMPP: mean (min..max). Full tables incl. standard errors and per
variant probe counts: `doc/research/scan-share/closed-loop-tables.md`.

| Cell | base harvest | **D6** | D4 | A | B94 | C75 |
|---|---|---|---|---|---|---|
| a1 | 99.01 | +0.00 (-0.04..+0.06) | +0.00 | -0.13 (-0.58..+0.04) | -0.00 | +0.01 |
| a2 | 99.49 | -0.01 (-0.04..+0.04) | -0.01 | -0.94 (-1.90..+0.02) | -0.00 | -0.75 (-1.92..+0.02) |
| a3 | 98.76 | -0.01 (-0.03..+0.02) | -0.00 | -0.01 | -0.01 | -0.01 |
| a4 | 98.94 | +0.00 (-0.02..+0.04) | -0.01 | -0.26 (-0.66..+0.05) | -0.12 (-0.73..+0.07) | -0.12 |
| a5 | 99.29 | -0.00 (-0.04..+0.07) | -0.00 | -3.33 (-6.69..+0.04) | -4.44 (-6.71..+0.00) | -3.31 (-6.69..+0.07) |
| a6 | 98.41 | **-0.06** (-0.16..+0.01) | -0.07 | -2.10 (-2.98..+0.06) | -1.86 (-3.00..+0.07) | -1.47 (-2.98..+0.06) |
| l1 | 95.25 | **+1.98** (+0.00..+3.23) | +1.98 | +0.00 | +0.02 | +0.01 |
| l2 | 93.44 | **+5.32** (+5.30..+5.34) | +5.31 | +0.00 | -0.02 | -0.00 |
| l3 | 97.38 | **+2.11** (+2.08..+2.13) | +2.11 | -0.00 | +0.00 | -0.01 |
| l4 | 94.03 | **+5.31** (+5.10..+5.36) | -0.00 | +0.00 | +0.04 | +0.00 |
| l5 | 93.81 | **+5.42** (+0.02..+6.21) | -0.01 | +0.00 | +0.00 | -0.03 |
| l6 | 99.22 | +0.00 (-0.01..+0.02) | -0.01 | +0.00 | -0.02 | -0.01 |
| l1d | 95.26 | **+3.48** (+2.97..+3.78) | +3.48 | +0.00 | -0.00 | +0.00 |
| a3d | 98.77 | +0.01 (-0.02..+0.04) | +0.00 | +0.00 | +0.01 | +0.00 |
| l2k | 98.35 | **+1.23** (+0.32..+1.48) | +1.24 | +0.02 | -0.51 (-1.63..+0.02) | +0.92 |
| a3k | 99.16 | **-0.03** (-0.09..+0.02) | -0.04 | +0.11 (-0.09..+0.73) | +0.12 (-0.05..+0.70) | +0.11 |
| wx-shade2-move | 99.13 | -0.01 (-0.03..+0.01) | -0.01 | -0.11 (-0.31..+0.01) | -0.00 | -0.01 |
| wx-shade3-move | 99.34 | +0.00 (-0.04..+0.02) | -0.01 | -0.01 | -0.01 | -0.00 |
| wx-shade-walk | 96.97 | +0.18 (-0.07..+0.56) | +0.18 | -1.06 (-2.85..+0.06) | -1.51 (-5.43..+0.06) | -0.20 (-0.87..+0.08) |
| wx-shade-cloud | 96.86 | +0.00 (identical) | +0.00 | +0.08 (-0.59..+0.85) | +0.07 (-0.48..+0.93) | +0.20 (-0.36..+1.12) |
| wx-sweep-shade | 99.27 | +0.02 (+0.01..+0.03) | +0.02 | +0.00 | -0.02 | -0.00 |
| wx-shade2 / wx-shade3 | 99.50 / 99.45 | +0.01 / -0.00 | | | | |
| wx-cloud | 99.00 | +0.00 (identical) | +0.00 | +0.03 | +0.02 | +0.04 |
| **mean of 24 cells** | | **+1.04** | +0.59 | -0.32 | -0.34 | -0.19 |

D2 (m = n probe at n sh): +0.15 mean, helps l3 and l2k only.

### Moves and placement, base -> D6 (sums over 10 runs)

| Cell | wrong-peak s (mean) | scans / run | HIT | MISS-place | MISS-noise | global-probe offset | read / true gain |
|---|---|---|---|---|---|---|---|
| l1 | 1406 -> 797 | 21.0 -> 11.3 | 0 -> 8 | 200 -> 95 | 0 -> 0 | -10.2 -> -4.6 % | 0.908 -> 0.965 |
| l2 | 1401 -> 241 | 21.0 -> 5.0 | 0 -> 10 | 200 -> 0 | 0 | -10.9 -> -5.2 % | 0.908 -> 0.965 |
| l3 | 301 -> 63 | 6.0 -> 6.0 | 10 -> 10 | 0 | 0 | -10.1 -> -5.0 % | 0.917 -> 0.969 |
| l4 | 1470 -> 138 | 21.0 -> 7.1 | 0 -> 10 | 200 -> 10 | 0 -> 1 | -10.2 -> -4.4 % | 0.910 -> 0.968 |
| l5 | 1359 -> 155 | 21.9 -> 6.5 | 0 -> 9 | 214 -> 14 | 0 -> 1 | -10.2 -> -4.7 % | 0.911 -> 0.968 |
| l1d | 1405 -> 311 | 21.0 -> 9.5 | 0 -> 10 | 200 -> 5 | 0 -> 8 | -8.3 -> -3.5 % | 0.927 -> 0.975 |
| l2k | 247 -> 45 | 6.2 -> 6.0 | 10 -> 10 | 2 -> 0 | 0 | -8.3 -> -3.3 % | 0.948 -> 0.990 |
| a6 | 442 -> 442 | 11.8 -> 16.8 | 8 -> 8 | 71 -> 71 | 0 | -4.3 % (both) | 0.971 |
| a3k | 257 -> 257 | 6.1 -> 8.7 | 10 -> 10 | 12 -> 12 | 0 | -2.5 % (both) | 0.996 |
| a1-a5, a3d, wx-shade2-move | unchanged | unchanged | unchanged | | | +0.3..+1.8 % | 0.995-0.999 |

No WRONG or PARTIAL move in any gen cell for any variant. wx-shade-walk counts 7 / 4 "wrong" (base / D6): the shade
moves during those scans, so the start-of-scan truth is stale there.

## Regressions and their mechanism

* **A, B, C**: the share also sets the current bound for lower candidates (`m sh iEnv < P (1 + margin)` skips
  them). A smaller share skips a lower maximum that is better (a5: m = 3 at 33 V, +11 %, never probed under A/B94/C75
  in 5-6 of 10 runs; a6 likewise), and lower placement drops reads below the 0.94 near-miss rescan (a2: the move at
  364 s happens at 600 s instead). Static and closed loop agree: none of A, B, C should be adopted.
* **D6**: the higher upward probe reads closer to the start power, so the near-miss rescan (best probe > 0.94) fires
  more often when the higher maximum is just worse: a6 11.8 -> 16.8 scans per 1800 s, a3k 6.1 -> 8.7, costing
  0.03-0.06 points. Static worst upward overshoot +7.1 % (onto the steep side) still reads >= 0.88, no wrong move.
  The full lift (l6) and the unshaded single maximum (wx-cloud) are unchanged.

## Not tested / limitations

* No hardware or field data; the exact series-string plant (fixed bypass-diode drop, no mismatch within a substring)
  sets every number here. Field sweeps (2026-11-15/16) place shaded global maxima at 0.85-0.94 Voc, consistent with
  the plant's high-voltage maxima, but there is no field shade event with a known global peak to replay.
* Only fry6 geometry (n = 6, Voc 80 V), 300 W, one battery voltage. n = 2..5 strings, other Voc/Vout ratios and the
  Vin floor touching low probes were only covered where the grid reached them (k = 4 substrings shaded).
* Voc drift +2 % (Voc rising since the sweep) and -8 % only statically; closed loop only -6 %.
* Downward targets with a weak substring (a6-like) still miss; no variant tested here fixes them without hurting
  the all-strong targets.
* On-target Unity run of `test/test_tracker.cpp` not done (the test image builds). The scan tests were compiled on
  the host against a minimal Unity shim: the new `test_scan_probe_above_weak_peak` passes with the change and fails
  with the old 0.97 rule. `test_scan_timeout_returns_to_start` failed on main without the change: a test bug since
  the near probes (ab966532). The first scan times out correctly (d0 = start duty), but the rig does not return to
  d0 as `mppt.cpp` does, the Ref phase settles only within 1 % after the near probes, and a second scan 5 s after
  the timeout overwrote d0 before the assert. The test now checks d0 and pRef at the first timeout.

## Files

* `src/control/peak_scan.h`: probe rule (`probeLow` 0.97 below m0, `probeHigh` 1.015 above since round 2; 1.03 in round 1).
* `test/host-stub/mppt-sim.cpp`: `wx-shade-gen`, `scan-static`, `== PROBE` / `== PROBES` lines, `SIM_SCAN_LOW` /
  `SIM_SCAN_UP`.
* `test/test_tracker.cpp`, `test/main.cpp`: `test_scan_probe_above_weak_peak`.
* `website/docs/internals/mppt-tracker.md`, `website/scripts/plots/mppt_tracker.py`: the probe rule (figure
  unchanged, it only probes below m0).
* `doc/research/scan-share/`: `job.sh`, `agg.py`, `static_agg.py`, `results.txt` (raw result lines, 1680 runs),
  `closed-loop-tables.md`.
* Round 2: `doc/research/scan-share/static_cmp.py`, `results-2.txt` (2240 lines, pgx93), `closed-loop-tables-2.md`.
* Round 3: `results-3.txt` (1400 lines, pgx93), `results-3-fix.txt` (840), `closed-loop-tables-3.md`,
  `fix-ls-hold.patch` (sim experiment); `src/sim/vconv.h`: faster exact-string table (byte-identical output).

## Reproduce

```bash
T=/tmp/scanshare-tree; rm -rf $T; mkdir -p $T; rsync -a src test config $T/      # offload cannot mirror /Users paths
OUT=/tmp/scanshare-bin $T/test/host-stub/mppt-sim.sh none >/dev/null; ~/bin/offload build-sim $T /tmp/scanshare-bin
cd doc/research/scan-share
for c in a1 a2 a3 a4 a5 a6 l1 l2 l3 l4 l5 l6 l1d a3d l2k a3k wx-shade2-move wx-shade3-move wx-shade-walk \
         wx-shade-cloud wx-sweep-shade wx-shade2 wx-shade3 wx-cloud; do for b in fry flat; do
  for o in 0 13 29 41 57; do for v in base D6 B94; do echo "$c $v $b $o"; done; done; done; done > /tmp/jobs.txt
HOST=vup.fabi.me xargs -P 14 -I{} ./job.sh "{}" < /tmp/jobs.txt > /tmp/results.txt   # ~2 h on vup (14 slots)
python3 agg.py /tmp/results.txt
/tmp/scanshare-bin scan-static > /tmp/static.txt && python3 static_agg.py /tmp/static.txt   # static grid, seconds
```

The 2026-11-24 runs used two binaries built from the tree before and after the `SIM_SCAN_UP` knob (base outputs
byte-identical between them), with the share and `HI` knobs that were dropped at landing (A, C75, D2, D4 closed loop
no longer reproduce). The landed tree with `SIM_SCAN_UP=0.97` matches main before the change byte for byte (wx-shade2,
wx-shade-walk, `== PROBE` lines aside), and its default matches the study binary's D6 (l2, fry, offset 0).


## Round 2: probe factor above the operating point (2026-11-24, evening)

An independent review of round 1 found three problems: (1) after heating (Voc 8 % below the sweep's Voc, module
Vmpp/Voc 0.86) a probe at 1.03 m sh overshoots a higher maximum onto its steep side and misses a move 0.97 found
(static grid: D6 gains 49 cases, loses 2; D7 gains 30, loses 0); (2) the `== PROBE` outcome read the maxima and
basins at the scan start but the probe powers on the plant at the scan end, and counted HIT / WRONG from the
"moving" log before the move had completed; (3) `job.sh` cached outputs by cell / variant / board / offset only, so a
changed binary, scenario or host reused old results. Round 2 fixes the tooling, extends the grid and re-runs
everything.

### Tooling changes

* `job.sh`: output file `<cell>.<var>.<board>.<ofs>.<sha256(BIN)[:12]>.<host>.txt`, offload tag `TAG`; variants
  `uNNNN` (SIM_SCAN_UP = NNNN/1000), `D6` now sets 1.03 explicitly; heating cells h1-h4. Fresh OUTDIR
  `/tmp/scanf-out`.
* `== PROBE`: maxima, basins and the probe powers (`x` ratios) all from the plant at the scan start; the outcome
  from the plant 5 s after the scan went idle (or when a sweep or the next scan starts): HIT when it moved and the
  landed basin is the global one, PARTIAL / WRONG when it moved to another basin better / not better than the start
  basin, else ok / MISS by the global gain at landing. The line adds `landed <V>, G now <V> x<gain>`.
  **The round 1 per-probe counters (HIT / WRONG / MISS columns above) have the old limitation**: they mixed scan-start
  maxima with scan-end probe powers and did not check where the move landed. The harvest numbers are unaffected
  (plant energy).
* `scan-static`: n = 4, 5, 6 substrings (string Voc 80 V for all; `SIM_STATIC_N`), Voc drift +2 / 0 / -4 / -8 / -12 %,
  factor variants u0.980 ... u1.050 (D7 = 1.000, D6 = 1.030), `SIM_STATIC_VARS` filter, a `land <V> x<P/PG>` field
  (the maximum it stays on or moves to, relative to the global). `static_cmp.py`: per-case gains / losses vs base.
  The n = 6, drift >= -8 % subset reproduces round 1 exactly (D6 +49 / -2, D7 +30 / -0, same two cases).
* `wx-shade-gen`: `SIM_SHADE=k,s,mode,k2,s0,tr` (ramp / hold time), modes `u` (unshaded cold boot sweep, step to s0
  at 120 s, to s at 120 + tr) and `v` (as u, k2 substrings unshaded until 120 + tr); `SIM_VOCDRIFT=d,t1,t0` (drift
  from t0 to t1).

### Static grid (Mac, deterministic; 4459 cases per variant)

Gain / loss: the maximum the case lands on is > 0.2 % (of the global) better / worse than under base (0.97).

By Voc drift since the sweep:

| variant | +2 % | +0 % | -4 % | -8 % | -12 % | all |
|---|---|---|---|---|---|---|
| u0.980 | +6 / -0 | +7 / -0 | +7 / -0 | +3 / -0 | +5 / -0 | +28 / -0 |
| u0.990 | +14 / -0 | +14 / -0 | +9 / -0 | +10 / -0 | +6 / -0 | +53 / -0 |
| D7 | +21 / -0 | +21 / -0 | +12 / -0 | +14 / -0 | +7 / -1 | +75 / -1 |
| u1.005 | +24 / -0 | +23 / -0 | +15 / -0 | +15 / -0 | +9 / -4 | +86 / -4 |
| u1.010 | +28 / -0 | +24 / -0 | +18 / -0 | +15 / -0 | +10 / -7 | +95 / -7 |
| u1.015 | +30 / -0 | +26 / -0 | +22 / -0 | +15 / -0 | +10 / -9 | +103 / -9 |
| u1.020 | +31 / -0 | +27 / -0 | +24 / -0 | +15 / -0 | +11 / -13 | +108 / -13 |
| D6 | +34 / -0 | +33 / -0 | +25 / -0 | +12 / -5 | +13 / -24 | +117 / -29 |
| u1.040 | +40 / -0 | +40 / -0 | +25 / -0 | +10 / -14 | +14 / -32 | +129 / -46 |
| u1.050 | +47 / -0 | +41 / -0 | +22 / -2 | +7 / -29 | +16 / -37 | +133 / -68 |

By n:

| variant | n = 4 | n = 5 | n = 6 | all |
|---|---|---|---|---|
| u0.980 | +6 / -0 | +8 / -0 | +14 / -0 | +28 / -0 |
| u0.990 | +12 / -0 | +18 / -0 | +23 / -0 | +53 / -0 |
| D7 | +14 / -1 | +27 / -0 | +34 / -0 | +75 / -1 |
| u1.005 | +17 / -1 | +30 / -3 | +39 / -0 | +86 / -4 |
| u1.010 | +17 / -2 | +33 / -5 | +45 / -0 | +95 / -7 |
| u1.015 | +18 / -2 | +35 / -6 | +50 / -1 | +103 / -9 |
| u1.020 | +17 / -3 | +38 / -8 | +53 / -2 | +108 / -13 |
| D6 | +18 / -8 | +40 / -17 | +59 / -4 | +117 / -29 |
| u1.040 | +19 / -13 | +44 / -24 | +66 / -9 | +129 / -46 |
| u1.050 | +18 / -19 | +45 / -36 | +70 / -13 | +133 / -68 |

By kp:

| variant | kp 0.80 | kp 0.86 | all |
|---|---|---|---|
| u0.980 | +10 / -0 | +18 / -0 | +28 / -0 |
| u0.990 | +24 / -0 | +29 / -0 | +53 / -0 |
| D7 | +31 / -0 | +44 / -1 | +75 / -1 |
| u1.005 | +38 / -1 | +48 / -3 | +86 / -4 |
| u1.010 | +41 / -1 | +54 / -6 | +95 / -7 |
| u1.015 | +46 / -1 | +57 / -8 | +103 / -9 |
| u1.020 | +49 / -2 | +59 / -11 | +108 / -13 |
| D6 | +57 / -4 | +60 / -25 | +117 / -29 |
| u1.040 | +64 / -8 | +65 / -38 | +129 / -46 |
| u1.050 | +65 / -13 | +68 / -55 | +133 / -68 |

Heated cases per n:

| variant | n = 4, -8 % | n = 4, -12 % | n = 5, -8 % | n = 5, -12 % | n = 6, -8 % | n = 6, -12 % |
|---|---|---|---|---|---|---|
| u0.980 | +0 / -0 | +1 / -0 | +0 / -0 | +1 / -0 | +3 / -0 | +3 / -0 |
| u0.990 | +1 / -0 | +1 / -0 | +2 / -0 | +2 / -0 | +7 / -0 | +3 / -0 |
| D7 | +1 / -0 | +1 / -1 | +5 / -0 | +2 / -0 | +8 / -0 | +4 / -0 |
| u1.005 | +2 / -0 | +0 / -1 | +5 / -0 | +3 / -3 | +8 / -0 | +6 / -0 |
| u1.010 | +2 / -0 | +0 / -2 | +5 / -0 | +3 / -5 | +8 / -0 | +7 / -0 |
| u1.015 | +2 / -0 | +0 / -2 | +5 / -0 | +3 / -6 | +8 / -0 | +7 / -1 |
| u1.020 | +1 / -0 | +0 / -3 | +5 / -0 | +3 / -8 | +9 / -0 | +8 / -2 |
| D6 | +0 / -0 | +0 / -8 | +4 / -3 | +3 / -14 | +8 / -2 | +10 / -2 |
| u1.040 | +0 / -1 | +0 / -12 | +3 / -6 | +3 / -18 | +7 / -7 | +11 / -2 |
| u1.050 | +0 / -5 | +0 / -14 | +2 / -14 | +3 / -21 | +5 / -10 | +13 / -2 |

Every loss of every factor is at drift <= -8 %; with drift >= -4 % no factor loses a case. Only 0.98 and 0.99 have
no loss at all; 1.00 loses one case at -12 % (n 4). 1.015 loses none at -8 % and these 9 at -12 % (all HIT under base):

```
n 4 kp 0.86 drift -0.12 k 1 k2 1 s 0.60 op 1/3 m0 3 gT 1.042: HIT -> MISS    (G probe dV -1.2 -> +3.4 %, read 0.996 -> 0.931)
n 4 kp 0.86 drift -0.12 k 1 k2 1 s 0.65 op 1/3 m0 3 gT 1.093: HIT -> MISS    (-0.8 -> +3.8 %, 0.998 -> 0.919)
n 5 kp 0.80 drift -0.12 k 1 k2 1 s 0.60 op 0/3 m0 3 gT 1.208: HIT -> PARTIAL x0.998 (-0.5 -> +4.1 %)
n 5 kp 0.86 drift -0.12 k 1 k2 1 s 0.40 op 0/3 m0 3 gT 1.042: HIT -> MISS    (-2.1 -> +2.5 %, 0.991 -> 0.969)
n 5 kp 0.86 drift -0.12 k 1 k2 1 s 0.60 op 0/3 m0 3 gT 1.172: HIT -> PARTIAL x0.975 (-0.7 -> +3.9 %)
n 5 kp 0.86 drift -0.12 k 1 k2 1 s 0.70 op 1/3 m0 4 gT 1.069: HIT -> MISS    (-0.8 -> +3.8 %, 0.997 -> 0.913)
n 5 kp 0.86 drift -0.12 k 1 k2 1 s 0.75 op 1/3 m0 4 gT 1.111: HIT -> MISS    (-0.5 -> +4.1 %, 0.999 -> 0.906)
n 5 kp 0.86 drift -0.12 k 2 k2 1 s 0.45 op 1/3 m0 3 gT 1.068: HIT -> MISS    (-1.0 -> +3.6 %, 0.998 -> 0.944)
n 6 kp 0.86 drift -0.12 k 2 k2 1 s 0.55 op 1/3 m0 4 gT 1.096: HIT -> MISS    (-0.9 -> +3.7 %, 0.998 -> 0.933)
```

The two round 1 regressions (n 6, kp 0.86, -8 %, k 1 k2 1, s 0.65 op 0/3 and s 0.75 op 1/3) are HIT under 1.015.

### Closed loop (pgx93 only, 10 paired realisations, fresh outputs)

Binary sha256 `377f519ec794...` (this tree with `SIM_SCAN_UP` per variant), built with `offload build-sim`, every
run on **pgx93** (`--host pgx93`, tags scanf-1 / scanf-2 / scanf-3; two runs that failed on ssh were re-run on pgx93).
28 cells: the 24 of round 1 plus four heating cells reproducing the static regressions of 1.03 in closed loop:

| Cell | Shade | Heating |
|---|---|---|
| h1 | unshaded boot sweep; 120 s: 1 at 0.20 + 1 at 0.60 (op moves to m = 4); 720 s: 1 at 0.65 + 1 at 0.825 | Voc -8 % over 420..700 s |
| h2 | as h1 with 1 at 0.30, the other unshaded (op to m = 5); 720 s: 1 at 0.75 + 1 at 0.875 | -8 % |
| h3 / h4 | h1 / h2 | -12 % |

With the shade ramping in (mode r) or a shaded boot sweep, closed loop moved before the overshoot case arose, and the
learned Vmpp/Voc (0.82 default after a shaded sweep) put the probes lower than the static grid; the cold unshaded
sweep and the step shade were needed to reach the static cases. Even so, closed-loop probe placement sits about
2-3 % lower than the static grid's for the same case (h1: static 1.03 probe +3.1 %, closed loop +0.5 %), which is why
1.00 / 0.99 gain little in closed loop (l2, l4, l1d) though they gain statically.

Harvest delta vs base (0.97), points of reachable GMPP energy, mean (min..max) over the 10 pairs:

| Cell | base harvest | u0990 | u1000 | u1010 | u1015 | u1020 | u1025 | D6 |
|---|---|---|---|---|---|---|---|---|
| a1 | 99.02 | +0.01 (-0.02..+0.03) | +0.00 (-0.02..+0.03) | -0.00 (-0.01..+0.02) | +0.00 (-0.02..+0.02) | +0.01 (-0.02..+0.03) | +0.01 (-0.02..+0.03) | +0.00 (-0.02..+0.03) |
| a2 | 99.52 | -0.00 (-0.02..+0.01) | -0.00 (-0.03..+0.02) | -0.00 (-0.03..+0.03) | +0.00 (-0.01..+0.02) | -0.00 (-0.03..+0.02) | -0.00 (-0.04..+0.01) | -0.01 (-0.04..+0.01) |
| a3 | 98.77 | -0.01 (-0.03..+0.03) | +0.00 (-0.03..+0.04) | -0.00 (-0.03..+0.04) | -0.00 (-0.03..+0.04) | -0.01 (-0.06..+0.03) | +0.00 (-0.02..+0.04) | -0.00 (-0.04..+0.05) |
| a4 | 98.89 | -0.00 (-0.03..+0.03) | +0.01 (-0.02..+0.03) | +0.00 (-0.03..+0.02) | -0.00 (-0.03..+0.03) | -0.01 (-0.05..+0.02) | -0.01 (-0.02..+0.02) | -0.00 (-0.02..+0.02) |
| a5 | 99.29 | -0.00 (-0.11..+0.11) | +0.00 (-0.07..+0.09) | +0.00 (-0.08..+0.08) | -0.00 (-0.07..+0.10) | -0.00 (-0.09..+0.07) | +0.00 (-0.04..+0.06) | +0.00 (-0.08..+0.09) |
| a6 | 98.04 | -0.00 (-0.01..+0.00) | +0.00 (-0.01..+0.01) | +0.00 (+0.00..+0.01) | +0.00 (+0.00..+0.01) | -0.01 (-0.04..+0.01) | -0.05 (-0.17..+0.00) | -0.06 (-0.17..+0.01) |
| l1 | 95.25 | +0.00 (-0.02..+0.05) | +0.01 (-0.01..+0.04) | +0.01 (-0.01..+0.03) | +0.01 (-0.02..+0.04) | +0.01 (-0.02..+0.05) | +0.62 (-0.01..+1.85) | +1.25 (+0.00..+2.87) |
| l2 | 93.43 | +0.01 (-0.02..+0.04) | +0.00 (-0.03..+0.05) | +2.50 (+0.01..+5.35) | +4.39 (+2.57..+5.34) | +4.93 (+4.19..+5.31) | +5.27 (+5.03..+5.36) | +5.32 (+5.30..+5.36) |
| l3 | 97.39 | +1.93 (+1.59..+2.11) | +2.08 (+2.04..+2.10) | +2.08 (+2.04..+2.11) | +2.09 (+2.04..+2.13) | +2.09 (+2.07..+2.12) | +2.10 (+2.06..+2.14) | +2.10 (+2.08..+2.12) |
| l4 | 94.03 | -0.01 (-0.04..+0.03) | -0.01 (-0.07..+0.02) | +1.02 (-0.07..+3.43) | +3.54 (-0.02..+5.32) | +4.32 (+2.90..+5.33) | +5.12 (+4.13..+5.36) | +5.28 (+5.08..+5.38) |
| l5 | 93.80 | +0.01 (-0.07..+0.07) | +1.79 (-0.11..+5.41) | +4.74 (+0.02..+5.73) | +5.31 (+0.01..+6.00) | +5.33 (+0.01..+6.00) | +5.36 (+0.02..+5.99) | +5.41 (+0.02..+6.19) |
| l6 | 99.22 | +0.00 (-0.01..+0.02) | +0.00 (-0.02..+0.03) | +0.00 (-0.01..+0.02) | +0.01 (-0.01..+0.02) | -0.00 (-0.02..+0.01) | +0.01 (+0.00..+0.02) | -0.00 (-0.02..+0.01) |
| l1d | 95.26 | +0.00 (-0.02..+0.02) | +0.03 (-0.04..+0.29) | +1.45 (+0.31..+2.57) | +1.98 (+1.22..+2.77) | +2.80 (+2.12..+3.56) | +3.47 (+2.96..+3.77) | +3.57 (+3.12..+3.77) |
| a3d | 98.77 | +0.00 (-0.02..+0.04) | +0.00 (-0.01..+0.04) | +0.01 (-0.01..+0.03) | +0.01 (-0.01..+0.03) | +0.00 (-0.02..+0.04) | +0.01 (-0.02..+0.04) | +0.01 (-0.02..+0.04) |
| l2k | 98.35 | +0.95 (+0.02..+1.45) | +0.96 (+0.03..+1.44) | +1.23 (+0.33..+1.52) | +1.23 (+0.34..+1.50) | +1.24 (+0.33..+1.52) | +1.24 (+0.34..+1.51) | +1.24 (+0.35..+1.52) |
| a3k | 99.09 | -0.01 (-0.07..+0.03) | -0.01 (-0.04..+0.02) | -0.01 (-0.05..+0.04) | +0.01 (+0.00..+0.02) | -0.00 (-0.03..+0.06) | -0.01 (-0.06..+0.03) | -0.02 (-0.11..+0.03) |
| h1 | 98.86 | -0.01 (-0.05..+0.02) | -0.02 (-0.05..+0.01) | -0.01 (-0.04..+0.01) | -0.01 (-0.06..+0.04) | -0.12 (-1.08..+0.01) | -0.34 (-1.11..-0.01) | -0.47 (-1.10..-0.01) |
| h2 | 97.28 | +1.77 (-0.01..+3.56) | +1.77 (-0.01..+3.55) | +1.76 (-0.01..+3.54) | +1.76 (-0.01..+3.55) | +1.76 (-0.01..+3.54) | +1.75 (-0.21..+3.55) | +1.42 (-3.54..+3.56) |
| h3 | 98.28 | +0.06 (-1.04..+1.79) | -0.06 (-1.87..+1.77) | -0.05 (-1.86..+1.74) | -0.19 (-1.82..+1.80) | -0.62 (-1.16..+0.62) | -0.22 (-1.12..+0.60) | -0.90 (-1.81..+0.05) |
| h4 | 98.55 | -0.19 (-1.03..+0.16) | -0.16 (-0.90..+0.51) | -0.56 (-3.64..+0.18) | +0.03 (-0.35..+0.37) | -0.09 (-1.37..+0.87) | -0.72 (-3.51..+0.62) | -0.80 (-3.17..+0.36) |
| wx-shade2-move | 99.12 | +0.00 (-0.01..+0.02) | +0.00 (-0.02..+0.01) | +0.01 (-0.03..+0.04) | +0.01 (-0.01..+0.02) | +0.01 (-0.01..+0.02) | -0.00 (-0.02..+0.01) | +0.01 (-0.01..+0.02) |
| wx-shade3-move | 99.35 | -0.00 (-0.02..+0.02) | -0.00 (-0.01..+0.01) | +0.00 (-0.02..+0.02) | +0.00 (-0.02..+0.02) | -0.00 (-0.05..+0.03) | +0.01 (-0.02..+0.04) | +0.01 (-0.01..+0.03) |
| wx-shade-walk | 97.04 | -0.20 (-0.62..+0.03) | -0.02 (-0.31..+0.53) | -0.23 (-0.88..+0.54) | -0.34 (-2.44..+0.54) | -0.20 (-0.89..+0.03) | -0.08 (-0.88..+0.51) | -0.22 (-2.31..+0.55) |
| wx-shade-cloud | 96.90 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) |
| wx-sweep-shade | 99.27 | +0.02 (+0.01..+0.02) | +0.02 (+0.01..+0.03) | +0.03 (+0.02..+0.03) | +0.02 (+0.01..+0.04) | +0.03 (+0.01..+0.03) | +0.03 (+0.02..+0.04) | +0.03 (+0.02..+0.04) |
| wx-shade2 | 99.49 | +0.00 (-0.04..+0.04) | +0.01 (-0.02..+0.04) | +0.01 (-0.03..+0.04) | +0.00 (-0.03..+0.05) | +0.00 (-0.02..+0.03) | +0.00 (-0.03..+0.03) | +0.01 (-0.01..+0.04) |
| wx-shade3 | 99.45 | +0.00 (-0.02..+0.02) | +0.00 (+0.00..+0.01) | +0.00 (-0.02..+0.02) | +0.00 (-0.01..+0.02) | -0.00 (-0.02..+0.02) | +0.00 (-0.01..+0.01) | +0.00 (-0.02..+0.02) |
| wx-cloud | 99.02 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) |
| **mean of 28 cells** | | **+0.16** | **+0.23** | **+0.50** | **+0.71** | **+0.77** | **+0.84** | **+0.83** |
| worst cell mean | | -0.20 (wx-shade-walk) | -0.16 (h4) | -0.56 (h4) | -0.34 (wx-shade-walk) | -0.62 (h3) | -0.72 (h4) | -0.90 (h3) |

Standard errors (agg.py, `scan-share/closed-loop-tables-2.md`): h3 1.03 -0.90 se 0.19, h4 1.03 -0.80 se 0.36, h1
1.03 -0.47 se 0.16 (real regressions: 5-6 PARTIAL landings on the m = 6 maximum per 10 runs in h1 / h3). The other
negative cell means are within noise: wx-shade-walk (all factors -0.02..-0.34, single pairs -2.4..+0.6 without
factor dependence; the moving shade makes it event-chaotic), h4 1.01 -0.56 se 0.36, h3 1.015 -0.19 se 0.35. In round
1 (vup) D6 was +0.18 on wx-shade-walk.

Landed outcomes (sum over 10 runs, new classification) for the cells that move:

| Cell | factor | wrong-peak s | scans / run | HIT | MISS-place | MISS-noise | PARTIAL |
|---|---|---|---|---|---|---|---|
| l2 | 0.97 / 1.015 / 1.03 | 1401 / 445 / 241 | 21.0 / 8.0 / 5.0 | 0 / 10 / 10 | 200 / 24 / 0 | 0 / 10 / 0 | 0 |
| l4 | | 1470 / 578 / 144 | 21.0 / 13.0 / 7.2 | 0 / 8 / 10 | 200 / 86 / 11 | 0 / 0 / 1 | 0 |
| l1d | | 1405 / 773 / 281 | 21.0 / 16.5 / 9.5 | 0 / 10 / 10 | 200 / 85 / 4 | 0 / 5 / 4 | 0 |
| h1 | | 32 / 32 / 32 | 11.0 / 16.0 / 15.2 | 20 / 20 / 17 | 0 | 0 | 0 / 0 / 5 |
| h2 | | 546 / 27 / 130 | 13.0 / 6.2 / 7.5 | 15 / 20 / 19 | 90 / 0 / 17 | 0 / 0 / 1 | 0 |
| h3 | | 86 / 86 / 142 | 15.0 / 11.6 / 11.4 | 20 / 19 / 17 | 1 / 0 / 2 | 0 | 0 / 2 / 6 |
| h4 | | 136 / 113 / 356 | 6.5 / 6.1 / 7.4 | 20 / 20 / 20 | 5 / 1 / 23 | 0 | 0 |

No WRONG landing in any cell except wx-shade-cloud (8 per variant, identical for all factors: clouds after the move).

### Choice: 1.015

Criterion asked for: maximum mean harvest with no cell mean below -0.1 points vs base and no static regression in the
heated cases. No factor meets it: every factor has a cell mean below -0.1 (wx-shade-walk -0.20 at 0.99, h4 -0.16 at
1.00, noise-level), and every factor above 0.99 has static losses at -12 %. The trade-off:

* 1.03 (round 1): best mean (+0.83) but real heating regressions in closed loop (h1 -0.47, h3 -0.90, h4 -0.80) and
  29 static losses (5 at -8 %).
* 1.025: +0.84 mean, h1 -0.34, h4 -0.72; 1.02: +0.77, h3 -0.62.
* **1.015: +0.71 mean (85 % of 1.03), h1 -0.01, h3 -0.19 (se 0.35), h4 +0.03; static: 0 losses at drift >= -8 % for
  n = 4..6, 9 losses vs 10 gains at -12 %.** It keeps all of l5, l3, l2k and most of l2 (+4.4 of +5.3), l4 (+3.5 of
  +5.3), l1d (+2.0 of +3.6), and drops the extra a6 near-miss rescans of 1.03 (13.7 scans / run as base, 1.03 18.3).
* 1.00 / 0.99: no static loss (0.99) or one (1.00), but closed-loop mean only +0.23 / +0.16: the upward gains of
  l2, l4, l1d are lost.

`test_scan_probe_above_weak_peak` (two substrings at 0.65, +8 % full-string maximum) passes at 1.015 and fails at
0.97 ... 1.01 (host Unity shim).

### Remaining regressions

* Static, heated -12 %: the 9 cases above (gains 10 at -12 %). Heating by 12 % since the last sweep with a higher
  maximum 4-21 % better.
* Closed loop: no cell mean below -0.2 points except wx-shade-walk (-0.34, noise-level, all factors negative there on
  this host).
* The closed-loop vs static placement gap (2-3 %) is the probe's own inputs. Measured 2026-11-24 by forcing each to
  the plant's exact value (paired over the 10 board/offset pairs, `SIM_KVMP_EXACT` / `SIM_VOC_EXACT`, all runs on one
  host; the same tree reproduces this table's l2 row: 0.97 -> 1395.6 s / 93.42 %, 1.03 -> 240.9 s / 98.73 %). The
  harvest is the `== TRACKER` figure, 2 dp, as in this document's tables:

  | cell | base | `kVmp` exact | `voc` exact | both |
  |---|---|---|---|---|
  | l2 (shaded) | 97.34 % | 98.75 % (+1.41) | 98.20 % (+0.86) | 98.75 % (+1.41) |
  | h1 (heated) | 98.83 % | 98.84 % (+0.01) | 98.86 % (+0.02) | 98.84 % (+0.01) |

  `kVmp` dominates. It is learned only from an *unshaded* sweep MPP, and only if `v/voc` lies in `(0.74, 0.86)`
  (`src/control/peak_scan.h`); a shaded maximum deliberately keeps the last value. With the shade already in at the boot
  sweep it therefore stays at the **0.820 default** while the plant's `kp` is **0.860** - a systematic **-4.7 %** on
  every probe, worth up to ~1.4 points of harvest.
  `voc` is secondary: it is the **Vin at the sweep start** and is never refreshed, so it sits below the true Voc.
  In the heated cells neither costs anything (h1 is already at 98.83 %), so that part of the gap is placement-only.
* The fallback is the cheap lever. In a shaded cell the learning never fires, so holding `kVmp` at a constant
  (`SIM_KVMP_SET`) is exactly the fallback the scan uses:

  | plant `kp` | 0.82 (today) | 0.84 | 0.86 | 0.88 |
  |---|---|---|---|---|
  | 0.86 | 97.34 % | **98.75 % (+1.41)** | 98.75 % (+1.41) | 98.74 % (+1.40) |
  | 0.80 | 99.59 % | 99.59 % (+0.00) | 99.59 % (+0.00) |  |

  Raising the fallback from 0.82 to **0.84** recovers the whole gap and costs nothing at the bottom of the field's
  0.79-0.85 range, so the wider-window and sweep-maxima candidates are not needed. The constants reproduce their
  references exactly (`kVmp`=0.82 gives the base 97.34, `kVmp`=0.86 gives `kVmp exact` 98.75), so the constant does
  stand in for the fallback. Shipped as `kVmp = 0.84f` in `src/control/peak_scan.h`.
* Regression-tested over the whole matrix, because a constant is only faithful where the learning never fires.
  `SIM_KVMP_START` sets the fallback once, before the first sweep, so the sweep's own learning still overwrites it; a
  per-tick constant would suppress the learning and fake a regression in every unshaded cell. 28 cells x {0.82, 0.84} x
  the 10 paired realisations, one host:

  | cell | mean delta | 95 % CI | |
  |---|---|---|---|
  | l4 | +1.72 | [+0.47, +2.97] | gain |
  | l1d | +1.50 | [+1.08, +1.93] | gain |
  | l1 | +1.15 | [+0.44, +1.87] | gain |
  | l2 | +0.94 | [+0.30, +1.57] | gain |
  | a6, wx-shade-walk | +0.28, +0.17 | straddle 0 | neutral |
  | h1-h4 | -0.00 .. -0.07 | straddle 0 | neutral |
  | the other 20 cells | -0.01 .. +0.06 | straddle 0 | neutral |

  0 significant regressions and 6 significant gains of 28 cells; the worst cell mean is -0.07 (h3, SE 0.25). The gains
  sit in the `l*` ramp cells, where the shade is already in at the boot sweep so the fallback is the value in use. The
  `a*` cells (shade arrives after an unshaded boot sweep) and the h1-h4 heating cells are flat - the control: where the
  sweep learns, the fallback is irrelevant and the change is invisible. So `kVmp = 0.82f` -> `0.84f` in
  `src/control/peak_scan.h` is a strict improvement where it acts and a no-op elsewhere. That is the fallback
  (line 50) only: the substring-count grid in `learn()` carries its own literal `0.82` (line 155) and is a separate,
  unmeasured knob, left as it was.

### Reproduce (round 2)

```bash
T=/tmp/scanf-tree; rm -rf $T; mkdir -p $T; rsync -a src test config $T/
OUT=/tmp/scanf-bin $T/test/host-stub/mppt-sim.sh none >/dev/null; ~/bin/offload build-sim $T /tmp/scanf-bin
cd doc/research/scan-share
for c in a1 a2 a3 a4 a5 a6 l1 l2 l3 l4 l5 l6 l1d a3d l2k a3k h1 h2 h3 h4 wx-shade2-move wx-shade3-move wx-shade-walk \
         wx-shade-cloud wx-sweep-shade wx-shade2 wx-shade3 wx-cloud; do for b in fry flat; do for o in 0 13 29 41 57; do
  for v in base u0990 u1000 u1010 u1015 u1020 u1025 D6; do echo "$c $v $b $o"; done; done; done; done > /tmp/jobs.txt
BIN=/tmp/scanf-bin HOST=pgx93 TAG=scanf-1 OUTDIR=/tmp/scanf-out xargs -P 18 -I{} ./job.sh "{}" < /tmp/jobs.txt > /tmp/results.txt
python3 agg.py /tmp/results.txt                                   # results-2.txt: the 2240 result lines of round 2
/tmp/scanf-bin scan-static > /tmp/static.txt && python3 static_cmp.py /tmp/static.txt --cases   # ~2 s
```

About 13-20 runs per minute on pgx93 (18 slots), 2240 runs in about 2.5 h.

## Round 3: current firmware (2026-11-24, night)

On main b8a489c5 with the study's sim commit on top (51994123 rebased, 8ecb5abe; not on main) the l2 gain of 1.015 had shrunk on the Mac: 97.9 % on the study base, 94.6 %
on main (base 0.97: 93.4 % on both). Round 3 finds the commit, measures the matrix on current firmware and tests a
fix in the sim.

### Culprit: ac7f3ffa (LS drop on accumulated duty decreases)

Bisect on origin/main from a754f0b2 (patch-equivalent of the study base e5fa75b1) to 446b8b71, each step with 51994123's
`mppt-sim.cpp` overlaid and the e7a1376d probe rule patched into `peak_scan.h` (no adaptation needed), cell l2,
fry, offset 0, Mac:

| Commit | l2 1.015 | PROBES (hit / miss-place / miss-noise) |
|---|---|---|
| a754f0b2, 44e16128, de7fb2b7, 6fe89389 | 97.92 % | 1 / 2 / 1 |
| **ac7f3ffa** "duty decreases that add up within the current filter's lag drop the LS to its minimum" | 93.45 % | 0 / 11 / 9 |
| 1819121a, 2b4916f5, fcf81a4e (after 3797fa4f) | 93.45 % | 0 / 11 / 9 |
| ba83c76c (scan near: start power before and after) .. 446b8b71 | 94.60 % | 1 / 8 / 7 |

0.97 stays at 93.41-93.45 % at every step (plant comparable). ba83c76c changes the scan sequence (near probes, then the
start point again), which recovers one hit in this realisation; the bias below is unchanged by it.

Mechanism: a scan moves to a probe above the operating point by lowering the duty in steps of up to pwmMax/64 + 1
per control update. Each step is below the single-step threshold (pwmMax/50), but since ac7f3ffa their leaky sum
`dropAcc` exceeds it within the current filter's lag, so the LS drops to `pwmRectMin` (320 counts) two or three times
per scan (`Set pwmLS 1490 -> pwmRectMin=320` at 600.7, 601.3, 601.6 s in l2; none before ac7f3ffa). The LS then
fades back in while the probe is settled and measured; the coil current freewheels through the LS body diode
(plant `diode_vf` 0.7 V on the fry/flat boards), so the output power the scan compares reads low. The start point
is measured before the travel and after the return (duty increases), so only probes above the operating point carry
the loss. Probe read / true gain, probes with true gain > 0.95 (Mac, SIM_V=1, 1.015):

| Cell (pairs) | a754f0b2 | 446b8b71 | 446b8b71 + LS hold |
|---|---|---|---|
| l2 (10) | 0.9969 | 0.9926 | 0.9986 |
| l4 (10) | 0.9984 | 0.9947 | 0.9998 |
| l1d (4) | 0.9983 | 0.9926 | 0.9992 |

Harvest, same runs: l2 98.06 / 96.21 / 98.13 %, l4 97.09 / 95.50 / 96.68 %, l1d 97.66 / 96.61 / 97.06 % (l1d only 4
pairs: the batch was stopped to take load off the Mac). In l2 the 1.015 probe sits at a true gain of 1.025..1.037
against the 3 % margin, so a 0.5-0.9 % low reading turns most hits into misses.

This is a firmware interaction, not a sim artefact: the scan travel trips the ac7f3ffa path, and a measurement
during the LS fade-in on a board with real body-diode conduction reads low in the same way. How large the loss is on
hardware depends on the real fade-in time and diode drop, which are not measured here.

### Fix tested in the sim: hold the probe measurement while the LS fades in

`scan-share/fix-ls-hold.patch` (sim experiment, not applied to the firmware): `PeakScan::hold`, set by
`MpptController` while sync rect is enabled, not forced and `pwmRect + pwmMax/64 < pwmRectMax`; while it is set, a
settled probe restarts its settle time. The ac7f3ffa protection stays as it is.

### Closed loop on current firmware

Binary sha256 `74bc3c9df196...` (tree 8ecb5abe = b8a489c5 + the study sim commit, before the vconv speed-up), the hold variant
`ac968ec2e4a0...` (same tree with the speed-up + `fix-ls-hold.patch`). Every run on **pgx93** (tags scanf3-matrix,
scanf3-fix), 28 cells x 10 paired realisations (fry/flat x offsets 0, 13, 29, 41, 57), fresh outputs
(`results-3.txt`, 1400 lines; `results-3-fix.txt`, 840; `closed-loop-tables-3.md`, with standard errors and landing
counts). Harvest delta vs base (0.97) of the same binary, points, mean (min..max):

| Cell | base harvest | u1000 | u1015 | u1020 | D6 | hold: base harvest | hold: u1015 | hold: u1020 |
|---|---|---|---|---|---|---|---|---|
| a1 | 99.02 | +0.00 (-0.02..+0.02) | -0.00 (-0.02..+0.01) | +0.00 (-0.02..+0.02) | -0.01 (-0.03..+0.01) | 99.01 | +0.00 (-0.01..+0.03) | +0.00 (-0.02..+0.02) |
| a2 | 99.51 | -0.00 (-0.02..+0.00) | -0.00 (-0.02..+0.02) | -0.01 (-0.03..+0.02) | -0.00 (-0.03..+0.01) | 99.49 | -0.01 (-0.02..+0.02) | +0.00 (-0.02..+0.03) |
| a3 | 98.75 | +0.00 (-0.03..+0.03) | +0.01 (-0.02..+0.04) | +0.01 (-0.02..+0.05) | +0.01 (-0.03..+0.04) | 98.73 | +0.01 (-0.01..+0.04) | +0.01 (-0.02..+0.02) |
| a4 | 99.07 | -0.00 (-0.03..+0.04) | -0.00 (-0.02..+0.03) | -0.00 (-0.05..+0.03) | -0.00 (-0.04..+0.03) | 99.01 | +0.00 (-0.03..+0.02) | +0.00 (-0.02..+0.04) |
| a5 | 99.29 | +0.00 (-0.05..+0.05) | -0.00 (-0.05..+0.04) | +0.00 (-0.03..+0.06) | +0.02 (-0.05..+0.09) | 99.23 | -0.00 (-0.05..+0.06) | +0.01 (-0.08..+0.09) |
| a6 | 97.94 | +0.00 (-0.01..+0.02) | -0.00 (-0.02..+0.01) | -0.00 (-0.05..+0.02) | -0.04 (-0.15..+0.01) | 98.39 | +0.01 (+0.00..+0.02) | -0.01 (-0.04..+0.01) |
| l1 | 95.23 | +0.02 (-0.01..+0.05) | +0.02 (-0.01..+0.05) | +0.03 (+0.00..+0.07) | +0.09 (+0.00..+0.51) | 95.23 | +0.03 (+0.01..+0.06) | +0.02 (-0.02..+0.06) |
| l2 | 93.43 | +0.00 (-0.04..+0.04) | +3.27 (+0.02..+5.35) | +4.40 (+0.03..+5.36) | +5.32 (+5.29..+5.35) | 93.36 | +4.55 (+1.38..+5.42) | +5.10 (+3.95..+5.41) |
| l3 | 97.39 | +1.98 (+1.55..+2.11) | +2.08 (+2.03..+2.11) | +2.08 (+2.04..+2.10) | +2.09 (+2.05..+2.12) | 97.37 | +2.09 (+2.06..+2.13) | +2.09 (+2.01..+2.14) |
| l4 | 94.02 | +0.00 (-0.02..+0.06) | +2.39 (-0.02..+5.34) | +3.76 (+0.51..+5.39) | +5.15 (+4.11..+5.38) | 93.95 | +4.20 (+2.16..+4.89) | +4.61 (+2.11..+5.37) |
| l5 | 94.45 | +1.08 (-0.06..+3.76) | +3.32 (-0.04..+5.95) | +4.49 (-0.02..+5.95) | +4.73 (+0.01..+5.95) | 94.30 | +4.70 (+0.00..+6.08) | +4.79 (+0.00..+6.08) |
| l6 | 99.20 | +0.02 (-0.02..+0.05) | +0.01 (+0.00..+0.05) | +0.02 (+0.00..+0.06) | +0.02 (+0.01..+0.03) | 99.20 | +0.01 (+0.00..+0.03) | +0.01 (+0.00..+0.04) |
| l1d | 95.26 | +0.00 (-0.02..+0.03) | +1.52 (+0.25..+2.40) | +1.89 (+0.66..+3.32) | +3.16 (+2.53..+3.72) | 95.25 | +2.17 (+1.04..+3.47) | +2.80 (+1.71..+3.54) |
| a3d | 98.77 | -0.00 (-0.05..+0.02) | -0.01 (-0.05..+0.01) | -0.01 (-0.06..+0.03) | -0.00 (-0.05..+0.02) | 98.75 | +0.00 (-0.02..+0.03) | +0.00 (-0.04..+0.03) |
| l2k | 98.35 | +1.01 (+0.00..+1.47) | +1.23 (+0.31..+1.50) | +1.23 (+0.32..+1.50) | +1.24 (+0.33..+1.52) | 98.64 | +0.91 (+0.33..+1.49) | +0.92 (+0.33..+1.49) |
| a3k | 99.14 | -0.03 (-0.08..+0.01) | -0.01 (-0.05..+0.02) | -0.01 (-0.07..+0.03) | -0.02 (-0.09..+0.02) | 99.18 | +0.00 (-0.03..+0.05) | -0.00 (-0.04..+0.05) |
| h1 | 98.86 | -0.03 (-0.12..+0.02) | -0.02 (-0.08..+0.04) | -0.02 (-0.06..+0.07) | -0.56 (-1.16..+0.01) | 98.79 | +0.00 (-0.04..+0.04) | -0.35 (-1.19..+0.04) |
| h2 | 98.10 | +0.93 (-0.01..+3.54) | +0.93 (-0.02..+3.55) | +0.94 (-0.01..+3.56) | +0.82 (-1.04..+3.55) | 97.95 | +1.07 (-0.01..+3.56) | +1.06 (-0.03..+3.56) |
| h3 | 98.08 | -0.20 (-1.56..+1.70) | +0.08 (-1.24..+1.80) | -0.08 (-2.54..+1.81) | +0.02 (-1.18..+1.99) | 98.30 | -0.07 (-1.09..+0.98) | -0.47 (-2.69..+1.80) |
| h4 | 98.56 | +0.01 (-0.54..+0.47) | -1.08 (-4.22..+0.91) | -0.84 (-3.47..+0.85) | -1.42 (-3.50..+0.33) | 98.60 | -0.62 (-1.75..+0.02) | -0.65 (-3.10..+1.13) |
| wx-shade2-move | 99.12 | +0.00 (-0.01..+0.02) | -0.00 (-0.01..+0.01) | +0.00 (-0.01..+0.02) | +0.00 (-0.02..+0.02) | 99.12 | -0.00 (-0.02..+0.02) | -0.00 (-0.01..+0.01) |
| wx-shade3-move | 99.33 | +0.00 (-0.01..+0.02) | +0.01 (+0.00..+0.04) | +0.01 (-0.02..+0.03) | +0.01 (-0.01..+0.03) | 99.31 | +0.01 (-0.01..+0.04) | +0.01 (-0.02..+0.04) |
| wx-shade-walk | 96.98 | -0.17 (-0.91..+0.02) | -0.46 (-3.54..+0.57) | -0.05 (-0.61..+0.54) | -0.13 (-1.28..+0.54) | 96.95 | -0.14 (-0.99..+0.49) | -0.11 (-1.59..+0.58) |
| wx-shade-cloud | 96.73 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | 96.71 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) |
| wx-sweep-shade | 99.25 | +0.02 (+0.01..+0.03) | +0.03 (+0.02..+0.04) | +0.03 (+0.01..+0.04) | +0.03 (+0.02..+0.04) | 99.23 | +0.03 (+0.01..+0.04) | +0.02 (+0.01..+0.04) |
| wx-shade2 | 99.50 | -0.01 (-0.03..+0.02) | -0.01 (-0.03..+0.01) | -0.02 (-0.08..+0.01) | -0.01 (-0.05..+0.01) | 99.49 | -0.01 (-0.04..+0.02) | +0.00 (-0.02..+0.03) |
| wx-shade3 | 99.44 | -0.00 (-0.02..+0.02) | -0.00 (-0.03..+0.02) | +0.00 (-0.02..+0.01) | +0.00 (-0.02..+0.02) | 99.43 | +0.00 (-0.03..+0.02) | +0.00 (-0.01..+0.04) |
| wx-cloud | 99.05 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) | 99.01 | +0.00 (+0.00..+0.00) | +0.00 (+0.00..+0.00) |
| **mean of 28 cells** | | **+0.17** | **+0.48** | **+0.64** | **+0.73** | | **+0.68** | **+0.71** |
| worst cell mean | | -0.20 (h3) | -1.08 (h4) | -0.84 (h4) | -1.42 (h4) | | -0.62 (h4) | -0.65 (h4) |

Compared with round 2 (+0.71 at 1.015): without the hold 1.015 gives +0.48 (l2 +3.27 vs +4.39, l4 +2.39 vs +3.54, l1d
+1.52 vs +1.98, l5 +3.32 vs +5.31) and h4 falls to -1.08 (se 0.60; 48 MISS-place landings in 10 runs, round 2: 1).
With the hold 1.015 gives +0.68 (l2 +4.55, l4 +4.20, l1d +2.17, l5 +4.70); absolute harvest of the hold binary vs
the current one at 1.015: +0.21 points over the 28 cells (l4 +1.75, l2 +1.20, l5 +1.23, l1d +0.64, h4 +0.49), cells
without upward moves -0.06..+0.05 (a6 +0.46, both base and probes). With the hold, 1.02 adds only +0.03 over 1.015
and costs h1 -0.35 and h3 -0.47.

h4 stays below round 2 with the hold too (-0.62, se 0.22; round 2 +0.03). Not bisected: it can come from other
commits since the round 2 base (the near-probe sequence of ba83c76c, the house base load and pack refit of 52063f84)
or from the hold lengthening the scans.

Main at 96bbd0bf (this commit's parent) has no change to `src/control/peak_scan.h`, `src/converter/buck.h` or the scan path of
`src/control/mppt.cpp` since b8a489c5; its `mppt-sim.cpp` has more scenarios and knobs (`SIM_KVMP_*` above), not re-run here.

### Recommendation

* Keep 1.015. On current firmware without a fix, 1.02 recovers more of the upward gain (+0.64) but with h4 -0.84
  and the heating risk of round 2; that trades the culprit's measurement error for overshoot.
* Fix the scan measurement instead: the probe must not be measured while the LS fades in after an ac7f3ffa drop.
  The sim fix (`fix-ls-hold.patch`) restores the round 2 gain (+0.68). Alternatives: let the scan travel in single
  steps above pwmMax/50 only once (one LS drop at the start of the travel instead of two or three), or exempt scan
  travel from `dropAcc` (not tested; it removes the reverse-current protection ac7f3ffa added for the travel).
* Open: the h4 regression vs round 2, and hardware confirmation of the probe bias (scan log `best x` vs a manual
  probe at the same Vin with the LS settled).

### Sim speed-up

Profile of one wx-shade-gen run (l2, fry ring board; macOS `sample`, 65 k samples): the cycle-by-cycle plant is
~95 % of the time (ring model `ringOff` / `RingSeg::at` / sincos / atan2 ~55 %, `expf` ~13 %, `stepOneCycle*`
~16 %, `pvCurrent` ~12 %, `xBuild` ~2-15 % depending on how often the shade changes); firmware, filters and output
are below 1 %, and runs without SIM_V print only the 30 s status lines. `src/sim/vconv.h` now evaluates equal
substrings once in `xBuild()` and starts `pvCurrent()`'s table search from the last bracket (host-only exact-string
path). Output is byte-identical (l2 fry 0, l1d flat 29 on vup, `cmp` apart from the tree path in the noise line);
wall time per run on vup 48-51 s before, 46-48 s after. Larger gains need a coarser plant (`SIM_RING=ideal`, fewer
plant steps per ADC sample), which changes results and would need re-validation.

### Reproduce (round 3)

```bash
T=/tmp/scanf3-tree; rm -rf $T; mkdir -p $T; rsync -a src test config $T/
OUT=/tmp/scanf3-bin $T/test/host-stub/mppt-sim.sh none >/dev/null; ~/bin/offload build-sim $T /tmp/scanf3-bin
cd doc/research/scan-share
for c in a1 a2 a3 a4 a5 a6 l1 l2 l3 l4 l5 l6 l1d a3d l2k a3k h1 h2 h3 h4 wx-shade2-move wx-shade3-move wx-shade-walk \
         wx-shade-cloud wx-sweep-shade wx-shade2 wx-shade3 wx-cloud; do for b in fry flat; do for o in 0 13 29 41 57; do
  for v in base u1000 u1015 u1020 D6; do echo "$c $v $b $o"; done; done; done; done > /tmp/jobs.txt
BIN=/tmp/scanf3-bin HOST=pgx93 TAG=scanf3-matrix OUTDIR=/tmp/scanf3-out xargs -P 18 -I{} ./job.sh "{}" < /tmp/jobs.txt > /tmp/results.txt
python3 agg.py /tmp/results.txt
# hold variant: a second tree with `git apply doc/research/scan-share/fix-ls-hold.patch`, base u1015 u1020 only
```

About 19 runs per minute on pgx93 (18 slots, ~50 s per run), 1400 runs in about 75 min. Bisect step (Mac): `git archive
<commit> src test config`, 51994123's `test/host-stub/mppt-sim.cpp` over it, `patch -p1` with e7a1376d's
`src/control/peak_scan.h` hunk where `probeHigh` is missing, the mppt-sim.sh compile line, then
`SIM_CONF=tracker.conf:pv_substrings=6 SIM_RING=fry SIM_NOISE=fry SIM_NOISE_OFS=0 SIM_SHADE=2,0.65,r,0,0.45
SIM_SCAN_UP=1.015 <bin> wx-shade-gen`.

## Round 4: LS hold in firmware (2026-11-25)

The round 3 sim patch, implemented in the firmware.

### Change

* `SynchronousConverter::lsFading()` (`src/converter/buck.h`): sync rect on and the LS command more than `pwmMax/64` below
  its limit. The same expression already decided when `pwmPerturbFractional()` keeps the fade going on a zero
  step; that call now uses the getter, so no state is duplicated.
* `PeakScan::update(..., bool hold = false)` (`src/control/peak_scan.h`): while `hold` is set, a settled measurement
  restarts its settle time and drops its partial average. Shared by every phase: the reference P0 and P0', the
  candidates, the near-point probes, the move's landing measurement and the sweep return pass.
* `MpptController::update()` (`src/control/mppt.cpp`) passes `converter.lsFading() && !converter.forcedPwm_()` at both
  call sites (scan and return pass). RT cost: a few loads and compares per tick, no new member, no RAM.
* Bound: the 30 s timeout now also covers the near-point phase (counted from the scan start; the candidates'
  30 s still start after it). Without that a fade that never ends would stall the scan in its near probes
  forever; the Ref / Probe / Back / Go phases and the return pass already had the 30 s timeout (ended 4, back to
  d0 / the captured duty). The near probes take about 8 s at most otherwise, so the new bound does not fire.
* ac7f3ffa's drop (`dropAcc`) is untouched.

Which probes carry the bias: those reached by lowering the duty, i.e. candidates above the operating point, the
+`scan_near_v` near probe, P0' after candidates that were all below the start point, and every return-pass probe
(the pass walks up from the sweep's bottom, so each step lowers the duty, and each probe is compared with its
down-pass power: `rDev` and the ranking read low by the fade). P0 (start point, before any travel) and probes
below the start point (duty increases) are not affected. The hold covers all of them; the return-pass effect was
not measured separately (wx-sweep-return harvest 97.6 % on both binaries).

### Test

`test_scan_probe_waits_for_ls_fade` (`test/test_tracker.cpp`, registered in `test/main.cpp`): the ScanRig gets an
LS model (duty decreases adding up to T/50 within about 40 ms mark the LS as fading for 400 ms, during which the
power reads `lsLoss` = 1 % low; the rig passes the fade as `hold`). Two substrings at 0.655, from the 45 V maximum:
the full-string maximum is 3.7 % better. Without the hold the probe reads x1.026 and the scan stays (ended 1);
with it x1.037 and it moves (ended 2, Vin > 64 V). A third run keeps the LS fading for good with near probes on: the
scan ends at the timeout (ended 4). Host Unity shim: passes with the change; fails without the hold line (first
part) and without the near-phase timeout (third part).

`test_scan_timeout_returns_to_start` failed on main: the rig's start duty was truncated while `update()` gets the
rounded one (773 vs 774); the test now rounds. `test_scan_probe_above_weak_peak` also fails on main and with this
change (probe x1.029 vs the 3 % margin; round 2 read x1.031): not addressed here.

### Closed loop

Binaries built from a tree export: origin/main e418cdf3 (sha256 `dd94eeda9cd5...`) and the same tree with this
change (`5b3290ba54c6...`), `offload build-sim`, every run on **pgx93** (tags lshold-main, lshold-fix), 28 cells x
10 paired realisations, base (0.97) vs u1015. 10 of 1120 runs lost their ssh link and were re-run (same host,
binary and key). Harvest delta vs the same binary's base, points, mean (min..max); scan time per scan from the
`== SCAN` line:

| Cell | main: base harvest | main: u1015 | fix: base harvest | fix: u1015 | s per scan at u1015, main / fix |
|---|---|---|---|---|---|
| a1 | 99.02 | -0.00 (-0.02..+0.01) | 99.01 | +0.00 (-0.01..+0.03) | 1.95 / 2.44 |
| a2 | 99.51 | -0.00 (-0.02..+0.02) | 99.49 | -0.01 (-0.02..+0.02) | 1.68 / 2.16 |
| a3 | 98.75 | +0.01 (-0.02..+0.04) | 98.73 | +0.01 (-0.01..+0.04) | 2.26 / 2.90 |
| a4 | 99.07 | -0.00 (-0.02..+0.03) | 99.01 | +0.00 (-0.03..+0.02) | 2.36 / 3.07 |
| a5 | 99.29 | -0.00 (-0.05..+0.04) | 99.23 | -0.00 (-0.05..+0.06) | 2.95 / 3.85 |
| a6 | 97.94 | -0.00 (-0.02..+0.01) | 98.39 | +0.01 (+0.00..+0.02) | 2.96 / 3.70 |
| l1 | 95.23 | +0.02 (-0.01..+0.05) | 95.23 | +0.03 (+0.01..+0.06) | 1.62 / 2.19 |
| l2 | 93.43 | +3.27 (+0.02..+5.35) | 93.36 | +4.55 (+1.38..+5.42) | 2.38 / 3.12 |
| l3 | 97.39 | +2.08 (+2.03..+2.11) | 97.37 | +2.09 (+2.06..+2.13) | 2.16 / 2.76 |
| l4 | 94.02 | +2.39 (-0.02..+5.34) | 93.95 | +4.20 (+2.16..+4.89) | 2.34 / 3.18 |
| l5 | 94.45 | +3.32 (-0.04..+5.95) | 94.30 | +4.70 (+0.00..+6.08) | 2.94 / 3.74 |
| l6 | 99.20 | +0.01 (+0.00..+0.05) | 99.20 | +0.01 (+0.00..+0.03) | 7.68 / 9.41 |
| l1d | 95.26 | +1.52 (+0.25..+2.40) | 95.25 | +2.17 (+1.04..+3.47) | 1.68 / 2.19 |
| a3d | 98.77 | -0.01 (-0.05..+0.01) | 98.75 | +0.00 (-0.02..+0.03) | 2.29 / 2.95 |
| l2k | 98.35 | +1.23 (+0.31..+1.50) | 98.64 | +0.91 (+0.33..+1.49) | 2.60 / 3.42 |
| a3k | 99.14 | -0.01 (-0.05..+0.02) | 99.18 | +0.00 (-0.03..+0.05) | 2.27 / 2.96 |
| h1 | 98.86 | -0.02 (-0.08..+0.04) | 98.79 | +0.00 (-0.04..+0.04) | 1.88 / 2.51 |
| h2 | 98.10 | +0.93 (-0.02..+3.55) | 97.95 | +1.07 (-0.01..+3.56) | 1.96 / 2.51 |
| h3 | 98.08 | +0.08 (-1.24..+1.80) | 98.30 | -0.07 (-1.09..+0.98) | 2.26 / 2.91 |
| h4 | 98.56 | -1.08 (-4.22..+0.91) | 98.60 | -0.62 (-1.75..+0.02) | 2.28 / 2.86 |
| wx-shade2-move | 99.12 | -0.00 (-0.01..+0.01) | 99.12 | -0.00 (-0.02..+0.02) | 2.10 / 2.73 |
| wx-shade3-move | 99.33 | +0.01 (+0.00..+0.04) | 99.31 | +0.01 (-0.01..+0.04) | 2.16 / 2.67 |
| wx-shade-walk | 96.98 | -0.46 (-3.54..+0.57) | 96.95 | -0.14 (-0.99..+0.49) | 3.19 / 3.95 |
| wx-shade-cloud | 96.73 | +0.00 (+0.00..+0.00) | 96.71 | +0.00 (+0.00..+0.00) | 2.32 / 2.78 |
| wx-sweep-shade | 99.25 | +0.03 (+0.02..+0.04) | 99.23 | +0.03 (+0.01..+0.04) | 3.94 / 5.09 |
| wx-shade2 | 99.50 | -0.01 (-0.03..+0.01) | 99.49 | -0.01 (-0.04..+0.02) | 2.81 / 3.95 |
| wx-shade3 | 99.44 | -0.00 (-0.03..+0.02) | 99.43 | +0.00 (-0.03..+0.02) | 2.85 / 3.70 |
| wx-cloud | 99.05 | +0.00 (+0.00..+0.00) | 99.01 | +0.00 (+0.00..+0.00) | 2.33 / 3.13 |
| **mean of 28 cells** | | **+0.48** | | **+0.68** | |
| worst cell mean | | -1.08 (h4) | | -0.62 (h4) | |

Every one of the 560 result lines per binary has the same `h2` as round 3 (main: `results-3.txt`, fix:
`results-3-fix.txt` with `fix-ls-hold.patch`), so the firmware change behaves exactly like the sim patch and the
new near-phase bound never fired. MISS-noise landings (10 runs): l2 24 -> 0, l4 11 -> 0, l5 24 -> 1, l1d 19 -> 5,
h4 10 -> 0. Scans take about 25-30 % longer (the fade-in time per probe reached by a duty decrease).

Suite: all 147 scenarios of `mppt-sim.sh --list` exit 0 on both binaries (pgx93, tags lshold-suite-main /
lshold-suite-fix); 11 differ in their SUMMARY / TRACKER lines, by at most 0.2 points of harvest
(wx-shade-cloud 97.1 -> 96.9 %, wx-sweep-learn 99.4 -> 99.3 %).

h4 stays at -0.62 (se 0.22); not investigated here.

### Open

* Hardware: the real fade-in time and diode drop set the bias and the extra scan time; neither is measured.
* Forced PWM is excluded as in the patch, although an LS that lags its complementary limit there also leaves a
  body-diode gap; ac7f3ffa's drop does not run in forced PWM, so the fade is short there.
* A manual LS count (`rect-cal`, bench) can keep `lsFading()` true: a scan then runs into its 30 s timeout.

Files: `scan-share/results-4-main.txt`, `results-4-fix.txt` (560 lines each), `closed-loop-tables-4.md`.

## h4 heating loss (2026-11-25)

Question: round 3 found h4 at 1.015 vs 0.97 = -1.08 (-0.62 with `fix-ls-hold.patch`), round 2 +0.03. What changed
besides ac7f3ffa?

Answer: once the LS hold is in, no firmware commit after a754f0b2 changes h4 beyond noise. Round 2's +0.03 and round
3's -0.62 come from the same 10 realisations falling on different sides of two thresholds. Over 30 pairs, every tree
with the hold gives -0.41 .. +0.03. The loss is firmware behaviour that predates the study base: if the boot sweep
learned `kVmp`, the stale Voc puts the probe above the heated global maximum. Two side findings: since 386cc936 the
sim runs the ring boards with the wrong input capacitance, and a 0.84 `kVmp` fallback makes h4 worse.

### Method

Cell h4 only (`SIM_SHADE=1,0.75,v,1,0.3,600 SIM_VOCDRIFT=-0.12,700,420`, `pv_substrings=6`), 30 paired
realisations: fry/flat x `SIM_NOISE_OFS` 0 13 29 41 57 (the round 2/3 offsets) 1 2 6 7 8 9 10 15 16 17, variants
base (0.97) and u1015.

Each tree is `git archive <commit> src test config` with 51994123's `mppt-sim.cpp` overlaid, e7a1376d's probe rule
patched in where `probeHigh` is missing, and `fix-ls-hold.patch` applied (suffix H; suffix N: without it). Builds
used `offload build-sim`. Every run was on **pgx93**, under `offload hold` (tags h4bis-*), with the binary run
directly on the host (`scan-share/h4bis/rjob.sh`). This was needed because the Mac's parallelism guard refuses a
local `xargs -P` above 4, even for ssh wrappers. Per-run lines are in `scan-share/h4bis/results.txt`; the scripts are
next to it.

Checks:

* r2N (round 2's tree `/tmp/scanf-tree`, rebuilt) reproduces round 2 byte for byte (h4 u1015 fry 57 98.95 %, flat 0
  98.78 %, ...).
* cur (round 3's hold tree) reproduces `results-3-fix.txt` (fry 57 97.50 %).
* a754N and 6fe89389N are byte-identical to r2N in all 60 outputs. So for h4, e5fa75b1 (the study base) equals
  a754f0b2, although their lineages differ (a754f0b2 also carries c4805eb8, 8627ff79, dcba51d3 and c9a4be4b).

### Bisect table

All values are h4, 1.015 minus 0.97, in points, as the mean over 30 pairs (se in brackets). Column meanings:

* "10 ofs": the 10 round 2/3 realisations only.
* "learned / default": pairs whose boot sweep learned `kVmp` (probe share x 6 > 67 V, see below), and the rest.
* "miss-place": MISS-place probes over 30 runs.

| Tree | u1015 - base | 10 ofs | vs a754H (paired) | learned / default | base | u1015 abs. | miss-place |
|---|---|---|---|---|---|---|---|
| r2N (round 2 tree, e5fa75b1) | -0.20 (0.16) | **+0.03** | +0.21 (0.14) | -0.39 (18) / +0.08 (12) | 98.55 | 98.35 | 39 |
| a754H (a754f0b2 + hold) | -0.41 (0.19) | -0.24 | 0 | -0.93 (9) / -0.19 (21) | 98.47 | 98.06 | 56 |
| ac7f3ffaN (no hold) | -0.54 (0.24) | -0.82 | -0.13 (0.30) | -0.97 (18) / +0.11 (12) | 98.65 | 98.11 | 65 |
| ac7f3ffaH | -0.21 (0.11) | -0.02 | +0.20 (0.21) | -0.48 (18) / +0.20 (12) | 98.55 | 98.33 | 29 |
| ba83c76cH | +0.03 (0.16) | -0.04 | +0.44 (0.28) | -0.10 (18) / +0.22 (12) | 98.46 | 98.48 | 30 |
| b446N (51994123, no hold) | -0.58 (0.21) | -0.51 | -0.18 (0.26) | -0.91 (18) / -0.10 (12) | 98.59 | 98.00 | 77 |
| b446H (446b8b71 + hold) | +0.03 (0.16) | -0.04 | +0.44 (0.28) | -0.10 (18) / +0.22 (12) | 98.46 | 98.48 | 30 |
| cur (8ecb5abe + hold, round 3's tree) | -0.35 (0.10) | **-0.62** | +0.06 (0.18) | -0.56 (17) / -0.08 (13) | 98.51 | 98.16 | 42 |
| cin (cur, sim Cin fixed) | +0.03 (0.16) | -0.04 | +0.44 (0.28) | -0.10 (18) / +0.22 (12) | 98.46 | 98.48 | 30 |

ba83c76cH, b446H and cin produce identical outputs. From ba83c76c to 8128b271 nothing changes h4, and cin's src
differs from b446H's only by config renames.

1819121a and 3797fa4f (between ac7f3ffa and ba83c76c) were not run, since the commits on either side are within noise
of each other. No step is significant; the largest paired step is +0.44 (se 0.28).

The only significant firmware difference is the hold itself: b446N vs cin is -0.61 (se 0.18), from 14 MISS-noise
landings on the two-probe scans described below.

Other candidates:

* 52063f84 (pack refit, base load) only touches the cv-hold scenarios; it does not change wx-shade-gen.
* The other session's SIM_KVMP_* knobs are not on main (they exist only in the `/tmp/scanf*` trees); the fallback
  experiment below stands in for them.

### Mechanism

Two thresholds decide each h4 realisation.

1. **`kVmp` learning at the boot sweep.** The plant's Vmpp/Voc is 68.8 / 80 = 0.860, and the learning window is
   `r > 0.74 && r < 0.86` (`onSweepMpp`). Noise decides whether the sweep's EWM Vin at the MPP lands just below or
   above 0.86 Voc.
   * Learned runs scan with vs0 = kVmp Voc / n = 68.2 / 6 = 11.37 V.
   * The others keep 0.82: vs0 = 0.82 x 79.9 / 6 = 10.92 V.

   The first PROBE line shows which case a run is in: probes at 35.0 / 46.7 / 58.4 V (learned) or 34.2 / 45.6 /
   57.0 V (default) at t = 146. Most trees learned in 18 of 30 pairs; a754H learned in 9 of 30.
2. **m0 at the scan after the shade step.** After the 12 % heating and the 720 s step, the operating point is the
   5-substring peak at 51.5 V, and G is the 6-substring maximum at 63.8 V (x1.067). The scan computes
   m0 = round(Vin / vs0) and probes at m shares of sh = (Vin / m0 + vs0) / 2. vs0 comes from the cold sweep, so it is
   12 % stale.

| kVmp | v0 | m0 | sh | probe (1.015) | vs G | outcome |
|---|---|---|---|---|---|---|
| 0.82 | 51.5 | 5 | 10.61 | 6 x: 64.6 V | +1.3 % | HIT (every such scan, all trees) |
| learned 0.853 | > 51.2 | 5 | 10.84 | 6 x: 66.0 V | +3.4 % | reads x0.97 .. 1.00: **MISS-place** |
| learned 0.853 | < 51.2 | 4 | 12.12 | 5 x: 61.3 V, 6 x: 73.6 V | -3.9 % | reads x1.030 .. 1.038 against the 3 % margin: HIT |
| 0.97, learned | > 51.2 | 5 | 10.84 | 6 x 0.97: 63.1 V | -1.1 % | HIT |

With `kVmp` learned, the m0 boundary (4.5 x 11.37 = 51.2 V) sits inside the operating point's dither (v0 50.5 ..
52.3 V), so every scan is a coin toss. A MISS-place leaves the reference off, and the scan repeats about every 62 s
until a draw gives m0 = 4. The number of misses is geometric: 1 to 17 per run, costing 0.5-4 points. Example (cin,
fry, offset 0): at 745 s `1 probe, best x0.970 at 66.2 V` (MISS-place), at 806 s
`2 probes, best x1.037 at 61.3 V, moving` (HIT).

Without the hold (ac7f3ffaN, b446N and the round 3 matrix), the m0 = 4 scan reads 0.5-0.7 % low because of the
ac7f3ffa LS drops (`best x1.030 at 61.2 V`, true 1.035). That falls under the margin, so the loop continues
(MISS-noise, up to 18 scans) and loses up to 4.2 points. This is round 3's -1.08.

Post-step scans on the wrong peak, 30 runs each:

| Tree | 1 probe HIT | 1 probe MISS-place | 2 probes HIT | 2 probes MISS-noise | max scans in one run |
|---|---|---|---|---|---|
| r2N | 13 | 37 | 15 | 0 | 18 |
| ac7f3ffaN | 11 | 62 | 13 | 17 | 18 |
| ac7f3ffaH | 10 | 25 | 18 | 0 | 6 |
| b446N | 12 | 74 | 16 | 14 | 18 |
| cin | 10 | 27 | 18 | 0 | 17 |
| cin-k82 (no learning) | 28 | 0 | 0 | 0 | 1 |

m0 = 5 is the correct count: 5 substrings conduct at the operating point. The probe overshoots because the cold vs0
enters the share mean, so half of the 12 % heating error remains. This is round 2's static -12 % regression
(`G probe dV -1.2 -> +3.4 %`); in closed loop it appears only when `kVmp` was learned.

This is firmware behaviour, not a sim artefact. On hardware it needs the same sequence: a cold clear sweep that
learns `kVmp`, heating of about 10 % without a new sweep, then a shade that puts G one substring above the operating
point. The dither around the m0 boundary would be a different size there.

### kVmp experiments (cin tree)

| Variant | base | u1015 | u1015 - base | u1015 min | miss-place |
|---|---|---|---|---|---|
| cin (learn in 0.74..0.86, fallback 0.82) | 98.46 | 98.48 | +0.03 (0.16) | 95.37 | 30 |
| k82: never learn, 0.82 | 98.58 | **98.72** | +0.14 (0.09) | 97.89 | 2 |
| k84: fallback 0.84 | 98.54 | 98.32 | -0.21 (0.16) | 95.37 | 51 |
| kL: window to 0.87 (always learns) | 97.91 | 98.31 | +0.39 (0.28) | 95.37 | 32 |

* k84 and kL have 29 and 28 pairs: 4 runs were deleted in flight by a stale-file cleanup.
* k84's fallback gives vs0 = 11.19 V and an m0 = 5 probe at 65.4 V (+2.5 %), so the default-kVmp runs miss too:
  -0.21 (se 0.11) paired vs cin.
* kL's positive delta comes from a worse base (0.97 also misses with a learned `kVmp`, at m0 = 4). Its absolute
  u1015 harvest is below cin's.

### Side finding: plant input capacitance on current main

Since 386cc936 the vconv plant reads `plant_c_in`, which `config/lab/vconv_mock/conf/vconv.conf` sets to `470e-6`.
`test/host-stub/plant_boards.h` still writes the board value under the old key `c_in` (1.2 mF for fry and flat), and
setup ignores it ("vconv.conf: c_in ignored, plant_c_in is set"). Before the rename, the appended duplicate `c_in` won.

So every SIM_RING run on 8128b271 or later used 470 uF, including all of round 3's matrix and hold runs. On h4 this
alone moved 1.015 by -0.38 (se 0.19): cur vs cin, same firmware. The fix is to write `plant_c_in` in
`PlantBoard::conf()`. It is applied here only in the cin* bisect trees, not in the repo, and round 3's tables were
not re-run with it.

### Recommendation

* Do not treat h4 as a firmware regression since round 2. With the hold, 1.015 costs -0.2 .. 0 points on h4 in
  expectation on every firmware since a754f0b2 (30 pairs), the same as on round 2's firmware (-0.20).
* Firmware fix for the remaining loss (proposed, not implemented or tested): keep the stale vs0 from lifting a probe
  above m0. When Vin / m0 is more than about 4 % below vs0 (heating since the sweep), use Vin / m0 alone as the share
  for probes above m0, or rescale vs0 by (Vin / m0) / vs0. In this case that gives 6 x 1.015 x 10.30 = 62.7 V
  (-1.7 %, HIT). A shaded operating point sits at or above its m shares, so the rule should trigger on heating, not
  on shade. Before it lands, check l2 / l4 / l1d (their 1.015 gain depends on sh) and h1-h4.
* Learning window: the plant's kp sits on the window edge, so learning flips per realisation. Field kp is 0.79-0.85,
  so mainly the sim's kp 0.86 cells are affected. Widen the window or accept the coin toss.
* The 0.84 fallback costs h4 -0.21 (se 0.11). That is small against its +1.41 on l2, but it adds to the heating loss
  until the probe rule above is in.
* Fix `plant_boards.h` (`c_in` -> `plant_c_in`) and re-run round 3's matrix: every ring-board result since 386cc936
  used 470 uF.

### Unverified

* Hardware: `kVmp` learning, the m0 dither and the heated overshoot are sim results only.
* The probe-share fix is a proposal; no run tested it.
* The Cin artefact's effect on the other 27 round 3 cells was not measured.
* 1819121a and 3797fa4f were not run with the hold; both ends of their range are within noise.

## Round 5: sim Cin fixed, heating rule (2026-11-25)

### Changes

* `test/host-stub/plant_boards.h` writes `plant_c_in` (1.2 mF); every ring-board run since 386cc936 had used 470 uF.
* `PeakScan::heatCut` (0.96): when `kVmp` was learned at a sweep and Vin / m0 < heatCut x vs0, probes above m0 use
  Vin / m0 as the share instead of the mean with vs0 (sim knob `SIM_SCAN_HEAT`, 0 = off; job.sh variants `tNN`).
* Unit tests: `test_scan_probe_after_heating` (rig: swept cold, Voc 80 -> 70.4 V; off: probe at 66.3 V reads x0.96 and
  stays, on: 63.3 V, moves x1.08). `test_scan_probe_waits_for_ls_fade` pins `kVmp` 0.82: with the 0.84 fallback
  (438c1ddf) its probe lands at 68.4 V and reads x1.038 even during the fade, so the no-hold case moved.

### Method

Round 4's 28 cells x fry/flat x offsets 0 13 29 41 57, all on pgx93 (`offload hold`, job.sh `DIRECT=1` on the host).
Tree = origin/main 438c1ddf (0.84 fallback) + the changes above. Variants: base (0.97, heat off), t0 (1.015,
heat off = current firmware with the Cin fix), u1015 (1.015, heatCut 0.96), t93 (0.93). First binary: rule ungated
(`results-5.txt`); second: gated on a learned `kVmp` (`results-5-gated.txt`, t0 and u1015 only; t0 byte-identical
to the first binary's in all 280 runs). `python3 agg5.py <file>`.

### Results (points, mean over 10 pairs, se in brackets)

| Cell | 1.015 - 0.97 (Cin fixed) | heat 0.96 ungated | heat 0.93 ungated | heat 0.96 gated |
|---|---|---|---|---|
| l2k | +0.41 (0.13) | **-0.31 (0.14)**, min -1.45 | -0.31 (0.14) | 0.00 |
| h3 | -0.41 (0.25) | +0.76 (0.18) | +0.76 (0.18) | +0.20 (0.14) |
| h4 | -0.13 (0.08) | +0.19 (0.06) | +0.15 (0.05) | +0.10 (0.05) |
| wx-shade-walk | -0.06 (0.09) | -0.01 (0.11) | 0.00 (0.12) | -0.04 (0.04) |
| other 24 cells | within +-0.02 except l1 +1.04, l2 +5.36, l3 +0.82, l4 +5.33, l5 +5.45, l1d +3.32, h2 +0.19 | within +-0.01 | 0 | within +-0.01 |
| mean of 28 | +0.763 | +0.022 | +0.022 | +0.009 |

* With the correct Cin, 1.015 vs 0.97 gains +0.76 points on average (round 4: +0.68 with 470 uF); the heated cells
  h3/h4 still lose -0.41/-0.13 against 0.97.
* Ungated, the rule also fires in l2k (plant Vmpp/Voc 0.80, sweep never learns, fallback 0.84): Vin / m0 sits 6 %
  below vs0 without any heating, and the 6x probe lands at 62.7 V for a maximum at 68.7 V (-8.7 %; the mean put it at
  -4.7 %). There the weak substrings lift the higher maximum ~10 % above 6 shares, and the mean's excess compensates.
* Gated, l2k is untouched and h3/h4 keep part of the gain: runs whose boot sweep did not learn `kVmp` fall back to
  the mean. Net h3 vs 0.97: -0.21, h4: -0.03.

### Unverified

* Hardware: the rule fires only after a learned `kVmp` and >4 % heating without a new sweep; seen in the field from 11-29 (below).
* The cutoff (0.96 vs 0.93) makes no difference in these cells; nothing between was run.

## Field check 2026-11-29/30 (fry, flat on 1278-1309, `heat` tag from 46488beb)

The heating rule fired in the field: 14 scans carried `, heat` (fry 6, flat 8) out of 186 scans on both devices.

* Moves from heat scans: 2. fry 11-30 14:49, upward 54.2 -> 66.0 V (x1.071), is the case the rule targets: the four
  5-minute scans after it read the lower peak at x0.85-0.88, so the move held until the 15:14 sweep. (The scan line's
  `P 163.0->163.6 W` is measured at the starting point around the probes, before the move; it says nothing about
  power after landing.) flat 11-30 16:33 moved downward (53.9 -> 35.9 V, x1.116); the rule changes only the
  upward probes, so that move does not involve it.
* No heat scan moved to a lower peak. 12 found no better candidate (best x0.36-0.99).
* fry 11-30 had 107 scans, 10 moves and 10 near misses: two peaks near 55 V and 68 V traded the lead (08:57-09:17 the
  far one read x1.01-1.03 every minute, then moves 44 -> 68 -> 56 -> 68 V). The near-miss retry (one scan a minute)
  explains the count; what the churn cost is not measured here (see the next section).
* Not enough heat moves to put a number on the gain. Log source: havan console log, scan-field-report 3f8972bd.

## Field check to 12-02 (fry, flat, 11-29..12-02)

Totals from `scan-field-report.py --days 7` (no partial days marked; 12-01 had only 5-7 sweeps per device):

| device | scans | moves | near misses | heat scans | heat moves |
|---|---|---|---|---|---|
| fry | 191 | 16 | 15 | 11 | 1 |
| flat | 74 | 4 | 0 | 9 | 1 |

* Heat moves: two, both 11-30. fry 14:49 (54.2 -> 66.0 V, x1.071): the next four scans read the old branch at
  54.7, 54.3, 54.6, 54.5 V, x0.877, 0.867, 0.863, 0.852, and the 15:14 sweep put the MPP at 68.7 V (136.8 W); at 15:17
  a scan moved fry back to 56.1 V. flat 16:33 (53.9 -> 35.9 V, x1.116, then 40.9-43.4 V): later scans probed the
  higher branch at 50.1 V (x0.659) and 51.0 V (x0.581), near but not at the 53.9 V it left; its 16:49 sweep landed at
  31.5 V. Both moves held until the next sweep or scan move. flat's move was downward, so it does not exercise the
  upward-probe change (see above).
* Power ratio to the other converter (1-min means, InfluxDB) as a rough light reference only: the strings differ and
  shade differently, and the ratio drifts without any move (fry/flat 0.625 -> 0.665 from 09:03 to 09:06 on 11-30 at a
  steady 70.6-70.9 V). Around fry's 14:49 move fry/flat was 0.671-0.689 at 14:46-14:48 and 0.731-0.759 from 14:49 to
  14:51; around flat's 16:33 move flat/fry went from 4.17 (16:32) to 5.35 and 5.07 (16:34, 16:35). Neither shows a
  drop at the move; neither isolates the gain.
* No heat move to a lower-power candidate. The other 18 heat scans found none better (best x0.359-0.988); fry 12-01
  10:14-10:29 read the 53.2-53.4 V branch at x0.892-0.895 four times at 463-493 W.
* No day passed 10 near misses per device (fry 11-30: 10, 12-02: 3). A near miss at x1.01-1.03 means the present
  point was 1.0-2.9 % below the candidate at that probe (1 - 1/x); the 08:57-09:01 run on fry 11-30 read x1.012-1.025,
  1.2-2.4 %, for five consecutive one-minute scans before the 09:02 move. Whether that shortfall held between probes,
  and what the moves gained, the ratios cannot separate from drift.
* Every move in the four days went to a higher-power candidate (x1.030-1.568).
* Coverage: the logs span midnight to 23:59 on all four days for both devices, but the report marks only a partial
  first day; gaps inside a day (about 4 min around noon on 12-01) would not show.
