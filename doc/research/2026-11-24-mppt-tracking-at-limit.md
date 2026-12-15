*this document is an LLM generated placeholder*

# MPPT tracking on fry and flat: where the loss is (11-21..11-24)

## Summary

**Update 2026-11-26:** the P&O dither slope, which does not use the sweep curve, puts flat at ≥300 W
on its local maximum (−0.13 V, 90 % CI −0.35..+0.06 V, 495 windows over 23 days); the ~22 Wh/day below is most
likely the sweep-curve voltage bias, not a tracking loss. See `2026-11-26-dither-vertex.md`.

**Update 2026-12-02:** with 28 clean flat samples at ≥300 W the offset is confirmed on flat: +2 V median 1.015,
16 of 28 above 1.01 (fry 0 of 136). See "update 2026-12-02" below.

**Update 2026-11-30:** near-probe archive, 5 clean flat samples at ≥300 W: +2 V median 0.954, none above
1.01, mixed (2 of 5 with both sides < 1). No sign of a consistent below-Vmpp offset, but too few samples
to close. See "Near-point probes v2" below.

Open for bright conditions. The identified mechanisms below ~300 W total a few Wh per
converter per day (≤0.5 %). The largest item from the 30-day study
(`2026-11-21-mppt-vs-fixed-voltage.md`), flat sitting 1.5–5 V below the sweep-curve Vmpp,
~22 Wh/day above 300 W, is neither confirmed nor disproven: the sweep-curve bias that would
explain it is unproven, and the near-point probes of 11-24 cannot detect an offset of that
size and never ran in the bright regime. Independent review:
`2026-11-24-mppt-tracking-at-limit.codex-review.md`.

## Analyses

| Question | Data | Result |
|---|---|---|
| MPPT vs a fixed voltage | 30 days of sweeps + 50 Hz Influx | fry +~1.5 % (shading), flat ~0 vs fixed 56 V |
| Peak scans miss better peaks (fry, afternoon shading) | 121 scans 11-19..11-21 | 0.3–1.8 Wh on 11-20, 0 on other days; fixed 3 % move threshold, probes read low on the far peak. Lowering it to 1 % is below re-measurement noise (p90 1.9 %): not done |
| fry tracks on the high-V flank (11-20 16:09–16:19) | dither P(V) fits, 42 windows | Not a fault: the full-string peak moved to 73–75 V as the sun came out; op point 0.23 V below the fitted vertex on average |
| Dawn, dusk, overcast | log events + 1 s Influx 11-14..11-23 | 2–5 Wh/day per converter in total; no-MPP backoff doubling costs nothing measurable; no overcast-specific mechanism |
| flat ≥300 W operating-point offset | 30-day per-band loss; `scan near:` probes 11-24 | Unresolved, see below |

## Near-point probes (11-24, scans at ≥100 W)

Each peak scan measures power at Vin−2 V and Vin+2 V relative to the operating point
(`tracker.conf::scan_near_v`, log line `scan near:`). A ratio above 1 on one side means the
peak lies that way.

| Converter | Scans | Both sides < 1 | +2 V > 1.01 | −2 V > 1.01 | Median +2 V / −2 V |
|---|---|---|---|---|---|
| flat | 14 | 11 | 1 | 0 | 0.986 / 0.962 |
| fry | 19 | 12 | 0 | 2 | 0.972 / 0.993 |

flat's +2 V ratio exceeded 1 three times (1.009, 1.002, 1.024). This does not show flat at
its peak:

- Both references (p0, p) are taken after the probes, so changing light shifts both ratios.
  At 11:15:19 flat's +2 V probe read x0.936 while power rose 291→312 W during the scan; against
  the earlier level it was a gain.
- With flat's reference variation (p90 1.5 %, p95 3.5 %) and a broad-peak quadratic, a probe
  reliably reveals an offset only from ~2.7–4.8 V (1.5–5 % loss). A 1.5–3 V offset gives a
  +2 V gain of 0.4–1.8 %, inside the noise.
- Median reference power of flat's 14 scans was 127 W; none started at ≥300 W, where 73 % of
  flat's energy is. A scan, and with it the near probe, is skipped when no other peak could
  beat the operating point (`src/control/peak_scan.h`, `if (!nc)`), which is the normal case with the
  full string conducting in bright light.

## Near-point probes v2 at ≥300 W (archive 11-27..11-30)

Source: `fugu-near-collector` archive on havan (`~/pv/near/*.jsonl`), 297 probes. UTC days covered:
fry 11-27 (from 15:24) to 11-30, flat 11-28 to 11-30 (none on 11-27). Clean = `min(ref_before, ref_after)
≥ 300 W` and no `drift`.

| Converter | Clean n | Both sides < 1 | +2 V > 1.005 | +2 V > 1.01 | −2 V > 1.005 | Median +2 V / −2 V |
|---|---|---|---|---|---|---|
| flat | 5 (1 on 11-28, 4 on 11-30) | 2 | 2 | 0 | 1 | 0.954 / 0.983 |
| fry (control) | 69 | 62 | 1 | 0 | 2 | 0.977 / 0.990 |

flat's five clean samples, +2 V ratios: 1.009 (446 W), 0.942, 0.954, 0.889, 1.006. The two above 1 are
below the unit-test calibration point (3 V below Vmpp gives x1.013), so flat sat at most ~2–3 V low in
those two. The 0.889 sample had −2 V x1.021: flat was *above* its peak there.

- The decision rule for "offset real" (+2 V > 1 in most samples, median ≥ ~1.005) is not met: median 0.954,
  0 of 5 above 1.01.
- The rule for "at the peak" (both sides < 1 in most samples) is not met either: 2 of 5. Mixed, n=5, so the
  question stays open.
- Size bound: mean below-Vmpp gain over the five, `mean(max(0, +2V − 1))`, is 0.3 % (~1 W at the mean
  362 W reference). The ~22 Wh/day would need well over 1 % at ≥300 W. The data so far do not support it,
  consistent with the 11-26 dither-vertex result.
- fry is at its peak: both sides < 1 in 62 of 69.
- Drift: flat 1 of 6 bright samples, fry 8 of 77; overall 9/90 and 35/207. The 1 % threshold does not
  discard most bright samples.
- `near only`: flat 15 of 90 probes (3 of 6 bright), fry 47 of 207 (44 of 77 bright).
- Probe cost: mean dip at the two probe points 2.8 % (flat) and 1.6 % (fry) for ~0.6 s per 300 s, i.e.
  ~0.006 % of energy (~0.02 W). Not measurable against weather in daily yield.
- Rate: flat's clean ≥300 W count went from 1 (11-28) and 0 (11-29) to 4 on 11-30, when it logged 66
  probes over the whole day versus 9 and 15 before. Another ~7 clean samples (n ≈ 12) take 2–3 clear days
  at the 11-30 rate, about two weeks at the 11-28/29 rate.

## Near-point probes at ≥300 W, update 2026-12-02: offset on flat confirmed

Same archive and filter, now covering 11-27..12-02. flat logged far more probes on 12-02 (every minute until 10:53
UTC, every 5 min from 15:19 on firmware 1374/1378, where its periodic scans no longer abort).

| Converter | Clean n | +2 V > 1.005 | +2 V > 1.01 | −2 V > 1.005 | Median +2 V / −2 V |
|---|---|---|---|---|---|
| flat | 28 (23 on 12-02) | 18 | 16 | 1 | **1.015** / 0.949 |
| fry (control) | 137 | 1 | 0 | 2 | 0.980 / 0.988 |

- 12-02 10:40–10:53 UTC: flat at v0 ≈ 46.7 V and ~510 W while the sweep MPP sat near 54 V; +2 V x1.018–1.039 in
  13 of 14 probes, x0.997 in the other. The tracker did not move for at least 13 minutes.
- 12-02 15:49–16:09: v0 ≈ 55 V, 300–375 W, +2 V x1.012–1.032. 15:19–15:39 at the same voltage: neutral
  (0.996–1.003).
- The decision rule for "offset real" (+2 V > 1 in most samples, median ≥ ~1.005, flat only) is met: median 1.015,
  16 of 28 above 1.01, fry 0 of 136.
- Caveat: the move to the +2 V probe lowers the duty and can drop the LS to its minimum, which shifts flat's
  unfiltered sense readings (`plans/vout-droop.md`, 12-02 update). That could bias the +2 V ratio. The 46.7 V vs ~54 V
  morning case, held for over 13 minutes, is a real offset either way.
- Size: 2–4 % at ~510 W is ~10–20 W while it lasts. Wh/day and the mechanism (why P&O does not climb) are being
  worked out next, with a sim-tested fix (`plans/scan-near-probe-data-check.md`).

## Near-probe move, first sunny day 2026-12-03: flat at its peak

Firmware 1408 (00:00–10:30 UTC), 1444 (10:30–11:35), 1448 after; all contain 9830b61e, d1768856, 27c40c57 and
eaf76961 (near move). Clear sky, flat up to ~580 W. Both units entered charger CV hold at 10:55 (cell 3.502 V), so
the MPPT window is ~07:30–10:55; the OTA reboots at 10:28–10:37 are excluded from the energy ratio.

Near probes and moves (havan `~/pv/near/2026-12-03.jsonl`, log `scan near: ... moving`):

| Converter | Probes | drift / near only | Moves + / − | Clean ≥300 W n | +2 V median, > 1.01 | −2 V median, > 1.01 | Both sides < 1 |
|---|---|---|---|---|---|---|---|
| flat | 33 | 2 / 25 | 2 / 2 | 22 | **0.966**, 1 of 22 | 0.990, 1 of 22 | 19 of 22 |
| fry | 40 | 8 / 13 | 1 / 0 | 16 | 0.982, 0 | 0.986, 0 | 16 of 16 |

12-02 for comparison: flat +2 V median 1.015, 16 of 28 above 1.01; fry 0.980.

- flat's moves: 08:04 + at 92 W (v0 49.3 V; P&O walked back, the 08:09 far probe x1.073 at 59.6 V then fixed it),
  08:33 − at 225 W (61.3 V), 09:28 + at 395 W (56.2 V, +2 V x1.022), 10:47 − at 537 W (58.7 V, −2 V x1.048). Each
  ≥200 W move was followed one minute later by a probe with both sides < 1 (0.944/0.991, 0.990/0.959, 0.996/0.954).
- The 10:47 case came from a scan aborted at 10:41:59 by the charger's CV approach (ilim cut to 6.6 A); the tracker
  sat ~2 V above the MPP until the next scan. About 25 W for ≤5 min, ~2 Wh, recovered by the move.
- flat walked to its peak and stayed there: v0 at ≥300 W stayed within ~0.5 V of the latest sweep MPP (57.7 → 55.6
  → 56.3 → 56.2 V as the panels warmed). The 12-02 park at 46.7 V against an MPP near 54 V did not recur.
- fry: 1 move (08:33, + at 30 W, 69.3 V); the next probe at 72.3 V had −2 V x0.996, so not reversed. No unneeded
  moves identified (predicted ~7 % of probes), cost ~0.

Sweep landings (Influx `sweep` point 0, log verdicts):

- flat ≥60 W: 7 sweeps, `land` vs `mpp_P` −0.4…+0.7 %; at 500–650 W −0.4 % (10:18, 518 W) and −0.4 % (10:35, 542 W),
  both `verified -0 %`. Old 14-day median −5.7 %. Landing voltage 0.2–0.5 V below the MPP voltage, same as fry
  (0.3–0.5 V); no flat-specific low landing.
- fry: 7 sweeps from 59 W, −0.1…+2.5 % (+2.5 % at 59 W in morning shade). No `not verified (limiter)`, no `flagged` on either unit.

Scan aborts:

- Old signature (`Reached target duty cycle` without a `sweep landed`/`scan` line, `Set pwmLS -> pwmRectMin`
  followed by `Limiting! ... idx=1`): 0 on both (flat 47 `pwmRectMin` events, no limiter line after any of them).
- `scan: aborted ... in near`: 1 per unit, 10:41:59/10:42:09, both at the charger's `cv approach` (a real limit).

Energy (Influx `mppt` P, 1-min means, flat/fry, both ≥300 W, no limiter):

- 12-03 09:27–10:40, 47 minutes: median 1.133, energy ratio 1.144.
- 12-02 had no unlimited ≥300 W minute before 10:26 and the ratio depends on the time of day (1.13 at 10 h to
  1.41 at 15 h), so there is no clean same-hour comparison. The same clock window 10:40–10:54 on both days (limiter
  minutes included): 12-02 1.034 with flat at 46.8 V, 12-03 1.121 at 58.1 V, fry 493 vs 478 W. That suggests the
  12-02 park cost ~8 %, but flat logged a Vout limiter in all 14 minutes on 12-02, so part of the gap may be the
  limiter rather than tracking. Indicative only.

Caveats: one day, ~2 h of ≥300 W MPPT before CV hold. The near move fired 3 times at ≥200 W and each time
helped; most of the change against 12-02 comes from sweeps and scans that now finish (d1768856, 27c40c57) and keep
flat at the peak. The root cause behind the backstop, P&O steps below the noise on the curve top, is unchanged.

## Iout x slow Vout, 2026-12-04

Both units ran fry-brk1-1473-gf48932fa all day. That image contains 1f2b4fce, where P&O and the peak scans judge power
as Iout × an EWM of Vout (τ 20 s), and f48932fa. It was a partly cloudy day, with flat at 230–660 W within minutes.
The pack discharged under a ~58 A load, so neither unit had a charger hold or a limiter field in `mppt`. Data runs to
12:40 UTC.

Excluded windows:

- 09:40–09:50 on both units: another session ran `dc 0` and `measure-coil`.
- From 12:35 on flat: a console `restart` (SW reset, no fault).

MPPT minutes at ≥300 W: flat 138 (09:05–12:34), fry 110 (09:30–12:33). There were no ADC stall, ina22x timeout,
loop-latency or panic lines on either unit.

Near probes (havan `~/pv/near/2026-12-04.jsonl`; clean = `min(ref) ≥ 300 W`, no drift):

| Converter | Day | Probes | Moves | Clean n | +2 V median, > 1.01 | −2 V median, > 1.01 | Both sides < 1 |
|---|---|---|---|---|---|---|---|
| flat | 12-03 (baseline) | 35 | 4 | 22 | 0.966, 1 | 0.990, 1 | 19 of 22 |
| flat | 12-04 | 60 | 7 | 35 | **0.989**, 2 | 0.978, 1 | 25 of 35 |
| fry | 12-03 (baseline) | 40 | 1 | 16 | 0.982, 0 | 0.986, 0 | 16 of 16 |
| fry | 12-04 | 61 | 7 | 30 | 0.984, 1 | 0.989, 0 | 27 of 30 |

- flat's medians are now nearly symmetric. A parabola through the two medians puts v0 about 0.3 V below the
  probe-implied peak; on 12-03 it was about 0.55 V above. fry matches its baseline (about 0.2 V above the peak on
  both days).
- flat's moves at ≥300 W were 10:10 −, 10:34 +, 10:35 −, 11:19 +, 11:59 −, 12:29 −: three up and three down, so
  no one-sided bias. The − moves had −2 V x1.006–1.012, the + moves x1.025–1.047.
- fry's moves at ≥200 W were 09:47 − (inside the `measure-coil` window), 10:03 +, 10:32 + and 12:39 +, each with
  x1.009–1.014. Its other three moves were below 200 W.
- The higher move count on both units follows the cloud transitions (below) and the longer MPPT window. 12-03 was
  clear and had a charger hold from 10:55.

Tracking and parking (Influx `mppt` 1-min means, `sweep` point 0):

- There was no park like 12-02's (46.7 V against 54.6 V for over 13 min).
- flat had two real off-peak stretches, both during a cloud edge:
  - 10:31–10:34: P 551 → 452 W, Vin 55.5 → 52.3 V.
  - 11:16–11:19: P rising, Vin 56 → 52.0 V. This one included a single-tick `Limiting! idx=15` with pert −6.3.

  In both, P&O walked the duty up by 150–170 counts within 1–2 min, and the next near probe moved it back
  (+2 V x1.047 and x1.025). Cost was about 1 Wh each.
- 10:02–10:09: flat sat ~2–3 V above the sweep MPP at 370–470 W. The 10:05 probe had both sides < 1, and the 10:10
  probe moved it down (x1.006). That is < 1 % for 8 min.
- fry did the same in milder form: 10:31–10:32 at 61.3 V against ~64 V (+2 V x1.014) and 11:03 at 61.6 V.
- Vin minus the latest sweep `mpp_V`, median: flat −1.07 V (p10 −2.67, p90 +1.06), fry −0.66 V. On 12-03 these
  were flat +0.16 V and fry −0.24 V, on a clear day.
  - Minutes more than 2 V off: flat 47, fry 12. Most are against a sweep taken in a cloud dip (10:44: 293 W, MPP
    57.9 V). Where a near probe falls in those stretches it has both sides < 1, for example flat at 54.3–54.9 V
    from 11:36 to 12:05 against MPPs of 55.6 and 53.8 V.
- The 1-min Vin range is wider than on 12-03: flat median 1.25 V (12-03: 0.73), fry 2.17 V (12-03: 2.26). The
  clouds explain this; there is no clear-sky stretch to compare.
- There was no fixed duty triangle. At 250 ms resolution, no minute had ≥60 reversals within a ≤6-count band; P&O
  walks about one count per 0.5 s and reverses every few seconds.

Sweeps (21 `sweep verified`, 0 `not verified`/`flagged`, 0 `scan: aborted`):

- flat ≥60 W `land` vs `mpp_P`: −0.6…+1.4 %. At ≥500 W it was −0.6…−0.1 % over 4 sweeps.
- fry: −4.3 % (08:54, 70 W) to +4.8 % (11:13, light rising during the sweep). At ≥500 W it was +0.1 %.

Recovery after clouds (1-s means; a rise > 25 % within 30 s; 15 events on flat, 10 on fry):

- Both units reached 97 % of the new level in 0–156 s with the same timing at the same moments (10:00:30: flat
  123 s, fry 119 s). That is the irradiance ramp.
- Vin was already within 1 V of its settled value at the start in all but three flat events: 09:01 (60.6 → 59.1 V),
  10:56 (56.5 → 54.5 V) and 11:14, the 11:16–11:19 walk-off above.
- There was no long climb, so the predicted slower recovery after a step up in light did not show.

flat/fry power ratio (1-min, both in MPPT, both ≥300 W):

| Window | 12-03 | 12-04 |
|---|---|---|
| 09:27–10:40 median (energy) | 1.141 (1.139), n 41 | 1.129 (1.138), n 22 |
| 09 h / 10 h median | 1.125 / 1.142 | 1.125 / 1.131 |
| 11 h / 12 h median | (charger hold) | 1.150 / 1.167 |

The 12-03 baseline of 1.133 used a slightly different filter (n 47). Both units changed and the sky differed, so this
is indicative only. There was no shift.

Verdict for this day:

- On flat the fix holds. There was no tooth park, the probe medians are centred, and landings are within 1 %.
- On fry nothing changed (probes, landings and ratio), as the simulator predicted. There was no fry regression.
- The remaining loss on both units comes from P&O drifting with irradiance during cloud edges. The 5-min near probe
  corrects it, at about 1 Wh per event.
- There is no evidence for moving the sweep MPP capture to the slow Vout. flat sits about 0.4 V further below the
  sweep MPP than fry, which is about 0.1 % on this curve.

Side notes:

- Heap alloc failures from the wifi/tcpip tasks hit both units at 12:06–12:11 (min free about 4.5 KB). They are not
  ADC errors and are tracked under the heap budget.
- The single-tick `Limiting! idx=15` events (act 131–508 against tgt 800/1000) need a look at what idx 15 is.

## 30-day study band loss

The ~22 Wh/day above 300 W reproduces at 21.4 Wh/day without sweep bins and 22.1 Wh/day on
fresh non-sweep bins. A uniform sweep-power scaling cancels in the normalisation; a
voltage-dependent bias of ~2.25 % in the right direction would erase it, but none is
established. The earlier evidence for a ~2 % sweep bias came from probes 10–16 V below the
operating point, not from Vmpp.

## Caveats

- One day of probe data.
- Iin is a virtual sensor (fixed 97 % efficiency), so converter losses are not visible in
  these logs; this note covers tracking only.

## Next step

Log-only probe changes so it can answer the question: run the near probe also when the scan
has no distant candidate, and bracket it with a reference measured before and after, dropping
probes where the light changed. Then collect clear days on fry and flat.

## Remaining energy items outside tracking

- flat `highI/highD-bflowOpen` trips near a full pack (11-14, 11-23): ~0 Wh lost, the pack was
  at termination or in CV hold. They are not the accepted join-at-float kind: a duty cut at
  240–640 W (termination latch, `dc 0`, `measure-coil`, selftest, OTA) gives a few negative
  current samples, the reverse-current branch opens the back-flow switch at 4–13 A and the
  next protect tick trips. Fix optional (log noise, switch opened under current).
- Pre-dawn Vin held within 0.7 V of Vout for 10–24 min every day: unexplained, no measurable cost.

## 1489 scan floor field check (2026-12-07)

Read-only check of 7657c00b (the scan floor follows the last sweep's end Vin/Vout, never below the Vin
floor). Both units actually run **fry-brk1-1500-gc90cef92** (OTA 12-06 15:16 fry / 15:20 flat), which
contains 7657c00b plus the Wi-Fi roam and HA BMS commits. Sources: havan `~/pv/fugu_console.log*`,
`~/pv/sweeps/2026-12-07.jsonl`, `bootinfo`/`heap` over MQTT at 16:00 UTC.

Day shape: clear morning, MPPT from ~07:40 to ~10:40 UTC (fry peak 483 W, flat 528 W). From ~10:40
the pack was full and both units sat in CC/CV or load-limited tracking (fry ~33 W, flat ~172 W) with no
scan or sweep after 10:32. **No afternoon shade case could occur**: the 12-04 scenario (falling power,
low peak below the scan) was not tested.

### Scan reach

- Last-sweep lowest Vin: 29.4–30.7 V (Vout 26.6–28.0 V). Those sweeps ended in CV mode, not at the
  floor, so the new floor is the Vin floor itself. Estimated from `minPulseRatioMax` (pwmMax ≈ 4000, `pwmRectMin` 320):
  Vin floor ≈ 31.8 V and old floor (1.05×) ≈ 33.4 V at Vout 27.1 V. That is an estimate, not a device reading.
- Lowest scan probe per scan: fry 39.3–54.2 V, once **32.7 V** (09:11, m=3, x0.764 at 239 W). That is the
  only probe in the band 7657c00b opened (~31.8–33.4 V). flat: 35.5–39.7 V. flat's m=3 candidate (~27–29 V)
  sits below its Vin floor, so the change cannot reach it.

### Morning low peak on fry (08:20–08:47)

The 08:20 sweep curve was flat (11–16 W across 31–72 V). The 08:47 sweep (power-doubled trigger, not a
scan) found a **69 W peak at 31–36 V** against a 27 W plateau at ~72 V; fry sat on the plateau at 24–28 W.
Scans at 08:29/08:34/08:39 probed only m=4/5 (40.9–42.1 V x0.73–0.79, 51–53 V). The m=3 candidate
(0.97·3·10.85 ≈ 31.6 V) was probably dropped twice. It is at or just under the ~31.8 V floor, and the
current-envelope bound (`m·sh·iEnv < pw`) applies: iEnv was ~0.42 A from the dim sweep and probes, so
3·10.85·0.42 ≈ 14 W < 24 W. The light rose 13 % between scans, below `riseK` 1.15. Loss: from the first
low-peak appearance (unknown, after 08:20) to 08:47, at most ~44 W × 27 min / 2 ≈ **≤10 Wh**, likely a
few Wh. 7657c00b did not help here. The limits were the iEnv bound under rising light and the m=3
probe placement (0.97× share) at the Vin floor.

Exit worked: fry operated at the low peak (33 V) from 08:47. At 09:00 the scan probed 42.7/53.3/64.0 V
(x1.08/1.17/1.28) and moved up 1.5 min before the 09:01 sweep confirmed 202 W at 71.4 V.

### Cost

| | fry | flat |
|---|---|---|
| scans with a verdict | 13 (2 moves) | 8 (1 move) |
| near-only scans | 25 | 32 |
| probes < 40 V | 2 (39.3, 32.7 V) | 7 (35.5–39.7 V) |
| low excursions that came back | 0 | 0 |
| aborted / timed out / reset / ended by sweep | 1 / 1 / 1 / 3 | 1 / 0 / 0 / 1 |

Each low probe lasts ~2 s at x0.70–0.82. The total is < 0.2 Wh for the day. Only the fry 32.7 V
probe (~0.03 Wh) is attributable to 7657c00b.

### Regressions vs 12-04

- Sweeps: 11/11 `sweep verified` (fry 5, flat 6, off by -0..+5 %), 0 flagged, 0 not verified.
- Near probes at ≥300 W, median x at -2 V / +2 V:

| device | 12-04 baseline | 12-05 | 12-06 | 12-07 (n) |
|---|---|---|---|---|
| fry | 0.989 / 0.984 | 0.990 / 0.980 | 0.988 / 0.980 | 0.988 / 0.980 (12) |
| flat | 0.978 / 0.989 | 0.984 / 0.986 | 0.988 / 0.987 | 0.983 / 0.992 (22) |

  (12-04 baselines as quoted in the task, mapping of +2/-2 assumed.) No shift beyond ±0.005.
- Two simultaneous aborts at 10:13:54/58 "in near" on both units: a common event (onset of limiting),
  not scan logic.

### Health (12-06 12:30 → 12-07 16:00)

- No ADC stall, ina22x timeout, loop latency, panic, coredump or unexpected reset lines. The only
  non-SW reset is flat `INT_WDT` reported at 12:34 on 12-06. That is the 1487 boot before the 1489 OTA,
  with flash auto-suspend `error(crash)`. Both 1500 boots are SW (OTA), uptime ~24.7 h, `rollback=VALID`.
- Heap min-ever on 1500, internal / DMA: fry **9.1 / 1.4 KB**, flat **11.2 / 3.4 KB**. The 1489 run
  on 12-06 12:30–15:00 showed fry 13.2 / 5.4 and flat 12.4 / 4.6 KB. Both minima were already set by
  15:25 on 12-06, within 9 min of the 1500 OTA boot, and have not moved since. That window had
  post-OTA verification (5–6 `bootinfo` per unit, `sweep-curve`, `wifi`). No `alloc failed` lines since
  12-06 12:30. Fry's DMA headroom of 1.4 KB is the lowest recorded; the cause, boot, OTA verification
  or the new 1500 code, is not established.

### Verdict

7657c00b did no harm: no regression, negligible cost, one probe in the new band. It is not validated
for its target case. The one real low-peak event of the day (fry morning) was missed for another reason:
the iEnv bound under rising light. Validation still needs a day with afternoon shade while MPPT is not
limited by a full pack.

## Near-probe archive check 2026-12-07: question closed

Source: havan `~/pv/near/*.jsonl`, 1021 probes from 2026-11-27 15:24 to 2026-12-07 10:30 UTC (11 UTC days). Clean =
`min(ref_before, ref_after) ≥ 300 W`, no drift. Image eras: A = up to 12-02 (before eaf76961), B = 12-03 (near move),
C = 12-04 on (1f2b4fce Iout × slow Vout; 1500 from 12-06 15:20).

| Converter | Era | Clean n | +2 V median, > 1.005, > 1.01 | −2 V median, > 1.005, > 1.01 | Both sides < 1 |
|---|---|---|---|---|---|
| flat | A | 28 | 1.015, 18, 16 | 0.949, 1, 1 | 7 |
| flat | B | 22 | 0.966, 1, 1 | 0.990, 1, 1 | 19 |
| flat | C | 179 | **0.987**, 16, 7 | **0.986**, 10, 4 | 127 (71 %) |
| fry | A | 137 | 0.980, 1, 0 | 0.988, 2, 1 | 128 |
| fry | C | 133 | 0.980, 3, 1 | 0.989, 1, 1 | 122 (92 %) |

- flat per day in era C (clean n, +2 V / −2 V median): 12-04 75, 0.988 / 0.987; 12-05 46, 0.986 / 0.984; 12-06 36,
  0.987 / 0.988; 12-07 22, 0.992 / 0.983. The 12-04 count is the whole day; the 12-04 section above stops at 12:40 UTC.
- flat's medians are symmetric on all four days and no day repeats 12-02 (16 of 23 above 1.01). Above 1.01 are 4 % of
  +2 V and 2 % of −2 V samples, which is the expected residue of P&O drift at cloud edges.
- Drift is not a problem (flat 8 of 248 probes in era C) and most probes are near-only (168 of 248).
- fry is unchanged across all eras.

Decision: the 12-02 offset on flat was real, and since the near move (12-03) and 1f2b4fce (12-04) flat sits at its
peak at ≥300 W on five days and 201 clean samples. The question in `plans/scan-near-probe-data-check.md` is closed.
The log-only probes keep running as part of the near move; no further periodic check is needed.

## Slow-mode Vin band, 2026-12-12

Field check of 3afc334a + 2789fc27 (slow mode resets the MPP record when Vin leaves a 2 % band around a 30 s average).
Both units ran fry-brk1-1660-ge141e5b9 all day (uptime ~20 h at 16:00 UTC, `rollback=VALID`). The sky was clear
apart from one short cloud dip at 09:05–09:08. The pack charged, and a charger partial hold (`chg=3`) began on both
units at 10:31, so the MPPT window runs to 10:30 UTC. Read-only: Influx `mppt`/`sweep`, havan console log,
`~/pv/near/2026-12-12.jsonl`.

MPPT minutes (`mppt_state` 4, no `cv_lim_idx`, no charger hold; sweep and probe minutes counted):

| Converter | All | ≥300 W | ≥300 W without sweep/probe minutes |
|---|---|---|---|
| flat | 171 (07:36–10:30) | 94 | 71 |
| fry | 158 (07:40–10:30) | 67 | 52 |

`Reset maxPower` does not log its cause. Each reset was classified from the 3 s status line (⇡/⇣ = slow mode), the
`Slow mode` entry line and P/m.power:

- **drop**: P < 0.85 m.power.
- **age**: slow for ≥ 265 s after entry, so the record is 5 min old.
- **band**: everything else in slow mode.

Resets in MPPT:

| Converter | Band, ≥300 W | Band, < 300 W | Drop (cloud) | Age |
|---|---|---|---|---|
| flat | 1 (09:27:57) | 2 (07:41 3 W, 07:54 13 W) | 3 (09:05–09:07) | 3 |
| fry | 1 (09:46:35) | 14 (07:54–08:39, 7–28 W) | 3 (09:05–09:07, < 300 W) | 2 |

### Band trips

- No band trip coincided with a power edge or a Vout step. All 18 came in steady light (1-min ΔP ≤ 7 %).
- **≥300 W, both real walks:**
  - flat 09:27:57: 433 W, a monotonic slow ⇡ walk 58.6 → 57.0 V in 33 s after the 09:27:29 near probe (−2 V
    x0.999, +2 V x0.977). After the reset, fast P&O held 56.4–57.5 V at 433–441 W; the next sweep (09:52) put the MPP
    at 57.1 V.
  - fry 09:46:35: 387 W, a slow ⇡ walk 66.8 → 63.8 V in 45 s. Fast P&O returned to 64–66 V; the 09:47 sweep MPP was
    65.3 V.
  - Neither trip came from the limit cycle. flat's slow-mode Vin swing at 430–520 W stayed inside the band (1-min Vin
    range median 1.03 V), so the open risk from the review (flat's ±0.9 V cycle against 1.1 V) did not trip once in
    71 min.
- **< 30 W on fry: limit-cycle flapping.**
  - At 13–22 W fry's slow-mode Vin swings 2–4 V on ~62 V (3–6 %, against a 1.2–1.3 V band). Most slow episodes ended
    in a band trip within 6–42 s.
  - Runs of trips: 08:12:57, 08:14:12, 08:15:12, 08:16:20 (4 in 3.4 min); 08:21:46, 08:23:28; 08:26:14, 08:27:17,
    08:28:09 (3 in 2 min). Light rose 2–7 %/min.
  - Rate: 14 trips in 2.6 MPPT hours (5.3/h), all at < 30 W. At ≥300 W the rate is 0.9/h, and that one trip was a real
    walk.
  - Energy effect: fast P&O instead of slow at < 30 W, < 0.1 Wh.
  - flat had 2 trips at < 15 W, no flapping.
- **A slow walk the band missed:** flat 09:45:50–09:46:53 walked 57.7 → 55.6 V (0.035 V/s) through a load step
  (Vout 27.0 → 26.0 V at 09:46:35). The 30 s average follows such a walk to within about 1 V, under the 1.1 V band,
  so the 5-min age reset ended it. The next two near probes moved it up (+2 V x1.012, x1.019).

### Cloud edge (flat 09:05–09:08, the only one at ≥300 W)

- P fell 347 → 191 W in two dips and was back at 335 W by 09:07:45. In 15 s means, Vin stayed within 1 V of the
  settled 61.4 V except at 09:05:45–09:06:10 (59.6 V). It was back within 1 V about 30 s later.
- The three resets were drop-rule resets. No slow walk developed, so the band had nothing to catch.
- No walk-off like 12-04's 10:31 and 11:16 (3–4 V, ~1 Wh each).
- fry saw the same dip below 300 W (234 → 134 W). Its Vin stayed at 67.7–71.4 V, settled by 09:06:30.

### Vin minus the latest sweep `mpp_V`

1-min, MPPT at ≥300 W, without sweep/probe minutes:

| Converter | Median | p10 | Minutes > 2 V off | 1-min Vin range median |
|---|---|---|---|---|
| flat 12-04 (baseline) | −1.07 V | −2.67 | 47 of 138 | 1.25 V |
| flat 12-12 | −1.80 V | −3.50 | 29 of 71, all below | 1.03 V |
| fry 12-04 (baseline) | −0.66 V | | 12 | 2.17 V |
| fry 12-12 | −0.24 V | −0.83 | 10 of 52, all above | 2.07 V |

- flat's offset is a stale-reference effect. All 29 minutes are against the 08:52 (63.3 V at 292 W) and 09:22
  (59.2 V) sweeps while the MPP fell with panel heating (57.1 V at 09:52, 55.3 V at 10:22).
- The nine near probes from 09:02 to 09:42 all had both sides < 1, so flat was at its peak. After the 09:52 and 10:22
  sweeps flat had no minute more than 2 V off.
- fry's 10 minutes (09:35–09:46, +10 V) sit at the upper peak (65–67 V) while the 09:17 sweep had captured the lower
  one (55.6 V, 273 W).
  - After the 09:33:13 age reset, fast P&O climbed 55 → 67.9 V in 30 s and P rose 319 → 371 W. flat's power was flat
    over the same minute, so most of that gain was the peak change.
  - The 09:47 sweep then confirmed 65.3 V.
  - Without that window fry has a median of −0.33 V and 0 minutes off.
- The sky differed from 12-04 (clear against partly cloudy), so the comparison is indicative.

### Near probes (through 10:30)

| Converter | Probes | Moves (≥300 W) | Clean n | +2 V median, > 1.01 | −2 V median, > 1.01 | Both sides < 1 |
|---|---|---|---|---|---|---|
| flat | 37 | 6 (5) | 21 | 0.996, 2 | 0.984, 0 | 12 |
| fry | 31 | 1 (0) | 13 | 0.971, 0 | 0.990, 0 | 13 |

- 12-04 had 7 moves on each unit, more of them at cloud edges.
- flat's ≥300 W moves were all upward (09:47, 09:48, 09:57, 10:13, 10:14, +2 V x1.005–1.019), after the 09:46 walk
  and the fall of the MPP to 55.3 V. Every move was below 2 % and none was downward.

### Health

- No ADC stall, `ina22x` timeout, loop-latency, panic or reboot line on either unit. The `reset reason: SW` lines are
  `bootinfo` replies.
- fry logged 10 `despike clipped` warnings and one `binary datagram > MSS`.
- Heap min-ever at 13:30: fry 14.5 KB, flat 14.6 KB.

### Verdict

- At ≥300 W the band works on hardware. Its two trips each stopped a real 1.6–3 V slow walk, it never tripped on
  flat's limit cycle, and the cloud edge showed no walk-off.
- No regression: tracking and probes matched 12-04, and Vin offsets came from stale sweeps.
- At < 30 W, fry's limit cycle exceeds the 2 % band: 14 steady-light trips (5.3 per MPPT hour) with flapping. The
  energy effect is negligible, but it fails the 3/h criterion.
- Tuning options: a power floor for the band (e.g. ≥50–100 W), or a band no narrower than the measured slow-mode Vin
  swing.
- Walks slower than ~0.04 V/s stay inside the band; the age reset and the near probe still catch them.

## Slow-mode Vin band, 2026-12-13

Second field check of 3afc334a + 2789fc27, this time on a partly cloudy day. Images: 1672-gb58c5d57 until the OTAs
(fry 12:26, flat 12:38), then 1693-gea0414ec. Both contain the band. Neither has the 50 W band floor (03ac1ef4).
Data runs to 15:02 UTC. Read-only: Influx `mppt`/`sweep`, havan console log, `~/pv/near/2026-12-13.jsonl`.

Sky and exclusions:

- Broken cumulus from 09:00 to 13:30: flat swung between 75 and 800 W within minutes. From 13:30 the light was steadier
  and fell slowly.
- 1-min P changes > 15 % at ≥300 W: flat 51, fry 47. 1-s edge events (> 25 % in 30 s): flat 26, fry 22.
- No charger hold (`chg=0` all day).
- Excluded: OTA windows (fry 12:24–12:37, flat 12:37–12:45) and two late-BMS-frame CV limits on both units (14:11–14:20,
  14:49–14:51).

MPPT minutes (`mppt_state` 4/5, no `cv_lim_idx`): flat 421 (242 at ≥300 W), fry 419 (236).

Resets were classified as on 12-12 (drop, age, band). One check was added: the slow Vin average was replayed from the
50 Hz Influx Vin (EWM, τ 30 s, seeded at the `Slow mode` line). Eight resets that the status lines put in the band
class were age resets:

- each came 300 s after the previous reset;
- the replayed deviation stayed ≤ 1.1 %, against 2 % for a band trip;
- they ran across two slow episodes on one MPP record, so the "since entry" time was short.

| Converter | Resets in MPPT | Drop | Age (slow / fast) | Band | Band at an edge | Band in steady light |
|---|---|---|---|---|---|---|
| flat | 106 | 71 | 16 / 15 | 4 | 3 (2 W dawn, 94 W, 90 W) | 1 (547 W) |
| fry | 115 | 70 | 10 / 17 | 18 | 7 (82–585 W) | 11 (12–531 W) |

### Band trips in steady light

Steady light means the 1-min ΔP stayed ≤ 15 % from 2 min before to 1 min after the trip, and Vout did not step.

- **flat, 1 trip (0.14 per MPPT hour):** 10:45:07 at 547 W, 7 s after a near-only probe (±2 V). The probe's hand-back
  left the slow average off. P stayed above the record (547 vs 544 W), so the trip cost nothing.
- **fry, 11 trips (1.6 per MPPT hour; 1.0/h at ≥300 W):** each trip came from the slow-mode limit cycle. None was a
  real walk: P was unchanged after the reset, and fast P&O returned to the same Vin.
  - < 120 W: 08:04 (12 W), 08:22 (19 W), 08:58 (82 W, ΔP 12 %), 09:25, 09:54, 10:09, 10:55 (73–119 W). The swing was
    ±1.2–1.4 V on 64–67 V.
  - ≥300 W: 13:13:53 (531 W, one leg 62.7 → 60.9 V in 25 s), 13:41:11 (516 W, 63.4 → 61.1 V), 14:57:36 and 15:00:06
    (346 W, 51.2–52.7 V).
  - In the afternoon fry worked on its lower peak (51–52 V), where the band is only 1.04 V, so the ±0.7 V cycle reached it.
    At 61–63 V, single slow legs of 1.8–2.3 V crossed the 1.24 V band.
- **No flapping:** no two steady-light trips within 2 min. The closest pair was fry 14:57:36 and 15:00:06, 150 s apart.
- flat's ±0.9 V cycle (the review's open risk) did not trip the band once at ≥300 W. Its 1-min Vin range median was
  0.81 V.

### Cloud edges

- **Edge trips:** 7 band trips on fry and 2 at > 50 W on flat coincided with a cloud edge. Each one ended slow mode
  while P and Vin were moving. Most edge resets were drop resets (P < 0.85 of the record).
- **No 12-04-style walk-off:** no slow-mode walk of 3–4 V over 90 s, and no near-probe move above 2.4 %. On 12-04 the
  walk-offs were followed by moves of x1.025–1.047.
- **One short rising-light dip:** flat 12:20:15–12:20:40 dropped 57.3 → 53.1–55 V while P rose 340 → 570 W. P&O was in
  fast mode there, so the band was not involved. The 12:20:42 scan ended it after about 25 s.
- **Vin during edges:** in 1-s means without sweep and scan seconds, Vin stayed within 1.4–4.9 V of the value it settled
  at 1–2 min after the edge (median 2.7 V on flat, 2.5 V on fry). Most of that gap was the MPP moving with irradiance.
  For example, flat ran at 59–61 V at 100–300 W and 55–57 V at 600–800 W.
- **Settling:** the settled value itself wanders by about ±1 V with fry's limit cycle, so a "back within 1 V" time is
  not well defined. It came out at a median of 70 s (flat) and 96 s (fry) after the edge ended.

### Vin minus the latest sweep `mpp_V`

1-min, MPPT at ≥300 W, without sweep/scan minutes and `light`-flagged or truncated sweeps; Vin range from 50 Hz min–max:

| Converter | Median | p10 | Minutes > 2 V off | 1-min Vin range median |
|---|---|---|---|---|
| flat 12-04 (baseline) | −1.07 V | −2.67 | 47 of 138 | 1.25 V |
| flat 12-13 | −0.00 V | −3.73 | 44 of 163 (40 below) | 0.81 V |
| fry 12-04 (baseline) | −0.66 V | | 12 | 2.17 V |
| fry 12-13 | −0.13 V | −1.37 | 13 of 154 | 1.42 V |

- flat: 40 of the 44 minutes are measured against the 09:56 (157 W, 61.1 V) and 11:26 (188 W, 58.9 V) sweeps. Those
  sweeps ran at low light, so they are stale references for 540–620 W.
- fry: 7 of its 13 minutes came after the 14:29 scan moved fry to the lower peak (+3.6 %, 67 → 51 V). The 14:35 sweep
  confirmed 51.3 V.
- Against a sweep less than 15 min old with ≥ 75 % of the current power: flat median +0.14 V with 1 minute off
  (n 61), fry −0.13 V with 0 minutes off (n 71).
- The sky differed from 12-04, so this comparison is indicative only.

### Near probes (07:50–15:01)

| Converter | Probes | Moves (≥300 W) | Clean n | +2 V median, > 1.01 | −2 V median, > 1.01 | Both sides < 1 |
|---|---|---|---|---|---|---|
| flat | 109 | 10 (6) | 53 | 0.987, 0 | 0.987, 3 | 41 |
| fry | 100 | 9 (0) | 42 | 0.980, 0 | 0.990, 0 | 40 |

- On 12-04 each unit had 7 moves, over a shorter window (to 12:40).
- flat's moves at ≥300 W all went down: 09:59, 11:48, 12:22, 12:50, 12:51 and 14:20, at −2 V x1.006–1.018. This is
  the mirror of 12-12, where all were up. fry's moves were all up, at < 300 W, x1.009–1.024.

### Health

- No ADC stall, `ina22x` timeout, loop-latency or panic line on either unit.
- The only reboots were the four OTA reboots: fry 12:26 and 12:35, flat 12:38 and 12:42. Each image was confirmed
  valid after about 22 s. The `reset reason: SW` lines are `bootinfo` replies.
- Warnings: fry logged 8 `despike clipped` (mostly vin), flat 5 (mostly iout).
- A host tool sends `tele-mqtt 120`, which this firmware does not know: `Command not found`, 12 times.

### Verdict

- On hardware the band does its job at cloud edges: it ends slow mode while P and Vin move, and no walk-off occurred.
- No regression: the medians against fresh sweeps are within ±0.15 V, and near-probe moves stayed ≤ 2.4 %.
- Steady-light trips stayed under the 3/h criterion: flat 0.14/h, fry 1.6/h (1.0/h at ≥300 W), with no flapping.
  Each one cost a ≥30 s fast-mode episode at unchanged power.
- The 50 W floor (03ac1ef4) removes fry's < 50 W trips but not its 4 trips at 346–531 W. Those come from a slow leg
  or cycle of 1.4–2.3 V against a band of 1.0–1.25 V.

Slow-mode Vin band, steady light 2026-12-14: flat 0 trips per MPPT hour (4.7 h; two candidates were 5-min age resets
after replay), fry 0.9/h (4 in 4.5 h, 280–540 W, ~2 V downward legs at unchanged power, 3 within 95 s of a near-only
scan), flapping no; clear sky, 1728-g80e9ed35 with the 50 W floor, no trip below 50 W, health clean.

## Scan floor shade case (2026-12-12)

Daily shade watch, UTC daylight 07:30–17:00. Images: fry 1660-ge141e5b9, flat 1629-gb933940d (both contain
7657c00b). Sources: Influx `sweep`/`mppt`, havan `~/pv/fugu_console.log`. Both units were in partial hold
(holiday ceiling 60 %, chg=3) from 10:31 to 16:22. During a hold `chargeHold()` blocks both the periodic sweep
and the peak scan (`batteryFull`, `src/control/mppt.cpp`), so no sweep and no scan ran in that window.

### Counted cases (PV-limited, chg=0, no limiter)

| Unit | Time | Sweep MPP | Before | Scan |
|---|---|---|---|---|
| fry | 08:42–08:55 | 34.8 V 57.8 W (08:43), 33.8 V 65.8 W (08:47) | plateau 72.5 V, 33 W | probe 33.5 V x1.235, **moved** 08:42:31 |
| flat | 08:04–08:09 | 28.6 V 44.9 W, `light` (08:04) | 61–65 V, 20–24 W | lowest probes 36.2 V (07:52), 38.0 V (08:00); none near 28.6 V |

- fry: the 08:37 sweep still had the plateau as the global peak (70.4 V, 28.6 W). The next scan, 5 min later,
  probed 33.5 V and moved there. The move raised power enough to trigger a power-doubled sweep at 08:43:39, which
  confirmed 34.8 V. Staying on the plateau, power would have doubled (57.2 W) at about 08:52:40. Gain over that
  window is about **3.3 Wh**. The plateau curve is interpolated from the sweep return at 70.0 V and the scan
  probes at 68.7 V and 67.9 V. At 08:55 a scan moved back up to 45.3 V (x1.135) and at 09:00 to 70.3 V
  (x1.244) as the light rose: correct moves, not excursions.
- The 33.5 V probe is not attributable to 7657c00b. It is the unclamped m=3 probe, above both the old floor
  (1.05 × vinFloor ≈ 32.5 V; the 08:37 sweep's Vin limiter target was 30.95 V) and the new one (≈ 31.0 V).
- flat: the 28.6 V peak was below the Vin limiter target of the 07:55 sweep (30.39 V), so no scan floor could
  reach it, old or new. A power-doubled sweep found it; the landing was flagged (light changing). The
  08:09 scan moved back up to 46.2 V (x1.123).
- Wasted low excursions: flat at 16:33:36 moved to 34.4 V (x1.030, `heat`). With power collapsing at sunset,
  P&O was back at 46–53 V by 16:40; this counts as 1. fry: 0.

### Shade case blocked by the hold (not counted)

The target case occurred on fry, but the partial hold was active:

- At 16:04–16:10 power fell from 168 W to 49 W at ~70 V. `mppt_state` stayed tracking with no `cv_lim_idx`
  from 15:11, so fry was PV-limited inside the hold.
- No scan or sweep ran until `hold end` at 16:22:35. The periodic sweep then found **30.9 V, 105 W** (plateau
  59.7 V, 28 W) and landed at 105.7 W.
- After that the low peak fell from 105 W to 56 W by 16:34, so it was probably at least 105 W before 16:22.
  Actual yield from 16:05 to 16:22 was 14.8 Wh. At 105 W it would have been 30.9 Wh: about **10–16 Wh lost**,
  the size of the 12-04 case.
- Cause: the hold's sweep and scan gate, not the scan floor. PV-limited tracking without scans inside a hold (today 70 min, 15:11–16:22) can
  recur on every afternoon of the holiday hold (until ~12-17) when PV falls below the load. Fix candidate (not
  done): gate on a limiter being active, not on `chargeHold()` alone.

### Health

None of these lines in today's daylight on either unit: ADC stall, ina22x timeout, loop latency, panic. No
reboot in daylight; `reset reason: SW` lines are `bootinfo` prints, and uptime runs on. fry was OTA'd at 17:28
(after dark, not part of this watch).

### Verdict

7657c00b is still not validated for its target case. No counted case needed the new floor band: fry's move
used a probe above the old floor, and flat's peak was below the Vin floor. The real afternoon shade case of the
day (fry 16:04) was decided by the partial hold blocking scans. The watch continues.

## Partial hold scans and slow band floor, 2026-12-13

Branch `hold-scan` (not pushed, not on hardware). Two changes:

1. `Charger::fullHold()` (termination, stale-full, cold, CV hold, stale pause) gates sweeps, peak scans and the sweep
   verdict in `MpptController::update()` (`batteryFull`). `chargeHold()` = `fullHold()` or the partial hold, unchanged
   for the stuck watchdog, the Vout-authority check (`lf_tasks.cpp`) and the sweep-cap re-sweep.
2. `Tracker`: the slow-mode Vin band (2 %) is armed only above `VinSlowBandMinP` = 100 × `SlowStep` = 50 W.

### Field details used (havan console log 12-12, read-only)

- fry status at 16:02–16:21: `PARTIAL HOLD (load-following)`, ceiling 60 % (holiday on), Cbat 245 Ah, 97.95 →
  100.30 Ah since full, ibat −3.4 A (16:02) to −7 to −8 A (16:07–16:21), so a house load of ~10 A. Vout_max wound up
  27.58 → 28.75 → 29.00 V as load-following stepped the pin up against the discharge.
- flat sat in `CV` at 0 W through the window (its Vout offset), so fry alone carried the load.
- fry's mode alternated `CV` and `MPPT` in the hold while PV covered the load (12-11 15:58 status lines).
- The 16:22:35 `hold end` came from the holiday ceiling going away (`holiday off (auto)` on the next status, no
  `partial hold` line): `_updateHoliday()` clears `_partialHold` silently. The periodic sweep fired in the same tick.
- 16:22 sweep: 105.1 W at 30.9 V (curve falls monotonically from 29.4 V, 103 W), plateau 24–30 W from ~45 to 75 V.

### Sim setup (`cv-hold-partial-*`, shared-bus fixture, fry board plant)

Unit 1 alone (unit 2 down: flat produced nothing), 8s pack at ~3.29 V/cell (`topOfCharge(-180)`), BMS frames as in the
cv-hold fixture. charger.conf as on fry: `bat_c=245`, `holiday_charge=0.6`, `holiday_ibat=7`, `recharge_dod=0.15`,
`balance_interval=0`; tracker.conf `pv_substrings=6`. The charger enters the partial hold by its own logic: a retained
RTC block (full 51 h ago, BMS reference, holiday override on, no termination tag) and 97.6 Ah since full put it in the
hold on the first BMS frames (36 s). No gate is bypassed.

- `-shade`: 10 A house load, fry's 6-substring string at 220 W clear. Three substrings 0.78 → 0.13 from 1200 s over
  360 s: the ~70 V peak falls from ~170 W to ~30 W, a hump at 33 V stays at 105.7 W. Holiday off at 2315 s (1115 s
  after the onset, as 16:04 → 16:22:35).
- `-sun`: 4 A load, 600 W string: the Vout limiter holds the pack at the hold target.
- `-steps`: 2 A + 400 W on 120 s / off 120 s from 300 s, 400 W string: limiter ↔ MPPT every 120 s.

Results on pgx93 (`offload build-sim`, both binaries from the same harness commit e990db4f, main = its firmware,
fix = d561ece8):

| Scenario | Metric | main | fix |
|---|---|---|---|
| shade | harvest 1200–2315 s (shade, in hold) | 49.5 % (17.18 of 34.69 Wh) | 97.9 % (33.96 Wh) |
| shade | wrong-peak time in that window | 906 s | 62 s |
| shade | sweeps / scan starts in the hold | 0 / 0 | 1 (1799 s) / 9, scan moved to the hump at ~1451 s |
| shade | harvest 2315–2400 s | 91.8 % (sweep at hold end) | 99.5 % |
| shade | ibat in hold, mean (min..max) | −5.78 A (−8.9..−3.1) | −4.62 A (−10.0..−3.0) |
| sun | sweeps / scan starts in the hold | 0 / 0 | 1 (1799 s) / 30 (0 verdicts) |
| sun | ibat in hold, mean (min..max) | −0.21 A (−0.5..−0.1) | −0.20 A (−4.0..+2.1) |
| sun | Ah charged in hold, Vout pin range, pin path | 0.000 Ah, 26.303 V, 0.00 V | 0.006 Ah, 26.302..26.325 V, 0.04 V |
| steps | sweeps / scan starts in the hold | 0 / 0 | 1 / 24 (2 verdicts, 0 moves) |
| steps | ibat min..max, time > 1 A, Ah charged | −15.9..13.0 A, 764 s, 1.129 Ah | −17.6..12.8 A, 771 s, 1.152 Ah |
| steps | Vout pin range, path | 26.300..26.642 V, 7.62 V | 26.300..26.710 V, 7.70 V |

The shade gain, 16.8 Wh over the 1115 s window, matches the field estimate (10–16 Wh). The sim's hump is constant
at 105.7 W while the field's fell with the sun.

### Finding: the CV term does not hold the gate while the limiter holds

In `-sun` the control mode alternates CV and MPPT while the Vout limiter holds the pin (the field shows the same
alternation). `batteryFull` reads the mode each tick, so in the MPPT ticks the gate is open:

- The periodic sweep starts when due (every `sweep_interval`, 30 min): converter off for a few seconds (the pack
  carries the 4 A load, ibat −4.0 A), then the Vout limit ends the sweep with a short +2.1 A pulse (0.006 Ah).
- The peak scan starts about every 60 s and aborts in its reference phase within ~65 ms (`scan: aborted at 79.4V
  in ref`), no probe, duty restored.

Main in the same hold: none of this. The battery effect is small (a 60 % pack, mAh), but the stated rationale
("the CV term still blocks while the Vout limiter holds") is only true per tick. With fry's afternoons in partial
hold mostly CV, the fix would add a sweep every 30 min and a scan attempt every minute there. Not fixed on the
branch, per instruction; `cv-hold-partial-sun` FAILs on the fix for this reason. Options: gate the partial hold on a
sustained limiter (`limSustained`, as the noise fingerprint uses) or on the time since the last CV tick, instead of the
instantaneous mode.

### Fix: 60 s free of a sustained limit

The partial hold now blocks sweeps and scans for 60 s after the last tick with a limit other than a touch
(`_limitFreeMs`, stamped each such tick before the gate; touches under 250 ms that are not past their limit do not
stamp it). A first version stamped the release instead; the review (below) found that a touch's release tick then
aborted a running scan and that `startSweep()` / `releaseCvFloorLatch()` clear the limit without a release. Rerun on pgx93, all 228 scenarios against the branch before this change: result lines differ only in the three
partial scenarios.

| Scenario | main | fix (instant CV term) | fix (60 s free) |
|---|---|---|---|
| shade: harvest in shade window, wrong peak | 49.5 %, 906 s | 97.9 %, 62 s | 97.8 %, 64 s |
| shade: after hold end | 91.8 % | 99.5 % | 99.8 % |
| sun: sweeps / scans in the hold | 0 / 0 | 1 / 30 (aborted) | 0 / 0, result lines identical to main, PASS |
| steps: sweeps / scans (verdicts) | 0 / 0 | 1 / 24 (2) | 1 / 6 (6, no moves) |
| steps: ibat max, time > 1 A, Ah charged | 13.0 A, 764 s, 1.129 Ah | 12.8 A, 771 s, 1.152 Ah | 12.9 A, 775 s, 1.166 Ah |

In `-steps` the extra charge (+0.04 Ah over 45 min) is within what the load steps themselves cause. A scan that
probes a hump worth more than the load hits the Vout limiter and ends there; the hold cannot use that power anyway.
The noise fingerprint's mode 2 records a sustained CC limiter in a partial hold again, as on main.

Other side effects checked in the code:

- Load-following steps only with Vout authority (duty above the minimum), so the sweep's low-duty start does not
  step the pin; at most 0.02 V per BMS frame during the rest of the sweep.
- Holiday statistics: the sweep adds seconds of discharge at the house load per 30 min; negligible.
- Ah trim, authority logic (`lf_tasks.cpp`), `capResweep`: still `chargeHold()`, unchanged.
- The decision-noise fingerprint mode 2 (`limSustained && batteryFull`): with the instantaneous gate it no longer
  recorded a sustained CC limiter in a partial hold; the 60 s gate below restores it.
- Termination and cold: `fullHold()` is the old condition without `_partialHold`; host test
  `test_partial_cold_full_hold` (charger-term-test) checks term/cold → full hold, partial alone → not; on-target
  asserts added to `test/test_charger.cpp` (not run here).

### Slow-mode Vin band floor

- `tracker-window-test`: new 20 W case (same toy plant as the 500 W battery step): no slow-mode exit in 60 s of steady
  light and the record survives the battery step. It fails against origin/main's `tracker.h` (slow mode ends on the
  step).
- Sim, `Reset maxPower` per hour (new `== MAXRESET` line):

| Scenario | main | fix | Harvest main → fix |
|---|---|---|---|
| wx-steady-20 (20 W, 1 h) | 11.0/h | 11.0/h | identical |
| wx-steady-60 (60 W, 1 h) | 12.0/h | 12.0/h | identical |
| wx-low (2 → 20 W rising) | 6 (11.6/h) | 5 (9.7/h) | 95.8 → 97.9 % |
| wx-shade-rise | 1 | 0 | 98.9 → 98.8 % |
| wx-dusk | 28 | 28 (other times) | 98.2 → 98.4 % |
| wx-edge-a / wx-edge-b | 8 / 13 | 8 / 13 | identical (all lines) |

- The sim does not reproduce fry's 2–4 V low-power limit cycle: in wx-steady-20 slow mode holds Vin within the band
  and every reset is the 5-minute age rule (identical counts). Raising the current-sensor noise (0.06, 0.12 A) or a
  rising-light ramp at 13 W (wx-ramp-fry, 3 and 6 %/min) gave no band trips on main either. The field flapping
  (5.3 trips per MPPT hour) is therefore not demonstrated fixed in the sim; only the mechanism is (unit test).

### Regression (all 228 default scenarios, pgx93, main vs fix)

Exit codes unchanged except the new partial scenarios (`-shade`: main FAIL, fix PASS; `-sun`: main PASS, fix FAIL,
see the finding). `==` result lines differ only in:

- wx-shade-rise, wx-dusk, wx-low: band (change 2), at < 50 W.
- cv-hold-recloud, cv-hold-recloud-early: band (change 2) during the 5 % cloud (~35 W). A build with change 1 alone
  reproduces main's lines exactly (local, recloud-early). Re-entry peak +4.8 → +3.1 mV and +12.2 → +6.9 mV over
  cv_eoc, back at cv_eoc 141 → 127 s and 137 → 119 s after the event; checks pass on both.
- cv-hold-partial-shade, -sun, -steps: change 1 (above).

Host tests: full `host-tests.sh` on pgx93 (`offload hold`), 49 PASS, 3 XFAIL (known-bad references), 0 FAIL.

### Not verified

No hardware run. The fix firmware was not built for the target (fleet build left to `etc/fleet-build.sh`). The sim's
PV-limited hold uses one unit; a two-unit hold with both converting was not simulated.

### On top of ea0414ec: gate for every hold, retry after an off-reference scan (2026-12-13)

A parallel fix, ea0414ec (`sweepHold()`, sweeps in a partial hold, scans in any hold unless the mode is CV that tick),
went to both units as 1693 the same afternoon. The branch was rebased onto it: its naming and its scans in any hold
stay; sweeps in a partial hold and scans in any hold now wait until 60 s pass without a limit other than a touch.

Shade onset sweep on ea0414ec's `wx-hold-shade` (`SIM_HS_S0` 200..320 s, step 10; pgx93, same harness):

| Firmware | PASS | Wrong peak after the shade |
|---|---|---|
| ea0414ec (per-tick gate) | 7 / 13 | 64 s, or 308-328 s at onsets 210-230 and 270-290 |
| 60 s gate only | 0 / 13 | 318-324 s |
| 60 s gate + off-reference retry | 13 / 13 | 83-89 s |

ea0414ec's passes come from its flapping: a scan starts and aborts every 60 s while the Vout limiter holds, and the
onset decides whether one lands after the 60 s shade ramp. With the 60 s gate the first scan after the shade sees the
low maximum half grown (x0.76-0.94, below the 0.94 re-scan threshold) and the next one comes 300 s later.

Retry: a scan that stays and started while the operating point had been off its reference for 15 s (the trigger's
condition, whatever made the scan due, e.g. an overdue periodic scan once a hold's limit ends) re-scans once 60 s
later; the re-scan starts at the new reference, so it chains only while Vin or power keep changing (a `nearGo` move
that takes the point off its reference re-arms it too). Worst case is one scan per minute (60/h vs 12/h nominal),
the cadence `scan_trigger` already allows. All numbers in this section are from pgx93; the Mac build differs (libm),
e.g. wx-shade-cloud there reads 96.76 % and 168 s wrong peak with the retry. Full suite (231 scenarios) against the gate
alone: result lines change in wx-shade-cloud (97.0 -> 97.3 %, wrong peak 103 -> 69 s, 9 -> 13 scans),
wx-shade-learn (unchanged harvest, 93 vs 91 s), wx-morning-shade-a/-b (identical harvest and wrong peak),
cv-hold-partial-shade (97.8 -> 96.5 %, 64 -> 106 s), wx-hold-shade (fail -> pass) and wx-sweep-learn-off, whose
expected event string gains the retry scan (pLps -> pLpss). Against ea0414ec: cv-hold-partial-sun and -steps pass
(fail on ea0414ec), wx-hold-shade-low 84.1 -> 96.0 %, band floor scenarios as above.


## Scan floor shade case (2026-12-14)

Havan daylight watch (07:35–17:25 UTC). Influx `sweep` point 0 (MPP and landing power), `mppt` 15 s medians and limiter counts, and the console log. PV-limited bins had MPPT mode 4 and no sampled limiter. Morning telemetry showed charging (`chg=0`). The late flat drop occurred in float (`chg=5`) and met the PV-limited criterion. Both morning units were on 1728; flat was on 1755 for the late case.

- **flat, 16:40–16:46 UTC.** After the 16:38:54 sweep (55.3 V, 59.8 W), un-limited MPPT fell from 57.2 W at 16:40:30 to 39.2 W at 16:42:15 (31% in 105 s), then to 29.3 W at 16:44:30. Vin held at 51–54 V. No scan probe or move occurred in that interval. A planned reboot at 16:45:04 interrupted the window. The 16:46:16 startup sweep found 30.7 V at 45.4 W (22.6 V below the final plateau bin) and landed at 32.4 V, 17.5 W, at 16:46:19 with a changing-light flag. From the start of the drop to landing was about 5 min 49 s, all the way to the sweep. Measured pre-sweep gain from a scan was 0 Wh. As a sensitivity estimate, applying the sweep's instantaneous ~22 W low-vs-high advantage (45.4 W vs 23.0 W at 53.1 V) throughout the ~4 min of observed dropping-plateau operation would imply ~1.5 Wh missed. The low peak's onset and actual loss are unknown across the reboot and changing light. The scan had already moved from 65.3 to ~51 V at 16:31 on a 49.6 V probe, before this drop.
- **fry, 08:43–08:49 UTC.** In rising light, fry stayed around 66–71 V and ~19–29 W until the 08:43:56 sweep found 35.5 V at 36.6 W and landed there at 08:43:58. The prior 08:27, 08:33 and 08:38 scans reached 31.2–31.3 V, below 35.5 V, but stayed on the plateau. The 08:43 scan was interrupted by the sweep. No qualifying power drop or pre-sweep move. Even applying the terminal ~8 W advantage for the entire 25 min since the prior sweep would only imply ~3.3 Wh missed, with unknown onset. The 08:49 sweep verified 33.9 V / 63.6 W (63.9 W landed) while fry was already operating around 34 V. The intervening completed scan reached 43.8 V and stayed low, so this second sweep adds no plateau delay or scan gain.
- **flat, 08:01–08:05 UTC.** At 08:01, operating power was rising (~14 W at 63 V). The scan was interrupted by the sweep, which found 31.3 V / 23.3 W and landed at 31.2 V / 23.4 W. No sustained scan move or drop-to-move time. Applying the instantaneous ~11 W advantage for all ~10 min since the prior sweep would imply ~1.9 Wh missed, with unknown onset. The 08:05 sweep found 28.3 V / 46.7 W with changing light and landed at 32.4 V / 27.5 W. Flat was already operating near 29–32 V. The preceding completed scans probed no lower than 38.4 V, above the 28.3 V peak and the ~31 V scan floor. The 45.7→27.2 W before/after scan reading occurred at the low point under changing light, with no high-plateau residence to recover.
- **Other low sweeps.** Fry's 07:41 near-startup sweep (40.6 V / 2.1 W) had no adjacent PV-limited high plateau. Its 16:37 sweep (34.2 V / 42.8 W) was a startup sweep after OTA, with limiter activity after landing and no continuous pre-sweep tracking window.

Zero accepted scan moves to below 42 V followed by a return on either unit. Temporary probes that returned without an accepted move were excluded. No ADC stall, ina22x timeout, loop-latency warning or panic observed. MPPT telemetry peak lag was 2.211 ms (fry) and 0.916 ms (flat). Daylight software reboots accompanied OTA or bootloader work.

The watch failed its pre-sweep move criterion. Flat stayed on the higher plateau until the reboot and subsequent sweep. There was no late scan to test whether the lowered floor would have reached the peak. Keep watching.

## Scan floor shade case (2026-12-15)

Fry reached the low peak before the next sweep twice. The afternoon move passes the watch criterion.
Havan, 07:35–17:25 UTC, Influx sweep point 0 (23 fry, 18 flat), 15 s MPPT medians and console logs.
Both moves had tracking mode 4 and no sampled limiter. No additional between-sweep drop met the 15 V
test against the final tracking voltage.

- **Fry, afternoon, build 1794.** In partial hold (`chg=3`) power fell from 113.9 W at 16:05:15
  to 73.3 W at 16:07:30 and 43.1 W at 16:09 on the high plateau. At 16:17:32 the 32.1 V probe
  gave only 0.692× reference power. At 16:27:15 the scan moved from 71.5 V / ~50 W to its 32.5 V
  probe (1.140×). Tracking resumed at 33.1 V / 62.7 W by 16:27:19. That was ~22 min from the
  start of the decline, 6 min 30 s before the 16:33:45 sweep confirmed 33.4 V / 57.5 W
  (57.8 W landed). The decline predates evidence of a better low peak. The 16:32 scan stayed low.
  The 26 bins before the sweep yielded ~7.24 Wh. A plateau falling linearly from 50.1 W to the
  sweep's best higher probe (58.5 V / 44.3 W) gives 5.11 Wh, or **~2.1 Wh gained**.
  Holding 50.1 W constant gives ~1.8 Wh gained. Changing light makes both estimates approximate.
- **Fry, morning, charging.** Power rose from 28 to 33 W with no drop to time. At 08:48:34 the scan
  moved from 72.1 V to 33.2 V (1.205×), 4 min 51 s before the 08:53:25 sweep found 33.9 V / 45.6 W
  (33.4 V / 45.7 W landed). At ~7 W advantage for 144 s until the 08:50:58 backflow self-test,
  the estimated gain was **~0.28 Wh**. Manual PWM and the subsequent sweep are excluded.
- **Flat** had no qualifying sweep. The 16:35:48 startup sweep found 51.4 V / 103.8 W.
  The return probes tied at 103.3 W and it landed at 39.3 V. No wasted low excursions on either
  device. Both accepted moves below 42 V persisted to the next tracking interruption or sweep.

The afternoon scan logged a 31.1 V floor and an unclamped third candidate (`ff+++o`). The 32.5 V
probe was close to the estimated old floor (~32.7 V using the Dec 7 ratio at 26.55 V output).
The field result confirms timely recovery with 7657c00b installed. An old-floor probe might also
have succeeded. Retire the watch under the agreed pre-sweep move criterion.

No ADC stall, INA22x timeout, loop latency warning or panic found. Peak lag was 33.278 ms on fry
(first seen in the 13:30:30 bin after OTA) and 0.903 ms on flat. Both logged SW resets with OTA
(fry 10:34, 13:30, 14:03, 16:39 and flat 10:23, 13:26, 13:59, 16:35). Repeated reset-reason
reports include status reads. Fry reported 8589 s uptime at 16:26:25 and tracked through the move.
