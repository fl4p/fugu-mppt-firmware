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
