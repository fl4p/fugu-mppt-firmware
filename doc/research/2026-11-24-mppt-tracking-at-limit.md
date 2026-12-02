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
