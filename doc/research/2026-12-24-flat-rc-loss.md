*this document is an LLM generated placeholder*

# Yield cost of flat's missing Vout-sense RC filter (sweep data, 12-04..12-19)

Question: how much energy does flat lose because its Vout sense divider has no filter cap (fry has it;
`~/dev/ee/hw/Fugu2/HW Stories/flat.md`, 2026-11-10)? The sweep's MPP pick maximises power_smooth − `_paceCap`
(Vout_ewm × Iout_ewm on the INA226 side less the input-cap discharge term, `src/control/mppt.cpp:63`, `:307`), so the
sense error enters the pick directly.

Window: 2026-12-04..12-19 UTC, after 1f2b4fce (P&O and scans judge Iout × slow Vout) and before fry's array drop
(12-20). Scripts in `2026-12-24-flat-rc-loss/` (`fetch.py`, `analyze.py`, `attrib.py`); Influx `ha_van`, measurements
`sweep` and `mppt`. Revised the same day after an independent review (below); the first version's 5 Wh/day "upper
bound" and ~1 Wh/day estimate are withdrawn.

## Method

- Per sweep (`mpp_P` ≥ 50 W, ≥ 15 points, `flag` = `""`, i.e. a verified clean sweep): roughness = median |second
  difference| of P over the points ≥ 20 % of the peak, relative to the peak.
- The `sweep` curve is decimated: the plot keeps the first sample after each 0.79 V step, not a per-bin maximum
  (`src/lib/plot.h:63`). The firmware's actual pick is the header's `mpp_V`. Pick loss = 1 − S(V) / max S on a
  Savitzky–Golay (order 2) smoothed curve S, at the plotted point nearest `mpp_V`.
- Attribution: 48 Hz `mppt` data of 25 sweeps ≥ 300 W per device, median relative |second difference| of `Uo` and `I`.
- Energy: 1-min mean P from `mppt`, summed per day.

## Results

| ≥ 300 W sweeps | flat | fry |
|---|---|---|
| sweeps | 89 | 76 |
| roughness (median) | 1.63 % | 0.25 % |
| firmware pick ≠ plotted maximum | 19 | 10 |
| … of these > 0.8 V apart | 18 | 3 |
| pick loss at `mpp_V`, SG5, mean | 0.39 % | 0.03 % |
| `land` / `mpp_P`, median | 0.998 | 1.001 |

Below 300 W, roughness is 4.4× fry's (6.6× at ≥ 300 W), and pick loss at `mpp_V` is 0.17 % (fry 0.08 %).
Example: 12-04 13:19:22, flat picked 54.5 V; the plotted maximum is at 52.5 V; SG5 at the pick is 3.2 % below the
smoothed maximum.

The pick-loss proxy depends strongly on the smoothing window (flat ≥ 300 W, plotted maximum): SG5 0.29 %, SG7 0.77 %,
SG9 0.19 %, SG11 0.34 %. Raw and smoothed curves carry the same sense error, so none of these is the true loss.

Attribution: flat's `Uo` sample-to-sample noise is 5–6× fry's, its `I` noise about equal. The 25 s window is mostly
before the ramp (the ramp is 8–10 s); restricted to the ramp the reviewer found `Uo` 0.17 % vs 0.035 %, `I` 0.14 %
vs 0.13 %. The excess is in flat's Vout, consistent with the missing cap. Second differences also keep real bus
movement, so this supports the mechanism but does not decompose the curve roughness quantitatively.

Energy: flat 2097 Wh/day mean (1520 at ≥ 300 W), fry 1613 (1113). The minute sum undercounts flat by ~1.2 %
(12-06 has 96 empty minutes 12:38–14:13 UTC; flat's cumulative `E` gives 2123 Wh/day).

## Estimate

- If every pick error persisted until the next sweep: 0.39 % × 1520 + 0.17 % × 577 ≈ 7 Wh/day (0.3 % of flat's
  yield) with SG5; 5–14 Wh/day across SG5–SG11. This is a scenario, not a bound: the proxy does not bound true loss,
  and irradiance changes, peak moves, limiter action and scans can make an error grow as well as shrink.
- Recovery is not measured. Post-mitigation near probes (`2026-11-24-mppt-tracking-at-limit.md`, 179 clean flat
  probes 12-04..07, ±2 V ratios 0.987 / 0.986) show good local tracking, but not how long P&O takes to recover a bad
  pick. The 11-26 dither result (−0.13 V) is a signed mean from before 1f2b4fce and excludes sweeps and CV-limited
  windows; it does not bound per-event loss.
- Not measured at all: the CV limiter acting on the offset, the shared-bus current split (fry idling is no loss by
  itself; whether it costs energy depends on combined headroom and charger state), sweep-return and landing logic,
  and scan aborts after the mitigation.

## Conclusion

flat's Vout sensing is clearly worse: 4–7× rougher sweep curves, with the excess in Vout. A sweep-pick scenario puts
the yield cost at several Wh/day (0.2–0.7 %) if errors persist, less if P&O recovers quickly; the actual figure is
unmeasured. The demonstrated reason to fit the cap is sensing quality (`Ro`/`Rc` fits, rect-cal, the CV offset,
Vout authority). The before/after pair after fitting it (this script on new data, plus the baseline in
`2026-11-24-flat-vout-baseline.md`) is the direct measurement.

## Review

Codex review 2026-12-24 (`codex exec`, live Influx access): no arithmetic errors; confirmed and fixed here: plotted
argmax ≠ firmware pick (decimated plot), SG window sensitivity, attribution window mostly pre-ramp, "upper bound" not
a bound, ~1 Wh/day unsupported, minute-energy gap, `flag` absent vs empty, loss channels outside the sweep proxy.
