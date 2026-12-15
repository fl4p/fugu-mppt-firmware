*this document is an LLM generated placeholder*

# Second cin-probe dawn run, 2026-12-15 UTC

**Flat again reads about half its nominal input bank.** At 5–6 W before the probes, the fixed-lag fits
give 0.423–0.449 mF on flat and 1.366–1.377 mF on fry. Both dawns show the shortfall. One run per
setting each morning leaves repeatability poorly quantified. A persistent measurement bias remains possible. An isolated, unpowered LCR measurement of
flat's C11 and C12 and inspection of their joints would test the open-capacitor hypothesis.

## Runs and recovery

The last logged bootinfo on December 14 showed 1755-g6cc161b4 on both devices (1660 on December 12).
Each locked MQTT command was accepted first try with last chg = 0. UTC is console probe start.
P spans the five retained pass means, Vin gives firmware target bounds. Before and after are mean P (W)
and Ui (V) for 30 s ending at JSON t0 + 1 s and starting at t1 respectively. The JSON links identify
InfluxDB windows and contain the full end lines. File stamps precede the MQTT handshake.

| Device, UTC | Pass ms | P W | Vin V | Before → after W/V | Console end |
|---|---:|---:|---:|---|---|
| [flat 07:55:14](cin-probe/flat-20261215T075510Z.json) | 1000 | 4.67–5.27 | 46.59–59.29 | 5.38/52.34 → 5.61/53.24 | `cin: done, last pass 1007 ms` |
| [flat 07:55:59](cin-probe/flat-20261215T075555Z.json) | 2000 | 5.10–5.46 | 47.58–59.58 | 5.68/53.62 → 5.88/53.94 | `cin: done, last pass 1986 ms` |
| [fry 08:02:57](cin-probe/fry-20261215T080253Z.json) | 1000 | 4.08–5.55 | 50.74–64.57 | 5.33/56.59 → 5.42/55.01 | `cin: done, last pass 1001 ms` |
| [fry 08:03:42](cin-probe/fry-20261215T080340Z.json) | 2000 | 4.20–5.91 | 44.79–57.00 | 5.37/53.51 → 5.75/57.66 | `cin: done, last pass 1870 ms` |

All four logged five turns and returned to comparable or higher power within 30 s. No ADC stall,
missing-sample, INA timeout, high loop latency or panic appeared in the console checks.
Fry's second start snapshot was 4.9 W despite the qualifying 30 s mean. Its first full pass took
907 ms of the requested 2000 ms and its post-run Ui rose 4.15 V. The fitter uses measured slopes.
Changing light and tracking motion preclude a claim of optimal recovery.

## Fits

`etc/cin_probe.py fit --run` at e2ad9bbb (unchanged since 1c0fc8b2), with and without `--fit-tau`.
All retained five full passes (UDUDU), clearing the four-pass and 8% swing minima. Eight bins, drift
enabled, eta assumed 0.97. Errors are conditional OLS standard errors, excluding pass correlations,
uncertainty in the estimated power gradient, calibration and model error. Positive tau means P trails Vin.
Signal is median cap term/P. Both fits in every row returned reliable (positive C and signal ≥2%).
This flag does not establish accuracy or constrain tau well, particularly for fry at 2 s.

| Device, pass | C at tau=0 mF | C free tau mF | tau ms | Signal fixed/free % | Plots |
|---|---:|---:|---:|---:|---|
| flat 1 s | 0.423 ± 0.009 | 0.399 ± 0.012 | −13.43 ± 4.91 | 7.7/7.3 | [fixed](cin-probe/flat-20261215T075510Z.png) / [free](cin-probe/flat-20261215T075510Z-tau.png) |
| flat 2 s | 0.449 ± 0.023 | 0.444 ± 0.031 | −2.81 ± 12.24 | 3.6/3.5 | [fixed](cin-probe/flat-20261215T075555Z.png) / [free](cin-probe/flat-20261215T075555Z-tau.png) |
| fry 1 s | 1.366 ± 0.009 | 1.367 ± 0.009 | 4.20 ± 2.98 | 35.3/35.3 | [fixed](cin-probe/fry-20261215T080253Z.png) / [free](cin-probe/fry-20261215T080253Z-tau.png) |
| fry 2 s | 1.377 ± 0.017 | 1.399 ± 0.104 | −11.68 ± 55.07 | 16.7/17.0 | [fixed](cin-probe/fry-20261215T080340Z.png) / [free](cin-probe/fry-20261215T080340Z-tau.png) |

**Fry 2 s has an unstable joint fit.** With 4, 6, 8 and 12 bins the free-lag C estimates are
0.827, 1.098, 1.399 and 1.361 mF respectively, all flagged reliable. Tau moves from +298 ms
at four bins to −12 ms at eight. Leaving out one pass at a time from the eight-bin regression
gives 1.14–1.58 mF (jackknife SE 0.355 mF). The data separate C and lag poorly. Fixed-tau C
stays within 1.375–1.378 mF across these bin choices, conditional on the zero-lag assumption.

## Comparison with December 12

The [first study](cin-probe-first-hw-2026-12-12.md#comparison-with-the-as-built-input-capacitance)
supplies the nominal banks including ceramics and the conditional BMS factors. At similar low power,
December 12 fixed-tau fits for 1 and 2 s were 0.431 and 0.489 mF on flat and 1.368 and 1.373 mF on fry.
Shifts from unrounded fits are −0.008 and −0.041 mF on flat and −0.003 and +0.004 mF on fry. The operating voltages
and actual pass durations differ. We repeated the two slopes only, without a higher-power run.

Refitting all six old records here preserved the signal verdicts in both modes. Only flat at ~18 W
was unreliable. The two higher-power fixed-tau refits here gave 0.415 and 1.403 mF (flat and fry),
slightly different from the first study's guard-update note (0.412 and 1.401). Replaying identical telemetry on havan
reproduces the former pair with NumPy 2.4.6 and the latter with 1.24.2. At one turn in each run,
successive five-point duty sums are equal. Floating-point smoothing yields a difference of order
1e−13 in one environment and zero in the other. The sign test shifts a pass boundary by one sample.
Neither verdict changes. All four new fixed-tau fits agree across these environments to the precision shown.

Flat gives 44–47% of 0.963 mF and fry 90% of 1.523 mF at fixed tau. Applying the earlier BMS ratios
conditionally gives flat 0.461–0.489 mF (×1.09) and fry 1.475–1.488 mF (×1.08). These factors came
from larger current steps and remain unverified here. Flat is compatible with the earlier single-bulk
estimate of 0.493 mF. The earlier full-bank simulation with modeled conversion timing and filters
recovered flat within 3.1%, but did not cover dawn dynamics, ESR or all hardware timing effects.
