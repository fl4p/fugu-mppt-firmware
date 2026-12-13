*this document is an LLM generated placeholder*

# cin-probe: first hardware runs (fry, flat), 2026-12-12 dawn

Firmware `cin-probe` (commit 9db60314) ramps Vin both ways from free MPPT tracking in the RT loop;
`etc/cin_probe.py fit` fits the input capacitance from the 20 ms `mppt` telemetry (Ui, P, pwm_duty) in InfluxDB.
Both devices ran `fry-brk1-1660-ge141e5b9` (contains 9db60314; `bootinfo` 07:00 UTC, rollback=VALID).
Runs were driven from havan over MQTT under `lock.sh fry|flat`; only `cin-probe` was sent (plus read-only
`hostname`, `bootinfo`, `get-config sensor.conf`).

Run records, plots (`<stem>.png` fixed tau = 0, `<stem>-tau.png` with `--fit-tau`): `doc/research/cin-probe/`.

All C values below are **effective capacitance estimates under the fit's model** (eta = 0.97 assumed, P from the
output-side INA226), not validated measurements of the physical capacitors.

## Runs

eta = 0.97, 8 Vin bins, drift term on. "cap/P" = median cap term over P. "signal" = the fit's only check at the
time, cap/P >= 2 %; it says the cap term is large against P, not that the estimate is accurate.
"+- OLS" is the conditional least-squares 1 sigma (independent, equal-variance residuals, P'(V) taken as exact);
"jk" is a leave-one-pass-out jackknife SE of the same fit, recomputed from the committed run records.

| run (UTC) | dev  | cmd              | P [W]     | Vin turns [V] | slope [V/s] | C tau=0 [mF] (+- OLS / jk) | cap/P | C fit tau [mF] (+- OLS / jk) | tau [ms]      | signal |
|-----------|------|------------------|-----------|---------------|-------------|----------------------------|-------|------------------------------|---------------|--------|
| 07:45:43  | flat | cin-probe 5 1000 | 5.0-5.5   | 47.4..59.6    | 12.5        | 0.431 (0.012 / 0.013)      | 7.3 % | 0.410 (0.016 / 0.017)        | -12.4 +- 6.6  | >= 2 % |
| 07:46:24  | flat | cin-probe 5 2000 | 5.6-6.0   | 48.3..59.8    | 5.8         | 0.489 (0.030 / 0.056)      | 3.2 % | 0.450 (0.036 / 0.063)        | -19.4 +- 10.6 | >= 2 % |
| 07:59:15  | flat | cin-probe 5 1000 | 17.5-18.9 | 54.7..65.7    | 11.2        | 0.407 (0.014 / 0.009)      | 1.8 % | 0.441 (0.053 / 0.066)        | -9.9 +- 14.4  | **< 2 %** |
| 07:51:07  | fry  | cin-probe 5 1000 | 4.6-6.9   | 47.5..60.5    | 14          | 1.368 (0.009 / 0.005)      | 38 %  | 1.367 (0.034 / 0.056)        | 0.7 +- 17.2   | >= 2 % |
| 07:51:38  | fry  | cin-probe 5 2000 | 5.2-6.3   | 50.7..64.8    | 7.1         | 1.373 (0.009 / 0.018)      | 20 %  | 1.363 (0.008 / 0.019)        | 18.1 +- 4.8   | >= 2 % |
| 08:20:07  | fry  | cin-probe 5 1000 | 15.7-18.5 | 54.3..69.2    | 15.5        | 1.403 (0.009 / 0.014)      | 11 %  | 1.396 (0.010 / 0.015)        | 4.2 +- 3.8    | >= 2 % |

Every run ended with `cin: done, last pass N ms` (N = 976, 1979, 998, 915, 1969, 1007 in table order).
Vin turns = the firmware's turn bounds; slope = whole-pass mean |dV/dt| of the retained passes (the local slope
mid-swing is up to ~2x higher, e.g. ~26 V/s at 51-53 V in the fry 07:51:07 run); P = range of per-pass means
(down passes read higher). The fit keeps passes spanning >= 70 % of the widest one; the initial partial leg from
the start Vin is dropped except in the flat 07:59 run, whose swing was asymmetric (-7.5 / +3.5 V around 62.2 V,
upper bound clipped by the firmware's Voc headroom), so its first leg was kept (6 passes, DUDUDU).

Summary: fry 1.37-1.40 mF over three runs, two slopes and 6-18 W; flat 0.41-0.49 mF over three runs (two above the
2 % signal threshold). The jackknife SEs are up to ~2x the OLS ones on the 2 s runs; with 5-6 passes per run they
are themselves rough. More independent repetitions are needed before quoting calibrated intervals.

## Probe behaviour

- All six runs were accepted on the first try (no limiter/sweep/scan refusal) and ended themselves with `cin: done`.
- Each run logged a start line (`cin: probe 5 passes of N ms, Vin a..b V from c V, duty d`) and five `cin: turn`
  lines. The swing was about +-12 % of Vin except where clipped (flat 07:59, above). The first leg ran at the
  initial rate (-378 counts/s for 1000 ms passes, -189 for 2000 ms; first turn after 314-823 ms), and the slope
  then adapted to the requested pass time (passes 2-5 within 13 % of `pass_ms`, most within 5 %).
- All runs were in DCM (status line `DCM(H|L|Lm)`), at 5-19 W.
- After each run tracking resumed. Mean P / Ui / duty over 11-41 s after the recorded end (`t1` in the run record,
  = end line + 1 s) vs the 30 s before the start:

  | run          | before P / Ui / duty | after P / Ui / duty  |
  |--------------|----------------------|----------------------|
  | flat 07:45   | 5.5 W / 53.0 V / 449 | 6.0 W / 54.5 V / 458 |
  | flat 07:46   | 6.0 / 54.5 / 453     | 6.6 / 54.7 / 482     |
  | flat 07:59   | 18.5 / 61.9 / 708    | 19.4 / 61.6 / 758    |
  | fry 07:51:07 | 6.0 / 54.7 / 621     | 6.2 / 58.9 / 577     |
  | fry 07:51:38 | 6.2 / 57.8 / 598     | 6.7 / 57.6 / 610     |
  | fry 08:20    | 18.1 / 61.9 / 885    | 18.4 / 65.0 / 851    |

  Measured power after each run was higher than before, in rising morning light. fry came back at a 3-4 V higher
  Vin after two runs. Without a simultaneous reference for the available power, any tracking loss from that is
  not isolated by this data.
- Console log 07:00-08:30 for both devices: no ADC stall, "Never got a sample", ina22x timeout, loop-latency
  shutdown, panic or reset. Before the runs, during start-up, both logged the usual `sweep-no-mpp` backoffs
  (10 between 07:22:15 and 07:34:44, 30-300 s); none during or after the runs.
- The status line printed with the `cin-probe` reply read `st=SWEEP,1`; the same label shows on flat after the
  07:42 sweep had landed, so it is the tracking-mode label, not an active sweep.

## Fit observations

- On both devices the cap term scales with the slope. fry's cap/P halved (38 % -> 20 %) when the pass time
  doubled, with C unchanged (1.368 vs 1.373 mF); flat: 7.3 % -> 3.2 % at the same power, C 0.43 vs 0.49 mF.
  A first-order lag of P behind Vin also scales with the slope, so this alone does not tell a capacitance from a
  lag, and neither tells it from a multiplicative error in P.
- tau is not determined on flat (-10..-19 ms, i.e. P ahead of Vin, all within 2 OLS sigma of 0) and is 0-18 ms on
  fry; C moves by at most 8 % when tau is fitted. After removing the bin intercepts and drift, the C and tau
  regressors correlate at ~0.96 in the fry 07:51:07 and flat 07:59 runs, so the two are poorly separated there.
- fry 07:51:07, bin near 52 V: up passes 3.8-4.2 W, down passes ~8.0 W, local slope 26-31 V/s. The model's
  up/down gap is 2 * eta * C * V * |dV/dt| (eta * C * V * |dV/dt| per side) = 3.6-4.3 W for 1.37 mF, consistent
  with the ~4 W loop. This checks the fit's internal consistency, not the physical capacitor value. flat's loop at
  a similar slope is ~1 W wide (rms residual ~0.08 W on both devices).
- flat 07:59 at 18 W: cap term 1.8 % of P, below the 2 % threshold; its C (0.41 mF) agrees with the other two
  flat runs.
- Varying the bin count 4-16 changes C by <= 0.005 mF in every run; dropping the drift term changes it by
  <= 0.008 mF.

## Comparison with the as-built input capacitance

The prior estimate was ~0.94 mF (2 x 470 uF).

**As-built input capacitance (added 2026-12-13, from the Mac).** Both boards are recorded as Fugu2 tag
`12vPSUoff-ina226-to220` (5a4b582); `~/dev/pv/ee/dcdc-tools/boards/fry.netlist.md` and `flat.netlist.md` list the
same capacitors on `Solar+`-`BuckGND`: C11 and C12 470 uF electrolytic (radial D16/D18 mm), C21 and C22 10 uF
100 V X7S (2220), C9, C16 and C27 1 uF 100 V X7S (0805), C17 and C18 220 nF 100 V X7S (0603): 0.963 mF nominal
(963.4 uF), less in operation (the ceramics lose part of their value under DC bias; that share is 2.4 %). C10
(470 uF) sits on `BflowS`, the converter output side of the back-flow FETs (`Bat+` is the other side), so it is not
part of the input capacitance. Both records have `parts_attested: false`: the
fitted part numbers, ratings and ages are not recorded, and neither record mentions a capacitor deviation.
(`kicad_netlist.py check` reports both digests STALE only because the yaml records were edited after the digest;
the schematic commit is unchanged. The digests' export conflicts are the Q5/Q6/Q7 pin-numbering defect, not the
capacitors.)

**fry as fitted (Fab, 2026-12-13).** fry's input bank is 2x Rubycon ZLH 470 uF 100 V plus one 560 uF 100 V (make
and position not stated), now recorded in `fry.yaml` (`cin`); the ceramics are not attested and are taken at their
schematic values. That gives fry 1.523 mF nominal, and its fit of 1.37-1.40 mF reads -10..-8 %, inside the +-20 %
band; with the BMS current correction of item 2 (x1.08) it is 1.48-1.51 mF, -3..-1 %. fry's excess below is
therefore the schematic value, not the estimate. flat's bank is still unattested; against the schematic it reads
-49..-58 % (-45..-53 % with x1.09), and the ratio between the boards drops from ~3x against equal banks to ~1.9x
against these nominals. The analysis below was written against the schematic value for both boards.

**flat as fitted (Fab, 2026-12-13).** flat's bulk is 2x Rubycon ZLH 470 uF 100 V (C11, C12), the schematic count and
value, now in `flat.yaml` (`cin`); ceramics at schematic values. Its bank stays 0.963 mF nominal and the fit stays
-49..-58 % (-45..-53 % with x1.09), outside the +-20 % band. With the bank's design confirmed, flat's shortfall
points at the parts or their connection, or at a flat-specific bias in the estimate (items 3-4), not at the design
value. One bulk cap open or lost entirely (a 470 uF + ceramics bank, 0.493 mF) would match the reading (0.41-0.49
mF, 0.45-0.53 with x1.09); that is a hypothesis, untested.

Against the 0.963 mF nominal: fry reads +42..+46 % (1.37-1.40 mF), flat -49..-58 % (0.41-0.49 mF). Aluminium
electrolytics are commonly specified at +-20 % (the fitted parts' tolerance is not recorded); both readings lie
outside that band, in opposite directions. Ordinary electrolytic wear-out (electrolyte dry-out) only lowers
capacitance (long voltage-free storage can raise it, Wurth SN019, but nothing records such storage here), so a
degraded part could explain a low reading on flat but not fry's high one: fry's excess needs a bias in the estimate or capacitance
outside the board's input (fitted parts larger than the schematic values are not excluded either, since parts are
not attested). Candidate explanations, none tested, roughly ordered by how well the data so far constrain them:

1. Different as-built input capacitors (part, count, or a degraded electrolytic on flat). The records give the
   design values only; an off-line measurement is needed.
2. P calibration. The fit returns eta*C from the output power (`P` = INA226 Iout x Vout on both), so C scales 1:1
   with P's scale. flat's `ina226_resistor` is 1.0 mOhm (recorded shunt deviation), fry's 0.5 mOhm (both read from
   the devices' logged `sensor.conf`). The BMS cross-check recorded in `flat.yaml` (2026-11-20..11-30, 1-min
   current steps, not reproduced here) gives a median battery/device current ratio of 1.09 for flat and 1.08 for
   fry: both devices read about 7.4-8.3 % low against the BMS (an 8-9 % upward correction), the same within ~1 %. If that holds at 5-20 W, both C
   values are ~8 % low by the same factor, and a P scale error does not explain the 3x ratio between the boards.
3. Measurement chain. Telemetry P is the product of 5-sample running medians of Iout and Vout (the member is named
   `med3` but is a `RunningMedian5`), after the notch/comb ripple filter (`ripple_filter=both` on both devices);
   the long EWM filters do not feed telemetry. flat samples at 1474 sps with `ina226_conv_time_us=332`, fry at
   512 sps with the default 1100 us; the median alone delays a ramp by 2 samples of its channel, so roughly 3x
   longer on fry (~1.4 vs ~3.9 ms if every sampler tick fed the channel; per channel it is longer). The
   `*_filt_len` settings (flat: 20 for Vin, 60 for the output channels; fry: 20) feed filters that telemetry
   does not use. These differences can bias the two devices differently, but nothing here shows they produce a
   3x difference; a fitted constant tau cannot represent every such distortion. The tool's assumption that the
   20 ms telemetry sees the cap energy in DCM was not checked per device.
4. Efficiency and other dynamic effects. The fit estimates eta*C with eta = 0.97 assumed. A constant efficiency
   cannot reconcile both boards with the prior: it would need eta ~1.41 on fry (impossible) and ~0.46 on flat.
   Direction-dependent losses, other stored energy in the connected system, and the baseline/drift model's
   bias are not excluded.
5. Vin gain: C scales with 1/gain^2; `hv_v_gain` 0.9914 (fry) vs 0.9960 (flat) is < 1 %.

Next steps: measure flat's C11 and C12 off-line (LCR, board unpowered) and inspect their joints and leads;
repeat at dusk. That tests the bulk capacitance but would not by itself
locate every in-system bias; a synchronized higher-rate capture of Vin and Iout during a probe would test the
measurement chain.

## Tooling issues found

- `etc/cin_probe.py run --mqtt` with no broker argument evaluated `$MQTT_HOST` when building the parser, before
  `etc/mqtt.env` was loaded, so on havan it ran with `mqtt=None` and fell back to the serial default
  `/dev/ttyUSB0` (an Exar USB-serial adapter, not a fugu). No hostname came back, so the lock guard refused and
  nothing but a `hostname` query was written to that port. The runs above passed the broker explicitly. Fixed in
  59c32edb.
- The fit's `reliable` flag only checked cap/P >= 2 %; a synthetic data set with C = -1 mF passed it (review).
  The flag now also requires a positive C (a85301d4).
