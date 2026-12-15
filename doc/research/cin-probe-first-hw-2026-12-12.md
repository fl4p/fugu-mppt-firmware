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

The prior estimate was ~0.94 mF (2 x 470 uF). Updated 2026-12-13 with the fitted bulk capacitors as stated by Fab;
the comparison below supersedes the first version (schematic values for both boards).

**Bank inventory.** Both boards are recorded as Fugu2 tag `12vPSUoff-ina226-to220` (5a4b582).
`~/dev/pv/ee/dcdc-tools/boards/fry.netlist.md` and `flat.netlist.md` list on `Solar+`-`BuckGND`: C11 and C12 470 uF
electrolytic (radial D16/D18 mm), C21 and C22 10 uF 100 V X7S (2220), C9, C16 and C27 1 uF 100 V X7S (0805), C17
and C18 220 nF 100 V X7S (0603). C10 (470 uF) sits on `BflowS`, the converter output side of the back-flow FETs
(`Bat+` is the other side), so it is not input capacitance. The fitted bulk parts (Fab, 2026-12-13, now the `cin`
blocks of `fry.yaml` and `flat.yaml`):

| Board | Bulk as fitted                                                        | Nominal bank |
|-------|-----------------------------------------------------------------------|--------------|
| fry   | 2x Rubycon ZLH 470 uF 100 V + 1x 560 uF 100 V (make, position unknown) | 1.523 mF     |
| flat  | 2x Rubycon ZLH 470 uF 100 V (C11, C12, as in the schematic)          | 0.963 mF     |

The ceramics are not attested and are taken at schematic values (23.4 uF, 2.4 % of flat's bank, less under DC
bias). Both records keep `parts_attested: false`: other part numbers and the parts' ages are not recorded. The
digests' export conflicts are the Q5/Q6/Q7 pin-numbering defect, not the capacitors.

**Deviation from the nominal bank.** Item 2 below gives the conditional BMS correction (x1.08 fry, x1.09 flat):

| Board | Fit (mF)  | Raw          | BMS-corrected fit (mF) | Corrected    |
|-------|-----------|--------------|------------------------|--------------|
| fry   | 1.37-1.40 | -10 .. -8 %  | 1.48-1.51              | -3 .. -1 %   |
| flat  | 0.41-0.49 | -57 .. -49 % | 0.45-0.53              | -54 .. -45 % |

Rubycon specifies ZLH capacitance at +-20 % (20 C, 120 Hz); the 560 uF part's tolerance is unknown, so no
whole-bank tolerance band is established. fry's fit is compatible with its nominal bank and plausible tolerances.
That agreement removes the apparent excess of the first comparison (+42..+46 % against the schematic's 0.963 mF);
it does not show that the estimate is unbiased, since a shared bias of a few percent could hide inside the parts'
tolerance. flat reads about half its nominal bank, well outside the ZLH tolerance. Raw fry/flat is 2.8-3.4x; divided
by the nominal-bank ratio (1.58x) it is 1.8-2.2x, so one or both boards still disagree with their banks by that
factor.

**Candidate explanations for flat**, none tested:

1. A fault in flat's bank. Ordinary electrolytic wear-out (electrolyte dry-out) lowers capacitance (long
   voltage-free storage can raise it, Wurth SN019; nothing records such storage here). One bulk cap open or lost
   entirely leaves 470 uF + ceramics = 0.493 mF; with one ZLH at +-20 % that spans 0.40-0.59 mF, which covers both
   the raw and the corrected fit. Compatible, not identified: an off-line measurement is needed.
2. P calibration. The fit returns eta*C from the output power (`P` = INA226 Iout x Vout on both), so C scales 1:1
   with P's scale. flat's `ina226_resistor` is 1.0 mOhm (recorded shunt deviation), fry's 0.5 mOhm (both read from
   the devices' logged `sensor.conf`). The BMS cross-check recorded in `flat.yaml` (2026-11-20..11-30, 1-min
   current steps, not reproduced here) gives a median battery/device current ratio of 1.09 for flat and 1.08 for
   fry: both devices read about 7.4-8.3 % low against the BMS (an 8-9 % upward correction), the same within ~1 %.
   Those ratios come from larger current steps and are not validated at 5-20 W. If they hold there, a P scale error
   moves both boards by the same factor and does not explain flat's shortfall.
3. Measurement chain. Telemetry P is the product of 5-sample running medians of Iout and Vout (the member is named
   `med3` but is a `RunningMedian5`), after the notch/comb ripple filter (`ripple_filter=both` on both devices);
   the long EWM filters do not feed telemetry. flat samples at 1474 sps with `ina226_conv_time_us=332`, fry at
   512 sps with the default 1100 us; the median alone delays a ramp by 2 samples of its channel, so roughly 3x
   longer on fry (~1.4 vs ~3.9 ms if every sampler tick fed the channel; per channel it is longer). The
   `*_filt_len` settings (flat: 20 for Vin, 60 for the output channels; fry: 20) feed filters that telemetry
   does not use. These differences can bias the two devices differently, but nothing here shows a 2x effect; a
   fitted constant tau cannot represent every such distortion. The tool's assumption that the 20 ms telemetry
   sees the cap energy in DCM was not checked per device. A bias shared by both boards, combined with different
   real capacitances, is also not excluded.
4. Efficiency and other dynamic effects. The fit estimates eta*C with eta = 0.97 assumed. Against the nominal
   banks the implied efficiency is 0.87-0.89 on fry (0.94-0.96 with x1.08), plausible, and 0.41-0.49 on flat
   (0.45-0.54 with x1.09), implausible for a converter at 5-20 W. Direction-dependent losses, other stored energy
   in the connected system, and the baseline/drift model's bias are not excluded.
5. Vin gain: C scales with 1/gain^2; `hv_v_gain` 0.9914 (fry) vs 0.9960 (flat) is < 1 %.

**Use as an ageing monitor.** One board agreeing within tolerance does not validate cin-probe as a capacitor
ageing monitor. That needs an independent baseline (LCR) per board and shown stability against efficiency,
calibration and measurement-chain changes.

Next steps: measure flat's C11 and C12 off-line (LCR, board unpowered, each capacitor isolated from the parallel
bank) and inspect their joints and leads; repeat at dusk. That tests the bulk capacitance but would not by itself
locate every in-system bias; a synchronized higher-rate capture of Vin and Iout during a probe would test the
measurement chain.

**[Second dawn run (2026-12-15)](cin-probe-dawn-2026-12-15.md).** At similar low power, flat again gave
about half its nominal bank (0.423–0.449 mF fixed tau), while fry gave 1.366–1.377 mF. An open capacitor
remains one possible explanation for flat.

## Simulation check (2026-12-13)

mppt-sim at origin/main 8a2baf10 (`test/host-stub/mppt-sim.sh` build), scenario `wx-sun-<board>` with
`SIM_PLANT=<board>:c_in=<C>`, `SIM_NOISE=<board>` (the measured noise profile, flat at 1468 Hz), `SIM_P` 6 or 18 W,
`SIM_CIN=60,5,<pass_ms>,6`, telemetry from `SIM_TELE`, fitted with `etc/cin_probe.py fit --csv --start 59 --end 90`
(eta 0.97, fixed tau = 0 and `--fit-tau`). Raw fit lines: `doc/research/cin-probe/sim-2026-12-13/matrix.txt`.

| Board model | plant C_in | fitted C, tau = 0 (4 sims per row: 6/18 W x 1000/2000 ms; tau-fit within 0.8 %) |
|-------------|------------|------------------------------------------------------------------------------|
| fry         | 1.523 mF   | 1.542-1.547 mF (+1.2..+1.6 %)                                               |
| fry         | 0.963 mF   | 0.975-0.979 mF (+1.2..+1.7 %)                                               |
| flat        | 0.963 mF   | 0.971-0.979 mF (+0.8..+1.7 %)                                               |
| flat        | 0.493 mF   | 0.494-0.500 mF (+0.2..+1.4 %)                                               |

The flat 0.963 mF 6 W rows came from probes started at 75 and 90 s: at 60 s the firmware refused the probe in
both runs (`cin-probe refused`), and fitting that window, which holds no probe, returned 1.248 mF flagged
UNRELIABLE (exit 2); `cin_probe.py fit` now refuses a window with fewer than 4 full passes or a Vin swing below 8 % of Vin (the sim tracker's own low-power oscillation, +-1.7 V at ~2.5 s, otherwise fitted as a probe). The swing is the median over the retained passes of each pass's 2-98 % Vin span (5-point smoothed), so one
spike or NaN cannot pass tracker motion; the full-pass filter uses the same span. With it the hardware refits give
flat 07:59 0.412 mF from 5 passes (its first leg no longer kept; table: 0.407, 6 passes) and fry 08:20 1.401 mF
(table: 1.403); the other four are unchanged. Two flat runs at
18 W / 2000 ms also carried the UNRELIABLE flag (cap term < 2 % of P) yet landed within 1.6 % of the plant; numerical
agreement there does not make those fits reliable identifications.

In the sim the method recovers the plant capacitance within +0.2..+1.7 % on both board models, at 6 and 18 W and
both pass lengths. The plant integrates capacitor charge and switching-cycle currents with its own conduction,
switching and diode losses; it does not impose the fitter's eta = 0.97, so recovery is a real check of the
integration and filtering, not an identity. The small positive bias is consistent with an effective plant efficiency
of ~0.98 against the assumed 0.97, not separately measured. The firmware's telemetry chain is exercised as on the
devices (`ripple_filter=both`, 5-sample medians, P = median Iout x median Vout).

What the sim does not reproduce:

- INA226 conversion apertures (332 us flat, 1100 us fry) and inter-channel timing: the sim ADC reads instantaneous
  plant values at the capture rate (fry 512 Hz, flat 1468 Hz). The replayed noise sets only the rate and residuals.
- flat's 60-sample output `*_filt_len`: all sim filter lengths are 20 (those EWMs do not feed telemetry).
- low-power noise: the noise captures were at 4.00 A (flat) and 2.69 A (fry) and are scaled down proportionally.
- dawn: `wx-sun` is steady irradiance; `SIM_P` sets the available MPP power, not the measured output, and flat's model
  keeps a fixed 70 V Voc, so changing light and history are not reproduced.
- ESR, the panel's own capacitance and direction-dependent losses beyond the plant's loss model.

So the sim clears the fit and the firmware's filter chain as modelled, and a flat model with its full bank does not
read low. It adds limited evidence for a real capacitance shortfall on flat (candidate 1): candidates 3-4 remain open
where they depend on what the sim omits. The LCR measurement remains the test.

### Sim gaps closed: flat's filters and INA226 timing (2026-12-14)

Two of the gaps above, closed in mppt-sim and rerun on vup (results are not bit-identical to the Mac runs above):

- `SIM_INA_US=T` reads output current as its mean over [t-2T, t-T] and output voltage over [t-T, t], the INA226's
  continuous shunt-then-bus conversion without averaging (T = 332 us on flat, 1100 us on fry, from their
  `sensor.conf`); the plant steps in 10 us pieces for it. One sequential ADC cannot convert a pair longer than the
  sample period, so T is capped at half the ADC tick: fry's 2 x 1100 us does not fit its measured 512 Hz (1953 us),
  so its windows are 970 us; flat's 2 x 332 us fits its 1468 Hz tick (681 us). The windows are uniform means read
  at once at the tick, without I2C latency or missed conversions.
- flat's output filter lengths: `lv_i_filt_len`, `lv_v_filt_len`, `hv_i_filt_len` = 60 (`hv_v_filt_len` stays 20),
  as logged by flat.

Fixed tau = 0, probe at 75 s, 5 passes, 6 and 18 W x 1000 and 2000 ms per row. Raw lines:
`doc/research/cin-probe/sim-2026-12-14/matrix.txt`.

| Model                     | plant C_in | fitted C (mF) | vs plant      |
|---------------------------|------------|---------------|---------------|
| flat, sim defaults        | 0.963 mF   | 0.975-0.984   | +1.2..+2.2 %  |
| flat, INA 332 us          | 0.963 mF   | 0.975-0.994   | +1.2..+3.2 %  |
| flat, filt_len 60         | 0.963 mF   | 0.972-0.984   | +0.9..+2.2 %  |
| flat, INA 332 us + 60     | 0.963 mF   | 0.976-0.993   | +1.3..+3.1 %  |
| fry, INA 1100 us (970 us) | 1.523 mF   | 1.552-1.567   | +1.9..+2.9 %  |

`--fit-tau` changes C by at most 0.7 %. The fry rows were rerun with the tick cap (uncapped: 1.551-1.564 mF). The 18 W / 2000 ms flat runs carry the UNRELIABLE flag (cap term < 2 % of P).
Known-bad check of the aperture model (run before the tick cap, which leaves flat's 332 us unchanged):
`SIM_INA_US=20000` (output samples lagging ~10-30 ms) gave flat 0.997 mF with fixed tau, +2.2 % over the matched
baseline (0.976 mF), and a fitted tau of 47.6 +- 8.9 ms with C 0.974 mF. The model takes effect; the fitted tau is an
effective P-vs-Vin lag coupled with C, not a measurement of the injected channel delays.

With flat's filters and INA timing in the model, flat with its full bank still reads within +3.1 % of the plant, not
the ~-50 % of the hardware. The tested conversion-window model and flat's filter spans are thereby excluded as
the cause; hardware output-side timing beyond that model (non-rectangular conversion response, I2C read latency,
missed conversions) and an ideal Vin ADC, no ESR and steady sun remain assumptions. That leaves a real capacitance shortfall on flat
(candidate 1) and the effects the sim still omits (dawn dynamics, ESR, the panel's own capacitance,
direction-dependent losses); the LCR measurement of C11/C12 remains the test.

## Tooling issues found

- `etc/cin_probe.py run --mqtt` with no broker argument evaluated `$MQTT_HOST` when building the parser, before
  `etc/mqtt.env` was loaded, so on havan it ran with `mqtt=None` and fell back to the serial default
  `/dev/ttyUSB0` (an Exar USB-serial adapter, not a fugu). No hostname came back, so the lock guard refused and
  nothing but a `hostname` query was written to that port. The runs above passed the broker explicitly. Fixed in
  59c32edb.
- The fit's `reliable` flag only checked cap/P >= 2 %; a synthetic data set with C = -1 mF passed it (review).
  The flag now also requires a positive C (a85301d4).
