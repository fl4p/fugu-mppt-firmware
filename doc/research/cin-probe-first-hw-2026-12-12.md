*this document is an LLM generated placeholder*

# cin-probe: first hardware runs (fry, flat), 2026-12-12 dawn

Firmware `cin-probe` (commit 9db60314) ramps Vin both ways from free MPPT tracking in the RT loop;
`etc/cin_probe.py fit` fits the input capacitance from the 20 ms `mppt` telemetry (Ui, P, pwm_duty) in InfluxDB.
Both devices ran `fry-brk1-1660-ge141e5b9` (contains 9db60314; `bootinfo` 07:00 UTC, rollback=VALID).
Runs were driven from havan over MQTT under `lock.sh fry|flat`; only `cin-probe` was sent (plus read-only
`hostname`, `bootinfo`, `get-config sensor.conf`).

Run records, plots (`<stem>.png` fixed tau = 0, `<stem>-tau.png` with `--fit-tau`): `doc/research/cin-probe/`.

## Runs

eta = 0.97, 8 Vin bins, drift term on. "cap/P" = median cap term over P; the fit flags < 2 % UNRELIABLE.

| run (UTC)          | dev  | cmd                | P [W] | Vin swing [V]  | slope [V/s] | end line                          | C (tau=0) [mF] | cap/P | C (fit tau) [mF] | tau [ms]     | reliable |
|--------------------|------|--------------------|-------|----------------|-------------|-----------------------------------|----------------|-------|------------------|--------------|----------|
| 07:45:43           | flat | cin-probe 5 1000   | 5.0-5.5 | 47.4..59.6   | 12.5        | `cin: done, last pass 976 ms`     | 0.431 +- 0.012 | 7.3 % | 0.410 +- 0.016   | -12.4 +- 6.6 | yes      |
| 07:46:24           | flat | cin-probe 5 2000   | 5.6-6.0 | 48.3..59.8   | 5.8         | `cin: done, last pass 1979 ms`    | 0.489 +- 0.030 | 3.2 % | 0.450 +- 0.036   | -19.4 +- 10.6| yes      |
| 07:59:15           | flat | cin-probe 5 1000   | 17.5-18.9 | 54.7..65.7 | 11.2        | `cin: done, last pass 998 ms`     | 0.407 +- 0.014 | 1.8 % | 0.441 +- 0.053   | -9.9 +- 14.4 | **no**   |
| 07:51:07           | fry  | cin-probe 5 1000   | 4.6-6.9 | 47.5..60.5   | 14          | `cin: done, last pass 915 ms`     | 1.368 +- 0.009 | 38 %  | 1.367 +- 0.034   | 0.7 +- 17.2  | yes      |
| 07:51:38           | fry  | cin-probe 5 2000   | 5.2-6.3 | 50.7..64.8   | 7.1         | `cin: done, last pass 1969 ms`    | 1.373 +- 0.009 | 20 %  | 1.363 +- 0.008   | 18.1 +- 4.8  | yes      |
| 08:20:07           | fry  | cin-probe 5 1000   | 15.7-18.5 | 54.3..69.2 | 15.5        | `cin: done, last pass 1007 ms`    | 1.403 +- 0.009 | 11 %  | 1.396 +- 0.010   | 4.2 +- 3.8   | yes      |

Vin swing = firmware turn points; slope = typical |dV/dt| of passes 1-4; P = range of per-pass means
(down passes read higher). The 08:20 fry run's first pass was 0.75 s (the first leg runs from the start Vin).
The flat 07:59 run had 6 passes (the window started mid-ramp, DUDUDU).

Summary: fry 1.37-1.40 mF over three runs, two slopes and 6-18 W; flat 0.41-0.49 mF over three runs (two reliable).

## Probe behaviour

- All six runs were accepted on the first try (no limiter/sweep/scan refusal) and ended themselves with `cin: done`.
- Each run logged a start line (`cin: probe 5 passes of N ms, Vin a..b V from c V, duty d`) and five `cin: turn`
  lines. The swing was symmetric around the start Vin (about +-12 % of Vin). The first leg ran at the initial
  -378 counts/s and the slope then adapted to the requested pass time (passes 2-5 within 13 % of `pass_ms`, most
  within 5 %).
- All runs were in DCM (status line `DCM(H|L|Lm)`), at 5-19 W.
- Return to tracking: mean P / Ui 10-40 s after the end vs the 30 s before:

  | run          | before P / Ui / duty | after P / Ui / duty |
  |--------------|----------------------|---------------------|
  | flat 07:45   | 5.5 W / 53.0 V / 449 | 6.0 W / 54.5 V / 458 |
  | flat 07:46   | 6.0 / 54.5 / 453     | 6.6 / 54.7 / 482     |
  | flat 07:59   | 18.5 / 61.9 / 708    | 19.4 / 61.6 / 758    |
  | fry 07:51:07 | 6.0 / 54.7 / 621     | 6.2 / 58.9 / 577     |
  | fry 07:51:38 | 6.2 / 57.8 / 598     | 6.7 / 57.6 / 610     |
  | fry 08:20    | 18.1 / 61.9 / 885    | 18.4 / 65.1 / 850    |

  Power after each run was at or above the level before (rising morning irradiance). fry settled at a 3-4 V
  higher Vin after two runs; on this flat-topped low-light curve that costs nothing visible in P.
- Console log 07:00-08:30 for both devices: no ADC stall, "Never got a sample", ina22x timeout, loop latency
  shutdown, panic or reset. The only backoff lines are the pre-dawn `backoff 300s [sweep-no-mpp]` at 07:34,
  before any run.
- The status line printed with the `cin-probe` reply read `st=SWEEP,1`; the same label shows on flat after the 07:42
  sweep had landed, so it is the tracking-mode label, not an active sweep.

## Fit observations

- Both devices: the cap term scales with the slope as a capacitance should. fry's cap/P halved (38 % -> 20 %)
  when the pass time doubled, with C unchanged (1.368 vs 1.373 mF). flat: 7.3 % -> 3.2 % at the same power, C
  0.43 vs 0.49 mF.
- tau is not determined on flat (-10..-19 ms, i.e. P ahead of Vin, all within 2 sigma of 0) and is 0-18 ms on
  fry; C moves by at most 8 % when tau is fitted.
- fry's P-vs-Vin plot is a clean loop (up and down passes ~4 W apart at 52 V and ~14 V/s; 2 * eta * C * V *
  |dV/dt| = 1.9 W per side for 1.37 mF). flat's loop at the same slope is ~1 W wide and noisier
  (rms residual ~0.08 W on both).
- flat 07:59 at 18 W: cap term 1.8 % of P, flagged UNRELIABLE, but its C (0.41 mF) agrees with the two reliable
  flat runs.

## Comparison with the as-built input capacitance

The prior estimate was ~0.94 mF (2 x 470 uF). The as-built records (`~/dev/pv/ee/dcdc-tools/boards/fry.yaml`,
`flat.yaml`, `*.netlist.md`) are not on havan, so the as-built capacitor values could not be checked here; this
comparison is open.

Against the 0.94 mF prior: fry reads +46 % (1.37 mF), flat -54 % (0.45 mF). The two boards are recorded as the same
Fugu2 revision, so a 3x difference is not explained by the nominal design. Candidate explanations, none tested:

1. Different as-built input capacitors (part, count, or a failed/aged electrolytic on flat).
2. P calibration. The fit returns eta*C from the output power (`P` = INA226 Iout x Vout on both). C scales 1:1 with
   P's scale. flat's `ina226_resistor` is 1.0 mOhm (recorded shunt deviation, effective ~1 mOhm by BMS cross-check), fry's
   0.5 mOhm. A 2x P error on flat would put it at ~0.9 mF, but that would also halve flat's reported energy, which
   the BMS cross-check argues against.
3. Measurement chain differences in what the 20 ms telemetry sees: flat samples at 1474 sps with
   `ina226_conv_time_us=332` and `*_filt_len=60`; fry at 512 sps with the default `ina226_conv_time_us` (1100) and
   `filt_len=20`. The tool's docstring notes the telemetry only sees the cap's energy when Vin settles slower than
   20 ms; this was not checked per device.
4. Vin gain: C scales with 1/gain^2; `hv_v_gain` is 0.9914 (fry) / 0.9960 (flat), < 2 % effect.

Next steps: read the board records on the Mac for the as-built Cin of each board; repeat at dusk; an
independent Cin measurement on one board (LCR on the bulk caps with the board off) would settle which reading is
biased.

## Tooling issue found

`etc/cin_probe.py run --mqtt` with no broker argument evaluated `$MQTT_HOST` when building the parser, before
`etc/mqtt.env` was loaded, so on havan it ran with `mqtt=None` and fell back to the serial default `/dev/ttyUSB0`
(an Exar USB-serial adapter, not a fugu). No hostname came back, so the lock guard refused and nothing but a
`hostname` query was written to that port. The runs above passed the broker explicitly. Fixed in a separate commit.
