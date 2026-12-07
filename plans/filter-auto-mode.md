*this document is an LLM generated placeholder*

# Filter auto mode: learn the noise profile, adapt the sensor filters

Status: plan rev 2, 2026-12-07 (rev 1 reviewed by Codex the same day; its 8 findings are folded in, see
"Review changes"). Owner: fugu-inv-noise session. Nothing here changes a device until step 4.

**2026-12-07 result: stopped after step 2.** Step 1 (fingerprint, diagnostics only) is on main. Step 2
(`doc/research/filter-auto-sim-2026-12-07.md`): on fleet-like noise no in-bound knob beats the fleet config (best
+0.01 pp, seed spread 0.02-0.03 pp; longer spans only lose). The only pass is fry-inv with Vout/Iout span 1.5x
(+0.9/+1.2 pp), and only under the sim's current-scaled noise model (+0.07/+0.10 pp without it); the candidate
fingerprint rule picks the same span for the held-out pv8a-inv and loses 0.5-1.6 pp (var-inv -3.4 pp with limiter
regressions), and nothing in the fingerprint separates the profiles. Notch-vs-both always picks both. Step 3 is not
started; reopen only with field fingerprint data from the step-1 fields that separates helped from hurt profiles, or
a sim noise model validated against the shunt's real inverter ripple.

## Goal

The converter characterises the noise on its own sensors and sets filter knobs that today are fixed in `sensor.conf`,
so that MPPT decisions and the limiters get the least lag that still gives a usable signal-to-noise ratio. Today only
the notch frequency adapts (`notch_adaptive`, 3-block steadiness rule 6e308ae6) and the notch/comb sample rate is
corrected from counted samples (293ec814).

Why: robustness on unknown installations (other inverters, chargers, heaters on the bus). The June fry collapse
(500 W to 130 W, fixed notch missed the tone) is the failure mode a fixed knob causes. The gain on the current fleet is
small: flat loses 0.5-1 % at 450-700 W from its Vout sense noise (12-04..12-07, surface method below); an RC on flat's
Vout sense line is the root fix there. Step 2's gate decides whether steps 3-4 happen at all.

## Signal map (origin/main be15ec2c)

`Sensor::add_sample` (`src/adc/sampling.h:145-175`): raw -> notch -> comb -> `med3` (a median of 5) -> despike (clips
to the median) -> `ewm` (two cascaded EWMA passes, `statmath.h`) -> ANF (diagnostics).

| consumer | reads | where |
|---|---|---|
| Vin OV, Iin OC protection | `last` (raw) | `mppt.cpp:1497,1573` |
| Vout OV protection | `last` (raw) | `mppt.cpp:1532` |
| Iout OC protection | `last` >1.5x, `med3` >1.25x, `ewm` >1.15x | `mppt.cpp:1584-1587` |
| Vin CV, Vout CV, Iin/Iout CC limiters | `med3`; `ewm` while sweeping | `mppt.cpp:150-171` |
| power limiter | `ewm` I x `ewm` V | `mppt.cpp:62,175` |
| P&O / scans | `ewm` I x V; on the Vout side V through a further 20 s EWMA (`kVOutSlowS`) | `mppt.cpp:58-70` |
| tracker decision | per-period average of that power (`_powerBuf.pop()`), dP vs `_lastPower`, thresholds fast 1 W / 1.5 %, slow 0.5 W / 0.15 % | `tracker.h:88-127,57-58` |

Consequences for this plan:

- `med3` is fed after notch/comb, so ripple mode/notch knobs reach the CV/CC limiters and the Iout OC 1.25x trip.
  `last` (raw) is untouched by every knob. The EWM span reaches the power limiter, the sweep-time limiters and the
  Iout OC 1.15x trip.
- EWM settling is two-pole: 99 % at about 6.6 / alpha samples, alpha = 2/(span+1). fry Vout/Iout at 512 sps: span 20
  is 134 ms, span 80 is 523 ms. Flat at ~1470 sps: span 20 is 47 ms.
- `powerSettleMs()` (`mppt.h:424-441`) already follows the active span; the settle suppression in the tracker only
  applies in fast mode and is capped at 1 s.

## Knobs in scope

| knob | conf key | today fry / flat | range auto may use | reaches |
|---|---|---|---|---|
| ripple filter mode | `ripple_filter` | both / both | notch, both (comb only with a steady tone) | med3, ewm |
| notch depth | `notch_depth` | -15 dB | -10..-20 dB | med3, ewm |
| notch Q | `notch_q` | 20 | 10..30 | med3, ewm |
| despike | `despike` | 8 / 8 | 0 or 6..12 | ewm |
| EWM span per channel | `<side>_filt_len` | conf | conf value as minimum, up to the time bound below | ewm |

Never adapted: `last` and the OV/input-OC trips, conversion times (`ina226_conv_time_us`), detector band/threshold,
comb length limits, `kVOutSlowS`, tracker thresholds and frequency.

Bounds:

- EWM span: the 99 % settling time of the Iout/Iin EWM stays <= 250 ms (Iout OC 1.15x and the power limiter), and
  of every channel <= 600 ms (sweep-time limiters, sweep landing). Sim scenario check in step 2 decides the final
  numbers; the bound is in time, converted with the counted fs.
- Ripple knobs: an Iout OC test at 1.25x and 1.15x overcurrent with each candidate filter set (host test, step 3).

## Objective

The tracker compares per-period averages of the power signal against thresholds. A filter setting is good when, at
fixed duty, the period-to-period noise of that averaged power is small against the threshold and against the power
change of one step, and when it adds the least delay.

Metrics (all on the decision signal, period-averaged, per mode):

- `sigma_dP0`: std of dP between consecutive periods at fixed duty (no step).
- crossing rate: fraction of no-step periods whose |dP| crosses the threshold (false decisions).
- direction-error rate on real steps, and recovery time after a reversal.
- for the limiters: overshoot and time over the CV/CC setpoint after a step (sim).

Candidate rule (fitted in step 2, not assumed): the shortest span whose `sigma_dP0` keeps the crossing rate below a
target (e.g. 5 %) in slow mode, bounded as above. Ripple knobs: notch vs both by tone presence and steadiness;
depth/Q by residual tone after the filter.

## Steps

### 1. Noise fingerprint (firmware, read-only, not deployed alone)

Per physical sensor, published in the `sensor` console output and in telemetry (binary symbol protocol,
`sym_line_protocol.h`), each field with a sample count and age, and a `filt_ver` counter that increments on any
filter change so windows that span a change are discarded:

- tone: detector Hz, SNR, steadiness (exist: `rippleDet`, `rippleSnr`, `rippleLastHz_`). Harmonic h2/h1 only where
  2f < fs/2 (not on 512 sps INA226 for f above 128 Hz); else marked n/a.
- residual broadband noise, pre-EWM: running mean of |v - med3| after notch/comb (cheap, one subtract and EWMA per
  sample). The ANF estimate is not used: it is a smoothed-output adjacent-difference statistic that needs calibration.
- spike rate: `despikeTrips` snapshot per window (the counter is cleared by the WARN window today; snapshot before).
- decision noise from the tracker: in slow mode and CV holds, the period-averaged power and dP at unchanged duty
  (duty stationarity checked: duty equal within the window), giving `sigma_dP0` and crossing rate; windows with a
  sweep, scan, calibration, limiter takeover or a `filt_ver` change are invalid.

Findings from the implementation (4af40b48, 6c49ed65):

- Slow P&O never holds the duty: it moves about 1 count per 500 ms period (0.02 x kCtrlSlewLimit 0.025 x pwmMax
  ~4100, about 2 counts/s). "Unchanged duty" is implemented as |dD| <= 2 counts over the period pair; near the MPP the
  power change of 2 counts (~0.04 W at 500 W) is far below the 0.5 W threshold.
- The crossing rate is a proxy: it uses dP between consecutive periods, while the tracker compares against
  `_lastPower`, the power at its last decision, which can lie several periods back.
- CV holds vs "limiter takeover invalid": a sustained limiter while the battery is full or at its voltage cap is its
  own mode (hold); a takeover (mode change) restarts the periods.
- There is one ripple detector, on Vout (`rippleSrc`), not one per sensor; tone fields are global.
- The residual (|v - med5| after notch/comb, `despikeScale`) depends on the upstream filters: the notch alone lowers it
  ~4.5 % on white noise at 512 sps. A filter change therefore moves the fingerprint (feedback risk below).
- `filt_ver` also bumps at every calibration (each sweep) and every notch steer, so windows spanning one are dropped.

RT budget: measure loop time max and tail (`rt-stats`, `rtprof`) on the bench before/after; anything that is not
per-sample arithmetic runs on core 0 from snapshots.

Acceptance: host test for the statistics (known tone, known noise, spike injection, a window across a filter change
is invalid); bench device shows the fields; RT max/p99 unchanged within noise; heap within 1 KB;
`etc/rt_callgraph.py check` clean; image size checked. Ships with the next fleet OTA that is due anyway.

### 2. Offline optimum (mppt-sim, no device)

Sim changes first:

- a total-energy metric: harvested / available energy over the whole run, including OFF/SWEEP/SCAN/LIMIT and wrong
  peak (the TRACKER line's loss excludes these, `mppt-sim.cpp:1622-1625,1706-1714`), plus mode durations, trips and
  limiter overshoot;
- knob overrides for the grid (ripple mode, depth, Q, despike, per-channel span), if not already settable.

Grid against the noise profiles (`SIM_NOISE=fry|flat|fry-inv|var-inv|china-inv|pv8a-inv|heater-inv|fry-wander|
flat-wander`, bus ripple with `SIM_RIPPLE_DRIFT`), several `SIM_NOISE_OFS` seeds, scenarios wx-sun-fry/flat at
several power levels plus cv-hold-*, wx-cloud-cv*, wx-ovl-*. Hold out one profile family to test the rule. On
pgx93 or vup through `offload --tag fugu-filterauto-*`, one host per comparison.

Output: per profile the best knob set and its total-energy gain over the fleet config, the seed-to-seed spread, the
limiter/protection deltas, and whether the step-1 fingerprint rule recovers most of the gain on the held-out profile.

Gate: continue to step 3 only if some profile gains >= 0.3 pp total energy beyond 2x the seed spread with no limiter
or trip regression, or a limiter metric improves materially. Otherwise stop and report; step 1 stays as diagnostics.

### 3. Online auto (firmware)

`sensor.conf::filter_auto` (0 default). When 1, a slow controller on core 0 (decisions every few minutes):

- decides only on valid fingerprint windows (enough samples, age, `filt_ver` matches, MPPT mode, no
  sweep/scan/calibration/limiter); unevaluable keeps the current settings.
- at most one knob change per decision, bounded, with hysteresis; every change logged (`sampling: auto ...`) and
  counted in telemetry; active vs configured values shown by `sensor`.
- fallback policy: evidence missing or expired for N windows -> hold current; observed degradation after a change
  (crossing rate or trips up versus the window before) -> revert that change and block it for hours; `filter_auto 0`
  or a failed check -> return to conf values at once.
- runtime mode switching: the comb is allocated at configure time only (`sampling.h:70,219-223`), so allocate it at
  startup when `filter_auto=1`, gate it with mode flags, seed the new stage's state from the current value, and apply
  through an RT-owned request/ack that re-checks eligibility (`fits()`) at apply time, staggered like
  `notchRetunePos_`. EWM span through `EWM::updateSpan()`, which keeps the state.
- plumbing: `website/docs/reference/config/sensor.md`, `internals/signal-filters.md`, conf-editor `META`,
  `FILE_KEYS`, `TYPE_KEYS` and default tables, console docs.

Acceptance: host tests (unevaluable input, monotonicity, hysteresis, bounds, fallback/revert, Iout OC trip at 1.25x
and 1.15x with every reachable filter set, known-bad: a profile where the fixed config fails and auto recovers);
mppt-sim A/B on the step-2 grid with no scenario worse than the fleet config beyond 2x seed spread; RT/heap/callgraph
as in step 1.

### 4. Field test

After step 3 is on main and a fleet OTA is due anyway (not during charge-termination work): `filter_auto=1` on flat
for 3 sunny days, fry as control, then swap. Metric: tracking ratio at 250-450 and 450-700 W (surface method), energy,
limiter events, protection trips, fingerprint and auto decisions. Revert: `set-config sensor.conf filter_auto 0` +
`restart`.

## Measurement method (tracking ratio)

Surface power at the 10 s operating Vin divided by the surface maximum, MPPT mode only, sweep gap <= 45 min, sweeps
smoothed with a 2 V moving median (the unsmoothed max of flat's noisy sweeps overstates the loss by about 1 pp);
power-weighted per band. Script: /tmp/trk/track_sm.py, moved into `etc/` in step 2.

## Risks

- Feedback: filter changes alter the fingerprint. Pre-EWM statistics where possible, `filt_ver` windowing, slow
  cadence, hysteresis, revert on degradation.
- A longer span hides real power changes (clouds): time bounds, sweep/scan triggers checked in sim.
- RT cost on core 1: measured max and tail, not mean.
- Small fleet gain: the gate in step 2 decides.

## Review changes (rev 1 -> rev 2)

1. Protection is not wholly untouched: Iout OC reads med3 and EWM; added the signal map, bounds and OC tests.
2. Objective moved from filtered-power sigma vs E|dP| to the tracker's period-averaged decision signal (crossings,
   direction errors, recovery).
3. Limiter timing corrected: two-pole EWM, span 20 at 512 sps settles in 134 ms (not 40 ms); bounds in time per
   consumer.
4. Sim metric: total energy including non-TRACKER modes, seeds, held-out profile, precise gate.
5. Fingerprint: duty stationarity, `filt_ver` windows, no causal E|dP| claim.
6. ANF dropped (needs calibration); harmonic bin only below Nyquist; RT max/tail measured.
7. Runtime mode switch protocol: preallocated comb, flags, seeding, RT request/ack.
8. Fallback policy defined.
