---
title: Protection
sidebar_position: 6
---

# Protection

*Configuration: [`limits.conf`](../reference/config/limits.md), [`charger.conf`](../reference/config/charger.md), [`sensor.conf`](../reference/config/sensor.md), [`board.conf`](../reference/config/board.md)*

Protection stops the converter when a measurement leaves its safe range. It runs in the real-time loop on core 1
before the [control loop](control-loop.md) step, and it is separate from the PD limiters: a limiter reduces duty to
hold a value at its limit, while a protection trip turns the half-bridge off.

## Check scheduling

The real-time loop calls two functions on every new sample while the converter is switching, in MPPT, PSU and
manual PWM modes. The control step that follows runs only on a new Vout sample:

- `mppt.protect()` checks the fast electrical faults on the latest sample.
- `mppt.protectLf()` checks supply voltage, battery detection, temperature and the wire-fault latch.

Both run on the same sample, so `protectLf()` also runs after `protect()` has tripped. Both are skipped while the
converter is off or while the sensors calibrate; calibration holds the converter off. While it is off, the
[start conditions](#start-conditions) decide whether it may start again.

Watchdogs in `src/main.cpp` (`loopRT`) and `src/lf_tasks.cpp` sit outside these functions and cover the sampler and the loop:
[ADC stall](#adc-and-loop-watchdogs), missing samples, loop latency and an output stuck near zero.

## Trip and backoff

Most trips call `shutdownDcdc(who, seconds)`, which:

1. Releases the LV power-good output and opens the backflow switch.
2. Disables the converter (both gates off).
3. With a backoff above 0: ends a running sweep, arms the backoff timer and logs `backoff <n>s [<who>]`.

The log line appears only when the backoff is newly armed or made longer, and carries ` mid-sweep` when a sweep was
running. A repeated trip extends a running backoff only if it asks for a longer one.

A failed check also makes the loop call `stopAndBackoff(4)`:

- It holds the next start for at least 4 s (100 ms in PSU mode). This timer is not reported as a start-block reason.
- If the converter is still on or a sweep is running, it calls `shutdownDcdc` with a 4 s backoff, logged as
  `backoff 4s [stopAndBackoff]`.

The converter restarts once both timers have expired and the [start conditions](#start-conditions) pass, so a 5 s or
30 s trip restarts after 5 s or 30 s. In MPPT mode the restart is a new sweep. It waits while a fresh BMS report says
the battery is full ([Start while full](charger.md#start-while-full)) or the charger holds the converter off on stale
cell data ([Stale near full](bms-feeds.md#stale-near-full)), and up to 12 s for the first BMS report when a BMS source is
configured.

A sweep that finds no usable power ends with `backoff 30s [sweep-no-mpp]`, logged at info level. It uses the same
mechanism but is not a fault. Each further sweep without usable power doubles the backoff (30, 60, 120, 240 s, then
300 s); a sweep that finds an MPP resets it to 30 s.

Two events end this backoff early:

- A battery that comes back ends it and resets it to 30 s: the output voltage was outside the battery range (below
  2.5 V per cell or above 1.03 × `vout_max`) and has been back inside it for 1 to 2 s. A battery connected all along, as
  at dawn, never leaves that range.
- After a sweep the Vout cap ended, the cap rising above Vout ends the backoff and starts a sweep at once; see
  [Vout cap re-sweep](global-sweep.md#vout-cap-re-sweep).

### PSU mode

In [PSU mode](../guide/operating-modes.md#psu-constant-voltage), including the
[PV emulator](../guide/operating-modes.md#pv-emulator), output over-voltage (`Vout-OV`) and supply under-voltage (`supply-UV`) trips retry
fast, because a load step can cause them:

| Trips within 60 s of the first trip in a window | Backoff |
|---|---|
| 1–4 | 100 ms |
| 5–8 | The trip's normal backoff |
| More than 8 | 30 s, and the converter stays latched off (`psu-latch`) |

Re-issuing `psu <V>` or `pv <isc> <voc>`, or leaving PSU mode, clears the latch and the trip count.

Trips with their own backoff, such as `Vin-OV`, `Iout-OC`, `temp`, `temp-stale` or `wire-trip`, keep it in PSU mode.
Stops without one (loop latency, calibration failure) may retry after 100 ms in PSU mode, once their start condition
clears.

## Trip reference

The table lists the checks in the order `protect()` and `protectLf()` evaluate them. Thresholds use the
[`limits.conf`](../reference/config/limits.md) values in their converter roles (Vin max, Vout max, Iin max, Iout max);
the side keys `hv_max`, `lv_max`, `hv_i_max` and `lv_i_max` map to these roles through `converter.conf::topo`.

| `who` tag | Condition | Backoff |
|---|---|---|
| `hw-OV` | INA226 bus over-voltage alert, or the alert could not be armed, see [Hardware over-voltage alert](#hardware-over-voltage-alert) | 5 s |
| `psu-setpoint-infeasible` | PSU setpoint no longer reachable: a boost setpoint below Vin, or a setpoint above the OV limit | 30 s, latched |
| `Vin-OV` | Vin sample > Vin max | 5 s |
| `BMS-cutoff` | The signature of a BMS opening its switch: Iout median below 25 % of its average (average > max(1 A, 5 % of Iout max)), Vout median more than 2 % of `Vbat_max` above its average, and Vin median above its average. Buck, battery voltage known, not PSU mode | 30 s |
| `Vout-OV` | Vout sample > the [OV threshold](#output-over-voltage-threshold) | 5 s |
| `Iin-OC` | Iin sample > 1.3 × Iin max | 5 s |
| `Iout-OC` | Iout sample > 1.5 × Iout max, median > 1.25 × Iout max, or average > 1.15 × Iout max | 30 s |
| `revI-highAvg` | The last two samples of the physical current sensor below −1 A while the average Iout is above 10 A. Not in forced PWM or during `selftest bflow` | 5 s |
| `revI-ewm` | Average current of the physical current sensor below −1 A | 5 s |
| `Vout>Vin-avg` | Buck: average Vout > 1.25 × (average Vin + 1 V) | 5 s |
| `Vout>2Vin` | Buck: Vout sample > 2 × (Vin + 0.5 V) | 5 s |
| `short` | Average Iout > `iout_short` while average Vout < 1 V | 30 s |
| `highI-bflowOpen` | Boards with a backflow switch: more than 6 A while the backflow switch is open or the duty cycle is below 10 % | 5 s |
| `highD-bflowOpen` | Boards with a backflow switch: duty cycle above 33 % with the backflow switch open, unless the DCM current estimate stays below 1 A. A buck sweep that reaches this point at near-zero current ends the sweep instead | 5 s |
| `highI-noSyncRect` | More than 6 A with synchronous rectification off | 5 s |
| `minpulse-M` | Buck in DCM: Vout/Vin above the low-side minimum-pulse stop ratio, or a current below −0.05 A with Vout/Vin above the start ratio, for 4 fresh Vout samples (at once if DCM is entered above the stop ratio). See [LS minimum pulse](ls-min-pulse.md) | 5 s |
| `Vr-sensor-fail` | Duty cycle well above what Vout and Iout imply while the current stays below 1 % of Iout max: a sensor or half-bridge fault. `reverse_current_paranoia` only; not in PSU mode while Vout is between half the setpoint and the setpoint | 5 s |
| `boost-no-input` | Boost: duty above 25 % of its maximum, the current below 1 % of Iout max and Vout more than 2 V below Vin, for 1 s. A conducting input passes Vin through to Vout, so the input path is open (a backflow switch that does not turn on). `Vr-sensor-fail` cannot see this case | 10 s |
| `supply-UV` | Board supply, max(Vin, Vout) − 0.3 V, below 9 V. Skipped in manual PWM | 5 s |
| `bat-detect` | `charger.conf::vout_max=auto` and no pack detected yet ([Pack detection](../reference/config/charger.md#pack-detection)), in every mode | 5 s |
| — | Not PSU mode, no battery voltage known (`charger.conf::vout_max`, `vset` or an earlier detection), and none can be detected from Vout. Starts a new sensor calibration. No `backoff` line outside a sweep; during a sweep the sweep ends with `backoff 4s [stopAndBackoff] mid-sweep` | 4 s |
| `temp-stale` | A fitted NTC or MCU temperature sensor is open, shorted or silent: 3 readings in a row outside −40…150 °C (about 9 s), or no valid reading for 90 s. A shorted NTC trips `temp` instead if the ADC saturates below the supply rail. An unfitted NTC never trips | 5 s, then until a valid reading |
| `temp` | NTC or MCU temperature > `temp_max`, logged as `Temp … > …°C, shutdown` | 5 s |
| `wire-trip` | Wire-fault guard tripped (`wire_protect = 2` only), see [Output wire-fault protection](../reference/config/limits.md#output-wire-fault-protection) | until `wire-reset` or reboot |

Fan control runs with the low-frequency temperature reads, including in manual PWM and while the converter
is stopped. It uses the hotter fresh NTC or MCU reading. If only one sensor has a valid reading, that
reading controls cooling; if neither does, the fan keeps its previous output. The `temp-stale` stop
and start block still apply to a fitted sensor without a valid reading.

The power limit treats an absent NTC differently from a failed fitted NTC. An absent NTC uses the MCU
temperature for derating. A fitted NTC without a valid reading keeps the 25 % power cap, even when
the MCU reading can control the fan. This cap is a fallback; it does not bypass the stale-temperature stop.

### Other stops

These stops come from outside `protect()` and `protectLf()`:

| `who` tag | Condition | Backoff |
|---|---|---|
| `ctrl-nan` | A PD controller output is not finite while the converter switches above 1 % duty | 5 s |
| `stale-full` | The converter runs or sweeps while the charger holds it off on stale BMS cell data near full, see [Stale near full](bms-feeds.md#stale-near-full). Not in PSU mode or manual PWM | 4 s |
| `term-restored` | The converter runs or sweeps when a termination latch kept across a software reset returns with fresh cell data, unless the charger joined a discharging pack, see [Termination after a reboot](recharge-release.md#termination-after-a-reboot). Not in PSU mode or manual PWM | 4 s |
| `calib` | Sensor calibration is running. No `backoff` line | none |
| `stop` | A switch to manual PWM at duty 0 that stops at once, without a ramp: `ota <url>`, coil measurement, backflow switch test. No `backoff` line | none |
| `stopAndBackoff` | An OTA push over BLE stops the converter before it halts the sampler | 5 s, start held 10 s |
| `calib-fail` | Sensor calibration fails. The converter is already off, so a `backoff` line appears only when a sweep was calibrating: the sweep ends with `backoff 4s [calib-fail] mid-sweep` | Start held 4 s (100 ms in PSU mode) |

Two latches act outside the checks as well. Neither logs a `backoff` line, and both hold until `selftest clear`:

- `hs-short`: the [high-side short check](hs-short-check.md) runs on every sample of an idle buck and turns all
  gates off itself, logged as `HS short (…): …`.
- `bf-fail`: a failed [backflow switch test](backflow-test.md) refuses every start; it does not turn the gates off
  itself.

### Sub-trip reverse current

Some reverse-current conditions reduce rectification instead of tripping:

- Two output-current samples below −1 A with a low average: open the backflow switch and set the low-side FET to its
  minimum pulse.
- A buck with `reverse_current_paranoia` and a filtered current below −0.05 A: the same, to prevent the low side from
  boosting energy back into the input.

The converter keeps switching in both cases.

While `selftest bflow` runs, both reductions and the `highD-bflowOpen` and `revI-highAvg` checks are suspended,
because the test drives reverse current on purpose. The test stops the converter itself when a sample falls below its
trip threshold, −0.3 A with the backflow switch off or −0.5 A with it on. All other trips stay active, including
`revI-ewm` and `highI-bflowOpen`. See [Backflow switch test](backflow-test.md).

### High-side short check

A buck that has been off for at least 0.5 s, on a board with `board.conf::bflow_bat=1`, checks every sample for a
shorted high-side FET: forward output current above a threshold while it is off, or (outside PSU mode) Vout above
the [OV threshold](#output-over-voltage-threshold) with Vin in a window around it. Suspect samples hold the start.
After 3 s (current) or 60 s (voltage only) the fault latches `hs-short`, which refuses every start until
`selftest clear`, also after a reboot (dropped if the board now runs as a boost). An optional low-side clamp
(`board.conf::hs_clamp`) routes the input current through the low-side FET at night instead of into the battery.
[High-side short check](hs-short-check.md) describes the criteria, the latch and the clamp.

### Backflow switch test

`selftest bflow` checks a battery-side backflow switch in two phases, one with the switch off (it must block reverse
current) and one with it on (it must conduct it). A toggle variant runs instead when the output current sensor cannot
read reverse current, or on request without a battery. Boards with `board.conf::bflow_bat=1` run the test on their
own once a day when the operating point allows. A failed phase latches `bf-fail`, which refuses every start until
`selftest clear`. [Backflow switch test](backflow-test.md) describes the phases, the variant and the daily run.

### Output over-voltage threshold

The `Vout-OV` threshold depends on the mode, in this order:

1. An explicit limit from the console command `ovset`: min(`ovset`, Vout max).
2. PSU mode: setpoint × 1.03 (× 1.5 without `reverse_current_paranoia`), capped at Vout max. The PV emulator uses its
   open-circuit voltage instead of the setpoint. After the setpoint is lowered, the old setpoint stays the base until
   Vout falls inside the new band. While the setpoint ramps up (`psu_slew_up`), the base is the commanded setpoint.
3. A known battery voltage: `Vbat_max` × 1.03 (× 1.5 without `reverse_current_paranoia`), capped at
   Vout max.
4. Otherwise Vout max.

If `Vout-OV` trips keep recurring with no clean protection pass for more than 20 s (not PSU mode), the firmware
reacts by where `Vbat_max` came from:

- Detected (`charger.conf vout_max=auto`): it clears the pack, requests a sensor calibration and detects the pack
  again. A `vset` on that pack counts as a numeric value until the next pack is detected.
- A numeric `charger.conf vout_max`, or the console command `vset`: it keeps `Vbat_max` and logs an error.

### Hardware over-voltage alert

With `sensor.conf::ina226_ov` set, the INA226 compares its bus voltage against that limit in hardware and raises its
ALERT pin. With the MCPWM gate driver, the ALERT interrupt forces the gates off immediately, without waiting for the
real-time loop. The loop then trips with `hw-OV`. An alert that arrives while the converter is off is discarded, so it
cannot block the next start. While the [low-side clamp](hs-short-check.md#low-side-clamp) is pending, ramping or held, the alert is kept
instead and releases the clamp, turning all gates off.

The loop also trips `hw-OV` when the alert cannot be armed, a poll of the INA226 fails or the chip has lost its alert
configuration, for example after an I2C error or a chip reset. The gates are then forced off at once, as for a real
alert, and the driver retries the arm once per conversion pair until it succeeds. Until then every start is refused
(`START blocked: ov-unarmed`). Without the MCPWM gate driver the firmware warns at boot that the alert cannot force
the gates off. See [`sensor.conf`](../reference/config/sensor.md).

### Overshoot on battery disconnect

When a BMS opens the battery path while the buck delivers current, the coil current has nowhere to go but the output
capacitor. Stopping the switches does not stop it: the low-side body diode keeps the coil discharging into the output.
The output therefore rises to about

$$
V_\text{pk} \approx V_0 + I \sqrt{L / C_\text{out}}
$$

with $V_0$ the battery voltage and $I$ the output current at the moment the battery opens. Over-voltage trips, in
software or hardware, cannot keep the output below this value.

Peaks from the host simulator for an 8S LFP pack (`Vbat_max` 29 V) charged at 28 A from 64 V, with nothing else on the output:

| L | C<sub>out</sub> | Vout sampled at 200 Hz | Vout sampled at 5 kHz |
|---|---|---|---|
| 30 µH | 470 µF | 38.0 V | 35.5 V |
| 30 µH | 560 µF | 37.3 V | 34.9 V |
| 100 µH | 470 µF | 41.4 V | 41.4 V |

The coil energy sets the peak: a faster trip lowers it by at most a few volts, and only for small coils. Absorbing that
energy ($\tfrac{1}{2} L I^2$, about 12 mJ at 30 µH and 28 A) or adding output capacitance lowers it further. A fast trip
still limits the damage, because a high side that keeps switching with the low side off drives Vout on towards Vin.

A measurement with the battery at 28.5 V showed 36 V at the output for
400 ms. Loads on the charger side of the BMS reduce the peak, but they are also exposed to it.

## ADC and loop watchdogs

The ADC stall, ADC reset, no-sample and calibration checks run in the real-time loop. The loop-latency and stuck-output
watchdogs run in the low-frequency loop on core 0.

| Watchdog | Condition | Action |
|---|---|---|
| ADC stall | The ADC reports an error; no fresh sample for 200 ms outside calibration; no sample at all 20 s after the sampler started, outside calibration; or a calibration without progress: no sample of a sensor still calibrating for 20 sample periods (at least 1 s), or a calibration running longer than twice its expected time (from the slowest sensor's sample rate, 10 s to 120 s; a halt of the sampler does not count) | Disable the converter, then reset the ADC peripherals: at most every 300 ms, or every 5 s while no sample has arrived yet and the ADC reports no error. A stuck calibration is also started again. A transient stall ends there, without a backoff. After 800 ms of stall, if no backoff runs: hold the start for 16 s (`stopAndBackoff(16)`), renewed while the stall lasts. After 60 s of stall: restart the system. A restarted calibration keeps the stall time running |
| ADC reset | A requested ADC reset | Stop during the reset; restart 6 s after it (30 s if the reset failed) |
| No sample | No sample at all 20 s after the sampler started | Disable the converter, switching or not, and log `Never got a sample! Please check ADC` at most every 5 s. The loop keeps running at the sample rate, so a slow calibration can still finish. The ADC stall watchdog resets the ADC and restarts the system |
| [Loop latency](../development/debugging/real-time-latency.md) | While switching: Vout sample rate below half its nominal rate for 3 consecutive 3 s windows. Always on, unless Vout is a virtual sensor | Stop with a 4 s backoff (100 ms in PSU mode) |
| Calibration failure | Sensor calibration fails | `stopAndBackoff(4, "calib-fail")`: hold the start for 4 s (100 ms in PSU mode). During a sweep, end the sweep and log `backoff 4s [calib-fail] mid-sweep`. A failed idle re-zero ([MPPT tracker](mppt-tracker.md)) keeps the old zeros without a hold |
| Stuck output | Average Iout within ±0.3 A despite input headroom (buck: average Vin more than 8 V above average Vout; boost: more than 2 V above Vin min), outside manual PWM, a no-MPP backoff and a pending pack detection (`vout_max=auto`). In PSU mode Vout must also be more than 2 V below the setpoint and the output not latched off; otherwise the charger must not be holding the charge (for example terminated, in a CV hold, too cold or held off on stale cell data) or capping bulk on a [late cell frame](bms-feeds.md#late-cell-frames) | After 30 s, not in PSU mode: release the CV-floor latch, which also clears the backoff. After 2 h: restart the system |

The latency watchdog ignores manual PWM, the first 2 s after a calibration, and the first samples after boot. A single
slow window logs a warning without stopping the converter.

## Start conditions

While the converter is off, `startBlockReason()` must return no reason before the loop starts it. In MPPT mode the
low-frequency status line logs the blocking reason as `START blocked: <reason>`, when it changes and at most every 30 s
otherwise. `temp-stale` is not logged before the first input-voltage sample, when every sensor is still empty.

The temperature and supply checks use a margin above their trip level, so the converter does not restart right at the
threshold.

The table lists the reasons in the order they are checked. The last column shows which reasons also hold off manual PWM
and which of those stop it while it runs:

| Reason | Blocks the start while | Manual PWM |
|---|---|---|
| `psu-latch` | PSU mode latched off after repeated trips |  |
| `restart` | A system restart is under way | held |
| `hs-short` | The [high-side short check](hs-short-check.md) latched | held, stops it |
| `hs-check` | The high-side short check has not yet seen a clean sample after 0.5 s off, or a sample is suspect | held |
| `bf-fail` | The [backflow switch test](backflow-test.md) failed | held |
| `conf-save` | A rectifier-calibration result or a `pwr pwm` setting is being saved | held |
| `psu-boost-setpoint` | PSU mode, boost: the setpoint is below Vin |  |
| `psu-ov-conflict` | PSU mode: the setpoint conflicts with the OV limit |  |
| `bat-detect` | `charger.conf::vout_max=auto` has not detected the pack yet, see [Pack detection](../reference/config/charger.md#pack-detection) | held, stops it |
| `backoff` | The backoff timer is running | held, stops it |
| `wire-trip` | The wire-fault guard is tripped | held, stops it |
| `temp-stale` | A fitted NTC or MCU temperature sensor has given 3 invalid readings in a row (outside −40…150 °C), no valid reading for 90 s, or none since boot | held, stops it |
| `temp` | NTC or MCU temperature > `temp_max` − 3 °C, or no MCU temperature | held |
| `Vin-Vout` | Not in PSU mode: a buck needs the lower of average and median Vin > average Vout + 1 V, a boost needs average Vin < average Vout + 1 V |  |
| `minpulse-M` | A buck start at the current Vout (or the PSU setpoint, if higher) would run the low-side minimum pulse above its start ratio | held |
| `Vout-still-OV` | PSU mode: Vout is still above 98 % of the OV threshold |  |
| `supply-UV` | Board supply below 9.5 V |  |
| `calibrating` | Sensor calibration is running | held, stops it |
| `filters-empty` | A Vin, Vout, Iin or Iout filter has not refilled after a calibration or ADC reset |  |
| `idle profile` | The idle power profile holds the converter off; the loop asks it to leave | held |

## Configuration

| Setting | Effect |
|---|---|
| [`limits.conf`](../reference/config/limits.md) | Voltage, current and temperature limits, short-circuit current, `reverse_current_paranoia`, wire-fault guard |
| [`charger.conf`](../reference/config/charger.md)`::vout_max` | Battery voltage that sets the output OV threshold |
| [`sensor.conf`](../reference/config/sensor.md)`::ina226_ov` | INA226 hardware over-voltage alert |
| [`board.conf`](../reference/config/board.md)`::bflow_enable_pin` | GPIO that controls the backflow switch |
| [`board.conf`](../reference/config/board.md)`::bflow_bat`, `hs_clamp` | Idle high-side short check and backflow switch test; low-side clamp |
| `ovset` (console) | Explicit output OV limit, RAM only |
