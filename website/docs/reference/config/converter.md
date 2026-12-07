---
title: converter.conf
sidebar_position: 5
---

# converter.conf

`converter.conf` sets the converter topology and operating mode, the forced-PWM gate,
wired clock sync, and the control-loop gains. The firmware reads it at boot, so reboot after `set-config` (see
[When changes take effect](index.md#when-changes-take-effect)). The keys are grouped by function below.

## Topology and mode

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `topo` | `buck`, `boost` | enum | buck | Converter topology; another value fails setup. Maps the `hv_` and `lv_` keys of `sensor.conf` and `limits.conf` to roles |
| `mode` | `mppt`, `psu`, `pvemu` | enum | mppt    | Operating mode: `mppt` (default), `psu` (constant-voltage supply; see `psu` console command) or `pvemu` (PV emulator: output follows a PV curve; see `pv` console command). See [Operating modes](../../guide/operating-modes.md). `psu` and `pvemu` need a build with `CONFIG_FUGU_WITH_PSU`; an unknown value, an invalid `psu_vout` or an invalid PV curve fails setup. `tracker.conf::target_duty_cycle` overrides `psu` and `pvemu` |

`pwm_driver` is no longer read: the gate driver is a build-time choice (Kconfig `FUGU_GATE_DRIVER`), and a set value is ignored with a warning.

## PSU mode

These keys apply with `mode=psu`. For lower output noise and better load regulation, also set
[`forced_pwm`](#forced_pwm).

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `psu_vout`   | V    | float | (required with `mode=psu`) | Output voltage setpoint, > 0 and at most the output voltage limit (`limits.conf::lv_max` in a buck, `hv_max` in a boost) |
| `psu_slew_down` | V/s | float | 2   | A lower setpoint is approached at this rate (min 0.1). A boost returns the output charge to its input when it pulls Vout down, so a step can pump a supply that cannot sink. While Vout is above the new band the OV threshold stays at the old setpoint |
| `psu_slew_up` | V/s | float | 5 (boost), 0 (buck) | A higher setpoint, and every start of the converter, ramps up from the measured Vout (a boost from at least Vin + 0.5 V) at this rate; 0 = immediate, negative counts as 0. The output is regulated against the ramp while the OV threshold and the boost feasibility check use the commanded setpoint. See [PSU (constant voltage)](../../guide/operating-modes.md#psu-constant-voltage) |

## PV emulator

These keys apply with `mode=pvemu`.

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `pvemu_isc`     | A    | float | (required with `mode=pvemu`) | Short-circuit current, > 0 (also caps the Iout limiter at 1.1×) |
| `pvemu_voc`     | V    | float | (required with `mode=pvemu`) | Open-circuit voltage, > 0 and at most the output voltage limit (`lv_max` in a buck, `hv_max` in a boost); carries the OV threshold and boost feasibility |
| `pvemu_k`       |      | float | 0.8     | Vmp/Voc curve factor, valid range [0.5, 0.95] |
| `pvemu_slew`    | V/s  | float | 200     | Setpoint slew limit (min 10) |
| `pvemu_shade`   |      | string | (unshaded) | Shaded string: 2..6 comma-separated Isc factors in (0,1], one per substring with a bypass diode, e.g. `1,1,0.4`; `off` or absent = one panel. An invalid value fails setup. See [PV emulator](../../guide/operating-modes.md#pv-emulator) |
| `pvemu_iout_span` |    | float | 16      | EWMA span of the Iout feedback for the curve (min 1; separate from the Iout sensor `_filt_len`) |

Older firmware named these keys `pv_*` and the mode `pv`. An old key without its new name, or
`mode=pv`, fails setup with a message naming the replacement. `etc/migrate_side_keys.py dir <dir>`
renames them in a config directory.

## Input capacitance

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `c_in`       | F    | float | 1e-3    | Input capacitance, board caps plus the array's. The sweep slows down so that the caps' discharge power C·V·dV/dt stays under 5 % of the input power, and subtracts that power from the power it records. Set it to the board's real input capacitance (2 × 470 µF on the standard board). 0 turns both off; a value outside 0..0.02 F or not a number is rejected with an error and the default is used. See [Global sweep](../../internals/mppt-tracker.md#global-sweep) |

## Wired clock sync

These keys need a build with `CONFIG_FUGU_WITH_WSYNC` and the MCPWM gate driver.

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `sync_role` | `none`, `leader`, `follower` | enum | none    | Role in wired MCPWM clock sync: `none`, `leader` (emit TEZ pulse on `board.conf::pwm_sync_pin`) or `follower` (phase-reload timer from that pin). Another value fails setup; a build without wired sync only warns. See [Wired clock sync](../../development/sync/wired-sync.md) |
| `sync_phase_deg` | ° | float | 0      | Leader only: pulse offset from its TEZ as an angle (= follower period-start shift; `180` for interleave), within ±360. Ignored on a follower (reload fixed at 0) |
| `sync_phase_ns` | ns | float | 0      | Leader only: additive trim on `sync_phase_deg`, for wire and receiver propagation delay (a time, so it does not scale with `pwm_freq`), within ± one PWM period |

## Control-loop gains

The five PD units in `src/control/mppt.h` limit duty against Vin (under-voltage), Vout (over-voltage and CV),
Iin, Iout, and power. Each unit produces a control value every tick, and the smallest response wins
(see [Control loop](../../internals/control-loop.md)).
Gains live here rather than in `charger.conf` because they are a property of the plant (L, output
capacitance, `pwm_freq`, `pwmMax`, buck vs boost), not of the battery. The following keys set them:

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `ctrl_<n>_kp`  |      | float | see below | Proportional gain of control unit `<n>` ∈ {`vin`, `vout`, `iin`, `iout`, `power`}; a non-finite value keeps the default |
| `ctrl_<n>_kd`  |      | float | see below | Derivative gain of unit `<n>`, applied to the **per-sample** error difference |
| `ctrl_<n>_td`  | s    | float | (unset)   | Derivative *time* of unit `<n>`. When set it replaces `_kd` and makes the D component sample-rate invariant; a negative value is ignored |

The following table lists the compiled-in defaults:

| unit    | `_kp` | `_kd` | error is relative to |
|---------|-------|-------|----------------------|
| `vin`   | -100  | -200  | `limits.conf::vin_min` |
| `vout`  | 1500  | 12000 | `charger.Vout_max()` |
| `iin`   | 100   | 200   | `limits.conf::hv_i_max` (buck) or `lv_i_max` (boost) |
| `iout`  | 200   | 400   | fixed 40 A control-gain reference |
| `power` | 20    | 5     | derived power limit |

The Iout controller uses `(smoothed Iout_max - measured Iout) / 40 A` as its error.
This fixed reference keeps the response to an ampere of error constant as the charger lowers its
current limit during a CV hold. At a settled 40 A limit, the gains match the previous relative-error
controller. Changing the battery's current limit leaves this reference unchanged.

These gains are not the whole loop gain. The limiter (`update()` in `mppt.cpp`) is the only duty-slew
path: it takes the minimum control value of the five PD controllers and scales it into a duty step by
`kCtrlSlewLimit` = 0.025.

PSU mode runs the same chain. When no limiter binds, the Vout controller's output drives duty toward
the setpoint (CV). When a current or power limit binds, it folds back (CC).

`mode=pvemu` runs the identical chain, but it recomputes the Vout setpoint each tick from the PV curve
V=f(Iout). The setpoint is clamped to [Vin+0.5, min(`pvemu_voc`, Vout max)] and slew-limited by `pvemu_slew`; Vout max
is `limits.conf::lv_max` in a buck and `hv_max` in a boost. The OV threshold and feasibility checks stay pinned at `pvemu_voc`, not at the moving setpoint.

### `_kd` and `_td`

`_kd` multiplies the raw difference between consecutive samples, so its contribution to duty scales
with the loop period. The same `_kd` is a *different* derivative gain at a different sample rate: if
you change `sensor.conf::esp32adc1_avg` or `esp32adc1_sr`, every `_kd` silently retunes. `_td`
expresses the same thing as a time (`de/dt`), which is invariant.

To port a board without changing its behaviour, set `_td = (_kd / _kp) * Ts`, where `Ts` is that
board's current control period. `Ts` is 1 / the Vout sensor's sample rate, since the loop runs once
per Vout sample. Setting `_td` makes `_kd` unused. The firmware logs both at boot
(`ctrl vout: Kp=… Td=…`).

### Examples

Each key overrides one gain of one unit; an absent key keeps its compiled-in default. To halve both
gains of the Vout unit (defaults 1500 and 12000):

```ini title="converter.conf"
ctrl_vout_kp=750
ctrl_vout_kd=6000
```

To change only the Iout unit's proportional gain, set that key alone. `ctrl_iout_kd` stays at 400:

```ini title="converter.conf"
ctrl_iout_kp=100
```

To make the Vout unit's D term independent of the sample rate, convert its `_kd` to `_td`. With the
Vout sensor at 1 kHz, `Ts` is 1 ms, and the defaults give `_td = (12000 / 1500) × 1 ms = 8 ms`:

```ini title="converter.conf"
ctrl_vout_td=0.008
```

The boot log then shows `ctrl vout: Kp=1500 Td=0.008s (Kd ignored)`.

From the console, set a gain with `set-config` and reboot:

```
set-config converter.conf ctrl_vout_kp 750
restart
```

## Forced PWM

| key          | unit | type  | default | description                                                |
|--------------|------|-------|---------|------------------------------------------------------------|
| `forced_pwm` |      | bool  | 0       | Force CCM PWM even at light loads; see [`forced_pwm`](#forced_pwm) |
| `fpwm_gate`  |      | bool  | 1       | Hold `forced_pwm` off until the duty reaches the voltage ratio (bring-up gate); see [`fpwm_gate`](#fpwm_gate-fpwm_gate_margin) |
| `fpwm_gate_margin` |  | float | 0.01    | Duty margin the gate requires on top of the measured ratio; a value outside 0 ≤ x < 0.5 uses 0.01 |
| `fpwm_gate_hold` |    | long  | 192     | Samples the gate must see a passing duty before it engages (the ramp is held meanwhile); clamped to 1..65535 |

### `forced_pwm`

With the default value `0`, the converter runs in DCM under light load. The controller uses the coil
inductance (`coil.conf::L0`) plus the input and output voltages to [decide whether to operate in DCM
or CCM](../../internals/diode-emulation.md#ccmdcm-decision).

Forced PWM is useful if you want to use the converter as a power supply. Set `forced_pwm` to `1` to
disable [diode emulation](../../internals/diode-emulation.md) and always run in CCM (*forced PWM* mode). This mode has the following
characteristics:

* less output noise, because the inductor never free-wheels
  (see [wave forms](https://www.nisshinbo-microdevices.co.jp/en/faq/083.html))
* much better output regulation during load changes, useful for a PSU
* lower efficiency: reverse coil current shuttles energy back and forth between output and input
* a buck converter in forced PWM can easily boost voltage from output back to input

### `fpwm_gate`, `fpwm_gate_margin`

The gate keeps a forced-PWM duty ramp from pumping reverse current into a stiff output.

The DC coil current in forced PWM is `(D·Vin − Vout) / R_loop`, and `R_loop` is only the coil DCR
plus the two `Rds(on)`, in the milliohm range. Zero current sits at `D = Vout/Vin` (boost: `D = 1 − Vin/Vout`),
so while a duty ramp is still *below* that ratio the converter pumps current backwards, out of the
output and into the input. Against a stiff output (a supply, a battery, the input node of a
[power loop](../../lab/power-loop.md)) that is hundreds of amps, and a ramp from duty 0 in forced PWM is
destructive.

`fpwm_gate=1` (the default) keeps the low side diode-emulating until the duty has passed the
measured ratio. Below that duty the body diode blocks, so the ramp cannot boost. The gate engages
once the converter is conducting forward in CCM, where diode and synchronous rectification share
the same operating point and the transition is seamless.

#### Engagement and disengagement

The gate has two engagement conditions, because a duty that is still *moving* and a duty that has
*settled* are different situations. The thresholds are as follows:

    engage, duty moving   at  D ≥ D₀ + err + fpwm_gate_margin     ("forward")
    engage, duty settled  at  D ≥ D₀ − err                        ("settled")
    disengage             at  D <  D₀ − err − fpwm_gate_margin
                                          err = r·kErr, kErr = 1.01/0.99 − 1 ≈ 2 %

While the duty is climbing, the only safe test is *provably forward*: a ramp that has not reached
its operating point may be climbing toward a stiff output, and engaging below `D₀` there is the
destructive case.

Once the duty has stopped moving for the whole `fpwm_gate_hold`, the gate applies the settled test instead. A settled
converter with no load sits at `D == D₀` by definition, since that is what zero current means.
Refusing forced PWM there would refuse it exactly where it is both harmless and wanted. A bench
converter parked at the ratio is steerable *only* in forced PWM, because diode emulation cannot pull
the output down. So a settled duty engages from `D₀ − err`, having converged onto the ratio rather
than ramping at it.

Disengage sits a margin below the converge floor so that steering by single counts does not chatter
the gate, while a ramp away from the operating point still drops it promptly. The control loop may
step the duty all the way to zero in one step, so the firmware also re-runs that test inside
`pwmPerturb()` against the duty about to be committed, not only once per sample. When the test fires
there, the same call also puts the rectifier back into diode emulation, rather than leaving one more
control interval of complementary low side behind.

#### Reverse current on a stiff output

A still duty shows that the converter has settled, but it doesn't show that its output is floating.
A stiff load, a manual target, or plain quantisation can hold `D` below the true `D₀` just as well.
On a stiff output the gate will then engage and *stay* engaged. The reverse current is bounded in
magnitude but not in duration.

At 26.2 V / 70.5 V with
`R_loop ≈ 30 mΩ`, a fresh settled engagement at the converge floor allows ≈ −18 A, and an engaged
gate may sit at the disengage floor at ≈ −41 A (≈ −59 A once worst-case ratio error is included).
This is accepted so that a bench converter can be parked at the ratio in forced PWM, where it is
steerable. `fpwm_gate_margin` is the knob, and a closed stiff loop wants it small.

#### Margin, hold, and preconditions

The margin sets the engagement current step, as follows:

    I_engage ≈ (r·kErr + fpwm_gate_margin) · Vin / R_loop      r = Vout/Vin (buck)

The sensor-error term at `Vout/Vin = 0.4` is `0.008`, nearly as large as the default margin, so the
real step is about twice what the margin alone suggests. On a 68 V bus with
`R_loop = 30 mΩ` that is roughly 40 A. Raise the margin only if reverse current at engagement is
a bigger concern than forward current.

`fpwm_gate_hold` is counted in fresh Vin and Vout samples, not in control-loop passes. The gate is
evaluated on every pass, but it only advances its counters when the sampler has actually produced
new voltage data. A stalled sensor therefore cannot be mistaken for a settled operating point.

While the gate is counting out `fpwm_gate_hold`, the duty ramp is held. The hold applies upward only,
and a retreat is never blocked. It applies in manual PWM and in the automatic control loop alike, so
a gated boost running `mode=pvemu` or MPPT gets the same treatment. The hold lets the voltage filters
settle. The gate compares an instantaneous duty against EWMA averages that are the Vin and Vout
sensors' `_filt_len` samples long, and on a moving duty that lag is a steady-state error, not noise. Sizing the hold
below the filter length defeats it.

The gate needs both side voltages above 0.1 V, with `Vin > Vout` (buck) or `Vout > Vin` (boost).
Anything else is not a conversion ratio, and the gate refuses to engage.

A light or purely capacitive load, where `D == Vout/Vin` by definition, reaches forced PWM through
the settled path once the duty stops moving. That happens only after `fpwm_gate_hold`, so a
converter whose duty never settles (an active regulator hunting) will stay armed.

#### Turning the gate off

`fpwm_gate=0` removes the gate entirely: forced PWM is active from the first duty count, without
the `fpwm_gate_hold` wait and without holding the duty ramp. Use it only when the output can never
be precharged or stiff, for example a bench supply into a resistive load (`config/psu_12v`) or a
bench buck with no sink on its output (`config/lab/f2_test`). On such an output the settled path
would engage forced PWM anyway, so turning the gate off only saves the wait.

Keep `fpwm_gate=1` whenever a battery, another supply or a [power loop](../../lab/power-loop.md)
can sit on the output. With the gate off, a duty ramp from zero into a charged output pumps reverse
current from the output into the input, which is [the destructive case](#fpwm_gate-fpwm_gate_margin).

With the gate off, never ramp the duty to 0 in forced PWM either, because a complementary low side
at duty ~0 shorts the output to ground through the coil.

#### Console

A bare `sync` reports the state (`off`, `armed`, `arming`, `engaged` or `on (ungated)`) together with the
threshold that currently applies. `sync forced!` engages immediately and bypasses the gate until the
next `disable()`. After a shutdown, a sweep, or `dc 0`, forced PWM has to pass the gate again.
