---
title: Operating modes
sidebar_position: 2.5
description: "Rules of manual PWM, PSU and PV emulator mode: limits, start blocks, fault handling, ramps and the emulated panel model."
---

# Operating modes

*Configuration: [`converter.conf`](../reference/config/converter.md), [`tracker.conf`](../reference/config/tracker.md),
[`limits.conf`](../reference/config/limits.md). Procedure: [Operating modes guide](../guide/operating-modes.md).*

## Manual PWM

- `dc N` accepts 0 up to the highest control count (90 % of the PWM period in a boost, the period less the LS
  minimum pulse in a buck) and prints the range when out of bounds.
- While the sensors calibrate, a non-zero duty is refused, but `dc 0` is accepted.
- While an on-device coil measurement runs (`CONFIG_FUGU_WITH_MEASURE_COIL`), every `dc` command, including `dc 0`,
  is rejected with `dc: busy measuring` until the measurement finishes. The measurement itself starts only after `dc 0`
  has stopped the converter, and leaves it at duty 0.
- While `selftest bflow` runs, `dc` (including `dc 0`), `+N`, `-N`, `sweep` and the other commands that change the
  PWM, rectification, backflow switch or sensors are refused; `selftest abort` stops it, and so does `mppt`.
- If the control loop does not take `dc 0` within ~1 s, it fails with `RT transition timed out`.
- If `dc` fails in any of these cases, assume nothing was stopped. Check the reply.
- `dc 0` stops the converter at once; a non-zero `dc N` ramps to the new duty.
- Protections stay active. Unless `limits.conf::reverse_current_paranoia` is set, a non-zero duty enables synchronous
  rectification and the backflow switch.
- In buck topology a non-zero duty does not start the converter (and does not restart it after a protection
  backoff) while `Vout` is at or above `M_start·Vin`, about Vin / 1.18 with the default `boot_refresh_ns`. In DCM
  the converter stops with `minpulse-M` when the ratio reaches `M_stop`; manual mode has no Vin floor.
- `sync` and `bf` require manual mode. `short-ls` works from any mode on a boost converter with `Vin` ≈ 0 and
  switches to manual mode itself. See [console](../reference/console.md#manual-pwm-commands).
- `tracker.conf::target_duty_cycle` (a fraction of the maximum duty) boots straight into manual mode at that duty.
  An explicit `0` boots into manual mode at duty 0 (converter off, as after `dc 0`); only an absent key boots MPPT.
  It overrides `mode=psu|pvemu`.

## PSU mode {#psu-mode}

- The setpoint is range-checked against the output voltage limit (`limits.conf::lv_max` in a buck, `hv_max` in a
  boost).
- In boost topology the setpoint must exceed Vin by at least 0.5 V. If Vin later rises past that, the output
  latches off.
- With an explicit OV limit (`ovset`), the setpoint must stay below 98 % of it.
- In buck topology the converter does not start while the setpoint is at or above `M_start·Vin`, about Vin / 1.18
  with the default `boot_refresh_ns` (start-block reason `minpulse-M`). The command is accepted and the converter
  starts once Vin is high enough. Running in DCM, it holds Vin at or above `Vout / M_start`, so with a weak input the
  output sags below the setpoint; with an input that does not give way it stops (`minpulse-M`). See
  [LS minimum pulse near unity ratio](diode-emulation.md#ls-minimum-pulse-near-unity-ratio).
- Output over-voltage and supply under-voltage trips retry fast. Within 60 s, the first 4 trips retry after 100 ms,
  trips 5–8 use the normal backoff, and the 9th latches the output off (`psu` shows the latch). Other faults use their
  normal backoff. Any mode command (`psu <V>`, `psu off`, `mppt`, `dc`) clears the latch.
- A higher setpoint, and every start of the converter (also the fast retry after a trip), ramps up from the
  measured Vout at `converter.conf::psu_slew_up`: 5 V/s in a boost, immediate in a buck. A boost ramp starts no
  lower than Vin + 0.5 V, because a boost cannot regulate below its input. A lower setpoint ramps
  down at `psu_slew_down` (2 V/s). The OV threshold follows the commanded setpoint, not the ramp.
- `+N` and `-N` are rejected. Use `psu off` first.
- The charger's battery logic does not act on the output: the wire-fault guard gets no samples, and the stuck-output
  watchdog neither releases the charger's voltage pin nor counts while the output is latched off.

The ramp matters at light load. An output with almost no load is an integrator: its capacitors keep whatever charge
the coil delivers, and a boost cannot take it back. On an immediate step the duty winds up while the capacitors charge,
and the charge still in flight when Vout reaches the setpoint overshoots it. In the host simulator a boost from 26.6 V
into 1.2 mF and a dark PV string overshot a step from 32 to 40 V to 41.2 V, the 1.03 × OV threshold. At 5 V/s the
overshoot stays below 0.2 V up to 70 V.

## PV emulator

The emulated panel is an ideal single-diode cell, a current source in parallel with a diode, with no series or shunt
resistance:

```
     ┌──────────┬──────────○ +   Vout
     │          │
    (↑) Isc    ─▼─ D
     │          │
     └──────────┴──────────○ −
```

The firmware regulates Vout to the curve's voltage at the filtered Iout. Where the curve is steeper than the load
line (|dV/dI| > V/I: left of the maximum power point, and at a [shading](#partial-shade) knee), that voltage loop
limit-cycles, so the Iout limiter follows the curve's current at the measured Vout instead, and the voltage setpoint
heads for 5 % of Voc above Vout. `k` sets the diode's steepness, and this curve has exactly one maximum.
[Simulation](../development/simulation.md#pv-source) gives the curve equation.

- The setpoint moves along the curve, slew-limited by `pvemu_slew` (V/s) and capped at min(Voc, Vout max), where
  Vout max is `limits.conf::hv_max` in a boost (`lv_max` in a buck). In a boost it is also held at Vin + 0.5 V or
  above, so a boost can only emulate the part of the curve above Vin.
- The Iout limiter is capped at Isc (with [partial shade](#partial-shade), at the string's Isc). A load step still
  overshoots it for the sensing delay: in the host simulator a step from 8 to 5 ohm drew 1.5 × Isc for about 40 ms,
  while the duty was unchanged.
- In buck topology the same ratio limit as in PSU mode applies: no start while the setpoint is at or above about
  Vin / 1.18.
- `pv off` goes to manual mode, not MPPT, since an emulator is a bench source.

### Partial shade

Over the last 5 % of a substring's Isc, its voltage falls linearly to the bypass drop. This bounds the slope of the
curve, which would otherwise turn Iout noise into large setpoint steps, and slightly lowers a peak next to the knee.
With `pv 8 40` and `pv shade 1,1,0.4`, the high-voltage peak drops by 0.4 % and moves 0.5 V up.

`pv scale` and a re-issued `pv <isc> <voc>` keep the shading. `converter.conf::pvemu_shade` sets it at boot. The Iout
limiter follows the string's Isc, Isc × the largest factor. A load line that crosses the curve at a bypass knee
limit-cycles across the knee: in the host simulator, `pv shade 1,1,0.4` into 15 ohm swung Vout between 20 and 24 V. In a boost, a peak below Vin + 0.5 V falls on the
truncated part of the curve and cannot be emulated.
