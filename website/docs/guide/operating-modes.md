---
title: Operating modes
sidebar_position: 7
---

# Operating modes

The converter runs in one of three modes: MPPT, manual PWM, or PSU (constant voltage, including the PV emulator).
`converter.conf` selects the mode at boot, and the [console](../reference/console.md) switches it live.
PSU and PV emulator need a build with `CONFIG_FUGU_WITH_PSU` (on by default). Without it the `psu` and `pv` commands
do not exist, and a board configured with `mode=psu` or `mode=pvemu` fails setup.

:::danger Half-bridge safety
Manual duty, forced PWM, PSU and PV emulator modes drive the half-bridge directly or regulate against a stiff source.
A wrong duty or setpoint can push hundreds of amps through the switches or put the input voltage on the output.
Use a current-limited supply for first tests and keep a scope on the switch node when changing timing.
`dc 0` stops the converter from any mode once it replies OK.
:::

## Quick start

```
status          # current mode, limits, charger state
dc 0            # stop: manual mode, duty 0
mppt            # back to automatic MPP tracking
```

## Modes

| Mode | Enter | Leave | Regulates |
|---|---|---|---|
| MPPT (default) | boot with `mode` unset or `mode=mppt`; `mppt`; `psu off` | `dc N`, `psu <V>`, `pv …` | input power, within the limiters and charger voltage |
| Manual PWM | `dc N`; `tracker.conf::target_duty_cycle` at boot; `pv off` | `mppt`, `sweep`, `psu <V>`, `pv …` | nothing: fixed duty, protections still active |
| PSU | `psu <V>`; `mode=psu` at boot | `psu off`, `mppt`, `sweep`, `dc N` (to manual) | Vout to the setpoint, CV/CC foldback |
| PV emulator | `pv <isc> <voc> [k]`; `mode=pvemu` at boot | `pv off`, `dc N` (to manual); `psu off`, `mppt`, `sweep` | Vout along a PV curve V = f(Iout) |

The topology (`converter.conf::topo=buck|boost`) is independent of the mode.

```mermaid
flowchart LR
  dc(["dc N"]) --> Manual
  pvoff(["pv off"]) --> Manual
  mppt(["mppt, sweep"]) --> MPPT
  psuoff(["psu off"]) --> MPPT
  psu(["psu V"]) --> PSU
  pv(["pv isc voc"]) --> PV
```

## MPPT

The tracker sweeps the duty to find the maximum power point, then follows it; a new sweep runs every 30 minutes
(`tracker.conf::sweep_interval`) or on `sweep`. Five limiters (Vin, Iin, Vout, Iout, power) override it, and the
Vout limit comes from the [charger](charging/lfp-charging.md). `speed <s>` scales the tracking speed, and `+N`/`-N`
perturb the duty while tracking. [MPP tracker](../internals/mppt-tracker.md) describes the sweep, the tracking phases
and when the periodic sweep waits.

## Manual PWM

```
dc 200          # fixed duty of 200 counts, switches to manual mode
+5              # step up
-20             # step down
dc 0            # stop
mppt            # resume tracking
```

Protections stay active, and unless `limits.conf::reverse_current_paranoia` is set, a non-zero duty enables
synchronous rectification and the backflow switch. A non-zero duty is refused while the sensors calibrate, and every
`dc` while a coil measurement or `selftest bflow` runs: check the reply, and if `dc` fails assume nothing was
stopped. `tracker.conf::target_duty_cycle` boots straight into manual mode, also when `converter.conf` sets a
`mode`.
[Manual PWM](../internals/operating-modes.md#manual-pwm) lists every rule.

:::warning
Large positive steps (`+N`, `dc N`) can cause current transients that destroy the switches. Step in small
increments and watch `sensor`.
:::

## PSU (constant voltage)

The converter regulates its output to a setpoint, with no tracker, no periodic sweep and no battery logic; the
limiters provide current and power foldback.

```
psu 24          # enter PSU mode at 24 V
psu             # print setpoint, ramp, trip count, latch state
psu off         # back to MPPT
```

To start in PSU mode, set `mode=psu` and `psu_vout=24` in `converter.conf`. The setpoint may not exceed the output
voltage limit (nor 98 % of an explicit `ovset`); a boost needs it more than 0.5 V above Vin, and a buck does not start while it is at or above about
Vin / 1.18. The 9th output over-voltage or supply under-voltage trip within 60 s latches the output off until the
next mode command. `+N`/`-N` are refused.
[PSU mode](../internals/operating-modes.md#psu-mode) gives the limits, the trip handling and the setpoint ramps.

`config/psu_12v` uses MPPT mode instead, with `forced_pwm=1` and the output voltage set in
`charger.conf::vout_max`. See [Supported boards](hardware/supported-boards.md#12-v-power-supply).

## PV emulator

A PSU variant for bench work: the output follows a solar panel curve, with `Voc` at no load and the MPP at
`k·Voc`, so another converter can track it like a real panel.

```
pv 8 40         # Isc = 8 A, Voc = 40 V, k = 0.8
pv 8 40 0.75    # k in [0.5, 0.95]
pv scale 0.5    # irradiance: Isc = 0.5 x the last full pv command
pv              # curve, live setpoint, trip state
pv off          # ramp to duty 0, manual mode
```

At boot, `mode=pvemu` with `pvemu_isc`, `pvemu_voc` and `pvemu_k` in `converter.conf` starts it. A boost can only
emulate the part of the curve above Vin + 0.5 V. The [power-loop rig](../lab/power-loop.md) uses a boost in
`mode=pvemu` as the source for a buck under test. [PV emulator](../internals/operating-modes.md#pv-emulator) gives
the panel model and the limits.

:::danger
In a boost, below the Vin floor the body diode conducts current the firmware cannot limit. Keep the current limit of the supply
feeding the emulator low.
:::

### Partial shade

`pv shade` turns the panel into a series string of 2 to 6 substrings with bypass diodes, each factor scaling one
substring's light, so the P-V curve has several peaks:

```
pv shade 1,1,0.4    # three substrings, one at 40 % light: two peaks
pv                  # lists the curve's peaks
pv shade off        # single panel again
```

`converter.conf::pvemu_shade` sets it at boot. [Partial shade](../internals/operating-modes.md#partial-shade)
describes the curve.

## Common scenarios

| Goal | Commands |
|---|---|
| Stop conversion now | `dc 0` |
| Update firmware while converting | `ota <url>` stops conversion itself; if the update fails, a build with BLE reboots into the running image, one without BLE resumes the previous mode; `ota bootloader <url>` needs `dc 0` first |
| Fixed output voltage from a battery | `topo=boost`, `mode=psu`, `psu_vout=<V>` |
| Test a charger against an emulated panel | emulator: `mode=pvemu`; charger under test: normal MPPT |
| Inspect the tracker | `+N`/`-N` while tracking, then watch it recover |

## Further reading

- [Operating modes internals](../internals/operating-modes.md): every rule of manual, PSU and emulator mode.
- [Console reference](../reference/console.md) and [`converter.conf`](../reference/config/converter.md).
- [MPP tracker](../internals/mppt-tracker.md) and [Protection](../internals/protection.md).
- [Simulation](../development/simulation.md#pv-source) for the PV curve equation, and the [Lab](../lab/index.md).
