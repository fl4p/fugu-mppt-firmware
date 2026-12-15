---
title: "Rectifier timing correction"
sidebar_position: 8.9
mdx:
  format: mdx
description: "Why the low-side window needs an empirical correction (rect_offset_ns), how it is stored and bound to the gate driver, measured on a bench, and shortened at runtime."
---

import {LsSweepChart} from '@site/src/components/charts/DiodeEmulationCharts';

# Rectifier timing correction

*Configuration: [`coil.conf`](../reference/config/coil.md)*

The correction adjusts the [diode emulation](diode-emulation.md) LS window of a buck.

## Error sources

The [DCM rectifier on-time](diode-emulation.md#dcm-rectifier-on-time) gives the *ideal* zero-crossing time from the
measured voltages. The LS window realized in hardware differs from it for reasons the voltage model does not see:

- Edge delays: gate-driver and FET propagation on both switches. A longer realized HS
  pulse raises the peak current and moves the zero crossing later. A delayed LS turn-off moves
  the actual turn-off later.
- Dead time: the commanded LS span starts at the HS turn-off, but the LS channel conducts
  only after the HS→LS dead time (the body diode carries the current meanwhile).
- Sensing error: errors in `V_i` or `V_o` shift `M` and with it the ideal window.

`coil.conf::rect_offset_ns` is an empirical net correction that the firmware adds to the
computed LS window, `>0` = LS off later. It comes from measurement (below), not from any
single effect, and its sign is whatever the measurement gives. A pure LS turn-off delay on
its own would call for a *negative* value. Measured values have been positive, so on those
boards the other effects outweigh it. The value is per board, because it depends on the gate
driver, FETs, and layout.

The firmware adds the correction as a constant time, independent of the HS on-time. That suits
edge delays. A voltage-sensing error scales with `t_on,HS` instead, so a calibration is only exact
near the operating point where it was measured. A positive offset is left out where the window
ratio is below 0.25 (buck `M` above about 0.8) and is otherwise capped so that the LS turns off
`T/32` plus the offset's drain time (`offset/ratio`) before the next HS turn-on; see
[Late results](rect-cal.md#late-results).

## Storage

The firmware stores the correction in nanoseconds and converts it to counts at boot (`ns·1e-9·tick_rate`, where
the tick rate is the full timer period × fsw or the [MCPWM](pwm-drivers.md) peripheral resolution, the same
basis as `boot_refresh_ns`). Storing a time instead of counts keeps the calibration valid
across changes of PWM resolution and `pwm_freq`. At the LEDC-equivalent 2048
counts/period at 39 kHz one count is ≈ 12.5 ns, while MCPWM `bestTiming` gives ~4103
counts/period from a 160 MHz source clock, ≈ 6.25 ns/count. The same correction stored in
counts would therefore be off by a factor of two after switching between the two drivers.

## Gate driver binding

The stored time still belongs to one gate driver: the dead time and edge delays it absorbs are
those of the driver it was measured on. A value carried over to another driver can hold the LS
past the zero crossing. In DCM near `D ≈ M` the output current then collapses and reverses as the
duty rises, which opens the backflow switch during a [global sweep](mppt-tracker.md).

`coil.conf::rect_offset_drv` therefore records the driver (`mcpwm`, `ledc`) next to the
value. At boot the firmware uses `rect_offset_ns` only if `rect_offset_drv` names the active
driver; otherwise it uses 0, logs a warning and marks the offset as uncalibrated. A missing `rect_offset_cal`
counts as 1 (measured). A value with `rect_offset_cal=0` (a backstop reduction, not a measurement) is used but also
counts as uncalibrated. `rect_offset_cal=2` marks a [bound](rect-cal.md#bounds): from a calibration run, or a stored
value above +125 ns, which boot uses as +125 ns (see [Late results](rect-cal.md#late-results)).

## Bench measurement

To measure the correction, hold a steep-edge HS duty in DCM and sweep LS on-time up from
zero. The steep edge lets you locate the peak. Flat plateaus yield no reliable peak.

Reading the converter's output charge per period as the measured `I_out` assumes that
`V_in` and `V_out` stay stable and that the converter is in periodic steady state at every
step (no net charging of the input or output capacitors). A current-regulated load, or a PV
input whose voltage moves with the extracted power, can shift or hide the peak. With stable
voltages, `I_out` goes through three phases as the LS on-time grows:

1. It rises as LS replaces the body diode (recovering the `V_f` loss).
2. It peaks when LS turns off exactly at the zero crossing (clean ideal triangle).
3. It falls as LS is held past zero and reverse current starts.

<LsSweepChart />

The body-diode side is a broad plateau: turning LS off early hands conduction back to the
diode at a small `V_f` loss, with no sharp drop. The late side also leaves the peak with
zero slope, but the loss grows with the square of the overshoot and with a much larger
coefficient (about 60× the early side in the charted example), so the drop steepens quickly.
This asymmetry makes the peak locatable. The offset between the peak and the
firmware's predicted point `rectCtrlRatio(M)·pwmCtrl` is the timing correction.

`measure-coil ls [hs]` (on-device) or `etc/measure_coil.py --ls-sweep --hs N` brackets the
peak (see [SR timing and the `Iout` peak](../lab/coil-inductance.md#6-synchronous-rectifier-timing-and-the-iout-peak)). `--apply` computes `peak − ideal − --apply-margin` (default 12 counts), converts it to
time with the tick rate read from `pwm-dump` (the basis the firmware uses to convert it back), and
writes `coil.conf::rect_offset_ns`, plus `rect_offset_drv` (the active gate driver, without which the value is
ignored) and `rect_offset_cal=1`. It takes effect at the next boot; check the `rect_offset=… ns (… ct)` boot log
line. The on-device `measure-coil ls apply` applies the offset at once and saves it to `coil.conf` once the converter
is off.

Both helpers locate the peak by fitting two half-parabolas that share an apex, one per side.
This is the shape described above: the early side is shallow, the reverse-current side steep. The
fit searches for the apex over the whole sweep. On the ideal model in the chart (6.25 ns counts,
default sweep of 0.5–1.4× the ideal window in 24 steps), the fit lands within one count of the
true peak.

With 1 mA of measurement noise on a 0.25 A output, the error stays around ±12 counts
and leans early, the safe side. The steep side's curvature also gives the `L` cross-check. The
printed table shows the raw maximum next to the fitted peak; on the flat side the raw maximum
is a poor estimate.

## Self-calibration

`rect-cal` lowers HS to a calibration point in DCM, sweeps the LS window across the zero crossing and stores the
result; see [Rectifier timing calibration](rect-cal.md).

## Runtime backstop

In DCM with sync rect on, a stored offset that is too long shows a distinct signature: the
output current collapses towards zero while the HS duty rises towards `D = M`, and `V_i` rises
because less power is drawn from the panel. A global sweep past the MPP does not do this,
because the panel current rises towards `I_sc` as `V_i` falls; a source drop such as a cloud
lowers `V_i`.

The backstop triggers when all of these hold:

- the current (the protection's fast filter) is below 25% of the peak of the averaged current seen on the rising
  duty run;
- that peak is above 0.5 A;
- HS is above 0.8·M;
- `V_i` is 0.5% above its value at the peak.

It then shortens the in-RAM offset: a positive offset drops to 0, a zero or negative one by 125 ns, at most once per
2 s. It never lengthens the offset and stops
at the lowest value a calibration can apply, −(2.5 µs + 0.75 µs); an offset already below that
stays.

The backstop is armed only on a buck in MPPT mode (including sweeps; not in PSU or PV emulator mode
or manual PWM, not during a calibration run or an ADC calibration), with no manual LS count and no
forced PWM, while `V_i > V_o + 1 V`, and from 2 s after the converter starts. Its peak history is
cleared whenever it is disarmed.

Each trigger marks the offset uncalibrated in RAM, so that the automatic calibration runs
again. After the second trigger the reduced value is written to `coil.conf` (with the converter
off, see [saving the result](rect-cal.md#saving-the-result)) with `rect_offset_cal=0`, so after a reboot it is used but still counts as
uncalibrated.

The active offset is published as the `rect_off` telemetry field (counts).

