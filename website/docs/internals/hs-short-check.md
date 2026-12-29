---
title: High-side short check
sidebar_position: 6.1
description: "How an idle buck detects a shorted high-side FET, latches the fault, and how the optional low-side clamp carries the input current at night."
---

# High-side short check

*Configuration: [`board.conf`](../reference/config/board.md), [`limits.conf`](../reference/config/limits.md)*

The check is part of [protection](protection.md); its latch `hs-short` holds until `selftest clear`.

A shorted high-side FET connects the input to the output whatever the duty cycle. A buck checks for it while off.
While switching, a short stops the converter within milliseconds through other trips: each low-side pulse shorts the
input capacitors through both FETs, so Vin collapses and `Vout>2Vin` or an over-current trip follows.

With both switches off, the high-side body diode blocks current from the input to the output. A forward
output current while the converter is off therefore means the high-side FET conducts. This check runs on every new
sample of a buck that has been off for at least 0.5 s, only on boards with `board.conf::bflow_bat=1` (a backflow
switch between the converter output and the battery, and the current sensor on the battery side), a configured
backflow switch and a real output current sensor, not a virtual one computed from the input side. Without that switch,
the battery discharges into the panel through the high-side body diode at night, so the check could not learn its zero.

The check judges the raw current, before the idle offset calibration subtracts its zero. That calibration accepts a
zero of up to 5 % of Iout max, so it would otherwise absorb a small short. The check keeps its own zero, learnt while no
current can flow: the backflow switch commanded off, Vin more than 2 V below Vout, and the raw current within half the
large-current threshold below (5 % of Iout max, at least 0.3 A).

A sample is suspect when, with $I$ the current above that zero and the window $w$ = max(1.5 V, 4 % of Vout):

- $I$ exceeds 10 % of Iout max (at least 0.6 A), whatever the voltages, or
- $I$ exceeds max(0.3 A, 1 % of Iout max), Vout is above 5 V, and Vin lies within −$w$ and
  $w$ + 0.05 Ω × $I$ of Vout, or
- Vout is above the [OV threshold](protection.md#output-over-voltage-threshold) and Vin lies within the same window, at any current.
  This covers a battery that has been disconnected, for example by its BMS: the shorted high side then holds the
  output at the panel voltage with no current flowing. Off in PSU mode.

The window covers two voltage dividers with 1-2 % gain error each (2.4 V at 60 V).

Suspect samples hold the start (`hs-check`). They latch the fault after a hold that depends on the criterion:

| Criterion | Hold | Trade-off |
| --- | --- | --- |
| current | 3 s | a short passes panel current to the battery, which a healthy idle converter cannot |
| voltage only | 60 s | with a real short and the battery disconnected, the loads see the panel voltage for about 60 s before the latch; a false latch needs `selftest clear` |

The voltage-only hold is 60 s with or without the [low-side clamp](#low-side-clamp): an earlier latch would only turn the
gates off, which cannot stop a shorted high side, and Vin is then far above the clamp's 9 V limit.

Vin leaving the window before the hold ends drops the suspicion without a latch. A short holds Vout at Vin, while
another charger on a shared output bus rarely holds the battery above the OV threshold for a whole minute.

### Latched fault

A latch:

- commands the backflow switch off and holds it off,
- refuses every start (MPPT, PSU and manual PWM), and
- turns all gates off. With the low-side clamp armed, the clamp then waits for a low input voltage.

The latch is written to flash right away (the converter is off then) and is restored after a reboot, with all gates
off; a restored latch never engages the low-side clamp. A stored record from an older firmware keeps its latches; one that cannot be read counts as a latched high-side
short. A latch stored on a board that now runs as a boost is dropped. Only `selftest clear` clears it, on any topology.
After a clear, a board that runs the check keeps the start blocked until a clean sample has been seen; on any other
board the start is free at once.

Unevaluable samples (any input NaN) give no verdict and hold the start; they never count as clean. A start within 0.5 s
of a stop, for example a sweep restart, is not held, because the converter was switching up to then. Any other start
waits for a clean sample.

### Low-side clamp

The clamp turns the low-side FET on and holds the high side off, so the input current flows through the shorted high
side and the low side instead of into the battery. It is off by default.

At a high input voltage the clamp would discharge the input capacitors through the shorted high side and the low side,
at a peak current above the low-side pulse rating. It therefore engages only at night: a latch turns all gates off and
leaves the clamp pending, but only if all of these hold at the latch; a latch that misses one stays all gates off:

- `board.conf::hs_clamp=1` and `bflow_bat=1`, a backflow switch is fitted and the converter is a buck,
- the output current sensor can read reverse current (see [Toggle variant](backflow-test.md#toggle-variant)), because the clamp is
  released on battery current flowing backwards,
- not PSU mode, where a stiff supply would be shorted,
- the latch came from the voltage criterion, or the check has learnt its zero, so a sensor offset cannot clamp,
- the blocks phase of the [backflow switch test](backflow-test.md) passed within the last 36 hours (a toggle
  variant pass does not count; after a reboot the stored pass needs the wall clock, else it counts as unverified), no `bf-fail`
  is latched, and
- no clamp has met battery current since the last blocks pass.

| State | Gates | Leaves the state |
| --- | --- | --- |
| pending | all off | to the ramp once Vin (EWMA) has stayed below 9 V for 60 s without a break; a NaN or a sample at or above 9 V restarts the 60 s. To all gates off when a check every 250 ms finds the clamp no longer armed, or on a hardware over-voltage alert |
| ramp | high side held low, low side pulsed at the switching frequency | to the hold after 20 ms; to all gates off on battery current, a gate shutdown from any other path, a hardware over-voltage alert, or the clamp no longer armed |
| hold | low side on, high side off | to all gates off on battery current, a hardware over-voltage alert, or when the clamp is no longer armed |

The ramp widens the low-side pulse linearly from 200 ns to the full period over 20 ms. The 200 ns is the realized
on-time: where the gate driver adds a hardware dead-time to the low-side turn-on, the commanded pulse is longer by that
dead-time. The width is updated once per sample, so the ramp is a staircase, about ten steps at 450 samples per
second. One step advances the ramp by at most 4 ms, so a stalled loop cannot skip it. Both gate drivers (MCPWM and
LEDC) support it.

The INA226 over-voltage alert interrupt keeps the low side off until the converter next starts, also when the ADC
stalls before the next sample. With the MCPWM driver the alert interrupt forces all gates off at once; with LEDC they go
off at the next sample or at the ADC stall watchdog's shutdown. An alert interrupt while the
converter is idle has the same effect: a clamp latched after it, before any start, ends in all gates off.

Battery current below −0.5 A when the ramp is about to start means the backflow switch already conducts. The ramp
then does not start; all gates stay off and the clamp is disarmed as after a release.

While ramping or clamped, a current below −0.5 A, or more than 0.5 A above its value at the start of the ramp (taken as
0 when it was negative), for two
finite samples in a row releases the clamp and turns all gates off. Such a current means the backflow switch conducts
and the clamp is shorting the battery. NaN samples hold the count. A release is written to flash right away and
discards the last blocks pass, so the clamp stays disarmed, across reboots and `selftest clear`, until a new blocks
pass. If the write fails, the clamp stays disarmed until the next reboot and the write is retried with a back-off.

Every 250 ms the hold is re-applied, in case something else forced the gates off, after checking the conditions
again; it does not start a new ramp. If they no longer hold (PSU mode, the pass older than 36 hours, a new `bf-fail`),
the clamp is released and all gates turn off.

:::warning

Validate `hs_clamp` on a bench before enabling it, with a shorted high side on a board that may be destroyed. Grounding
the switch node at once rings the output capacitor through the coil. On boards where the backflow switch source follows
that node and its gate is only pulled to ground through a resistor, the ring can drive the source well below ground and
turn the backflow switch on, so the battery feeds the ring. The 9 V limit and the pulse-width ramp are meant to avoid
that ring. Record the backflow switch source voltage and its gate-source voltage with an oscilloscope while the ramp
runs, at an input voltage just below 9 V.

:::

### Limits

- Without a learnt zero, a sensor offset above the 0.3 A threshold reads as a short when Vin is near Vout (dawn, dusk).
  A board that boots at such a time can latch falsely, without the clamp. The zero is learnt during the first night.
- Below 9 V and with a per-period ramp, the clamp's peak current is about a third of the low-side pulse rating
  (circuit simulation).
- The 9 V limit relies on the Vin reading. A divider whose reading floors near 9 V in the dark never arms the clamp.

