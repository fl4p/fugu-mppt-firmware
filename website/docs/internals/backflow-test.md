---
title: Backflow switch test
sidebar_position: 6.2
description: "How selftest bflow checks a battery-side backflow switch: the blocks and conducts phases, the toggle variant for one-direction sensors or no battery, and the daily run."
---

# Backflow switch test

*Configuration: [`board.conf`](../reference/config/board.md), [`limits.conf`](../reference/config/limits.md)*

The test is part of [protection](protection.md); a failed phase latches `bf-fail`, which holds until `selftest clear`.

`selftest bflow` checks a battery-side backflow switch in two phases. Both take the converter over in manual mode, ramp
the duty up in diode emulation until the coil current is continuous, then engage forced PWM (complementary low side)
and step the duty down until D × Vin is 1 V below Vout. Each step waits a quarter of the power sensors' settling time
(20-500 ms), so a run takes 10-30 s on fast filters and up to about 3 minutes on slow ones.

The phases differ in the switch state and the verdict:

| Phase | Backflow switch | Pass | Fail |
|---|---|---|---|
| blocks | Commanded off at least 20 ms before switching | No sample below −0.3 A and a minimum of at least −0.2 A | A sample below −0.3 A, or a minimum below −0.2 A |
| conducts | On | A sample below −0.5 A | No such sample by the end of the ramp |

The thresholds are trip levels, not bounds: one duty count moves the current by up to about 1 A on a low-resistance
path. The blocks phase engages forced PWM at once and steps down faster while the current exceeds 2 A, because the
switch's body diode carries the forward current. It also engages at 4.5 A or at the duty cap without waiting for CCM; the 4.5 A limit stays clear of
the 6 A `highI-bflowOpen` trip. The conducts phase engages only in CCM, after 150 ms for the switch's gate supply: in
DCM, D × Vin is below Vout and forced PWM would pull reverse current at once.

The ramp's cap is the proven-forward duty or, with the switch on, the duty the converter ran at before the test,
whichever is higher. The conducts ramp may climb past it: leaving DCM takes more current than staying in CCM (half
the coil ripple below 0.9 × the current instead of 1 ×), so a live point that held CCM need not reach it again after
the restart. Above the cap, the ramp continues one count per step, at most 1/8 further, while all of these hold:

- the forward current stays within the search limit: the lowest of 5 A, half of `limits.conf` `lv_i_max` and the
  charger's current limit. 5 A keeps 1 A to the 6 A level the firmware allows through the switch's body diode. The
  control loop checks every sample (median of 3) and stops the converter above it,
- Vin stays at least 1.2 × Vout and 3 V above it (it falls as the duty passes the panel's maximum power point),
- the climb takes at most 60 s.

A breach aborts the run without a verdict, as does reaching 1/8 above the cap without CCM.

A blocks FAIL ends the run: the conducts phase is not run on a switch that leaks backwards. The FAIL also discards the
last blocks pass, which disarms the low-side clamp. Both are written to flash as soon as the converter has stopped.

A run aborts, without a verdict, when a protection trips, the input voltage collapses, the mode changes, a high-side
short latches, a step times out or `selftest abort` is given. After a mode change the new mode stays; otherwise the previous mode is restored. The
test keeps backoffs and the charger's latches as they were.

A failed phase latches `bf-fail`: every start is refused until `selftest clear`, also after a reboot. A stored `bf-fail`
is dropped at boot where the test cannot run to clear it: with `board.conf::bflow_bat=0`, on a boost, without a
configured backflow switch, or with a virtual output current sensor.

### Toggle variant

The two phases need a current sensor that reads reverse current, and a battery. The test runs a toggle variant
instead when either is missing:

- the output current sensor cannot read below −1 A: an INA226 current channel counts as bidirectional; another ADC
  only when its transform rises with the raw value and the raw zero, less the learnt zero offset, maps below −1 A (an
  offset amplifier). The ADS1x15 driver reads single-ended, so it counts like the internal ADC.
- Vout (battery side) reads below 2 V when the test starts: no battery. The Vout divider bleeds an open battery side
  toward 0 V; a stale charge on the output capacitors makes the test refuse (Vout implausible) until it has decayed.

The variant holds forced PWM at a fixed duty and turns the switch off and on 3 times. It takes a reading once all of
these hold:

- the real-time loop has switched, and 10 ms more have passed (the gate's turn-on time);
- since then, the current, Vin and Vout sensors have each delivered enough fresh samples to settle their filters (a
  sample count, not a time);
- the settling time plus 20 ms, at least 60 ms, has passed since the previous reading.

A reading that takes longer than 4 times that wait aborts the run (no fresh samples), so a filter that still holds
samples from before the edge never yields a verdict. The test refuses to start when the wait exceeds 1 s (sensor
filters too slow for the toggle).

The criterion is y = D × Vin − Vout, the voltage across the loop. With the switch on, y is the resistive drop. While
off, a blocking switch adds its body-diode drop, or, on a stiff source, the current collapses instead.

| Case | Operating point | Pass | Fail |
| --- | --- | --- | --- |
| battery | ramp as above with the switch on, to CCM with at least 1 A (0.5 A at the duty cap), then forced PWM | every off reading: y at least 0.1 V above both on neighbours, or the current below 30 % of both | an off reading that does neither, with steady neighbours |
| no battery | switch off, low side at its minimum pulse (an asynchronous buck), the duty climbing from its minimum until Vout has risen 1 V (at most to D × Vin = Vout + 3 V); the real-time loop then engages forced PWM, the duty goes above the output and ramps to min(Vin/2, 0.8 × Vbat max) − 3 V | every off reading: y at least 0.1 V above both on neighbours | an off reading below that, with steady neighbours |

Steady neighbours means the two on readings around an off reading agree: y within 0.15 V and, with a battery, the
current within 15 %. With a battery, Vout must also hold:

- the two on readings within 50 mV of each other;
- the off reading at most 50 mV above both;
- the off reading at most 50 mV below both, plus 0.2 Ω times the current's drop while off (a blocking switch lowers
  the charge current, and with it the IR drop on the battery side).

Otherwise the run aborts without a verdict. A Vout reading that moves during the off reading shifts y by the same
amount, which can hide the diode step or fake one.

A switch stuck closed steps 0.00 V. The 0.1 V threshold lies below a hot body diode's drop at a few hundred
microamperes (0.15–0.35 V) and above the error of a settled reading. Without a battery, each turn-off also raises the
duty by 1 V, so a blocking switch leaves the output one diode drop below the new D × Vin.

The variant never lowers the duty with the switch on. The real-time loop owns the switch and these guards, because
reverse current through the closed switch is invisible to a one-direction sensor:

- with a battery, a stop when y falls below −0.3 V, and with the switch on, when the current falls below 30 % of the
  last on reading, at least 0.3 A. The current check starts after the median filter's depth plus the gate's turn-on time in fresh
  current samples (3 + 10 ms × the sample rate).
- without a battery, a stop at a current beyond ±0.5 A, at Vin more than 3 % plus 0.5 V above its value at the start, which only energy
  from the output side can cause, and with the switch on in forced PWM at y below −1 V. Vin and y use the raw
  samples, two in a row, not the filtered values.

Each stop aborts the run, as does a Vin drop of 1 % before a turn-on.

Without a battery, the test runs only on request, never as the daily run. It refuses to start when:

- BMS cell data is fresh,
- a battery has been seen since boot: [BMS data](../guide/charging/bms-integration.md), or Vout above 9 V with the converter off for 2 minutes, so a pack may
  sit behind an open BMS,
- Vbat max is unknown, or
- min(Vin/2, 0.8 × Vbat max) is below Vout + 5 V, or below D × Vin at the minimum duty plus 4 V.

It aborts when BMS data arrives or Vout does not rise within 3 s of the duty reaching its probe limit: a pack holds the output, or an open Vout divider reads
no rise and may hide one. Without the low side, a switch stuck closed cannot pull reverse current from such a pack. A
raised output after a no-battery run does not count as a battery.

A FAIL latches `bf-fail` like a blocks FAIL. A PASS counts as a blocks pass for the verified state, but does not arm
the [low-side clamp](hs-short-check.md#low-side-clamp).

A pack that reconnects without BMS data while the switch is on, at a voltage above D × Vin, back-feeds until Vin rises
(a few samples). With a battery, a sudden rise of the battery voltage right after a turn-on is unobservable for up to
the current check's hold.

### Daily run

Boards with `board.conf::bflow_bat=1` run the test on their own once a day, at the first opportunity
when all of these hold for 60 s:

- MPPT mode, no limiter active, no sweep, no backoff, a battery present,
- the live operating point in CCM, with the current at least 1.5 × the CCM boundary (half the coil ripple), the
  current the test needs: with the switch on, its ramp may climb to this live duty,
- Vin at least 1.2 × Vout and 3 V above it,
- no rectifier calibration, coil measurement, OTA, USB drive or [bsync](../development/sync/beacon-sync.md) owning the PWM period.

The next run is due 20 hours after the last run with a verdict for each phase it ran (two, or one for the toggle
variant) or with a FAIL, at the first opportunity with enough power. An aborted conducts phase does not count as a
run; the blocks pass it may have produced still counts for the verified state. An aborted run, manual or daily,
retries after 30 minutes; the fourth abort in a row waits 20 hours. A refused start waits
5 minutes. The time of the last blocks pass is stored in flash. Without a pass for 36 hours, for example after days
without sun, the switch counts as unverified (also after a reboot without the wall clock): the low-side clamp is off, but conversion continues.

