---
title: Perturb & observe
sidebar_position: 5.2
---

# Perturb & observe

*Configuration: [`tracker.conf`](../reference/config/tracker.md), [`limits.conf`](../reference/config/limits.md), [`converter.conf`](../reference/config/converter.md)*

Perturb & observe (P&O) follows the MPP between [global sweeps](global-sweep.md), in the fast and slow tracking [phases](mppt-tracker.md#phases) of the [MPP tracker](mppt-tracker.md).

`Tracker::update()` (`src/control/tracker.h`) averages power and Vin over one tracker period, then compares the period
mean with the last reference power. These rules set the direction:

- If the power change exceeds the absolute or relative [threshold](#thresholds) and is negative, the direction reverses, unless
  Vin moved more than 1 % against the steering since the last reversal (up while the duty rises, down while it
  falls). Then the drop did not come from the step, and only the reference power follows it. The exception does
  not apply for 3 s after a limiter hand-back (see
  [Plant moving against the step](#plant-moving-against-the-step)).
- After a reversal, the reference power follows the measurement during a [settle window](#settle-window), and the
  tracker does not judge the power change. The filtered power still lags behind the old direction, and the input
  capacitor discharges while Vin falls and charges while it rises, so the output power dips right after a turn
  toward higher Vin. A decision in that window would reverse again, mostly toward lower Vin. A hand-back from a
  limiter to P&O starts the same window.
- If Vin moved by more than 5 % since the last reversal in the steered direction, the direction reverses as well.
  Within 3 s of a limiter hand-back, a 5 % move in either direction counts.
  This handles cloud recovery, because tracking a light transient can drift far from the MPP. The 5 % refers to
  the higher of the two voltages, so a leg down and the following leg up have the same length.
- Below 1 W, the tracker always increases duty.

In low light the power change across one 5 % leg near the MPP is about 1 % of the power, below the
thresholds and close to the current-sensor noise. The tracker then oscillates within the 5 % band around
where it is. The 5 % reference and the settle window keep that oscillation free of a bias toward the battery voltage. A band
measured from each leg's start (5 % down, then 5 % of the lower voltage up) would end every cycle 0.25 % lower,
and judging the power right after a turn would walk Vin down in the same way.

## Power signal

P&O and the [partial peak scan](peak-scan.md) compare power at nearby duty values. They use the filtered
output current times a slow average of the output voltage ($\tau$ = 20 s), not the product of the two filtered
readings. On a battery, or on any load whose voltage does not fall as its current rises, the duty with the most
output current is also the duty with the most output power, so the slow voltage does not move the maximum.

The slow average removes a duty-dependent error of the output voltage reading from the comparison. On one
converter without an RC filter on the output voltage sense, the shunt monitor's bus voltage reading carried a
sawtooth over the duty: about ±0.5 V on 25.6 V, rising over about 80 counts and then dropping. That turned the
product into a P(D) curve with a local maximum on every tooth, about 2 % high. P&O settled on a tooth top and stayed
there, even far below the MPP. The error is systematic, so a larger step or a longer average leaves it in place.

During a sweep and its landing, the voltage average follows the reading at once, so the return pass and the sweep
verdict compare values on the sweep's own scale. If the output current is the virtual one, P&O uses input current
times input voltage.

## Settle window

The window applies in fast mode and lasts until both of these hold, but never longer than 1 s (past that, a
reversal still waits while Vin is more than 1 % against the steering, see
[Plant moving against the step](#plant-moving-against-the-step)):

- The power filter has settled. Each power sensor (current and voltage) has a median of 5, which delays a
  step by 2 samples, and a 2-pass EWMA with span $N$, so each pass has a time constant of $\tau \approx N/2$
  samples. The EWMA step response reaches 99 % after $6.64\,\tau$. At the sensor's sample rate $f_s$, the
  settling time is $t_f = (3.32\,N + 2) / f_s$; a [ripple comb](signal-filters.md#ripple-comb) of $L$ samples adds
  $L + 1$ samples. The slower of the two sensors sets $t_f$. The sample rate is
  the one the sampler uses to tune the sensor's notch filter (see [Signal filters](signal-filters.md)).
- Vin is back at the voltage of the reversal. In low light the input capacitor makes Vin lag the duty by
  about $C V / (2.5\, I)$, for example 0.34 s with 470 µF at 2 W and 60 V. Vin keeps moving in the old
  direction for a moment, then turns. When it gets back to the reversal voltage, the capacitor current has
  mostly reversed. This measures the plant lag directly, so the capacitance does not need to be configured.
  The condition has no deadband.

![Vin and power after a reversal: Vin keeps falling, turns, and is back at the reversal voltage after 600 ms; the filtered measured power drops below the string power](img/mppt-tracker/settle-window.svg)

*Model of a reversal at 2 W: string $P(x) = P_m(1 - 9x^2)$ with the MPP at 60 V, 470 µF input capacitance, converter
conductance ramped at ±12 %/s, power filter median-5 + 2-pass EWMA (span 20, 450 Hz). The filter settles after
152 ms; Vin returns to the reversal voltage after 600 ms, which ends the window. While Vin rises, the measured power
stays below the string power by the capacitor charging power.*

| Power sensor profile                  | $f_s$  | $N$ | $t_f$   |
|---------------------------------------|--------|-----|---------|
| INA226, 1.1 ms conversion             | 450 Hz | 20  | 152 ms  |
| INA226 at its slowest rate            | 200 Hz | 20  | 342 ms  |
| INA226, filter length 60              | 450 Hz | 60  | 447 ms  |
| ADS1015, three muxed channels         | 120 Hz | 60  | 1 s (capped from 1.7 s) |

A limiter hand-back starts the window but does not count as a reversal. For the slow-mode condition it is a
takeover (see [Fast and slow mode](#fast-and-slow-mode)): it ends slow mode, and the tracker continues in fast mode
for at least 30 s after a derate, a CV hold, or a sweep.

The 1 s cap bounds a leg that the tracker walks without judging power, as long as Vin stays within 1 % of the
reversal voltage.

Slow mode skips the settle window. It evaluates every 500 ms, so a window there can only end at an evaluation, and
any window that covers one skips it: the leg runs a whole period longer, and twice as long in total.

Without the window, the first slow evaluation compares against a reference that still carries the filter lag
and the input-capacitor current. That costs little because the slow-mode slew is 25 times slower than in fast
mode. The capacitor power $C V \, dV/dt$ scales with the slew. In slow mode it is a few mW (470 µF at 60 V), below
the slow-mode threshold of 0.15 % of $(P + 5\,\text{W})$, which is 10.5 mW at 2 W.

## MPP record

The tracker keeps its own MPP record. It resets the record (`Reset maxPower <record> (P=<power>)`) in three cases:

- The record is 5 min old.
- The current power is below 85 % of the recorded MPP and the record is more than 30 s old.
- In slow mode above 50 W, the period's mean Vin is more than 2 % away from the slow-mode Vin average (see
  [Slow-mode Vin band](#slow-mode-vin-band)).

A [peak scan](peak-scan.md)'s move and a switch from PSU to MPPT mode also clear the record, without that log line.
A period whose power exceeds the record by 0.5 % replaces it, which includes the first period after a reset.

## Fast and slow mode

| Parameter              | Fast mode | Slow mode |
|------------------------|-----------|-----------|
| Update rate            | 30 Hz     | 2 Hz      |
| Step (control value)   | 0.5       | 0.02      |
| Min. power step, abs.  | 1.0 W     | 0.5 W     |
| Min. power step, rel.  | 1.5 %     | 0.15 %    |

The mode is decided once per tracker period, after the MPP record is updated. The tracker enters slow mode when
all of these hold:

- Power is above 2 W (0.5 W to stay, hysteresis).
- No new MPP was recorded for 30 s.
- The last takeover is more than 30 s ago, and the direction reversed since then. A takeover is a limiter
  hand-back, which includes the end of a sweep's fade or return pass, a scan's move and the start-up.
- The last reversal is less than 45 s ago.

Slow mode ends in these cases:

- A new MPP record (a 0.5 % gain, or the first period after a reset).
- A takeover.
- Power falls to 0.5 W or below.
- 45 s pass after the last reversal. Moving one way for that long means the MPP has moved.
- Above 50 W, Vin moves more than 2 % from the slow-mode Vin average, which resets the record.

The MPP record reset is evaluated before the entry, so the tracker does not enter slow mode in the same period in
which the record is about to be reset. The 5-minute record reset also ends slow mode: the record is at least 30 s
old at entry, so a slow-mode episode lasts at most about 270 s.

On entry to slow mode the tracker returns the distance from the current duty to the duty of the recorded MPP
in place of a step. The control loop applies it like any control value, scaled with the slew rate and the
loop period and capped by the limiters, so the duty moves by a small fraction of that distance. The log shows
the duty before and after that tick (`Slow mode, duty <from> -> <to> (<step>, MPP duty <d>, P=<W>)`).

The console command `speed <x>` (0 ≤ x < 10) scales the tracker step (default 1.0).

## Slow-mode Vin band

A slow step moves the duty by 0.05 % of its range per second, about one count per 500 ms period at the standard
board's 39 kHz. Its effect on power is far below the slow-mode
threshold, so in changing light each decision follows the light, not the P-V slope:

- In rising light every period shows a gain. P&O never reverses and walks the duty one way at about 2 counts/s.
- In falling light every period shows a loss. P&O reverses each period and stays in place.

A step of the battery voltage also moves Vin at a constant duty. In CCM $V_{in} = V_{out}/D$, so a 1.1 V load step
on a 27 V battery moves Vin by about 2.3 V. Slow P&O cannot see that offset on the flat top of the curve.

The MPP voltage barely changes with the light, so slow mode keeps an average of Vin. It starts at the first period
mean after slow-mode entry, once the entry step toward the MPP duty has been applied, and follows the period means
with a time constant of 30 s, so it sits in the middle of the slow-mode limit cycle. The MPP record's own Vin is not
used: it can be from before a fast-mode walk or from an earlier slow-mode episode.

When the period's mean Vin is more than 2 % away from the average, the light or the battery moved the
operating point. The tracker resets its MPP record, which ends slow mode. Fast mode has a large enough step to find
the slope in changing light, and it re-enters slow mode after 30 s without a new MPP record.

| Case | Without the band | With the band |
|---|---|---|
| Rising light from slow mode | duty walks 80–170 counts, Vin 2–4 V off the MPP until the 5 % rule or a scan | fast mode after about 30 s and 1.8 V |
| Battery step at a constant duty | Vin stays 2–3 V off for minutes | fast mode in the next period, back within about 10 s |
| Steady light | slow mode | mostly slow mode |

On a converter with a 55 V MPP the band is 1.1 V. A walk at 2 counts/s (about 0.055 V/s there) leaves it after
about 33 s. In steady light the limit cycle stays inside it; a slow wander of the current reading can still move the
operating point across it.

The band is armed only above 50 W (`Tracker::VinSlowBandMinP`, 100 × the 0.5 W slow-mode threshold). At lower
power the absolute threshold dominates and the slow limit cycle can swing wider than the band, which then trips in
steady light. The average still follows Vin below 50 W, and the 5-minute record age, the 5 % rule and the
peak scan catch a walk there.

## Plant moving against the step

P&O on the duty assumes that Vin follows it: more duty, lower Vin. Near the boundary between DCM and CCM ($D \approx M$) on a
low-impedance output this does not always hold. The switch-node ring after the coil current reaches zero leaves a
current in the coil at the next high-side turn-on, and its value depends on the idle time, which shrinks as the
duty rises.

Over a span of the PWM period just below $D = M$ the extra on-time is cancelled: Vin barely follows the
duty, $P(D)$ is flat with a shallow local maximum whose dip lies below both power thresholds, and at an unchanged
duty Vin can step down by several volts within a fraction of a second.

When such a step comes while the tracker steers Vin up, a 5 % Vin rule that counted moves in either direction
would reverse it toward lower Vin. Repeated, that leaves the tracker on the local maximum, far below the MPP, until
the next sweep. The 5 % rule therefore counts only a move in the steered direction.

A power drop that coincides with such a step could reverse the tracker the same way. As a guard, a power drop does
not reverse while Vin is more than 1 % against the steering.

The 1 % margin keeps reversals on light changes that
move Vin. In DCM the converter input acts like a resistance, so dimming light lowers Vin and power together. Without
a margin, the guard would block every reversal of a leg toward higher Vin and none toward lower Vin, and the
tracker would ratchet up the steep side of the P-V curve. In CCM against a stiff battery, $V_{in} = V_{out}/D$ does
not move with the light, and only the power drops.

Both exceptions start 3 s after a limiter hand-back. The fade back to the sweep's MPP, or the limiter step before
the hand-back, still moves Vin when P&O takes over, so the Vin at the hand-back is no reference. Vin can overshoot
it by more than 1 %, and the direction at the hand-back is that of the last fade step. Blocking reversals there
would hold the tracker off the MPP.

In normal tracking a leg crosses the MPP, so Vin is past the last reversal point when the power drops, and neither
exception changes anything. They do not help a tracker that sits on a flat P-V curve far below the MPP while Vin
follows the duty, for example with bypass-diode humps.

## Thresholds

The tracker reverses when the power change exceeds the absolute threshold $\Delta P_\text{abs}$ or the relative
threshold $\theta_\text{rel}$ applied to $P + 5\,\text{W}$ (only while $P > \Delta P_\text{abs}$), so the smaller of
the two sets the effective relative threshold:

$$
\theta_\text{eff} = \frac{\min\left(\Delta P_\text{abs},\; \theta_\text{rel}\,(P + 5\,\text{W})\right)}{P}
$$

$\theta_\text{eff}$ is larger at low power and smaller at high power. Below about 62 W in fast mode and 328 W in
slow mode the relative term is the smaller one.

In steady light the operating point wanders in a band below the MPP set by the threshold. The resulting threshold
loss is $\theta/3$ to $2\theta/3$ of the power; for the relative thresholds alone:

| Mode | $\theta$ | $\theta / 3$ |
|------|----------|--------------|
| Fast | 1.5 %    | 0.5 %        |
| Slow | 0.15 %   | 0.05 %       |

![Effective relative threshold versus power for fast and slow mode, log-log](img/mppt-tracker/theta-eff.svg)

*$\theta_\text{eff}$ from the tracker's thresholds. The dots mark where the absolute term takes over. The
threshold loss is $\theta_\text{eff}/3$ to $2\theta_\text{eff}/3$.*
