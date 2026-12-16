---
title: Charger
sidebar_position: 5.5
description: "How the charger decides termination, holds the top of charge, releases for recharge and limits the pack current."
---

# Charger

*Configuration: [`charger.conf`](../reference/config/charger.md), [`mqtt.conf`](../reference/config/mqtt.md)*

The charger (`src/charge/charger.h`) sets the output voltage and current limits of the converter from the BMS data:
the highest cell voltage, the pack current, and optionally the remaining charge, cell spread and pack temperature.
[LFP charging](../guide/charging/lfp-charging.md) describes the settings; this page describes how the charger
uses them. [BMS integration](../guide/charging/bms-integration.md) covers the data feed.

## Termination line

`Li_ChgTerminationCondition` implements the termination line of
[Charging Marine Lithium Battery Banks](https://nordkyndesign.com/charging-marine-lithium-battery-banks/): a straight
line in the (current, voltage) plane from `cv_float` at zero current to `cv_eoc` at the tail current
`tail_c_rate × bat_c`. As a per-current threshold:

```
r           = (cv_eoc - cv_float) / (tail_c_rate * Cbat)
v_term(ibat) = cv_float + ibat * r       (clamped at cv_eoc)
```

With the defaults (`cv_eoc` 3.5 V, `cv_float` 3.325 V, `tail_c_rate` 0.05) and a 280 Ah pack,
r = 0.175 V / 14 A = 12.5 mΩ. [Charge cycle](../guide/charging/lfp-charging.md#charge-cycle) plots the line for these
defaults.

The charger declares termination when the highest reported cell voltage
is above `v_term` on two consecutive BMS cell frames (`termCond.update()` runs
once per cell frame) while the pack is not discharging (`ibat` above
−0.02 × `tail_c_rate` × `bat_c`). The line is evaluated only while both the cell
voltages and `ibat` are fresh. The `cv_ceiling` backstop (default `cv_eoc` + 0.05 V) also needs two consecutive frames,
regardless of current.

The current that places the line is the recent peak of the battery current, decaying with a time
constant of 2 minutes, not the instantaneous value. When the charge current drops suddenly, for example
under a passing cloud, the cell voltage needs minutes to relax, and an instantaneous line would
drop below it at once and end the charge early.

The Nordkyn article states the manufacturer termination condition for LFP as 3.65 V at 0.033C (older cells) or 0.05C
(newer cells), and about 3.37 V as the resting voltage of a fully charged cell; its own table puts the tail at 3.5 V at
0.015C and 0.023C. The firmware defaults lie below that line: 3.5 V at 0.05C, which the article calls a conservative
charging voltage, and 3.325 V at zero current, its suggested voltage for supplying loads without charging. Termination
thus comes earlier, trading some capacity for less time at full charge.

Setup fails and the converter stays off if `cv_eoc` is below `cv_float`, `cv_ceiling` is below `cv_eoc`, or
`cv_hold_band` is not positive. With the CV hold or top balancing enabled, `cv_hold_band` must also be smaller than
`cv_eoc − cv_float`.

## Absorption target

The termination line only *decides* termination. It is not a setpoint.

The EOC feedback loop (`BatteryCharger::_updatePackVoltagePinning`) lowers the
pack-voltage pin whenever the highest cell is above its target. That target is
the fixed `cv_eoc` while charging and `cv_float` once terminated. The pin may
fall to `vout_max_fallback − vout_offset_max` (default 0.6 V below the float
target), so a converter whose Vout reading is high still pulls the highest
cell down.

The target must not be the current-dependent `v_term`. Lowering the pin
reduces the current, which lowers `v_term`, which lowers the pin again, until
the current is zero and the line trips at `cv_float`, a premature termination.

## Stale cell data

Cell voltages older than 180 s count as stale. The charger then limits the output to `vout_max_fallback` −
`vout_offset_max` on its own Vout reading. When the data drops out mid-charge with the highest cell below
`cv_float` + 50 mV (and `bat_c` set), the limit ramps down from the bus voltage over 600 s instead. A terminated
pack, a CV hold, or a cell within 50 mV of `cv_eoc` switches the converter off. Before the data turns stale, a late
cell frame in bulk caps the output at the bus voltage and halves the current.
[BMS feeds](bms-feeds.md#stale-data-and-fallback) describes these rules, and
[stale near full](bms-feeds.md#stale-near-full) how a converter switched off this way starts again.

## Recharge release

With fresh BMS cell and current data, a terminated charger charges again after a net discharge of `recharge_dod` ×
`bat_c`, taken from the BMS remaining charge (`bat_charge_topic`, or the charge of a Home Assistant or BLE BMS source)
or else its own `ibat` integrator, or once the
highest cell stays below `cv_float` − `recharge_vfloor_band` for 4 consecutive cell frames.
[Recharge release](recharge-release.md) covers the counters and BMS re-seeds.

## Termination after a reboot

A software reset keeps the termination latch in RTC memory. With the BMS remaining charge reporting and a full charge
younger than `full_charge_interval`, the latch returns on the first cell frame, unless the update changed the RTC
layout; see [Termination after a reboot](recharge-release.md#termination-after-a-reboot) for all conditions and the
start-up.

## Parallel chargers on one pack

When several chargers feed one pack and the pack is terminated, usually only
one of them drives the bus. A converter drives the bus while it is enabled
and above its minimum duty. The others sit at minimum duty, and charging into
a full pack would only fight that converter. A charger that does not drive
the bus therefore pins its target at the float floor
(`vout_max_fallback - vout_offset_max`) and delivers no current.

While the BMS reports the pack discharging (pack current below −1 A), the load
is larger than what the driving charger supplies. The idle charger then joins
at the float target (`vout_max_fallback`) and helps cover the load. It returns
to the floor once the pack current rises above +0.5 A, or when the BMS current
goes stale. The join target is fixed, so a converter that is off overnight
does not build up a higher setpoint.

Set `bat_charge_topic` (with Home Assistant, `ha.conf::bat_charge_entity`) so that all chargers leave termination
together (see
[Recharge release](recharge-release.md#deficit-from-the-bms)).

## Start while full

A terminated pack with fresh cell data blocks the start-up sweep of a stopped
converter, for example at dawn, because the sweep would push a charge pulse into
the full pack.

The converter starts anyway while the BMS reports the pack discharging, with the
[join](#parallel-chargers-on-one-pack) thresholds (below −1 A, back above
+0.5 A), and the highest cell is below `cv_float`. A pack still above float
after a full charge discharges toward it first.

While joined, an output-current limit steers the pack current toward 0 A, so the
converter covers the load. Until the first BMS frames correct it, a start can
briefly charge the pack by up to 2 A per converter.

The current limit works as follows:

- it is in place before the converter may start, at the converter's own output
  current plus 2 A, which also caps the start-up sweep;
- each BMS current frame moves it by −0.25 × the pack current, never more than
  2 A above the own output current and never below 0.25 A;
- it drops to 0.25 A while the BMS current is stale and the cell data fresh;
- it stays after the pack stops discharging (a stopped converter then stays
  off), and ends when termination releases or the cell data goes stale (then the
  converter is held off, see [stale near full](bms-feeds.md#stale-near-full)).

The limit works on the BMS current, so it holds also when the converter's Vout
reads low and the float target (`vout_max_fallback`) would let current into the
pack. Once running, the converter stays on until low light or a protection trip
stops it.

## CV hold

With `cv_hold_max_s` > 0 (default 0, off), a crossing of the termination line within `cv_hold_band` of `cv_eoc`
enters a CV hold instead of terminating. The charger regulates the pack current from the BMS data so that the
highest cell stays at `cv_eoc` while the current tapers. It terminates on the tail current, the hold timeout, the
ceiling or after 600 s of stale data; it returns to charging without terminating when the sun goes.
[CV hold](cv-hold.md) covers the loops, the approach, the exits and stale data, and the
[load-step cap](load-step-cap.md) the output-current cut when a load switches off near the top.

## Top balancing

An active cell balancer equalizes the cells only while they sit at the top of
the charge curve, where the voltage separates them. With `balance_interval` > 0
(days, default 0, off) the charger periodically holds the pack there long
enough for the balancer to work. Time at the top ages LFP cells, more so when
warm (see [LFP longevity](lfp-longevity.md)), so the run is
infrequent, bounded, and deferred when the pack is warm.

A run is due once the last completed run is `balance_interval` days old. While
it is due:

- The partial-charge ceiling does not hold, as when `full_charge_interval`
  expires. Holiday mode defers the run instead (see below), so its ceiling
  stays.
- A crossing of the termination line within `cv_hold_band` of `cv_eoc` enters
  the [CV hold](cv-hold.md), also with `cv_hold_max_s` = 0. The tail and the
  `cv_hold_max_s` timeout do not end it.
- The time the highest cell spends within `cv_hold_band` of `cv_eoc` adds up
  across charge sessions (a cloudy day, a sunset) until it reaches
  `balance_hold_s` (default 7200 s).
- With `mqtt.conf:cell_voltages_delta_topic` configured, the run also completes
  when the BMS cell spread is at or below `balance_delta` (default 0.01 V) on 3
  frames in a row while the cell is in band. A delta older than 60 s does not
  count.

When the run completes, the hold ends through its normal exits: with
`cv_hold_max_s` = 0 the charger terminates at once and marks the pack full.
The ceiling and sun-gone exits of the hold apply unchanged; they do not
complete the run. A run that stops on the ceiling, in the hold or in its
[approach](cv-hold.md#approach), stays pending with its in-band time but is deferred for
a quarter of `balance_interval`, at least 20 h, so the next charge ends
normally (the `balance` reason is `ceiling`). `balance now` clears the
deferral; a software reset keeps it.

Stale BMS data pauses the run's hold, as in any [CV hold](cv-hold.md#stale-pause):

- The paused time counts neither as in-band time nor as session time.
- A pause that ends in termination leaves the run pending with its in-band
  time; it resumes on the next charge.

Limits and deferral:

- A single session ends after 2 × `balance_hold_s` in the hold (for example
  when the PV cannot keep the cell in band) through the normal hold exits. The
  run stays pending with its in-band time. A software reset during a session
  does not restart this count.
- The run is deferred while holiday mode is on, while the hottest fresh pack
  sensor is above 35 °C (the top of the LFP storage range; it resumes below
  33 °C), and while the BMS cell or current data is stale. A deferred run that
  is already holding ends the hold through its normal exits and keeps its
  progress; stale data pauses it instead (see above). With `mqtt.conf:bat_temp_topic` configured but no fresh
  temperature (each sensor expires after one hour), the run is deferred as well;
  without a configured temperature topic there is no temperature deferral.
- A pack that is already terminated when the run becomes due is not released
  for it; the run happens on the next charge.
- The age of the last run, the in-band time, the session time and a ceiling
  deferral survive a software reset. After
  a power loss the age counts from boot, so a run is never due right after
  power-on.

The console command `balance` shows the state (off, days to the next run, due,
running or the deferral reason, and the in-band time); `balance now` makes a
run due, `balance skip` marks it done. During a run `status` reports
`CV HOLD balance (<in band>/<balance_hold_s>s, ilim <amps>A)`. The telemetry
fields `chg` and `bal` carry the same state and in-band time
([Telemetry fields](../reference/telemetry-fields.md#chg)). Parallel
chargers on one pack each run their own balance hold on the same BMS data, with
the same current regulation as the CV hold.

## Partial-charge hold

With `partial_charge` and `bat_c` set and live BMS data, the charger stops short of full after a full charge and
holds the pack at that ceiling by load-following until it is `recharge_dod` below it; every `full_charge_interval` days it
charges to full. `holiday_charge` applies a ceiling automatically while the pack barely discharges for days.
[Partial-charge hold](partial-charge-hold.md) describes both.

## Pack temperature

When `mqtt.conf:bat_temp_topic` is configured (up to four BMS sensors), the
charger limits the pack current by temperature:

- If the coldest sensor is below `bat_temp_min` (default 0 °C), the same
  load-follower as the partial hold holds the pack current at zero. Loads are
  still served from PV, and discharging a cold pack is fine. The cold hold has
  no voltage floor, so a cold pack may sit at any SoC; on cold entry and while
  discharging, the pin tracks within 0.01 V of `Vout` while driving the bus and
  never steps up without bus authority, preventing `vpack_pin` wind-up to
  `Vbat_max` during overnight or weak-PV discharge (a sudden downward shift in
  the `Vout` reading still takes BMS frames to pull down). The hold releases
  2 °C above `bat_temp_min`.
- If the hottest sensor is above `bat_temp_derate` (45 °C), the load-follower
  regulates the BMS *pack* current to `iout_max` scaled linearly down to zero
  at `bat_temp_max` (55 °C). Because it
  regulates the pack current and not this converter's output, it holds on a
  shared bus, where neither converter can tell the load from the sibling.
  The derate applies while charging only. A terminated pack holds float as at
  any temperature.
- Without a live `ibat` (no topic, or the stream stopped for 180 s), both
  fall back to an output-current limit: 0.25 A when cold, and the derated
  `iout_max` when hot.

The charger drops a sensor whose reading is outside −40…100 °C. Each sensor
expires an hour after its last frame. With none left, the policy switches off
(as without a sensor). Without a topic, nothing changes.

## Pack current cap

With `ibat_pack_max` set, every charger on the BMS adjusts its output-current
limit from the same `ibat` frames, so the pack charge current of all chargers
together stays at or below the cap.
[Total charge current](../reference/config/charger.md#total-charge-current)
describes the rules. The cap is off without a fresh `ibat`. The CV hold and the
load-follower holds also cap their pack-current target at `ibat_pack_max`.
