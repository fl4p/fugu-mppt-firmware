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

Cell voltages older than 180 s count as stale, and the output is limited to
`vout_max_fallback` − `vout_offset_max`, open-loop on the Vout reading. The
margin covers a Vout reading that is low by up to `vout_offset_max`, which
would otherwise charge a full pack past float with no cell feedback to stop
it.

If the data goes stale
before termination (with `bat_c` set) and the last highest cell was below
`cv_float` + 50 mV, the limit ramps instead of dropping at once: it starts at the bus
voltage plus 0.1 V (at most the previous limit) and ramps down to
`vout_max_fallback` − `vout_offset_max` over 600 s, so the charger does not fall below a charging
pack.

### Late cell frames

Bulk charging uses the last cell value until it turns stale after 180 s. Near the top of charge, that
can push the highest cell past `cv_ceiling`. The charger therefore learns the interval of the cell
frames as a decaying maximum of the gaps between them, leaving out gaps over 60 s. A feed that sends
every 12 s settles at about 12 s.

A frame is late when none has arrived for three learned intervals, bounded to 20–180 s. While bulk
charging with a late frame, the output limit is capped at the lower of the averaged bus voltage and
the present Vout reading, plus 0.1 V. The cap only goes down, also while the converter has no Vout
authority, until the next frame lifts it. If the data turns stale instead, the
[stale cell data](#stale-cell-data) rules start from the capped limit. Until two frames have arrived
within 60 s of each other, there is no interval and bulk runs until the 180 s timeout.

The averaged bus voltage lags the rising bus in bulk, so the cap usually sits below the bus. Holding
the bus voltage itself at the knee can charge the highest cell past `cv_ceiling` as the current
tapers. A late frame can therefore stop the converter until the next frame arrives or the data
turns stale.

The voltage cap relies on the converter's own Vout reading. A reading that drops once the cap
limits the converter follows the cap down and keeps the current flowing. The late frame therefore
also limits the output current to half of its value when the frame went late (at least 0.25 A).
The voltage cap then holds its value instead of following the bus, which the lower current pulls
down; a sweep or mode change that releases it caps again from the bus. If the data turns stale, the [stale cell data](#stale-cell-data) ramp starts from that held
value. The current limit ends with the next frame or when the data turns stale.

### Stale near full

Without cell feedback, a Vout reading that is low by more than
`vout_offset_max` would charge a full pack past float. The converter therefore
switches off when the cell data goes stale and one of these holds:

- the charger is terminated;
- a [CV hold](#stale-pause) runs or is paused;
- the last highest cell was within 50 mV of `cv_eoc`;
- after a software reset, a kept termination latch waits for its first cell frame.

Loads run from the pack while it is off. A release needs no person and
repeats for as long as the cell data stays stale:

| Release | Condition | Runs until |
|---|---|---|
| Fresh cells | cell data arrives again | normal charging |
| Discharge | the BMS pack current shows `recharge_dod` × `bat_c` discharged, integrated without a gap of 25 s or more between frames | half of it is back, or the last pack-current frame is 25 s old |
| Idle voltage | output below 0.05 A and Vout below `N_cells` × (`cv_float` − 0.1 V) for 30 min | this unit has put out `recharge_dod` × `bat_c`, or 10 min |

The discharge count covers every unit on the pack. The idle-voltage release
uses only the unit's own readings, so it also works when the whole BMS feed is
gone. A heavy load can pull the bus below its threshold while the pack is still
near full. The run limit then bounds the charge, and the next idle check, once
the load is gone, keeps the converter off.

A load that keeps returning gets one run per 30 min it holds the bus low. Each
run adds at most `recharge_dod` × `bat_c`, or the unit's current limit for
10 min, per unit, and there is no limit across runs. Whether the load removes
more than that depends on the current it takes to pull the bus below the
threshold, which the unit cannot measure without the BMS. Without `bat_c` only
the 10 min limit applies. While a release runs, the stale limits above apply.
Manual duty (`dc N`) and PSU mode are not held off.

A software reset keeps the hold-off, including one already released by
discharge or idle voltage: after the reset the converter stays off until fresh
cell data or the release rules above restart it. A pack terminated at the
reset also returns held off until its first cell frame, and when the
restored latch is later dropped because the BMS data went stale, the
converter is held off the same way. A power-on boot has no
retained state and starts with the stale limits above.
The stop logs `backoff 4s [stale-full]`, and `status` adds
`OFF (BMS stale near full)` to the charger state.

With the cell data gone, neither the repeated runs nor a power-on boot need a
second limit to keep a full pack in range. Both charge under the stale limit,
`vout_offset_max` below `vout_max_fallback`, where a full pack takes almost no
current. They charge it past `vout_max_fallback` only when the Vout reading is
also low by more than `vout_offset_max`. A cell that then rises to its limit
still trips the BMS's own over-voltage cut-off, which does not depend on the
data feed.

## Recharge release

The charger releases termination after a set amount of net discharge, not on
cell voltage alone. LFP cells discharge nearly flat: a 1 % SoC drop from full
can take voltage from 3.45 V down to 3.35 V. Releasing termination on
`vcell_high < cv_float` alone therefore causes micro-cycling at the top of
charge. The charger oscillates between "terminated" and "charging" every few
minutes while the cells barely move.

To measure that discharge, the charger integrates `-ibat` over time (positive =
pack discharging) and tracks Ah-since-the-last-full event. Termination releases
when either of these conditions holds:

- Ah condition (primary): `ahSinceFull > recharge_dod * Cbat`. With the
  default `recharge_dod = 0.20` and a 280 Ah pack, this is ~56 Ah of net
  discharge before recharge is permitted.
- Voltage floor (fallback): `vcell_high < cv_float - recharge_vfloor_band`
  (band default 0.05 V) for 4 consecutive BMS cell frames. That is 3.275 V with
  the firmware defaults and 3.32 V with `cv_float=3.37`. This condition catches
  integrator drift, a wrong `Cbat`, or a missing BMS, any of which would
  otherwise leave the charger stuck terminated while the pack is genuinely
  empty.

With `mqtt.conf:bat_charge_topic` set, the charger takes the deficit from the
BMS remaining-charge counter instead, as long as that value is fresh (a frame
within the last 120 s). The charge is sampled on every cell frame, and the
reference is the sample on the frame that latched termination.

Chargers that
share one BMS therefore compute the same deficit and release on the same cell
frame. With independent integrators, small differences let one charger release
first. Its charging then pulls the other's deficit back below the threshold, so
that one stays terminated until the next full charge. The release compares the
deepest deficit since the last full charge, so a sibling that starts charging
cannot undo a release that is already due. If the BMS charge goes stale, the
integrator takes over.

While a charger is terminated, its full point follows the BMS charge up. On a
cell frame where the BMS deficit is negative (a sibling charged the pack past
the reference), the reference moves to that frame's BMS charge and the deepest
deficit is cleared. Two chargers on one BMS that both see that peak thus end on
the same reference, even when only one of them latched again after more
charge, for example on the cell ceiling or a hold timeout.

A charger that
misses the peak frame (stale BMS data) keeps its lower reference. The
`ibat` integrator fallback does not follow. After the release the reference
stays where it is, so charge added during a recharge does not delay the next
release. The raised reference is the one saved for a reboot.

Some BMSs re-seed their remaining charge, for example to 90 % of the nominal
capacity after a reconnect. The charger treats a step as a re-seed when no
battery current could cause it: the change since the previous BMS value
exceeds 200 A (the pack maximum) times the time between the two values, plus
0.5 Ah, and that time is at most 120 s. The time counts as at least 12 s (one BMS
publish period), so values that arrive late, in a batch or twice still pass.

- A re-seed is logged as `BMS charge re-seed ...`. Its step is replaced by the
  `ibat` estimate for that one window (the integrated `ibat`, plus the last
  `ibat` for time without data, limited to 200 A), and the difference is kept
  as an offset.
- Every other change passes unchanged, whatever the `ibat` rate or timing.
- The error at a re-seed is that of the `ibat` estimate over the one window,
  at most the change in current times the window.

The reference saved for a reboot is stored in the BMS's own scale together
with the offset, so an absorbed step does not reappear after a restart.

The last BMS value, the offset and the time of that value are also kept in RTC
memory across a software reset or a panic, task and interrupt watchdog
included (not a power loss, brownout or other reset). The first value after a reboot is checked against it
with the same bound. The time between the two comes from the RTC slow-clock
counter and includes the reboot. A re-seed during a reboot is then replaced by
the `ibat` received since the boot, or 0 A without one. The RTC time counts as
unknown, and the value as real, when it is shorter than the time since boot
(the counter restarted).

Some re-seeds are taken as real charge or discharge:

- a re-seed after a gap of more than 120 s between BMS values, a reboot
  included;
- a re-seed during a reboot after a power loss, brownout or other reset that
  may restart the RTC clock, or with an unknown RTC time;
- a re-seed during a reboot when the reference was last saved by a firmware
  without this check (after a rollback);
- a re-seed small enough for 200 A to explain, for example up to 1.2 Ah
  within 12 s, or a 3.8 Ah step after a 69 s gap.

A downward one can release termination early; the next full charge sets a new
reference. An upward one delays the release by its size. While terminated, the
part of it above the reference moves the reference up instead; that delay is
then at most the deficit before the step. A single wrong value above the
reference that is taken as real keeps the reference raised after the value
returns, so the release comes that much early (up to 1.2 Ah at the 12 s
spacing).

The charger re-zeroes the integrator on every termination event. The
integrator counts the "deficit since the last known full" and recalibrates
itself each cycle, so it does not have to be a precise long-term SoC gauge.

The integrator is RAM-only. The BMS reference of the last full charge is kept
in RTC memory across a software reset (not a power loss), so the BMS-based
deficit continues from that full point.

## Termination after a reboot

A software reset (restart, panic, OTA update) also keeps the termination latch
in RTC memory. The charger comes back terminated when all of these hold:

- it was terminated at the reset;
- the BMS reference of that full charge and the last BMS remaining charge were
  kept (`mqtt.conf:bat_charge_topic` reporting);
- the full charge is younger than `full_charge_interval`. Its age includes the
  time the converter was down, and later saves keep that time in it. The
  downtime comes from the RTC tick count since the last save before the reset,
  converted at this boot's clock calibration plus 1 % and 1 s. While this
  boot's calibrated tick period is at most 0.99 % shorter than the average
  period over the downtime, the age can only come out too high.

The latch is kept only between builds that store it in the same RTC layout.
The first OTA update to a build with a new layout, and a rollback to a build
with an older one, start not terminated.

The latch returns with the first cell frame. Until then the output glides to the
float voltage as on any boot, and a further reset keeps the saved latch. From
that frame on the output stays at float, also during the `ibat` warm-up. Both
release conditions apply from the first evaluated frame, and the DoD counts from
the full charge before the reset, not from the boot.

A restored latch is kept only while those release conditions can run. It is
released when, 120 s after the restore, the cell or `ibat` data is still
missing or has gone stale, and when the BMS remaining charge is not live once
`ibat` is fresh.

A restored latch blocks the start-up sweep like any other latch while the BMS
data is fresh (see [Start while full](#start-while-full) for the exception).
While the latch is pending, the boot sweep waits for the BMS
data, as a start after a shutdown does. When the first cell frame arrives after
that 12 s wait, the converter may already run, and the restore then stops it.

The control loop stops any start while a restored latch holds with fresh cell
data and the pack is not discharging, so the converter stays off until the latch
releases or a start while full is allowed. The sweep would
stop at the float cap, but a Vout reading that is low while converting would put
the real bus above float and charge the full pack.

In all other cases the charger starts not terminated, as after a power loss. It
charges until termination latches again (within two cell frames if the pack is
still full). That termination re-zeroes the counter, and from then on both
release conditions apply as usual.

Termination needs the pack current, which takes about eight `ibat` frames to
settle after a boot. If a cell frame in that gap shows the highest cell within
30 mV of `cv_eoc`, the charger limits its output current to 0.25 A until the
termination line has run on two cell frames. A sibling charger may hold the
pack at the top meanwhile, and a full-power start would push it over
`cv_ceiling`. Without an `ibat_topic` this idle ends 120 s after boot.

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

Set `bat_charge_topic` so that all chargers leave termination together (see
[Recharge release](#recharge-release)).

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
  [stale-BMS](#stale-cell-data) float target applies).

The limit works on the BMS current, so it holds also when the converter's Vout
reads low and the float target (`vout_max_fallback`) would let current into the
pack. Once running, the converter stays on until low light or a protection trip
stops it.

## CV hold

At a high charge current the internal resistance raises the highest cell
above the line long before the pack is full. With `cv_hold_max_s` > 0 (default 0, off) the
line crossing does not terminate. The charger enters a CV hold instead: it
holds the highest cell at `cv_eoc` and lets the current taper.

The crossing enters the hold only with the highest cell within `cv_hold_band`
of `cv_eoc`, where the tail exit can end it. At a low `ibat` the line sits near
`cv_float`: a load or a cloud takes most of the PV current, or a restart or a
BMS data gap has cleared the line's peak-current memory. A cell still relaxing
from a higher current then crosses it far below the top. Below the band the
charger keeps charging, and the [approach](#approach) limits the current on
the way up.

The hold regulates the pack charge current from BMS data only. The output
voltage limit stays at `vout_max` as a protection ceiling, so an error of the
converter's own Vout reading cannot shift the regulated cell voltage. Two
loops run on the BMS frames:

- Cell loop, on each cell frame: the pack-current target is the measured
  `ibat` plus $K (cv\_eoc - vcell\_high)/r$, where
  $r = (cv\_eoc - cv\_float)/(tail\_c\_rate \cdot bat\_c)$ is the cell
  resistance implied by the termination line (12.5 mΩ for 280 Ah with the
  defaults, see above).
  $K$ is 1.5 with the cell above `cv_eoc` and 0.5 below it.
- Look-ahead, part of the cell loop: the polarization of a nearly full cell
  builds over minutes, so a cell below `cv_eoc` that still rises has no room
  left. Within 60 mV of `cv_eoc`, a cell that rose faster than 0.25 mV/s
  (3 mV per 12 s frame) on two frame pairs in a row, beyond the ohmic step of
  the `ibat` change (1.5 mΩ, the cell's step within a frame), uses its voltage
  projected 36 s ahead at that rate instead of the present one. $K$ follows the sign of this projected
  error, so a cell still below `cv_eoc` can get the downward gain. The rate is
  taken over the frames' arrival times. A pair less than 3 s or more than 30 s
  apart (lost frames, a burst) starts the count of two pairs again. The 3 s
  bound leaves room for the jitter of a BMS that sends every 4 s. A falling
  cell is never a rise: after a current cut the ohmic step can overstate the
  drop, and such a pair starts the count again. When `ibat` and the cell both
  rose but the ohmic step turns the pair into a fall, the pair is skipped: no
  look-ahead on it, and the next pair counts with the one before.
- Current loop, on each `ibat` frame: the converter's output-current limit
  moves by 0.25 × (target − `ibat`). Upward steps are at most 2 A, and the limit
  stays at most 2 A above the converter's own output current, so it does not
  wind up while the PV power is short and the returning sun does not push the
  cell over `cv_eoc`. The limit never goes below 0.25 A.
- During an MPP sweep the current loop holds its limit: the sweep starts from
  zero output current, which would otherwise pull the limit down to 2 A. A hold
  or approach that begins during a sweep starts at the tail current.

The output current includes the house load ($i_{out} = i_{bat} + i_{load}$);
regulating `ibat` with the limit as the integrator lets a load step settle
within a few `ibat` frames, without waiting for the cell voltage to move. The
limit starts at the output current when the hold begins, or keeps the limit of
the [approach](#approach), so entering the hold does not step the output. In PSU mode the limit stays where it is. A colder or
hotter pack than the temperature policy allows lowers the target to its
pack-current limit, and `ibat_pack_max` caps it as well.

The target is the constant `cv_eoc`, for the same reason as in
[Absorption target](#absorption-target):
a target that follows the current would walk the current down to zero.

### Approach

Near the top of charge the cell voltage keeps rising for minutes after the
current drops, and cell frames arrive seconds apart. A hold that starts at
full current overshoots `cv_eoc`. The charger therefore starts the current limit
before the line crossing.

When the highest cell comes within 30 mV of
`cv_eoc` while the pack current is above the tail current
(`tail_c_rate × bat_c`, the line's current at `cv_eoc`), the output-current
limit drops at once to the output current scaled by tail current / `ibat`. The
cell loop then raises it again at the slow gain. The approach lasts until the
hold begins, termination latches, the BMS data goes stale, or the pack
discharges. It applies only where a line crossing enters the hold
(`cv_hold_max_s` > 0 or a balance run).

A hold that begins at a low `ibat` starts without an approach limit, and its
cell loop alone would let the limit follow the output current when the sun
returns. Such a hold keeps the cut pending and applies it once, the same way,
when the pack current rises above the tail current with the cell in the band.

### Hold exits

The hold ends in one of these ways:

- Tail: the BMS pack current stays below `tail_c_rate × bat_c` and the highest
  cell stays within `cv_hold_band` (default 0.02 V) of `cv_eoc` for
  `tail_hold_s` (default 180 s) without a break. The band test rejects a low
  current caused by clouds or a load: then the cell falls below the band and
  the tail timer restarts. The charger terminates and marks the pack full.
- Timeout: the hold has lasted `cv_hold_max_s`. The charger terminates and logs
  a warning.
- Ceiling: the highest cell reaches `cv_ceiling` on 2 consecutive frames. The
  charger terminates at once, as without the hold.
- Stale BMS data: the cell voltage or the pack current is older than 180 s. The
  hold [pauses](#stale-pause). It terminates without marking the pack full
  only if the data stays stale for 600 s more.
- Sun gone: the highest cell stays below `cv_float` for 4 consecutive frames.
  The charger returns to charging without terminating, so a cloudy afternoon
  does not end in a false "full".

### Missing BMS frames

While BMS frames are missing, the hold runs blind: neither loop nor the ceiling check
sees the pack. Once the newest cell or current frame is older than 20 s, the
current limit decays from `iout_max` towards its 0.25 A floor with a 20 s time
constant (with the default `iout_max` of 20 A, below 1 A about 80 s after
the last frame), during the hold and its approach.

The
floor is safe however many chargers share the pack, and it matches where the
180 s expiry ends anyway. Fresh frames resume the regulation from the decayed
limit, so the current ramps back up at the upward step limit instead of
stepping. The 180 s expiry and its exits do not change.

### Load steps

When a load that the converters cover switches off, its current moves into
the pack at once, between two cell frames. With a 30 A load the cell's ohmic
step alone is 40–65 mV. The BMS current frames arrive every few seconds, more
often than the cell frames, so on each current frame the charger predicts the
highest cell from the last cell frame:

$$v_{pred} = vcell\_high + R \cdot (ibat - ibat_{cell})$$

- $R$ is 1.5 mΩ per cell: in field data the cell moved by 0.8–2.3 mΩ times
  a pack-current step of 10 A or more within 1–5 s (median 1.37 mΩ).
- $ibat_{cell}$ is the current frame just before the cell frame. The two
  topics arrive independently, so a step between that frame and the next one
  may already be in the cell value. If the cell rose by at least half of
  $R$ times that step since the previous cell frame, $ibat_{cell}$ is the
  frame after the cell frame instead. The step counts once.
- If $ibat_{cell}$ is 4 A or more above the current paired with the previous
  cell frame, the cell's rise per ampere between the two cell frames
  (limited to 1.5–4.5 mΩ) replaces $R$ until the next cell frame.
- If $v_{pred}$ is above `cv_eoc` + 10 mV, a cap on the output current drops
  at once by this converter's share (its output current over the pack
  current, at most 1) of the current above that level. The cut is at most
  the rise in pack current since the previous cell frame: a cell that is
  high without a step is left to the hold and approach loops.
- The cap takes each excess once per cell frame. Later current frames
  before the next cell frame cut only by what the excess has grown since.
  Before the second cell frame after a start there is no earlier pairing
  to bound the cut, and the cap does not cut.

The cap is separate from the [approach](#approach) and hold limits: the
output current is the lowest of them, and the cap never arms, disarms or
replaces the approach cut. Each later cell frame raises the cap by its room
below `cv_eoc` + 10 mV (converted with $R$), and the cap ends once it is
more than 2 A above the converter's output current.

The prediction runs while the hold runs, and in bulk whenever the approach
could start (hold or balance run enabled, fresh BMS cell and current data,
not terminated, not in a partial or cold hold, not discharging). It does not
run during an MPP sweep or in PSU mode, and not while this converter's
output current is zero, negative or unknown. It uses no Vout reading.

The cap can hold the cell below `cv_eoc`. With a true cell resistance below
$R$, or when a step that is already in the cell value rose by less than half
of $R$ per ampere, the prediction overestimates the cell and the cap cuts
more than needed.

Each cell frame then raises the cap by its room: a cell
10 mV below `cv_eoc` frees about 13 A per cell frame. In bulk the cap keeps
the current below what the approach would allow until then. While the cap
limits the output, the hold and approach loops see a lower output current
and their limit follows it down, so after the cap ends the current comes
back at their rate.

In simulation with a cell resistance of 0.8–1.2 mΩ, 8 of 32 load-off runs
spent up to about 2 minutes longer below `cv_eoc` − 5 mV than without the
prediction.

The share assumes the pack current is the converters' output. With a load
still on the bus the pack current is lower, so each converter's share is
overstated: two converters can together cut up to twice the excess.

The hold has two known overshoot limits:

- Re-entry: a BMS data gap or a cloud dip lets the highest cell fall below
  the approach band, and its polarization relaxes. When the data or the sun
  comes back, the polarization rebuilds faster than the cell loop lowers the
  current, and the cell overshoots `cv_eoc` by about 20 mV (measured). The
  peak stays below the ceiling cutoff (3.55 V with `cv_eoc` at 3.50 V).
- Load steps: the [prediction](#load-steps) acts on the
  first current frame after a step, so the ohmic step lasts until then (up
  to one current-frame interval plus one charger period). In simulation, a
  30 A load step in the hold took the cell to 3.571 V; from the next current
  frame on it stayed at or below 3.525 V (3.543 V without the prediction).
  The peak itself does not change.

When the hold ends in termination, the output voltage limit glides from the
bus voltage as the converter reads it to the float voltage, so the output does
not step. After termination the float and recharge rules above apply
unchanged. `status` reports `CV HOLD (<seconds>s, ilim <amps>A)` during the
hold.

Parallel chargers on one pack each run their own hold on the same BMS data,
without coordination. The gains are sized for that:

- All chargers compute the same pack-current target from the same frames, so
  the cell loop gain does not add up. Its proportional part has a gain per
  frame of $K R/r$, with $R$ the cell's resistance within a frame, and must
  stay below 1 with a frame of lag: downward for $R < r/1.5$ (8.3 mΩ at
  280 Ah with the defaults), upward for $R < 2r$.
- A model fitted to a field charge of a 245 Ah LFP pack near the top has
  2.1 mΩ at once plus a polarization that follows the current with a 410 s
  time constant and grows with the charge put in. At a 3.50 V hold its
  incremental resistance is about 23 mΩ once settled, but it builds by less
  than 3 % in a 12 s frame, so $R$ is about 3 mΩ, well inside both bounds.
  The slow upward gain keeps the polarization that relaxes after a current cut
  from being read as room for more current.
- The look-ahead lies outside that bound. It acts only near `cv_eoc` and
  only on a sustained rise, and lowers the target. Each lower current shrinks
  the next rise, so the look-ahead lets go by itself. The measured `ibat` step
  is taken out of the rise, so a current step is not read as a rise or fall of
  the cell.
- With ideal current tracking, a fixed target and inactive caps, N chargers sum
  to a gain of 0.25 N per `ibat` frame: 0.5 for two. The smaller correction damps
  the response when the BMS reports current one frame late. This approximation
  does not establish stability of the full cell and converter control loops.
- A charger whose Vout sensor reads wrong regulates the same pack current as
  the others; the reading only matters at the `vout_max` ceiling.

### Stale pause

When the BMS cell voltage or pack current goes stale (older than 180 s)
during a hold, the hold pauses instead of terminating:

- The charger leaves the hold. With stale cell data it switches the
  converter off ([stale near full](#stale-near-full)) and loads run from the
  pack; with only the pack current stale it holds the float fallback, as a
  termination would: the output voltage limit glides from the bus voltage to
  the float voltage and the hold's current limit is dropped. It does not mark
  the pack full.
- With fresh cell and current data again, the hold resumes on the next cell
  frame. Its current limit restarts at the output current and ramps up, so
  the output does not step. The hold time stops during the pause, so
  `cv_hold_max_s` counts only the time in the hold. The tail timer starts
  again.
- Data still stale 600 s into the pause (780 s after the last frame)
  terminates the charger without marking the pack full. The float and
  recharge rules apply from there.

A broker, network or BMS-publisher outage of a few minutes thus costs the
hold only the gap. During the pause, `status` reports
`CV HOLD paused, BMS stale (<seconds>s, ilim <amps>A)` with the hold time
before the pause, and the telemetry
field `chg` reports 1.

A software reset ends the pause. After the reset the hold starts anew, with
a new hold time, once the BMS data is fresh and the highest cell crosses the
line within the band again.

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
  the [CV hold](#cv-hold), also with `cv_hold_max_s` = 0. The tail and the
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
[approach](#approach), stays pending with its in-band time but is deferred for
a quarter of `balance_interval`, at least 20 h, so the next charge ends
normally (the `balance` reason is `ceiling`). `balance now` clears the
deferral; a software reset keeps it.

Stale BMS data pauses the run's hold, as in any [CV hold](#stale-pause):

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

The charger can stop short of full to lower the average SoC, which is the
best-evidenced LFP lifetime lever (see
[LFP longevity](lfp-longevity.md)). Recharge hysteresis alone
keeps the pack in the 80–100 % window.

The partial-charge ceiling works as follows:

- After a termination (the only point where the Ah counter is known to be at
  zero), charging stops once `ahSinceFull <= (1 - partial_charge) * Cbat`. The
  charger then holds the pack there by load-following: on every BMS `ibat`
  frame, the pin steps by up to 20 mV (4 mV/A, 0.2 A deadband) so the pack
  current goes to a small target and the converter covers the load only.
- The charger trims the target by the Ah error (±1 A at 2 Ah off the ceiling),
  so a BMS current offset inside the deadband cannot walk the SoC away over the
  week.
- The hold starts from the measured bus voltage and only steps while the
  converter drives the bus (not at night).
- The pin may fall to
  `n_cells * (cv_float - recharge_vfloor_band) - vout_offset_max` and rise to
  `Vbat_max`. If the load exceeds the PV, the pin sits at `Vbat_max` and the
  pack discharges normally.
- The hold releases when the deficit exceeds the ceiling by `recharge_dod`
  (the pack cycles between `partial_charge - recharge_dod` and
  `partial_charge`).
- Every `full_charge_interval` days, the charger drops the ceiling and charges
  the pack to full for BMS balancing.
- A software reset (restart, crash, OTA update) keeps the age of the last full
  charge and the BMS remaining charge at that point in RTC memory. With
  `mqtt.conf:bat_charge_topic` reporting, the hold continues after such a reset
  from the BMS charge. Otherwise, and after a power loss, the deficit counter
  starts unknown and the charger charges to full first.
- The hold needs live BMS data. If the cell-voltage or the `ibat` stream stops
  (180 s), the charger drops the hold and falls back to its ordinary behaviour.
  It re-engages the hold when the data returns.
- Unlike termination, the hold does not block the dawn start. The converter
  has to run to serve the loads, and the pin keeps the pack current at zero.

`status` reports `PARTIAL HOLD (load-following)`, the ceiling, and the age of
the last full charge. The stuck watchdog treats the hold like termination. Sweeps
and peak scans run once the converter has tracked below the load for 60 s
without a sustained limit; while the Vout limiter holds the pin they wait (see
[sweep gating](mppt-tracker.md#when-the-tracker-does-not-sweep)).

The configuration must satisfy `0 < recharge_dod < partial_charge`. Otherwise,
the release band would reach below 0 % SoC. Without `bat_c`, the ceiling is
disabled.

### Holiday detection

A pack that is cycled every day benefits from charging to full; a pack that
barely moves for days, for example while the owner is away, only sits at the
top. With `holiday_charge` set, the charger detects such quiet periods and
applies a ceiling automatically:

- The charger measures the mean discharge current of the pack in consecutive
  24 h windows on its own uptime clock: the Ah discharged while the BMS `ibat`
  was below −0.2 A, divided by the time it was. Charging is ignored, so a full
  charge is not counted as activity, and neither is discharge caused by the
  hold itself while it drains the pack down to the ceiling. A window is quiet
  when this mean (taken over at least 2 h) stays below `holiday_ibat`.
- A window is only evaluated when live `ibat` data covered at least 80 % of it
  (a gap of more than 60 s between frames counts as not covered) and, if the
  pack discharged for 2 h or more, the `ibat` reading changed in at least 5 %
  of the frames (a stuck reading is not quiet). A covered window with almost no
  discharge counts as quiet. A window that fails these
  checks neither counts nor resets the streak. Before holiday mode is on, two
  such windows in a row reset the streak; once it is on, missing data never
  ends it (without fresh BMS data the hold is off anyway, and the next
  evaluated window decides).
- After `holiday_days` quiet windows in a row, the ceiling `holiday_charge`
  applies (the lower of `holiday_charge` and `partial_charge` if both are set).
  It works like the partial-charge ceiling above, including the hold and the
  periodic full charge every `full_charge_interval` days, but the hold
  releases `holiday_band` (instead of `recharge_dod`) below the ceiling.
- With `holiday_charge=0.6` and the default `holiday_band` of 0.1, the pack
  cycles between about 50 and 60 % SoC. That lies on the same calendar-aging
  plateau as lower storage levels and below the step near 70 % (see
  [LFP longevity](lfp-longevity.md)), and it keeps several
  days of base-load reserve. The hold refills towards the ceiling at no more
  than 1 A, so a base load that discharges more overnight than that refills
  during the day slides the pack down to the release point, where normal
  charging takes it back up to the ceiling.
- Holiday mode ends when a window closes with a mean at or above
  `holiday_ibat`, or earlier, as soon as the running window has discharged for
  3 h at a mean above 1.2 × `holiday_ibat`. The pack then charges to full again
  (or to `partial_charge`).
- The holiday state, the quiet-day streak and the console override survive a
  software reset (RTC memory), not a power loss.

Set `holiday_ibat` to about 1.5 times the pack's idle discharge current (standby
consumers, BMS, inverter idle), measured from the BMS current on days when the
installation is unattended. Below the idle current holiday mode never engages;
far above it, normal use counts as quiet. There is no default: the mode
refuses to load without it.

The console command `holiday on|off|auto` overrides the detection: `on` applies
the holiday ceiling now, `off` disables it, and `auto` returns to the detection.
`status` shows the holiday state, the mode, the quiet-day streak, the
unevaluated windows and the discharge time and mean current of the running
window. The configuration must satisfy `0 < holiday_band < holiday_charge`;
without `bat_c` the auto mode is disabled.

## Pack temperature

When `mqtt.conf:bat_temp_topic` is configured (up to four BMS sensors), the
charger limits the pack current by temperature:

- If the coldest sensor is below `bat_temp_min` (default 0 °C), the same
  load-follower as the partial hold holds the pack current at zero. Loads are
  still served from PV, and discharging a cold pack is fine. The cold hold has
  no voltage floor, so a cold pack may sit at any SoC. The hold releases 2 °C
  above `bat_temp_min`.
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
