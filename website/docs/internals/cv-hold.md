---
title: CV hold
sidebar_position: 5.51
description: "How the charger holds the highest cell at cv_eoc while the current tapers: the cell and current loops, the approach, load steps, the exits and stale BMS data."
---

# CV hold

*Configuration: [`charger.conf`](../reference/config/charger.md), [`mqtt.conf`](../reference/config/mqtt.md)*

The CV hold is part of the [charger](charger.md); [LFP charging](../guide/charging/lfp-charging.md#cv-hold)
describes when to enable it.

At a high charge current the internal resistance raises the highest cell
above the line long before the pack is full. With `cv_hold_max_s` > 0 (default 0, off) the
line crossing does not terminate. The charger enters a CV hold instead: it
holds the highest cell at `cv_eoc` and lets the current taper.

The crossing enters the hold only with the highest cell within `cv_hold_band`
of `cv_eoc`, where the tail exit can end it. At a low `ibat` the line sits near
`cv_float`: a load or a cloud takes most of the PV current, a restart has
cleared the line's peak-current memory, or a BMS data gap has let it decay. A
cell still relaxing from a higher current then crosses the line far below the
top. Below the band the charger keeps charging, and the [approach](#approach)
limits the current on the way up.

## Control loops

The hold regulates the pack charge current from BMS data only. The output
voltage limit stays at `vout_max` as a protection ceiling, so an error of the
converter's own Vout reading cannot shift the regulated cell voltage. Two
loops run on the BMS frames:

- Cell loop, on each cell frame: the pack-current target is the measured
  `ibat` plus $K (cv\_eoc - vcell\_high)/r$, where
  $r = (cv\_eoc - cv\_float)/(tail\_c\_rate \cdot bat\_c)$ is the cell
  resistance implied by the termination line (12.5 mΩ for 280 Ah with the
  defaults, see [Termination line](charger.md#termination-line)).
  $K$ is 1.5 with the cell above `cv_eoc` and 0.5 below it. A
  [look-ahead](#look-ahead) can replace the present cell voltage.
- Current loop, on each `ibat` frame: the converter's output-current limit
  moves by 0.25 × (target − `ibat`). Upward steps are at most 2 A, and the limit
  stays at most 2 A above the converter's own output current, so it does not
  wind up while the PV power is short and the returning sun does not push the
  cell over `cv_eoc`. The limit never goes below 0.25 A.
- During an MPP sweep the current loop holds its limit: the sweep starts from
  zero output current, which would otherwise pull the limit down to 2 A. A hold
  or approach that begins during a sweep starts at the tail current.

The output current includes the house load ($i_{out} = i_{bat} + i_{load}$).
With the limit as the integrator, the `ibat` regulation settles a load step
within a few `ibat` frames, without waiting for the cell voltage to move. The
limit starts at the output current when the hold begins, or keeps the limit of
the [approach](#approach), so entering the hold does not step the output. In
PSU mode the limit stays where it is. A colder or hotter pack than the
temperature policy allows lowers the target to its pack-current limit, and
`ibat_pack_max` caps it as well.

The target is the constant `cv_eoc`, for the same reason as in
[Absorption target](charger.md#absorption-target):
a target that follows the current would walk the current down to zero.

### Look-ahead

The polarization of a nearly full cell builds over minutes, so a cell below
`cv_eoc` that still rises has no room left. Within 60 mV of `cv_eoc`, the cell
loop therefore uses the cell voltage projected 36 s ahead in place of the
present one when the cell rose faster than 0.25 mV/s (3 mV per 12 s frame) on
two frame pairs in a row. The rise counts beyond the ohmic step of the `ibat`
change (1.5 mΩ, the cell's step within a frame), and the projection uses that
rate. $K$ follows the sign of this projected error, so a cell still below
`cv_eoc` can get the downward gain.

The rate is taken over the frames' arrival times. These pairs restart the count
of two pairs, or are skipped:

- A pair less than 3 s or more than 30 s apart (lost frames, a burst) starts the
  count again. The 3 s bound leaves room for the jitter of a BMS that sends
  every 4 s.
- A falling cell is never a rise: after a current cut the ohmic step can
  overstate the drop, and such a pair starts the count again.
- When `ibat` and the cell both rose but the ohmic step turns the pair into a
  fall, the pair is skipped: no look-ahead on it, and the next pair counts with
  the one before.

## Approach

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
when the pack current rises above the tail current with the cell within 30 mV
of `cv_eoc`.

## Hold exits

The hold ends in one of these ways. During a
[top-balancing run](charger.md#top-balancing) the tail and timeout exits do not
apply.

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

When the hold ends in termination, the output voltage limit starts from the bus
voltage as the converter reads it, so the output does not step up. From there
the terminated rules take it to float: while the highest cell is above
`cv_float`, the [EOC feedback](charger.md#absorption-target) lowers it on each
cell frame, otherwise it glides to the float voltage. After termination the
float and [recharge](recharge-release.md) rules apply unchanged. `status`
reports `CV HOLD (<seconds>s, ilim <amps>A)` during the hold.

## Missing BMS frames

While BMS frames are missing, the hold runs blind: neither loop nor the ceiling
check sees the pack. Once the newest cell or current frame is older than 20 s,
the current limit decays from `iout_max` towards its 0.25 A floor with a 20 s
time constant (with the default `iout_max` of 20 A, below 1 A about 80 s after
the last frame), during the hold and its approach.

The floor is safe however many chargers share the pack, and it matches where the
180 s expiry ends anyway. Fresh frames resume the regulation from the decayed
limit, so the current ramps back up at the upward step limit instead of
stepping. The 180 s expiry and its exits do not change.

## Load steps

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
  may already be in the cell value. If the cell's rise since the previous cell
  frame exceeds $R$ times the current change up to $ibat_{cell}$ by at least
  half of $R$ times that step, $ibat_{cell}$ is the frame after the cell frame
  instead. The step counts once.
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

## Overshoot limits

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

## Parallel chargers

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

## Stale pause

When the BMS cell voltage or pack current goes stale (older than 180 s)
during a hold, the hold pauses instead of terminating:

- The charger leaves the hold without marking the pack full. With stale cell
  data it switches the converter off ([stale near full](bms-feeds.md#stale-near-full))
  and loads run from the pack. With only the pack current stale it holds float
  as a termination would: the output voltage limit starts from the bus voltage
  and the hold's current limit is dropped.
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
before the pause, and the telemetry field `chg` reports 1.

A software reset ends the pause. After the reset the hold starts anew, with
a new hold time, once the BMS data is fresh and the highest cell crosses the
line within the band again.
