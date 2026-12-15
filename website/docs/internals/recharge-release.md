---
title: Recharge release
sidebar_position: 5.52
description: "When a terminated charger charges again: the discharge counter, the voltage floor, the BMS remaining charge, re-seeds, and the termination latch across a reboot."
---

# Recharge release

*Configuration: [`charger.conf`](../reference/config/charger.md), [`mqtt.conf`](../reference/config/mqtt.md)*

This page describes how the [charger](charger.md) leaves termination; [LFP charging](../guide/charging/lfp-charging.md#recharge-hysteresis-dod-based-release)
describes the settings.

The charger releases termination after a set amount of net discharge, not on
cell voltage alone. LFP cells discharge nearly flat: a 1 % SoC drop from full
can take voltage from 3.45 V down to 3.35 V. Releasing termination on
`vcell_high < cv_float` alone therefore causes micro-cycling at the top of
charge. The charger oscillates between "terminated" and "charging" every few
minutes while the cells barely move.

To measure that discharge, the charger integrates `-ibat` over time (positive =
pack discharging) and tracks the Ah since the last full charge. Termination
releases when either of these conditions holds:

- Ah condition (primary): `ahSinceFull > recharge_dod * Cbat`. With the
  default `recharge_dod = 0.20` and a 280 Ah pack, this is ~56 Ah of net
  discharge before recharge is permitted.
- Voltage floor (fallback): `vcell_high < cv_float - recharge_vfloor_band`
  (band default 0.05 V) for 4 consecutive BMS cell frames. That is 3.275 V with
  the firmware defaults and 3.32 V with `cv_float=3.37`. This condition catches
  integrator drift or a wrong `Cbat`, either of which would
  otherwise leave the charger stuck terminated while the pack is genuinely
  empty.

## Deficit from the BMS

With a BMS remaining charge (`mqtt.conf::bat_charge_topic`, or the charge value
of a Home Assistant or BLE BMS source), the charger takes the deficit from that
counter instead, as long as the value is fresh (a frame within the last 120 s). The charge is sampled on every cell frame, and the
reference is the sample on the frame that latched termination.

Chargers that share one BMS therefore compute the same deficit and release on
the same cell frame. With independent integrators, small differences let one charger release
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

A charger that misses the peak frame (stale BMS data) keeps its lower reference. The
`ibat` integrator fallback does not follow. After the release the reference
stays where it is, so charge added during a recharge does not delay the next
release. The raised reference is the one saved for a reboot.

## BMS charge re-seeds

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

## Integrator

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
  kept (a BMS remaining charge reporting, such as `mqtt.conf::bat_charge_topic`);
- the full charge is younger than `full_charge_interval`. Its age includes the
  time the converter was down, and later saves keep that time in it. The
  downtime comes from the RTC tick count since the last save before the reset,
  converted at this boot's clock calibration plus 1 % and 1 s. While this
  boot's calibrated tick period is at most 0.99 % shorter than the average
  period over the downtime, the age can only come out too high.

The latch is kept only between builds that store it in the same RTC layout.
The first OTA update to a build with a new layout, and a rollback to a build
with an older one, start not terminated.

The latch returns with the first cell frame. Until then the converter stays
off, held off as with [stale cells near full](bms-feeds.md#stale-near-full),
and a further reset keeps the saved latch. From
that frame on the output stays at float, also during the `ibat` warm-up. Both
release conditions apply from the first evaluated frame, and the DoD counts from
the full charge before the reset, not from the boot.

A restored latch is kept only while those release conditions can run. It is
released when, 120 s after the restore, the cell or `ibat` data is still
missing or has gone stale, and when the BMS remaining charge is not live once
`ibat` is fresh.

A restored latch blocks the start-up sweep like any other latch while the BMS
data is fresh (see [Start while full](charger.md#start-while-full) for the
exception). While the latch is pending, the boot sweep is deferred and the
hold-off keeps the converter off. If a release of that hold-off (discharge or
idle voltage) has started the converter by the time the first cell frame
arrives, the restore stops it.

The control loop stops any start while a restored latch holds with fresh cell
data and the pack is not discharging, so the converter stays off until the latch
releases or a start while full is allowed. The sweep would stop at the float cap, but a Vout reading that is low while converting would put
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

