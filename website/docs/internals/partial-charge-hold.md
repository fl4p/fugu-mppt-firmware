---
title: Partial-charge hold
sidebar_position: 5.53
description: "How the charger stops short of full and holds the pack there by load-following, and how holiday detection lowers the ceiling while the pack is idle."
---

# Partial-charge hold

*Configuration: [`charger.conf`](../reference/config/charger.md), [`mqtt.conf`](../reference/config/mqtt.md)*

The hold is part of the [charger](charger.md). LFP charging describes the
[ceiling settings](../guide/charging/lfp-charging.md#partial-charge-ceiling-partial_charge)
and [holiday mode](../guide/charging/lfp-charging.md#holiday-auto-mode-holiday_charge).

The charger can stop short of full to lower the average SoC, which is the
best-evidenced LFP lifetime lever (see
[LFP longevity](lfp-longevity.md)). Recharge hysteresis alone
keeps the pack in the 80–100 % window.

## Charge ceiling

- After a termination (the only point where the Ah counter is known to be at
  zero), charging stops once `ahSinceFull <= (1 - partial_charge) * Cbat`. The
  charger then holds the pack there by load-following: on every BMS `ibat`
  frame, the pin steps by up to 20 mV (4 mV/A, 0.2 A deadband) so the pack
  current goes to a small target and the converter covers the load only.
- At or above the ceiling the target stays at 0 A (0.2 A deadband), so the
  converter covers the load while night or low-PV loads bring an over-full pack
  down; current up to +0.2 A inside the deadband is not corrected above the
  ceiling. Below the ceiling the target rises with the Ah error up to +1 A at
  2 Ah below the ceiling (0.2 A deadband), so while PV covers the load and the
  converter drives the bus without a tighter limit, a small discharge or a
  negative `ibat` drift in the measured deficit refills instead of walking down
  to the release point over the week.
- The hold seeds from the live measured bus voltage and regulates across three
  bus-authority states:
  - **Driving the bus:** upward wind-up is bounded to
    `max(floor, bus + max(0.20 V, 0.01 * bus) + 0.05 Ω * max(target - ibat_raw, 0))`
    (at most `Vbat_max`), where `bus = max(Vout, min(vout_avg, Vout + 0.15 V))`.
    Upward steps are suppressed whenever `ibat_raw` is already more than 0.2 A
    above the target. Outside a sweep, return pass, fade or peak scan, excess
    pin headroom above that cap drops at once when `ibat_raw` is more than 0.2 A
    above the target and trims at most `min(20 mV, 0.1 % of bus)` per frame
    otherwise, so `VoutController`'s derivative term does not enter CV while PV-limited.
  - **Off at night (or in manual PWM or PSU mode):** the pin freezes so
    overnight load does not move it.
  - **Enabled without bus authority** (or held in a Vout-capped no-MPP sweep
    backoff because a sibling charger holds the bus higher): the pin never steps
    down; if `ibat` falls more than the 0.2 A deadband below the target, an
    output-current follower arms and the pin ramps by up to 20 mV per frame
    (4 mV/A) from `max(vpack_pin, Vout - 0.25 V)` up to `Vout + 0.25 V`
    (leaving an already-higher pin unchanged; a saved sweep cap at or below
    `Vout + 0.05 V` clears the backoff early, while a higher cap waits out its
    normal timer) so the floored sibling wakes onto the bus without hunting on a
    load-dependent Vout offset.
- The pin may fall to
  `n_cells * (cv_float - recharge_vfloor_band) - vout_offset_max` and rise up to
  the authoritative headroom cap (or `Vout + 0.25 V` while waking without
  authority), never above `Vbat_max`. If the load exceeds the PV, the converter
  runs uncurtailed in MPPT and the pack covers the remaining load.
- The hold releases when the deficit exceeds the ceiling by `recharge_dod`
  (the pack cycles between `partial_charge - recharge_dod` and
  `partial_charge`).
- Every `full_charge_interval` days, the charger drops the ceiling and charges
  the pack to full for BMS balancing.
- A software reset (restart, crash, OTA update) keeps the age of the last full
  charge and the BMS remaining charge at that point in RTC memory. With a BMS
  remaining charge reporting (such as `mqtt.conf::bat_charge_topic`), the hold
  continues after such a reset from the BMS charge. Otherwise, and after a power loss, the deficit counter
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

With `partial_charge` set, setup fails unless `0 < recharge_dod < partial_charge`,
which keeps the release band above 0 % SoC. Without `bat_c`, the ceiling is disabled.

## Holiday detection

A pack that is cycled every day benefits from charging to full; a pack that
barely moves for days, for example while the owner is away, only sits at the
top. With `holiday_charge` set, the charger detects such quiet periods and
applies a ceiling automatically:

- The charger measures the mean discharge current of the pack in consecutive
  24 h windows on its own uptime clock: the Ah discharged while the BMS `ibat`
  was below −0.2 A (outside the hold's deadband), divided by the time it was.
  Charging is ignored, so a full charge is not counted as activity. A window is
  quiet when this mean (taken over at least 2 h) stays below `holiday_ibat`.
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
  [LFP calendar aging](lfp-calendar-aging.md#soc-steps)), and it keeps several
  days of base-load reserve. The hold refills towards the ceiling with a target
  of up to 1 A (0.2 A deadband), so a base load that discharges more overnight
  than that refills during the day slides the pack down to the release point,
  where normal charging takes it back up to the ceiling.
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
window. Setup fails unless `0 < holiday_band < holiday_charge`; without `bat_c`
the auto mode is disabled.

