---
title: "Charge termination"
sidebar_position: 2
---


# Charge termination

*Configuration: [`charger.conf`](../../reference/config/charger.md). Mechanism: [Charger](../../internals/charger.md).*

The charger ends a charge on a termination line for LFP and other lithium chemistries, as described in
[Charging Marine Lithium Battery Banks](https://nordkyndesign.com/charging-marine-lithium-battery-banks/). It works on
the highest cell voltage and the pack current reported by the [BMS](bms-integration.md), so the charger can keep every
cell below the BMS over-voltage cut-off (and the voltage transient of that disconnect), give the cell balancer time,
and avoid a trickle charge into a full pack.

The line runs from `cv_float` (the "float" voltage) at zero current to `cv_eoc` (the absorption voltage) at the
tail current. A highest cell above the line at the present current means the pack is full:

```
v_term(ibat) = cv_float + ibat * r       (clamped at cv_eoc)
r            = (cv_eoc - cv_float) / (tail_c_rate * Cbat)
```

With the firmware defaults (`cv_eoc` 3.5 V, `cv_float` 3.325 V, `tail_c_rate` 0.05) and a 280 Ah pack,
r = 0.175 V / 14 A = 12.5 mΩ. After termination the output holds the float voltage until the pack has discharged
enough to [recharge](#recharge-hysteresis-dod-based-release).

## Tail current {#the-tail_c_rate-parameter}

`tail_c_rate` is the current, as a fraction of capacity, at which the termination line reaches `cv_eoc`: the tail
current at the absorption voltage. It defaults to `0.05` (LFP).

| Chemistry                            | `tail_c_rate` |
|--------------------------------------|---------------|
| LFP                                  | `0.05`        |
| Sanyo/Panasonic NCR18650GA (67 mA / 3500 mAh, [spec sheet copy at a reseller](https://www.orbtronic.com/content/Datasheet-specs-Sanyo-Panasonic-NCR18650GA-3500mah.pdf)) | `~0.02` |
| EVE INR18650                         | `0.033`       |

The values apply at the firmware's `cv_eoc`. For LFP, the Nordkyn article's tail currents of 0.033C (older cells) and
0.05C (newer cells) are given at 3.65 V; its own table puts the tail at 3.5 V at 0.015C and 0.023C. The default 0.05C
at 3.5 V therefore terminates deliberately earlier than the Nordkyn line (see
[Related parameters](#related-parameters)). The EVE INR18650 value has no cited source; check it against the cell's
datasheet.

- A larger `tail_c_rate` makes termination trigger at a higher current, earlier in the constant-voltage phase. The cell
  is left less fully charged, with more headroom against over-charge.
- With a smaller `tail_c_rate` the charger holds CV down to a smaller tail current. The cell ends closer to full, with
  a narrower cell-voltage tolerance.

For unknown cells, the default `0.05` is the conservative choice. The tail rate leaves the voltage limit unchanged:
the line is capped at `cv_eoc`, and `cv_ceiling` is a current-independent per-cell backstop above it.

## Recharge hysteresis {#recharge-hysteresis-dod-based-release}

LFP cells discharge nearly flat: a 1 % SoC drop from full can take a cell from 3.45 V to 3.35 V. Releasing
termination on cell voltage alone would make the charger switch between "terminated" and "charging" every few
minutes. The charger therefore releases termination on net discharge, with a voltage floor as fallback. It releases when
either condition holds:

- Ah condition: the discharge since the last full charge exceeds `recharge_dod × bat_c`. With the default
  `recharge_dod = 0.20` and a 280 Ah pack, that is ~56 Ah.
- Voltage floor: the highest cell stays below `cv_float - recharge_vfloor_band` (band default 0.05 V) for 4
  consecutive BMS cell frames. This catches a wrong `bat_c` or a missing BMS.

The discharge comes from the BMS remaining charge when `mqtt.conf:bat_charge_topic` is set, otherwise from the
integrated pack current. Set the topic whenever several chargers share one pack, so they release together.

A higher `recharge_dod` releases later: deeper discharges between full charges, fewer cycles, and more time at mid-SoC.
A lower value releases sooner: more frequent topping, more cycle wear, and less time below 100 %. LFP off-grid systems
commonly run 0.10–0.30.

A software reset (restart, crash, OTA update) keeps the termination while `bat_charge_topic` reports and the last full
charge is younger than `full_charge_interval`; a power loss starts the charger not terminated. [Recharge release](../../internals/charger.md#recharge-release) and
[Termination after a reboot](../../internals/charger.md#termination-after-a-reboot) give the details.

## Related parameters

- `cv_eoc`: absorption voltage, where the line meets the tail current (default 3.5 V)
- `cv_float`: float voltage, where the line meets zero current (default 3.325 V)
- `cv_ceiling`: hard per-cell ceiling, default `cv_eoc + 0.05`. It latches termination after 2 consecutive frames at
  or above it, regardless of current.
- `bat_c`: effective pack capacity in Ah. For parallel packs, use the summed Ah (e.g. 2P 280 Ah → 560).
- `recharge_dod`: DoD threshold for releasing termination (see above).
- `vout_max_fallback`: pack output limit without BMS data and float target after termination, default
  `n_cells × cv_float`. The cell count is `floor(vout_max / cv_eoc)`, or detected at boot with `vout_max=auto`.

Setup fails and the converter stays off if `cv_eoc` is below `cv_float`, `cv_ceiling` is below `cv_eoc`, or
`cv_hold_band` is not positive. With the [CV hold](#cv-hold) or [top balancing](#top-balancing) enabled,
`cv_hold_band` must also be smaller than `cv_eoc − cv_float`.

The Nordkyn article states the manufacturer termination condition for LFP as 3.65 V at 0.033C (older cells) or 0.05C
(newer cells), and about 3.37 V as the resting voltage of a fully charged cell. The firmware defaults deliberately lie
below that line: 3.5 V at 0.05C, which the article calls a conservative charging voltage, and 3.325 V at zero current,
its suggested voltage for supplying loads without charging. Termination thus comes earlier, trading some capacity for
less time at full charge.

:::warning Set `bat_c` on any battery system
Without `bat_c`, the termination line and the cell feedback are disabled. The output is held at the pack-level
`vout_max_fallback`, open-loop on the Vout reading, and lowered further by `vout_offset_max` when cell data is stale.
Only the `cv_ceiling` latch can still flag termination, and it does not lower the output. The pack floats near
`cv_float` per cell, does not reach full, and the highest cell is not individually limited.
:::

Cell voltages older than 180 s count as stale. The output limit then drops to `vout_max_fallback − vout_offset_max`.
When the data goes stale before termination with the highest cell below `cv_float` + 50 mV, it ramps there over
600 s instead. A pack that is terminated, in a CV hold or near `cv_eoc` gets no charge until the data returns: the
converter switches off ([stale near full](../../internals/charger.md#stale-near-full)). See
[Stale cell data](../../internals/charger.md#stale-cell-data).

## Parallel chargers

Several chargers can feed one pack, each on the same BMS data. While the pack is terminated, a charger that does not
drive the bus delivers no current; it joins while the pack discharges, to help cover the load. A terminated pack also
keeps a stopped converter off at dawn unless the pack is discharging. See
[Parallel chargers on one pack](../../internals/charger.md#parallel-chargers-on-one-pack) and
[Start while full](../../internals/charger.md#start-while-full).

## CV hold

At a high charge current the internal resistance raises the highest cell above the line long before the pack is
full. With `cv_hold_max_s` > 0 (default 0, off) the line crossing does not terminate. The charger enters a CV hold
instead: it holds the highest cell at `cv_eoc` by regulating the pack current from BMS data, and lets the current
taper.

The hold terminates the charge, and the pack counts as full, when:

- the pack current stays below the tail current with the cell within `cv_hold_band` (default 0.02 V) of `cv_eoc` for
  `tail_hold_s` (default 180 s);
- it has lasted `cv_hold_max_s` (with a warning);
- the highest cell reaches `cv_ceiling` on 2 consecutive frames (at once).

When the highest cell stays below `cv_float` for 4 frames (sun gone), the charger returns to charging instead.

Stale BMS data pauses the hold (stale cell data with the converter off); it resumes when the data returns. Data that stays stale for 600 s more terminates the
charge without counting the pack as full. `status` reports `CV HOLD (<seconds>s, ilim <amps>A)`, or
`CV HOLD paused, BMS stale (...)`. [CV hold](../../internals/charger.md#cv-hold) describes the control loops, the
approach before the hold, and the [stale pause](../../internals/charger.md#stale-pause).

## Top balancing

An active cell balancer equalizes the cells only while they sit at the top of the charge curve. With
`balance_interval` > 0 (days, default 0, off) the charger periodically holds the pack there for the balancer. Time at
the top ages LFP cells, more so when warm (see [LFP longevity](../../internals/lfp-longevity.md)), so the run is
infrequent, bounded, and deferred when the pack is warm.

- A run is due once the last completed run is `balance_interval` days old. It enters the [CV hold](#cv-hold), also
  with `cv_hold_max_s` = 0, and ignores the partial-charge ceiling.
- It completes after `balance_hold_s` (default 7200 s) with the highest cell in band, summed over charge sessions, or
  with `mqtt.conf:cell_voltages_delta_topic` set, once 3 consecutive cell-spread readings during the hold are at or below `balance_delta` (default 0.01 V).
- It is deferred while holiday mode is on, while the pack is above 35 °C (until it is below 33 °C), while a configured
  pack temperature is unavailable, while BMS data is stale, and for `balance_interval`/4 (at least 20 h) after a run
  stopped on `cv_ceiling`. `balance now` ends that last wait.

The console command `balance` shows the state; `balance now` makes a run due, `balance skip` marks it done. During a
run `status` reports `CV HOLD balance (<in band>/<balance_hold_s>s, ilim <amps>A)`. The telemetry fields `chg` and
`bal` carry the same state ([Telemetry fields](../../reference/telemetry-fields.md#chg)).
[Top balancing](../../internals/charger.md#top-balancing) gives the full rules.

## Partial-charge ceiling {#partial-charge-ceiling-partial_charge}

The charger can stop short of full to lower the average SoC, which is the best-evidenced LFP lifetime lever (see
[LFP longevity](../../internals/lfp-longevity.md)).

- After a termination, a recharge stops once the pack is back at `partial_charge` of full (a deficit of
  `(1 - partial_charge) × bat_c` since the last full charge). The charger then holds it there: the converter covers
  the loads and the pack current stays near zero.
- The hold releases `recharge_dod` below the ceiling, so the pack cycles between `partial_charge - recharge_dod` and
  `partial_charge`.
- Every `full_charge_interval` days the charger charges to full for BMS balancing.
- The hold needs live BMS data, `bat_c` (without it, `partial_charge` is ignored with a warning) and a full charge to
  count from; a balance run suspends it. The configuration must satisfy `0 < recharge_dod < partial_charge`.

`status` reports `PARTIAL HOLD (load-following)`, the ceiling, and the age of the last full charge.
[Partial-charge hold](../../internals/charger.md#partial-charge-hold) describes the regulation.

### Holiday auto mode {#holiday-auto-mode-holiday_charge}

A pack that barely moves for days, for example while the owner is away, only sits at the top. With `holiday_charge`
set, the charger detects such quiet periods and applies a ceiling automatically:

- A 24 h window is quiet when the mean current while the pack discharges stays below `holiday_ibat`. Windows with gaps
  in the BMS current data do not count. After `holiday_days` quiet
  windows in a row, the ceiling `holiday_charge` applies like `partial_charge`, releasing `holiday_band` below it.
- With `holiday_charge=0.6` and the default `holiday_band` of 0.1, the pack cycles between about 50 and 60 % SoC.
- Holiday mode ends when a window shows normal use again, or sooner once 3 h of discharge average more than
  1.2 × `holiday_ibat`. The pack then charges to full (or to `partial_charge`).

Set `holiday_ibat` to about 1.5 times the pack's idle discharge current (standby consumers, BMS, inverter idle),
measured from the BMS current on days when the installation is unattended. Below the idle current holiday mode never
engages; far above it, normal use counts as quiet. There is no default: the mode refuses to load without it. The
configuration must satisfy `0 < holiday_band < holiday_charge`.

The console command `holiday on|off|auto` overrides the detection; `status` shows the holiday state and the quiet-day
streak. [Holiday detection](../../internals/charger.md#holiday-detection) describes the window rules.

## Pack temperature {#pack-temperature-bat_temp_}

With `mqtt.conf:bat_temp_topic` configured (up to four BMS sensors), the charger limits the pack current by
temperature:

- Below `bat_temp_min` (default 0 °C), it holds the pack current at zero; loads are still served from PV.
- Above `bat_temp_derate` (45 °C), it derates the pack current linearly to zero at `bat_temp_max` (55 °C).

[Pack temperature](../../internals/charger.md#pack-temperature) describes the fallbacks without a live pack current
and how sensors expire.
