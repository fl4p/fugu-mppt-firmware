---
title: "LFP charging"
sidebar_position: 1
---


# LFP charging

*Configuration: [`charger.conf`](../../reference/config/charger.md). Mechanism: [Charger](../../internals/charger.md).*

The charger charges a lithium iron phosphate (LFP) pack from the highest cell voltage and the pack current that the
[BMS](bms-integration.md) reports. It keeps every cell below the BMS over-voltage cut-off, ends the charge when the
pack is full, and waits for a set discharge before it charges again. Other lithium chemistries work with a different
`cv_eoc`, `cv_float` and `tail_c_rate`.

## Quick start

1. Connect the BMS feed: `mqtt.conf` `cell_voltages_max_topic` (highest cell) and `ibat_topic` (pack current), or
   Home Assistant entities ([BMS integration](bms-integration.md)).
2. Set the pack in `charger.conf`. An 8s 280 Ah pack with the firmware defaults for the rest:

   ```
   vout_max=29.0
   bat_c=280
   ```

3. Apply with `set-config charger.conf <key> <value>`, then `restart`. The charger reads the file at boot only.
4. Check with `status`: it shows the charger state, the output limit, the highest cell and the age of the BMS data.

`vset <V>` and `iset <A>` change the voltage and current limits at once, until the next reboot; a message on
`mqtt.conf::iout_lim_topic` replaces an `iset` value. `iout_max` limits the converter output (charge plus loads), not
the battery current, and a limit of 0 still allows 0.25 A.

## Charge cycle

1. Bulk (MPPT): the highest cell is below `cv_eoc` (default 3.5 V). The converter delivers all available power up
   to `iout_max`.
2. Absorption: the highest cell reaches `cv_eoc`. The charger lowers the output voltage to hold it there, and the
   current tapers.
3. Termination: the highest cell crosses the termination line on two consecutive BMS frames. The output drops to
   the float voltage `vout_max_fallback` (default cell count × `cv_float`). With the [CV hold](#cv-hold) on, the
   crossing starts the hold instead.
4. Recharge wait: termination holds until the pack has discharged by `recharge_dod` of its capacity, or the highest
   cell sags below float ([Recharge](#recharge-hysteresis-dod-based-release)).

The termination line runs from `cv_float` (default 3.325 V) at zero current to `cv_eoc` at the tail current
`tail_c_rate × bat_c`. The current that places the line is the recent peak charge current, decaying over about
2 minutes, so a passing cloud does not end the charge. A highest cell to the right of the line means the pack is full:

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 600 410" font-family="sans-serif" font-size="12">
  <text x="300" y="20" text-anchor="middle" font-size="14" font-weight="bold">LFP cell termination line</text>
  <text x="300" y="38" text-anchor="middle" font-size="11" fill="#666">firmware defaults: cv_float = 3.325, cv_eoc = 3.5, tail_c_rate = 0.05</text>
  <polygon points="80,350 80,50 320,50 320,100 110,350" fill="#c8e6c9" />
  <rect x="80" y="50" width="480" height="300" fill="none" stroke="#999" />
  <line x1="80" y1="350" x2="560" y2="350" stroke="black" stroke-width="1.5" />
  <line x1="80" y1="50" x2="80" y2="350" stroke="black" stroke-width="1.5" />
  <g text-anchor="middle">
    <line x1="80" y1="350" x2="80" y2="355" stroke="black" /><text x="80" y="370">3.30</text>
    <line x1="200" y1="350" x2="200" y2="355" stroke="black" /><text x="200" y="370">3.40</text>
    <line x1="320" y1="350" x2="320" y2="355" stroke="black" /><text x="320" y="370">3.50</text>
    <line x1="440" y1="350" x2="440" y2="355" stroke="black" /><text x="440" y="370">3.60</text>
    <line x1="560" y1="350" x2="560" y2="355" stroke="black" /><text x="560" y="370">3.70</text>
  </g>
  <text x="320" y="395" text-anchor="middle">Highest cell voltage (V)</text>
  <g text-anchor="end">
    <line x1="75" y1="350" x2="80" y2="350" stroke="black" /><text x="72" y="354">0.00</text>
    <line x1="75" y1="275" x2="80" y2="275" stroke="black" /><text x="72" y="279">0.015</text>
    <line x1="75" y1="200" x2="80" y2="200" stroke="black" /><text x="72" y="204">0.030</text>
    <line x1="75" y1="125" x2="80" y2="125" stroke="black" /><text x="72" y="129">0.045</text>
    <line x1="75" y1="50" x2="80" y2="50" stroke="black" /><text x="72" y="54">0.060</text>
  </g>
  <text x="20" y="200" text-anchor="middle" transform="rotate(-90 20 200)">Charge current (C-rate)</text>
  <polyline points="80,350 110,350 320,100 320,50" fill="none" stroke="#1565c0" stroke-width="2.5" />
  <text x="110" y="130" fill="#2e7d32" font-weight="bold">still charging</text>
  <text x="430" y="320" fill="#888" font-style="italic">terminated</text>
</svg>

`cv_ceiling` (default `cv_eoc` + 0.05 V) latches termination at any current after two frames, as a backstop for an imbalanced pack.
[Termination line](../../internals/charger.md#termination-line) gives the formula and why the defaults sit below the
Nordkyn reference line.

## Tail current {#the-tail_c_rate-parameter}

`tail_c_rate` is the current, as a fraction of capacity, at which the line reaches `cv_eoc`.

| Chemistry                                                                                                                                                       | `tail_c_rate` |
|-----------------------------------------------------------------------------------------------------------------------------------------------------------------|---------------|
| LFP (default)                                                                                                                                                   | `0.05`        |
| Sanyo/Panasonic NCR18650GA (67 mA / 3500 mAh, [spec sheet copy at a reseller](https://www.orbtronic.com/content/Datasheet-specs-Sanyo-Panasonic-NCR18650GA-3500mah.pdf)) | `~0.02`       |
| EVE INR18650 (no cited source; check the datasheet)                                                                                                             | `0.033`       |

A larger value terminates earlier, at a higher current, and leaves more headroom against overcharge. A smaller value
charges closer to full. For unknown cells keep `0.05`.

## Recharge {#recharge-hysteresis-dod-based-release}

LFP voltage is nearly flat near full, so the charger releases termination on discharged charge, not on voltage. It
charges again when either condition holds:

- The pack has discharged `recharge_dod × bat_c` since the last full charge (default 0.20, about 56 Ah on 280 Ah).
- The highest cell stays below `cv_float − recharge_vfloor_band` (default 0.05 V) for 4 BMS frames.

A higher `recharge_dod` means deeper cycles and less time at full; 0.10–0.30 is common off-grid. With several chargers
on one pack, set `mqtt.conf::bat_charge_topic` (with Home Assistant, `ha.conf::bat_charge_entity`) so they all count
from the BMS and release together. A software reset (restart, crash, OTA) keeps the termination while the BMS remaining
charge reports and the last full charge is younger
than `full_charge_interval`; a power loss starts the charger not terminated
([Termination after a reboot](../../internals/recharge-release.md#termination-after-a-reboot)).

## Missing data

:::warning Set `bat_c` on any battery system
Without `bat_c` the termination line and the cell feedback are disabled; only the `cv_ceiling` latch remains. The output sits at `vout_max_fallback`,
open-loop on the Vout reading, and the highest cell is not individually limited.
:::

Cell data older than 180 s counts as stale. The output limit then drops to `vout_max_fallback − vout_offset_max`
(over 600 s when the last highest cell was below `cv_float` + 50 mV), and
a pack that is terminated, in a CV hold or near `cv_eoc` gets no charge until the data returns: the converter switches
off. [Stale cell data](../../internals/bms-feeds.md#stale-cell-data) gives the rules.

## Optional features

All are off by default.

### CV hold {#cv-hold}

At high current the cell's internal resistance crosses the line before the pack is full. With `cv_hold_max_s` > 0
the charger holds the highest cell at `cv_eoc` and lets the current taper; it terminates once the current stays below
the tail current for `tail_hold_s` (180 s), or after `cv_hold_max_s`. `status` shows `CV HOLD (<s>s, ilim <A>A)`.
See [CV hold](../../internals/cv-hold.md).

### Top balancing {#top-balancing}

A balancer only equalizes cells at the top of the curve. With `balance_interval` (days) set, the charger holds the
pack in a CV hold for `balance_hold_s` (7200 s), or until the cell spread is at or below `balance_delta` when
`mqtt.conf::cell_voltages_delta_topic` is set. Holiday mode, stale BMS data, a recent stop on `cv_ceiling` and,
with `bat_temp_topic`, a pack above 35 °C defer the run. `balance` shows the state,
`balance now` and `balance skip` override it. See [Top balancing](../../internals/charger.md#top-balancing).

### Partial-charge ceiling {#partial-charge-ceiling-partial_charge}

A lower average state of charge is the best-evidenced lever for LFP life ([LFP longevity](../../internals/lfp-longevity.md)).
With `partial_charge` (for example `0.8`) the charger stops a recharge at that fraction of full and holds the pack
there, covering the loads. It charges to full every `full_charge_interval` days for balancing. `status` shows
`PARTIAL HOLD (load-following)`. See [Partial-charge hold](../../internals/partial-charge-hold.md).

### Holiday mode {#holiday-auto-mode-holiday_charge}

With `holiday_charge` and `holiday_ibat` set, the charger detects days on which the pack barely discharges and then
applies `holiday_charge` as the ceiling (`0.6` cycles the pack between about 50 and 60 %). Set `holiday_ibat` to
about 1.5 × the pack's idle discharge current. `holiday on|off|auto` overrides the detection. See
[Holiday detection](../../internals/partial-charge-hold.md#holiday-detection).

### Pack temperature {#pack-temperature-bat_temp_}

With `mqtt.conf::bat_temp_topic` set, the charger stops charging below `bat_temp_min` (0 °C) and derates the current
from `bat_temp_derate` (45 °C) to zero at `bat_temp_max` (55 °C). See
[Pack temperature](../../internals/charger.md#pack-temperature).

### Parallel chargers {#parallel-chargers}

Several chargers can feed one pack from the same BMS data. Set `ibat_pack_max` to limit their sum. See
[Several chargers on one battery](bms-integration.md#several-chargers-on-one-battery) and
[Parallel chargers on one pack](../../internals/charger.md#parallel-chargers-on-one-pack).

## Further reading

- [`charger.conf` reference](../../reference/config/charger.md): every key, its default and validation.
- [Charger internals](../../internals/charger.md): control loops, timings and edge cases.
- [BMS integration](bms-integration.md): the cell, current and charge feeds.
- [LFP longevity](../../internals/lfp-longevity.md): what the settings trade off.
- [Charging Marine Lithium Battery Banks](https://nordkyndesign.com/charging-marine-lithium-battery-banks/): the
  termination model.
