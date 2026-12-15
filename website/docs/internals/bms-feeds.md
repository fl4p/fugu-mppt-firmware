---
title: BMS feeds
sidebar_position: 5.6
description: "How BMS values reach the charger: payload checks, the BLE advert fallback, how the charger uses the data and what it does when the data is missing."
---

# BMS feeds

*Configuration: [`mqtt.conf`](../reference/config/mqtt.md), [`ha.conf`](../reference/config/ha.md),
[`bms.conf`](../reference/config/bms.md), [`ble.conf`](../reference/config/ble.md),
[`charger.conf`](../reference/config/charger.md)*

The charger takes its battery data from one source, selected by `charger.conf::bms_source`: MQTT topics (the
default), Home Assistant entities (`ha`) or a Bluetooth BMS the converter polls itself (`ble`). The
[BMS integration](../guide/charging/bms-integration.md) guide sets them up.

## Payloads

All MQTT payloads are a plain decimal number, for example `3.412`. The firmware logs and ignores:

- a payload that is not a plain number: empty payloads, text such as Home Assistant's `unavailable`, numbers with a
  unit such as `3.4V`, `nan` or `inf`;
- a payload of 32 bytes or more;
- a value out of range: a cell or pack voltage ≤ 0, or a negative current limit, charge or cell spread.

Two values are dropped without a log line: a temperature out of range (below), and `bat_capacity_topic` unless
`charger.conf::bat_c=auto`, where only a value outside 1..10000 Ah is logged. A temperature outside −40…100 °C drops
that sensor, and a sensor without a frame for 1 h expires.

An ignored frame on `cell_voltages_max_topic` leaves the last good value in use until it goes stale after 180 s (see
[Stale data and fallback](#stale-data-and-fallback)).

## Data flow

The following diagram shows how the cell voltage and battery current reach the Vout controller, whatever the source:

```mermaid
flowchart LR
  BMS --> V[vcell_high] --> P[pack voltage limit]
  BMS --> I[ibat] --> T[termination / hold]
  V --> T
  P --> C[Vout controller]
  T --> P
```

The charger uses the data in three places:

- Pack voltage limit: the charger adjusts the Vout setpoint so that the highest cell stays at `charger.conf::cv_eoc`,
  instead of charging to `vout_max` blind. See [LFP charging](../guide/charging/lfp-charging.md).
- Termination: the charger evaluates it on each new cell-voltage frame, and only while both the cell-voltage and the
  current feed are fresh. See [Charge cycle](../guide/charging/lfp-charging.md#charge-cycle).
- Cell count: the charger derives it from the charger settings as `floor(vout_max / cv_eoc)`. With `vout_max=auto` it
  detects the count from Vout at boot, and fresh BMS frames must agree with it
  ([Pack detection](../reference/config/charger.md#pack-detection)).

## BLE advert fallback

In builds with `CONFIG_FUGU_WITH_BMS_ADV`, the charger can take the BMS values from BLE advertisements while the
MQTT, Home Assistant or Bluetooth BMS feed is down. batmon-ha broadcasts each sample of one BMS as a short frame. The
frame carries the highest cell voltage, battery current, pack voltage, remaining charge, capacity, cell spread and
two temperatures.

While `ble.conf::bms_adv_key` is set, the converter scans passively for 50 ms every second. It uses the frames only
when:

- a BMS cell source is configured in [`mqtt.conf`](../reference/config/mqtt.md),
  [`ha.conf`](../reference/config/ha.md) or [`bms.conf`](../reference/config/bms.md), so the frames stand
  in for an existing feed;
- that feed has delivered no value for 30 s.

The charger returns to the feed with the feed's first new value of any kind. `ble` shows the scan counters and
whether the frames are in use.

The converter accepts a frame only when:

- its truncated HMAC-SHA256 tag matches the shared key;
- its highest cell voltage is between 1 and 5 V;
- its sample time is newer than the last frame's and within 10 s of the converter's clock.

Without a set clock (after a power-on reset with no network), the converter drops all frames, because their age
cannot be checked. A software restart keeps the clock. As with MQTT, the 180 s
[stale-data](#stale-data-and-fallback) timeout runs from the frame's arrival. batmon-ha withdraws the
advertisement after 60 s without a sample, so a lost BMS link still ends in
[stale data](#stale-data-and-fallback).

## Stale data and fallback

A feed is stale when no message arrived for 180 s. `VCELL_EXPIRATION_TIME_SEC` in `src/charge/charger.h` sets this
timeout, and the same timeout applies to `ibat`. The output voltage limit then depends on the situation:

| Situation | Output voltage limit |
|---|---|
| Cell voltage fresh and `charger.conf::bat_c` set | regulated on the highest cell |
| BMS cell source configured (topic, entity or `bms.conf`), no data yet (boot) | `Vbat_fallback` − `vout_offset_max` |
| Bulk charging, no cell frame for three learned frame intervals (20–180 s) | capped at the bus voltage + 0.1 V, output current at half its value, until the next frame or until the data turns stale ([late cell frames](#late-cell-frames)) |
| Cell data goes stale | glides to `Vbat_fallback` − `vout_offset_max` over 5 s |
| Cell data goes stale while charging: highest cell below `cv_float` + 0.05 V, `bat_c` set, not terminated | held at bus voltage + 0.1 V, lowered to `Vbat_fallback` − `vout_offset_max` over 600 s |
| Cell data goes stale while terminated, in a CV hold, or with the highest cell within 0.05 V of `cv_eoc` | converter off ([stale near full](#stale-near-full)) |
| No BMS cell source, or fresh cells with `bat_c` missing (or `auto` with no capacity yet) | `Vbat_fallback` |

`Vbat_fallback` is `charger.conf::vout_max_fallback`, by default `N_cells × cv_float`. This float voltage does not
overcharge a full pack. Without cell data the limit applies to the converter's own Vout reading, so a configured BMS
whose cells are missing or stale lowers it by `vout_offset_max`: a reading that is low by up to that much then still
keeps the pack at or below float, and a full pack carries the load until the data returns. The effective limit is
never above `charger.conf::vout_max`.

A CV hold at `cv_eoc` pauses with the converter off and resumes on fresh data within 600 s
([stale pause](cv-hold.md#stale-pause)). See also [stale cell data](#stale-cell-data).

Termination, the `partial_charge` hold, and recharge counting need a fresh `ibat` feed. Without it, the temperature
policy falls back to an output-current limit.

### Stale cell limits {#stale-cell-data}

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
- a [CV hold](cv-hold.md#stale-pause) runs or is paused;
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
the 10 min limit applies. While a release runs, the [stale limits](#stale-cell-data) apply.
Manual duty (`dc N`) and PSU mode are not held off.

A software reset keeps the hold-off, including one already released by
discharge or idle voltage: after the reset the converter stays off until fresh
cell data or the release rules above restart it. A pack terminated at the
reset also returns held off until its first cell frame, and when the
restored latch is later dropped because the BMS data went stale, the
converter is held off the same way. A power-on boot has no
retained state and starts with the [stale limits](#stale-cell-data).
The stop logs `backoff 4s [stale-full]`, and `status` adds
`OFF (BMS stale near full)` to the charger state.

With the cell data gone, neither the repeated runs nor a power-on boot need a
second limit to keep a full pack in range. Both charge under the stale limit,
`vout_offset_max` below `vout_max_fallback`, where a full pack takes almost no
current. They charge it past `vout_max_fallback` only when the Vout reading is
also low by more than `vout_offset_max`. A cell that then rises to its limit
still trips the BMS's own over-voltage cut-off, which does not depend on the
data feed.
