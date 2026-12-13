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

All MQTT payloads are a plain decimal number, for example `3.412`. The firmware logs and ignores a payload that is
not: empty payloads, text such as Home Assistant's `unavailable`, numbers with a unit such as `3.4V`, `nan` or `inf`,
and payloads of 32 bytes or more. Values out of range are ignored the same way: a cell or pack voltage ≤ 0, and a
negative current limit, charge or cell spread. Two values are dropped without a log line: a temperature out of range
(below), and `bat_capacity_topic` unless `charger.conf::bat_c=auto`, where only a value outside 1..10000 Ah is
logged. An ignored frame on `cell_voltages_max_topic` leaves the last good
value in use until it goes stale after 180 s (see [Stale data and fallback](#stale-data-and-fallback)).

A temperature outside −40…100 °C drops that sensor, and a sensor without a frame for 1 h expires.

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
MQTT, Home Assistant or Bluetooth BMS feed is down. batmon-ha broadcasts each sample of one BMS as a short frame; the frame carries
the highest cell voltage, battery current, pack voltage, remaining charge, capacity, cell spread and two
temperatures.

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
timeout, and the same timeout applies to `ibat`. The following table shows the output voltage limit in each
situation:

| Situation | Output voltage limit |
|---|---|
| Cell voltage fresh and `charger.conf::bat_c` set | regulated on the highest cell |
| BMS cell source configured (topic, entity or `bms.conf`), no data yet (boot) | `Vbat_fallback` − `vout_offset_max` |
| Bulk charging, no cell frame for three learned frame intervals (20–180 s) | capped at the bus voltage + 0.1 V, output current at half its value, until the next frame or until the data turns stale ([late cell frames](charger.md#late-cell-frames)) |
| Cell data goes stale | glides to `Vbat_fallback` − `vout_offset_max` over 5 s |
| Cell data goes stale while charging: highest cell below `cv_float` + 0.05 V, `bat_c` set, not terminated | held at bus voltage + 0.1 V, lowered to `Vbat_fallback` − `vout_offset_max` over 600 s |
| Cell data goes stale while terminated, in a CV hold, or with the highest cell within 0.05 V of `cv_eoc` | converter off ([stale near full](charger.md#stale-near-full)) |
| No BMS cell source, or fresh cells with `bat_c` missing (or `auto` with no capacity yet) | `Vbat_fallback` |

`Vbat_fallback` is `charger.conf::vout_max_fallback`, by default `N_cells × cv_float`. This float voltage does not
overcharge a full pack. Without cell data the limit applies to the converter's own Vout reading, so a configured BMS
whose cells are missing or stale lowers it by `vout_offset_max`: a reading that is low by up to that much then still
keeps the pack at or below float, and a full pack carries the load until the data returns. The effective limit is
never above `charger.conf::vout_max`. A CV hold at `cv_eoc` pauses with the converter off and resumes on fresh data
within 600 s ([stale pause](charger.md#stale-pause)). See also [stale cell data](charger.md#stale-cell-data).

Termination, the `partial_charge` hold, and recharge counting need a fresh `ibat` feed. Without it, the temperature
policy falls back to an output-current limit.
