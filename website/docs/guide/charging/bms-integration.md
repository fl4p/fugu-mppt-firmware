---
title: BMS integration
sidebar_position: 3
---

# BMS integration

The charger takes battery data from a BMS and regulates on the highest cell voltage instead of the pack voltage divided
by the cell count.

The firmware reads the BMS from MQTT topics, in builds with `CONFIG_FUGU_WITH_HA_BMS` from
[Home Assistant entities](#home-assistant), and in builds with `CONFIG_FUGU_WITH_BLE_BMS` from a
[Bluetooth BMS](#bluetooth-bms) it connects to itself. Any other BMS on BLE, CAN bus or RS485 connects through a
bridge that publishes plain numbers to MQTT or Home Assistant, for example
[batmon-ha](https://github.com/fl4p/batmon-ha) for Bluetooth BMSes.

## Benefits

With the cell voltages available, the charger keeps the highest cell below the BMS cut-off. This gives:

- no BMS over-voltage cut-off and no disconnect transient,
- more time for cell balancing,
- proper [termination](lfp-charging.md) instead of a trickle charge into a full pack.

Without this data, a BMS may disconnect the battery at any time during charging, for example on a cell over-voltage.
Only the fast shutdown limits the resulting transient at the charger output.

## Quick start

To connect the charger to a BMS, run these console commands with your broker, credentials, and topics:

```
set-config mqtt.conf broker_uri mqtt://<broker-ip>:1883
set-config mqtt.conf username <user>
set-config mqtt.conf password <pass>
set-config mqtt.conf cell_voltages_max_topic <bms>/cell_voltages/max
set-config mqtt.conf ibat_topic <bms>/current
svc rs mqtt
status
```

The topic names depend on your BMS bridge. `status` shows the BMS feed (`vcell_high` with its age, `ibat`).

## Topics

Configure the topics in [`mqtt.conf`](../../reference/config/mqtt.md). All payloads are a plain decimal number, for
example `3.412`. The following table lists the topic keys:

| `mqtt.conf` key | Payload | Used for |
|---|---|---|
| `cell_voltages_max_topic` | highest cell voltage, V | pack-voltage pinning, end-of-charge, termination |
| `ibat_topic` | battery current, A, positive while charging | termination, recharge counter, `partial_charge` hold, temperature derating, `ibat_pack_max` |
| `iout_lim_topic` | output-current limit, A (≥ 0) | overrides `charger.conf::iout_max` at runtime (old name `ibat_lim_topic`) |
| `bat_temp_topic` | pack temperature, °C; up to 4 comma-separated topics | `bat_temp_min` / `bat_temp_derate` / `bat_temp_max` policy |
| `bat_charge_topic` | BMS remaining charge, Ah (≥ 0) | charge deficit since full, shared by all chargers on the BMS; see [recharge hysteresis](lfp-charging.md#recharge-hysteresis-dod-based-release) |
| `bat_capacity_topic` | pack capacity, Ah (1..10000) | `charger.conf::bat_c=auto`, see [capacity from the BMS](../../reference/config/charger.md#capacity-from-the-bms) |
| `bat_voltage_topic` | pack voltage, V | output wiring resistance fit (with `ibat_topic`); see [wire-fault protection](../../reference/config/limits.md#output-wire-fault-protection) |
| `cell_voltages_delta_topic` | cell-voltage spread (max − min), V (≥ 0) | early end of a [top-balancing](lfp-charging.md#top-balancing) run |

A temperature outside −40…100 °C drops that sensor, and a sensor without a frame for 1 h expires.

:::note Non-numeric payloads
The firmware logs and ignores a payload that is not a plain number: empty payloads, text such as Home Assistant's
`unavailable`, numbers with a unit such as `3.4V`, `nan` or `inf`, and payloads of 32 bytes or more. Values out of
range are ignored the same way: a cell or pack voltage ≤ 0, and a negative current limit, charge or cell spread.
An ignored frame on `cell_voltages_max_topic` leaves the last good value in use until it goes stale after 180 s
(see [Stale data and fallback](#stale-data-and-fallback)).
:::

## Home Assistant

For a BMS that Home Assistant already knows, a build with `CONFIG_FUGU_WITH_HA_BMS=y` reads the same values from
Home Assistant entities (service `ha`); the charger uses them when `charger.conf` has `bms_source=ha`. To connect it, run these console commands with your address, token and
entities, and set the remaining entity keys of [`ha.conf`](../../reference/config/ha.md) the same way:

```
set-config ha.conf url http://<home-assistant-ip>:8123
set-config ha.conf token <long-lived access token>
set-config ha.conf cell_voltages_max_entity sensor.<bms>_cell_voltages_max
set-config ha.conf ibat_entity sensor.<bms>_current
set-config charger.conf bms_source ha
svc on ha
restart
```

`ha find` lists Home Assistant instances on the local network with their URLs. Each `mqtt.conf` topic key has an
`ha.conf` entity key with the same role, for example `bat_temp_entity` for `bat_temp_topic`. The service converts
units that differ from the [topic table](#topics), such as mV, mA, mAh, °F and K. With `bms_source=ha` the charger
ignores the `mqtt.conf` BMS topics; `iout_lim_topic` keeps working.

`ha` shows the link and the last value of each entity with its age. `status` shows the values the charger uses.
A steady value goes to the charger again every 10 s while any of the entities reports, see
[Updates](../../reference/config/ha.md#updates).
The converter's own values reach Home Assistant over MQTT, see [Telemetry & Home Assistant](../telemetry/index.md).

## Bluetooth BMS

In builds with `CONFIG_FUGU_WITH_BLE_BMS`, the converter connects to one BMS over Bluetooth (service `bms`) and
polls it, by default every 2 s. The charger uses the values when `charger.conf` has `bms_source=ble`. The client
supports JBD (Xiaoxiang), JK (JK02), Daly and ANT boards from 2021 on, see
[Protocols](../../reference/config/bms.md#protocols), and needs the `ble` service running.

To connect a BMS:

1. Start Bluetooth and look for the BMS:

   ```
   svc on ble
   bms scan
   ```

   `bms scan` lists nearby devices with their addresses and the protocols whose GATT service they advertise.

2. Set the protocol and the address from the scan, select the BLE source and restart:

   ```
   set-config bms.conf type jk
   set-config bms.conf address c8:47:8c:12:34:56
   set-config charger.conf bms_source ble
   svc on bms
   restart
   ```

Most BMS boards accept one connection at a time. While the converter holds the link, batmon-ha or a phone app cannot
reach the BMS, and no other charger gets its values. For several chargers on one battery, use a bridge and the MQTT
topics instead.

`bms` shows the link and the last sample, and `status` shows the values the charger uses. A lost link delivers
nothing, so the [stale-data fallback](#stale-data-and-fallback) applies as for MQTT. See
[`bms.conf`](../../reference/config/bms.md) for the keys and the connection behaviour.

## BLE advert fallback

In builds with `CONFIG_FUGU_WITH_BMS_ADV`, the charger can take the BMS values from BLE advertisements while the
MQTT or Home Assistant feed is down, for example during a broker or Wi-Fi outage. batmon-ha broadcasts each sample
of one BMS as a short frame from a Bluetooth adapter in radio range of the converters (its `fugu_adv` options).
The frame carries the highest cell voltage, battery current, pack voltage, remaining charge, capacity, cell
spread and two temperatures.

Both ends need the same key of 32 hex digits, for example from `openssl rand -hex 16`: batmon-ha's `fugu_adv_key`
and the converter's `ble.conf::bms_adv_key`:

```
set-config ble.conf bms_adv_key <hex key>
svc rs ble
```

While `bms_adv_key` is set, the converter scans passively for 50 ms every second. It uses the frames only when:

- a BMS cell source is configured in [`mqtt.conf`](../../reference/config/mqtt.md),
  [`ha.conf`](../../reference/config/ha.md) or [`bms.conf`](../../reference/config/bms.md), so the frames stand
  in for an existing feed;
- that feed has delivered no value for 30 s.

The charger returns to the feed with the feed's first new value of any kind. `ble` shows the scan counters and whether the
frames are in use.

The converter accepts a frame only when:

- its truncated HMAC-SHA256 tag matches the shared key;
- its highest cell voltage is between 1 and 5 V;
- its sample time is newer than the last frame's and within 10 s of the converter's clock.

Without a set clock (after a power-on reset with no network), the converter drops all frames, because their age
cannot be checked. A software restart keeps the clock. As with MQTT, the 180 s
[stale-data](#stale-data-and-fallback) timeout runs from the frame's arrival. batmon-ha withdraws the
advertisement after 60 s without a sample, so a lost BMS link still ends in
[stale data](#stale-data-and-fallback).

## Data flow

The following diagram shows how the two BMS feeds reach the Vout controller:

```mermaid
flowchart LR
  BMS -->|MQTT| V[vcell_high] --> P[pack voltage limit]
  BMS -->|MQTT| I[ibat] --> T[termination / hold]
  V --> T
  P --> C[Vout controller]
  T --> P
```

The charger uses the data in three places:

- Pack voltage limit: the charger adjusts the Vout setpoint so that the highest cell stays at `charger.conf::cv_eoc`,
  instead of charging to `vout_max` blind. See [LFP charging](lfp-charging.md).
- Termination: the charger evaluates it on each new cell-voltage frame, and only while both the cell-voltage and the
  current feed are fresh. See [Charge cycle](lfp-charging.md#charge-cycle).
- Cell count: the charger derives it from the charger settings as `floor(vout_max / cv_eoc)`. With `vout_max=auto` it
  detects the count from Vout at boot, and fresh BMS frames must agree with it
  ([Pack detection](../../reference/config/charger.md#pack-detection)).

## Stale data and fallback

A feed is stale when no message arrived for 180 s. `VCELL_EXPIRATION_TIME_SEC` in `src/charge/charger.h` sets this timeout,
and the same timeout applies to `ibat`. The following table shows the output voltage limit in each situation:

| Situation | Output voltage limit |
|---|---|
| Cell voltage fresh and `charger.conf::bat_c` set | regulated on the highest cell |
| Cell topic (or entity) configured, no data yet (boot) | `Vbat_fallback` − `vout_offset_max` |
| Bulk charging, no cell frame for three learned frame intervals (20–180 s) | capped at the bus voltage + 0.1 V, output current at half its value, until the next frame or until the data turns stale ([late cell frames](../../internals/charger.md#late-cell-frames)) |
| Cell data goes stale | glides to `Vbat_fallback` − `vout_offset_max` over 5 s |
| Cell data goes stale while charging: highest cell below `cv_float` + 0.05 V, `bat_c` set, not terminated | held at bus voltage + 0.1 V, lowered to `Vbat_fallback` − `vout_offset_max` over 600 s |
| Cell data goes stale while terminated, in a CV hold, or with the highest cell within 0.05 V of `cv_eoc` | converter off ([stale near full](../../internals/charger.md#stale-near-full)) |
| No cell topic, or fresh cells with `bat_c` missing (or `auto` with no capacity yet) | `Vbat_fallback` |

`Vbat_fallback` is `charger.conf::vout_max_fallback`, by default `N_cells × cv_float`. This float voltage does not
overcharge a full pack. Without cell data the limit applies to the converter's own Vout reading, so a configured BMS
whose cells are missing or stale lowers it by `vout_offset_max`: a reading that is low by up to that much then still
keeps the pack at or below float, and a full pack carries the load until the data returns. The effective limit is never above `charger.conf::vout_max`. A CV hold at `cv_eoc` pauses
with the converter off and resumes on fresh data within 600 s ([stale pause](../../internals/charger.md#stale-pause)). See also
[stale cell data](../../internals/charger.md#stale-cell-data).

:::note
`vout_max_fallback` must be greater than `vout_offset_max` (default 0.6 V). The firmware rejects a smaller value,
including `0`, at boot. Setup fails and the converter stays off, with the console available to fix the file. When BMS
data is missing, the converter holds the fallback voltage. There is no setting that stops it instead.
:::

:::warning
Termination, the `partial_charge` hold, and recharge counting need a fresh `ibat` feed. Without it, the temperature
policy falls back to an output-current limit. Check that both feeds are live in `status`.
:::

## Common scenarios

### Several chargers on one battery

Point every charger at the same BMS topics. Each charger regulates independently on the same highest cell voltage.
Set `bat_charge_topic` as well, so that all chargers count the same charge deficit and leave termination together.
Their `charger.conf::iout_max` limits add up; to cap the pack charge current of all of them together, set
`charger.conf::ibat_pack_max` on each charger (needs `ibat_topic`, see
[Total charge current](../../reference/config/charger.md#total-charge-current)).

### Charge current limit from the BMS

Publish the allowed current to the topic in `iout_lim_topic`, for example from a BMS that reduces current near full or
at low temperature. Each message replaces this converter's output-current limit. The `iset` console command and
`charger.conf::iout_max` set the same value. It limits one converter's output, not the pack current: with several
chargers each one needs its share, or use `charger.conf::ibat_pack_max` for the total.

### Link check

To check the BMS link, run these commands:

```
status
svc list
```

`svc list` must show `mqtt` running, and `status` must show a fresh `vcell_high`. For topics the device publishes
itself, see [MQTT topics](../../reference/mqtt.md).

## Further reading

- [LFP charging](lfp-charging.md): what the charger does with the BMS data.
- [`mqtt.conf`](../../reference/config/mqtt.md) and [`ha.conf`](../../reference/config/ha.md): the topic and entity keys.
- [Charger internals](../../internals/charger.md#stale-cell-data): stale data, holds and parallel chargers.
- [MQTT topics](../../reference/mqtt.md): what the device publishes itself.
