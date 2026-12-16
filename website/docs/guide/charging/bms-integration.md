---
title: BMS integration
sidebar_position: 3
---

# BMS integration

The charger takes battery data from a BMS and regulates on the highest cell voltage instead of the pack voltage divided
by the cell count.

The firmware reads the BMS from one of three sources:

- [MQTT topics](#topics);
- [Home Assistant entities](#home-assistant), in builds with `CONFIG_FUGU_WITH_HA_BMS`;
- a [Bluetooth BMS](#bluetooth-bms) it connects to itself, in builds with `CONFIG_FUGU_WITH_BLE_BMS`.

Any other BMS on BLE, CAN bus or RS485 connects through a bridge that publishes plain numbers to MQTT or Home
Assistant, for example [batmon-ha](https://github.com/fl4p/batmon-ha) for Bluetooth BMSes.

## Benefits

With the cell voltages, the charger keeps the highest cell below the BMS cut-off: no over-voltage disconnect and its
transient at the charger output, more time for balancing, and proper [termination](lfp-charging.md) instead of a
trickle charge into a full pack.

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

The topic names depend on your BMS bridge. `status` must then show a fresh `vcell_high` (with its age) and `ibat`;
if not, check that `svc list` shows `mqtt` running.

## Topics

Configure the topics in [`mqtt.conf`](../../reference/config/mqtt.md). Each payload is a plain decimal number, for
example `3.412`:

| `mqtt.conf` key | Payload | Used for |
|---|---|---|
| `cell_voltages_max_topic` | highest cell voltage, V | pack-voltage pinning, end-of-charge, termination |
| `ibat_topic` | battery current, A, positive while charging | termination, recharge counter, `partial_charge` hold, temperature derating, `ibat_pack_max` |
| `iout_lim_topic` | output-current limit, A (≥ 0) | overrides `charger.conf::iout_max` at runtime (old name `ibat_lim_topic`) |
| `bat_temp_topic` | pack temperature, °C; up to 4 comma-separated topics | `bat_temp_min`, `bat_temp_derate` and `bat_temp_max` policy |
| `bat_charge_topic` | BMS remaining charge, Ah (≥ 0) | charge deficit since full, shared by all chargers on the BMS; see [recharge hysteresis](lfp-charging.md#recharge-hysteresis-dod-based-release) |
| `bat_capacity_topic` | pack capacity, Ah (1..10000) | `charger.conf::bat_c=auto`, see [capacity from the BMS](../../reference/config/charger.md#capacity-from-the-bms) |
| `bat_voltage_topic` | pack voltage, V | output wiring resistance fit (with `ibat_topic`); see [wire-fault protection](../../reference/config/limits.md#output-wire-fault-protection) |
| `cell_voltages_delta_topic` | cell-voltage spread (max − min), V (≥ 0) | early end of a [top-balancing](lfp-charging.md#top-balancing) run |

A payload that is not a plain number (`unavailable`, `3.4V`) or is out of range is ignored; see
[Payloads](../../internals/bms-feeds.md#payloads) for the ranges and which values are logged.

## Home Assistant

A build with `CONFIG_FUGU_WITH_HA_BMS=y` reads the same values from Home Assistant entities (service `ha`). The
charger uses them when `charger.conf::bms_source=ha`. Run these commands with your address, token and entities:

```
set-config ha.conf url http://<home-assistant-ip>:8123
set-config ha.conf token <long-lived access token>
set-config ha.conf cell_voltages_max_entity sensor.<bms>_cell_voltages_max
set-config ha.conf ibat_entity sensor.<bms>_current
set-config charger.conf bms_source ha
svc on ha
restart
```

`ha find` lists Home Assistant instances on the local network. Each topic key has an entity key with the same role
(`bat_temp_entity` for `bat_temp_topic`), and [Entities](../../reference/config/ha.md#entities) lists them with their
units. `ha` shows the link and the last value of each entity with its age; `status` shows the values the charger
uses.

## Bluetooth BMS

In builds with `CONFIG_FUGU_WITH_BLE_BMS`, the converter connects to one BMS over Bluetooth (service `bms`) and
polls it. The charger uses the values when `charger.conf` has `bms_source=ble`. The client supports JBD (Xiaoxiang),
JK (JK02), Daly and ANT boards from 2021 on ([Protocols](../../reference/config/bms.md#protocols)) and needs the
`ble` service running.

To connect a BMS:

1. Start Bluetooth and look for the BMS:

   ```
   svc on ble
   bms scan
   ```

2. Set the protocol and the address from the scan, select the BLE source and restart:

   ```
   set-config bms.conf type jk
   set-config bms.conf address c8:47:8c:12:34:56
   set-config charger.conf bms_source ble
   svc on bms
   restart
   ```

Most BMS boards accept one connection at a time, so for several chargers on one battery use a bridge and the MQTT
topics. `bms` shows the link and the last sample; [`bms.conf`](../../reference/config/bms.md) lists the keys, the poll
interval and the [connection](../../reference/config/bms.md#connection) behaviour.

## BLE advert fallback

In builds with `CONFIG_FUGU_WITH_BMS_ADV`, the charger can take the BMS values from signed BLE advertisements while
the MQTT, Home Assistant or Bluetooth BMS feed is down, for example during a broker or Wi-Fi outage. batmon-ha sends
them from a Bluetooth adapter in radio range of the converters (its `fugu_adv` options). Its `fugu_adv_key` and the
converter's `ble.conf::bms_adv_key` must hold the same key of 32 to 64 hex digits (an even count), for example from
`openssl rand -hex 16`. On the converter:

```
set-config ble.conf bms_adv_key <hex key>
svc rs ble
```

The converter uses the frames only while the configured feed has been silent for 30 s and the converter's clock is set.
`ble` shows the scan counters and whether the frames are in use;
[BLE advert fallback](../../internals/bms-feeds.md#ble-advert-fallback) gives the rules.

## Missing BMS data {#stale-data-and-fallback}

BMS data is stale after 180 s without a message. The charger then lowers the output limit, on its own Vout reading, to the
float voltage (`charger.conf::vout_max_fallback`, by default cells × `cv_float`) less `vout_offset_max`. With the pack
terminated, in a CV hold or its highest cell within 0.05 V of `cv_eoc`, it turns the converter off instead.
[Stale data and fallback](../../internals/bms-feeds.md#stale-data-and-fallback) lists every case and how a stopped
converter starts again.

:::note
`vout_max_fallback` must be greater than `vout_offset_max` (default 0.6 V). A smaller value, including `0`, fails
setup at boot and leaves the converter off, with the console available to fix the file. No setting turns the
fallback off.
:::

:::warning
Termination, the `partial_charge` hold, and recharge counting need a fresh `ibat` feed. Without it, the temperature
policy falls back to an output-current limit. Check that both feeds are live in `status`.
:::

## Common scenarios

### Several chargers on one battery

Point every charger at the same BMS topics. Each charger regulates independently on the same highest cell voltage.
Set `bat_charge_topic` as well (with Home Assistant, `ha.conf::bat_charge_entity`), so that all chargers count the same
charge deficit and leave termination together.
Their `charger.conf::iout_max` limits add up; to cap the pack charge current of all of them together, set
`charger.conf::ibat_pack_max` on each charger (needs `ibat_topic`, see
[Total charge current](../../reference/config/charger.md#total-charge-current)).

### Charge current limit from the BMS

Each message on `iout_lim_topic` replaces this converter's output-current limit, as `iset` does, with any
`bms_source`. With several chargers each needs its share ([Output-current limit](../../reference/config/mqtt.md#output-current-limit)),
or use `charger.conf::ibat_pack_max` for the total.

## Further reading

- [LFP charging](lfp-charging.md): what the charger does with the BMS data.
- [`mqtt.conf`](../../reference/config/mqtt.md) and [`ha.conf`](../../reference/config/ha.md): the topic and entity keys.
- [BMS feeds](../../internals/bms-feeds.md): payload checks, the advert fallback, how the charger uses the data and
  every stale-data case.
- [Charger internals](../../internals/charger.md): stale data, holds and parallel chargers.
- [`bms.conf`](../../reference/config/bms.md) and [`ble.conf`](../../reference/config/ble.md): the Bluetooth BMS and
  the advert key.
- [MQTT topics](../../reference/mqtt.md): what the device publishes itself.
- [Telemetry & Home Assistant](../telemetry/index.md): the converter's own values in Home Assistant.
