---
title: bms.conf
sidebar_position: 15.5
---

# bms.conf

`bms.conf` configures the BLE BMS client (service `bms`). The service exists only in builds with
`CONFIG_FUGU_WITH_BLE_BMS=y` (off by default). It connects to one BMS over Bluetooth Low Energy, polls it and feeds
the charger when [`charger.conf`](charger.md) has `bms_source=ble`. With another `bms_source`, the client still runs
and `bms` shows its values, but the charger ignores them.

The client runs on the Bluetooth stack that the `ble` service brings up at its first start, so [`ble.conf`](ble.md)
needs `enabled=1`. The stack stays up when the `ble` service stops later, and so does the client. Most BMS
boards accept one connection at a time: while the converter holds the link, a phone app, batmon-ha or another
charger cannot connect to the same BMS.

The service reads the keys when it starts (`svc rs bms`). A missing or bad `type` or `address`, or no Bluetooth
stack, fails the start; `svc list` then shows `Failed`, with the reason in the log.

## Service

`enabled` (0/1) and `log_level` are the common service keys. For details, see
[Service architecture](../services.md#per-service-conf-file).

| key                          | unit | type   | default | description |
|------------------------------|------|--------|---------|-------------|
| `enabled`                    |      | bool   | 0       | Start this service at boot |
| `log_level`                  | `error`, `warn`, `info` | enum   | info    | Verbosity |

## BMS

| key                          | unit | type   | default | description |
|------------------------------|------|--------|---------|-------------|
| `type`                       | `jbd`, `jk`, `daly`, `daly2`, `ant` | enum | — | Protocol of the BMS, see [Protocols](#protocols) |
| `address`                    |      | string | —       | Bluetooth address of the BMS, `aa:bb:cc:dd:ee:ff` as `bms scan` prints it |
| `poll_s`                     | s    | int    | 2       | Poll interval, clamped to 1..60 |

To find the address, run `bms scan` near the BMS. It lists each advertising device with its address, signal
strength, name and first service UUID, and the protocols that use that service:

```
bms scan
set-config bms.conf type jbd
set-config bms.conf address a4:c1:38:12:34:56
set-config charger.conf bms_source ble
svc on bms
restart
```

The `charger.conf` change takes effect at the restart.

## Protocols

Each protocol polls the BMS once per cycle and merges the replies into one sample:

| `type`  | BMS | GATT service | Values |
|---------|-----|--------------|--------|
| `jbd`   | JBD and Xiaoxiang Smart BMS | `ff00` | pack voltage, current, remaining and nominal charge, SoC, temperatures, cell voltages |
| `jk`    | JK (Jikong) with the JK02 protocol, 24 and 32 cells | `ffe0` | the same |
| `daly`  | Daly with the `A5` protocol | `fff0` | the same, without the nominal charge |
| `daly2` | Daly with the Modbus protocol (`D2`) | `fff0` | the same, without the nominal charge |
| `ant`   | ANT boards from 2021 on (`7E A1` protocol) | `ffe0` | the same |

Boards that ask for a PIN or passkey before they answer are not supported. When a board starts pairing without
one, the converter keeps no bond with it. The older JK04 protocol, older ANT
boards and Daly boards that use service `ff00` are not supported either.

## Connection

The client scans passively for the configured address for up to 10 s, then connects. After that:

- A failed scan, connection or setup retries after 5 s, then doubles the wait up to 120 s. A delivered sample resets
  the wait.
- A request without a complete reply within 3 s ends that cycle; the next one starts on time.
- Without a complete sample for 30 s, or for five poll intervals if that is longer, the client reconnects.
- During a BLE OTA push the client keeps an open link without polling, and does not scan or connect.
- An OTA over Wi-Fi releases the Bluetooth stack, and the client disconnects first. The link returns with the
  reboot.
- The [setup access point](portal.md#heap-and-bluetooth) keeps Bluetooth on while the charger uses the client.

A lost link delivers nothing, so the charger's [stale-data fallback](../../internals/bms-feeds.md#stale-data-and-fallback)
takes over after 180 s. The BMS client and the [BLE advert fallback](../../internals/bms-feeds.md#ble-advert-fallback)
share the radio: the advert scan pauses while the client scans or connects.

### Console pairing

The BMS link shares the Bluetooth stack with the [BLE console](ble.md). While the console's
[pairing window](ble.md#pairing-window) is open and new bonds need the passkey (`ble_security=passkey`, or
`justworks` once a first bond was made, see [Bond policy](ble.md#bond-policy)), a console client that is connected
but has not paired or re-encrypted yet silences the BMS link: the stack drops notifications on unencrypted links
then. Replies resume once that console client has paired, re-encrypted with its bond, or disconnected.

A console client that stays connected without pairing keeps the BMS link silent until it disconnects or the window
closes. Without a sample, the BMS client reconnects as described above, and the charger's cell data expires 180 s
after the last sample.

While the BMS link is up and new bonds need the passkey, the console refuses a pairing request that arrives in the
first moments of a connection; see the [pairing window](ble.md#pairing-window).

## Delivered values

Each complete sample goes to the charger with the same roles as the `mqtt.conf` BMS topics:

| Value | Charger input | `mqtt.conf` topic with the same role |
|-------|---------------|--------------------------------------|
| highest cell voltage | termination and Vout cap | `cell_voltages_max_topic` |
| spread between the highest and lowest cell | top balancing | `cell_voltages_delta_topic` |
| current, charge positive | battery current | `ibat_topic` |
| pack voltage | voltage-drop fit | `bat_voltage_topic` |
| remaining charge | deficit since full | `bat_charge_topic` |
| nominal charge | `bat_c=auto` | `bat_capacity_topic` |
| battery temperatures, up to 4 | pack temperature | `bat_temp_topic` |

A value the BMS does not report is not delivered, and the charger keeps its own fallback for it. Temperatures
count as a source from the first sample that has one.
