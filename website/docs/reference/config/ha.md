---
title: ha.conf
sidebar_position: 14.7
---

# ha.conf

`ha.conf` configures the Home Assistant BMS source (service `ha`). The service exists only in builds with
`CONFIG_FUGU_WITH_HA_BMS=y` (off by default). It reads BMS values from Home Assistant entities over the Home Assistant
WebSocket API of Home Assistant 2024.3 or later. The charger uses them when [`charger.conf`](charger.md) has
`bms_source=ha`. `enabled` (0/1) and
`log_level` (`error`, `warn` or `info`) are the common service keys. For details, see
[Service architecture](../services.md#per-service-conf-file). For the other direction, the converter's own values in
Home Assistant, see [Telemetry & Home Assistant](../../guide/telemetry/index.md).

| key                          | unit | type   | default | description |
|------------------------------|------|--------|---------|-------------|
| `url`                        |      | string | —       | Home Assistant address: `http://host[:port]` (the WebSocket API at `/api/websocket` below it) or `ws://host[:port][/path]`. Without a port, 80. Home Assistant usually listens on 8123. `https://` and `wss://` fail the service start |
| `token`                      |      | string | —       | Long-lived access token, created in Home Assistant under the user profile, tab Security: 20 to 512 characters of `A-Z`, `a-z`, `0-9`, `.`, `_` and `-`. Prints as `***` |
| `max_age`                    | s    | int    | 60      | The entities stay live while the newest report of any of them is at most this old, by Home Assistant's clock (5..300). See [Updates](#updates) |
| `cell_voltages_max_entity`   |      | string | —       | Highest cell voltage, V or mV |
| `ibat_entity`                |      | string | —       | Battery current, A or mA, positive while charging |
| `bat_charge_entity`          |      | string | —       | Remaining charge, Ah or mAh |
| `bat_voltage_entity`         |      | string | —       | Pack voltage, V or mV |
| `bat_capacity_entity`        |      | string | —       | Pack capacity, Ah or mAh; read with `charger.conf` `bat_c=auto` |
| `cell_voltages_delta_entity` |      | string | —       | Cell-voltage spread (max − min), V or mV |
| `bat_temp_entity`            |      | string | —       | Up to 4 comma-separated pack temperature entities, °C, °F or K |
| `enabled`                    |      | bool   | 0       | Start this service at boot |
| `log_level`                  |      | enum   | info    | Verbosity: `error`, `warn`, or `info` |

Each entity key has an `mqtt.conf` topic key with the same role in the
[BMS integration](../../guide/charging/bms-integration.md#home-assistant) and feeds the same charger input. At least
one entity is required. An entity id has the form `sensor.bat_cell_voltages_max`: lowercase letters, digits and `_`,
one dot, at most 96 characters.

To find the entity ids, run [`ha scan`](../console.md): it lists the Home Assistant sensors that fit a role, with
their state and unit, from `url` with `token`. It needs the token of a Home Assistant administrator; the service
itself also works with another user's token. The [setup wizard](../../guide/getting-started/setup-wizard.md#home-assistant)
uses it to offer the entities and writes them to `ha.conf`.

The service reads the keys when it starts (`svc rs ha`). A bad URL, token or entity id fails the start, and
`svc list` then shows `Failed`, with the reason in the log. A cell entity removed at runtime still counts for the
charger until the next `restart`.

The link is plain WebSocket, so the token travels unencrypted and grants the rights of its Home Assistant user.
Use it on a trusted network only.

## Updates

The service subscribes one template. For each configured entity it reports the state, the `unit_of_measurement` and
the time Home Assistant last recorded a report. Home Assistant renders the template again whenever one of the
entities changes, and at the start of every minute.

For MQTT-fed sensors Home Assistant records a report only when the value changes. A steady value, such as the
highest cell voltage of a resting pack, therefore keeps an old report time while the BMS integration still publishes
it. The service treats the configured entities as one source:

- The source is live while the newest report of any entity is at most `max_age` old, by Home Assistant's clock.
- While the source is live, a value goes to the charger when its entity reports, and again every 10 s while it
  does not.
- While the source is not live, only capacity goes to the charger.

The charger dates a value by its arrival. After the BMS stops reporting, the charger therefore keeps the last
values for up to `max_age` plus its own expiry (180 s for cell voltage and current) before it falls back, see
[Stale data and fallback](../../guide/charging/bms-integration.md#stale-data-and-fallback). One entity that keeps
reporting keeps the whole source live, so a cell entity that froze next to a live current entity goes unnoticed. Use
entities that one BMS integration updates together.

The service ignores a value whose state is not a number (`unavailable`, `unknown`) or whose unit does not fit the
role (`unit not usable` in `ha`).

## Connection

The service runs its own task and reconnects in these cases:

- A failed connection retries after 5 s, then doubles the wait up to 60 s. After a link that was live, the first
  retry comes after 5 s.
- A link that stays quiet for 30 s gets a WebSocket API ping. Without an answer within 10 s, the service reconnects.
- Without a render for 150 s, the service reconnects.

A refused token (`auth refused` in `svc list`) stops the retries until `svc rs ha`. The service needs about 8 KB of
internal heap while connected.

`ha` prints the link state, the Home Assistant version, the render count and the last value of each entity with its
age.
