---
title: mqtt.conf
sidebar_position: 8
---

# mqtt.conf

`mqtt.conf` sets the MQTT broker connection and the [BMS topic](../../guide/charging/bms-integration.md#topics) subscriptions of the service `mqtt`. All keys
except `enabled` and `log_level` are read when the service starts, so `svc rs mqtt` applies them. `enabled` and
`log_level` are read at boot; `svc on|off` and `svc log` change them at runtime. The console masks `password` as
`***` (see [Secrets](../console.md#secrets)).

## Broker connection

The following keys set the broker address and login:

| key                       | unit | type   | default | description                                             |
|---------------------------|------|--------|---------|---------------------------------------------------------|
| `broker_uri`              |      | string | `""`    | MQTT broker URI, `mqtt://host:port` or `mqtts://host:port` (see [TLS](#tls)); empty = no MQTT connection |
| `username`                |      | string | `""`    | Broker login username; empty = none                     |
| `password`                |      | string | `""`    | Broker login password; empty = none                     |
| `ca_file`                 |      | string | `""`    | CA certificate (PEM) that verifies an `mqtts://` broker: a file name in `/littlefs/conf` or an absolute path; ignored for `mqtt://`. Empty = the built-in CA bundle. Needs `CONFIG_FUGU_WITH_HTTPS` |

### Examples

A plain connection with a broker login:

```ini title="mqtt.conf"
broker_uri=mqtt://broker.example.com:1883
username=fugu
password=change-me
```

From the console, set each key and restart the service:

```
set-config mqtt.conf broker_uri mqtt://broker.example.com:1883
svc rs mqtt
```

## TLS

With `mqtt://`, the broker password, the BMS data and the console (`cmd_input`) cross the network in plaintext. A
build with `CONFIG_FUGU_WITH_HTTPS` connects to `mqtts://host:port` instead. A broker with a certificate from a
private CA needs that CA on the device: copy the PEM file into the config partition (FTP, the
[HTTP endpoint](http.md) or the provisioning image) and name it in `ca_file`:

```
broker_uri=mqtts://<broker>:8883
ca_file=mqtt-ca.pem
```

The server certificate must name the address in `broker_uri`, as a DNS name or an IP address in its subject
alternative names. A missing or unreadable `ca_file` fails the service start rather than falling back to the CA
bundle.

`ca_file` applies to the broker only: an `https://` OTA download is always verified against the CA bundle.

A TLS connection needs considerably more heap than a plain one. See
[TLS heap](../../guide/getting-started/build-options.md#tls-heap) for measured figures and the
`CONFIG_MBEDTLS_DYNAMIC_BUFFER` option.

## BMS topics

The charger reads battery data that a BMS bridge publishes to the broker, one value per topic. The following keys
name those topics; an empty key is not subscribed. They are subscribed only with `charger.conf` `bms_source=mqtt`
(the default):

| key                       | unit | type   | default | description                                             |
|---------------------------|------|--------|---------|---------------------------------------------------------|
| `cell_voltages_max_topic` |      | string | `""`    | BMS highest cell voltage |
| `ibat_topic`              |      | string | `""`    | Battery current from the BMS |
| `bat_charge_topic`        |      | string | `""`    | BMS remaining charge in Ah (batmon-ha: `<dev>/mosfet_status/capacity_ah`). While fresh (< 120 s), it replaces the integrated `ibat` for the deficit since full, see [Parallel chargers on one pack](../../internals/charger.md#parallel-chargers-on-one-pack). A jump the battery current cannot explain (a BMS re-seed) is replaced by the `ibat` estimate |
| `bat_capacity_topic`      |      | string | `""`    | BMS pack capacity in Ah (batmon-ha: `<dev>/soc/aged_capacity`, else `<dev>/soc/capacity`). Read only with `charger.conf` `bat_c=auto`, see [Capacity from the BMS](charger.md#capacity-from-the-bms) |
| `bat_voltage_topic`       |      | string | `""`    | BMS pack voltage (batmon-ha: `<dev>/soc/total_voltage`). With `ibat_topic`, it feeds a fit of the output-to-pack voltage drop against output and battery current; telemetry `Rc`/`Rb` |
| `bat_temp_topic`          |      | string | `""`    | Up to 4 comma-separated topics for pack temperatures from the BMS (batmon-ha: `<dev>/temperatures/1,<dev>/temperatures/2`); drives `bat_temp_*` in charger.conf |
| `cell_voltages_delta_topic` |    | string | `""`    | BMS cell-voltage spread in volts (batmon-ha: `<dev>/cell_voltages/delta`); lets a [top-balancing](../../guide/charging/lfp-charging.md#top-balancing) run finish early (`balance_delta` in charger.conf) |

### Example

Highest cell voltage, battery current and two pack temperatures from a BMS that a bridge publishes under `bms/`:

```ini title="mqtt.conf"
cell_voltages_max_topic=bms/cell_voltages/max
ibat_topic=bms/soc/current
bat_temp_topic=bms/temperatures/1,bms/temperatures/2
```

## Output-current limit

| key                       | unit | type   | default | description                                             |
|---------------------------|------|--------|---------|---------------------------------------------------------|
| `iout_lim_topic`          |      | string | `""`    | Topic for this converter's output-current limit in A; each message replaces `charger.conf::iout_max` until the next reboot. Old name `ibat_lim_topic`, still read with a boot warning; both set: an error is logged and `iout_lim_topic` is read. Empty = not subscribed |

With several chargers subscribed to the same topic, each one applies the full value, so the publisher must divide
the total limit by the number of chargers.

```ini title="mqtt.conf"
iout_lim_topic=pv/current_limit
```

## Console and service

| key                       | unit | type   | default | description                                             |
|---------------------------|------|--------|---------|---------------------------------------------------------|
| `cmd_input`               |      | bool   | 0       | Accept console commands over MQTT (`pv/log/<host>/cmd`), see [Trusted consoles](../console.md#trusted-consoles) |
| `enabled`                 |      | bool   | 1       | Start this service at boot                              |
| `log_level`               | `error`, `warn`, `info` | enum   | info    | Verbosity                    |

An MQTT console is trusted because the broker authenticates it. With `cmd_input=1`, use broker credentials and
ACLs on `pv/log/<host>/cmd`; over `mqtt://` the commands cross the network in plaintext (see [TLS](#tls)).
