---
title: wifi.conf
sidebar_position: 10
---

# wifi.conf

This file holds the [Wi-Fi](../../guide/connecting.md#wi-fi-setup) credentials and the roaming setting. Wi-Fi is a precondition for the network services, not
a service itself.

Any key that starts with `ssid` (and doesn't end in `_psk`) names a network; its passphrase is the same key plus
`_psk`, and a missing passphrase means an open network. The `wifi add ssid:psk` console command writes such a pair
as `ssid_<name>` and `ssid_<name>_psk`. A network stored in NVS (`wifi_ssid`, `wifi_psk`) is joined as well. The
device scans and joins the strongest configured network it sees.

The file is read when Wi-Fi first starts after boot, so edits take effect after `restart` (`mdns` at the next
Wi-Fi connect); `wifi add` applies at once. The console masks `_psk` values as `***` (see [Secrets](../console.md#secrets)).

| key                | unit | type   | default | description |
|--------------------|------|--------|---------|-------------|
| `ssid_<name>`      |      | string | —       | SSID to join |
| `ssid_<name>_psk`  |      | string | `""`    | Passphrase for that SSID; empty = open network |
| `switch_delay`     | s    | int    | 30      | Keep retrying the lost AP (router reboot) before roaming to another configured network; 0 = roam immediately |
| `mdns`             |      | bool   | 1       | Run the mDNS responder: answers `<hostname>.local` and announces the [telnet](telnet.md) and [scope](scope.md) services. 0 = off, which saves about 5 KB of heap; host tools that discover devices over mDNS no longer find it, and [`ha find`](../console.md#system-commands) fails with `mdns not running`. Read at each Wi-Fi connect |
| `improv_offline_s` | s    | int    | 600     | Wi-Fi down this long before [Improv over BLE](ble.md#improv) is offered; while the BLE pairing window is open, at most 20 s. 0 = only while no network is configured; negative = Improv off (no GATT service). Read when BLE first starts after boot |

## Example

Two networks, the second one open, with roaming to the other network as soon as the joined AP is lost:

```ini title="wifi.conf"
ssid_home=<ssid>
ssid_home_psk=<passphrase>
ssid_shop=<open-ssid>
switch_delay=0
```

`wifi add <ssid>:<passphrase>` writes such a pair and applies it at once. After editing other keys with `set-config`,
reboot:

```
set-config wifi.conf switch_delay 0
restart
```
