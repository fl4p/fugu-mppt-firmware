---
title: Connecting
sidebar_position: 4
---

# Connecting

The device serves one text [console](../reference/console.md) over serial, telnet, TLS, BLE and MQTT. The host client
`etc/fugu_console.py` speaks all of them.

## Quick start

Install the client's dependencies, then find a device or connect to one:

```bash
pip install pyserial bleak                         # + paho-mqtt, aioesphomeapi, zeroconf as needed
python3 etc/fugu_console.py                              # scan all transports, print how to connect
python3 etc/fugu_console.py -p /dev/cu.usbmodemXXXX      # interactive console over serial
python3 etc/fugu_console.py --ip <device-ip> -c status   # one command over telnet
```

Repeat `-c`, or pipe commands on stdin, to run several over one connection. Before sending state-changing commands,
confirm which device you reached: the telnet banner reads `Welcome to <hostname> (<ip>)`, and `ip` prints the address
on any transport.

## Wi-Fi setup

A device joins the networks listed in [`wifi.conf`](../reference/config/wifi.md). Add one in any of three ways:

- On any console: `wifi add <ssid>:<password>`, then `restart`.
- In the [setup wizard](getting-started/setup-wizard.md), over USB or BLE.
- With Improv over BLE, from a phone (below).

### Improv over BLE

Builds with `CONFIG_FUGU_WITH_IMPROV` (on by default) offer [Improv Wi-Fi](https://www.improv-wifi.com/) while the
`ble` service runs and the device has no network configured, or has been offline for `wifi.conf::improv_offline_s`
(20 s while the pairing window is open); never after `wifi off`. Use [improv-wifi.com](https://www.improv-wifi.com/) in Chrome, or Home
Assistant's Improv via BLE integration, which discovers the device on its own. Improv has no authentication of its
own, so the device accepts credentials only while the BLE pairing window is open: restart or power-cycle it, then
send the credentials within `ble.conf::pair_window_s` (default 300 s). With the default `justworks` security the
phone pairs first; if the device already has a bond, it needs the [setup code](../reference/config/ble.md#setup-code).
[Improv](../reference/config/ble.md#improv) gives the exact conditions.

## Transports

| Transport | Device side | Client flags |
|---|---|---|
| Serial | UART0 at 115200 baud; on ESP32-S3 also the USB-Serial-JTAG port | `-p PORT` (default `$ESPPORT`, else the first matching `/dev/cu.usbmodem*`, `/dev/ttyUSB*`, `/dev/ttyACM*`, …), `-b BAUD` |
| Telnet | `CONFIG_FUGU_WITH_TELNET` build, Wi-Fi up, `telnet` service running (off by default), TCP port 23, one client at a time | `--ip HOST[:PORT]` |
| TLS-PSK | `CONFIG_FUGU_WITH_TLS_CONSOLE` build, Wi-Fi up, `tlscon` service running with a key (off by default), TCP port 992 by default (`tlscon.conf::port`), one client at a time | `--tls HOST[:PORT]`, `--psk-id`, `--psk` |
| BLE | `CONFIG_FUGU_WITH_BLE` build and the `ble` service running (off by default) | `--ble [NAME]`, `--name`, `--address`, `--adapter hciN` (Linux) |
| BLE via ESPHome proxy | same as BLE, reached through an ESPHome `bluetooth_proxy` | `--ble-proxy HOST[:PORT]` (default port 6053), `--proxy-password` |
| MQTT | `mqtt.conf::broker_uri` set; `cmd_input=1` to accept commands | `--mqtt BROKER`, `--mqtt-port`, `--mqtt-user`, `--mqtt-pass`, `--mqtt-readonly`, `--name` |

### Serial

Serial works before Wi-Fi is configured and shows the complete boot log, so start there. Any terminal program works
as well (115200 8N1, commands terminated with `\n` or `\r`). Opening the port may reset the board, depending on how
its USB-UART bridge drives RTS/DTR.

### Telnet

Add a network, read the address with `ip` on the serial console, and enable the service with `svc on telnet`. Then
connect with `fugu_console.py --ip <device-ip>` or any telnet client (terminate commands with `\n`).

:::warning
Telnet is unauthenticated and unencrypted. It runs only read-only commands such as `status`, `sensor` and
`get-config` unless `telnet.conf` sets `trusted=1`; then anyone on the network can run any command, including
`ota`. See [Trusted consoles](../reference/console.md#trusted-consoles).
:::

For an encrypted console, use TLS-PSK instead: set a key as described in
[`tlscon.conf`](../reference/config/tlscon.md), then connect with `--tls <device-ip> --psk-id <identity> --psk <hex key>`
(Python 3.13 or later).

### BLE

The BLE console (Nordic UART Service) works without Wi-Fi. Enable it once over serial with `svc on ble` (telnet
refuses it unless `telnet.conf` sets `trusted=1`).
The device advertises under its hostname (default `fugu-<target>-<chip id>`):

```bash
python3 etc/fugu_console.py --ble                        # first device whose name contains "fugu"
python3 etc/fugu_console.py --ble --name <name>          # filter by advertised name
```

With the default `ble_security=justworks`, the first client pairs without a passkey, inside the pairing window
(300 s after boot, or after `ble pair` on another console). Every later client types the setup code, which only
`setup-code` on the USB or UART console prints. A host that still holds a bond the device deleted must remove the
device in its Bluetooth settings and pair again. [`ble.conf`](../reference/config/ble.md) describes the
[pairing window](../reference/config/ble.md#pairing-window), [bond policy](../reference/config/ble.md#bond-policy)
and [setup code](../reference/config/ble.md#setup-code).

### BLE through an ESPHome proxy

An ESP32 running ESPHome's `bluetooth_proxy` bridges the BLE console to the network, which extends range:
`fugu_console.py --ble-proxy <proxy-ip> --name <device-name>`. The proxy pairs with the device and cannot enter a
passkey, so it must be the device's first bond, made inside the pairing window.

### MQTT

With a broker in [`mqtt.conf`](../reference/config/mqtt.md), the device mirrors all console output to
`pv/log/<hostname>`; with `cmd_input=1` it also runs commands published to `pv/log/<hostname>/cmd`:

```bash
python3 etc/fugu_console.py --mqtt <broker-ip> --mqtt-user <user> --mqtt-pass <pass> --name <hostname> -c status
python3 etc/fugu_console.py --mqtt <broker-ip> --mqtt-readonly    # passive log monitor, never publishes
```

:::warning
Anyone who can publish to the command topic controls the converter, including the half-bridge. Leave `cmd_input`
off unless the broker requires authentication.
:::

## Further reading

- [`fugu_console.py`](../reference/host-tools.md#fugu_consolepy): every flag, client modes, environment defaults and
  protected devices.
- [Console commands](../reference/console.md): the command reference.
- [MQTT topics](../reference/mqtt.md) and [Services](../reference/services.md).
- [OTA over BLE](updating/ota-ble.md) for firmware updates without Wi-Fi.
- [Troubleshooting](troubleshooting.md).
