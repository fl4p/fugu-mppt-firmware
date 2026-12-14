---
title: ble.conf
sidebar_position: 15
---

# ble.conf

`ble.conf` configures the BLE/NUS console, which is the service `ble` in `CONFIG_FUGU_WITH_BLE` builds. The service is off by default because it exposes the console; the Fugu2 board config (`config/fmetal`) turns it on.

`enabled` and `log_level` are the common service keys. For how services use them, see [service architecture](../services.md#per-service-conf-file).

The BLE stack applies `ble_security`, `ble_passkey` and `pair_window_s` when it first starts after boot. `svc rs ble`
only resumes advertising, so a change needs `restart`. `idle_adv_ms` is read at boot. The console masks
`ble_passkey` and `bms_adv_key` as `***` (see [Secrets](../console.md#secrets)).

| key             | unit | type   | default   | description |
|-----------------|------|--------|-----------|-------------|
| `ble_security`  | `justworks`, `passkey`, `none` | string | justworks | `justworks` (encrypted; the first bond needs no passkey, later ones the [setup code](#setup-code)) or `passkey` (bond + MITM); any other value, e.g. `none`, means no pairing and a read-only console (see [Trusted consoles](../console.md#trusted-consoles)). Also applies to the [Improv](#improv) command characteristic |
| `ble_passkey`   |      | int    | setup code | Static passkey for `passkey` mode, 0..999999. Absent or out of range: the [setup code](#setup-code) |
| `pair_window_s` | s    | int    | 300       | How long new devices can pair after boot, see [Pairing window](#pairing-window). 0 = only after `ble pair`; max 86400 |
| `idle_adv_ms`   | ms   | int    | 1000      | Connectable advertising interval while the idle power profile is on (see [`board.conf::idle_cpu_mhz`](board.md#idle-power-profile)), 20..10240; the stack default (30–60 ms) returns when the profile ends. In connectable mode the `tele.conf::adv_ms` payload rides this interval. 0 = unchanged |
| `bms_adv_key`   | hex  | string | empty     | Key for [BMS frames from BLE adverts](../../guide/charging/bms-integration.md#ble-advert-fallback), 32 to 64 hex digits, the same as batmon-ha's `fugu_adv_key`. Empty: no scan. Only in `CONFIG_FUGU_WITH_BMS_ADV` builds; read when the service starts |
| `enabled`       |      | bool   | 0         | Start this service at boot |
| `log_level`     | `error`, `warn`, `info` | enum   | info      | Verbosity |

## Pairing window

With `justworks` or `passkey`, a device that has no bond yet can pair only while the pairing window is open. Bonded
devices connect and use the console at any time. Which pairing method the window accepts is set by the
[bond policy](#bond-policy). The window opens:

- For `pair_window_s` after every boot, so a power cycle stands for physical access.
- With the console command `ble pair [seconds]` from any console that already accepts commands (serial, telnet,
  MQTT, or a bonded BLE client). Without an argument it opens for `pair_window_s`, or 300 s if that is 0.

While the window is closed, the device rejects every pairing request before any keys are exchanged. This covers a
bonded device that tries to pair again, so a peer that impersonates a bonded address cannot replace that bond. A peer
without a bond stays connected without encryption: it cannot write commands and receives no console output. The
device logs a warning with the peer address, and an info line for each paired or bonded peer.

The device stores up to 3 bonds in NVS. They survive reboots and firmware updates, and `ble unpair` or erasing the NVS
partition removes them. When the table is full, the device refuses a new pairing; free a slot with `ble unpair` first.
It never evicts a bond for a peer that has not yet proven anything.

Stored notification subscriptions have their own table; when it is full, the device drops a stored subscription
(another peer's first), never a bond. Clients subscribe again on every connection anyway.

List and remove bonds with `ble bonds` and `ble unpair <address|all>`, see
[Console commands](../console.md#ble-commands).

The window applies to every client: `fugu_console.py`, a browser using Web Bluetooth (the dashboard and the config
editor pair through the operating system) and a BLE proxy. A proxy cannot enter a passkey, so it can only be the
first bond; whether it keeps that bond across its own restarts depends on the proxy firmware, and one that does not
needs a new window after each restart. A host that still holds a bond the device has deleted (after `ble unpair` or an
NVS erase) must remove the device in its Bluetooth settings and pair again inside a window.

In builds with the [BLE BMS client](bms.md), while its link is up and new bonds need the passkey, a pairing request
that arrives in the first moments of a connection is refused. Hosts that pair as soon as they connect (pairing from the
system Bluetooth settings, `bluetoothctl pair`) may need a second attempt; pairing that starts on the first console
access is not affected.

With `ble_security=none` the window does not apply: any device can connect and run read-only commands, and
[Improv](#improv) accepts credentials whenever it is offered.

## Bond policy

With `justworks` the first bond needs no passkey, and every later one needs the setup code:

| State | New bond inside the window |
|---|---|
| No bond kept yet (first-bond state) | Just Works, no passkey |
| A bond was kept | Passkey entry: the client types the setup code; a Just Works request is refused |

The device leaves the first-bond state when it keeps its first bond, and records that in NVS. Removing the last bond
with `ble unpair <address>` empties the table but does not return the device to Just Works. Only `ble unpair all`
does; it deletes every bond and the record. If the bond table or the record cannot be read, new bonds keep needing
the setup code.

Outside the first-bond state the device refuses a pairing request without the MITM or the Secure Connections flag
before any keys are exchanged. Legacy passkey pairing, which a recorded exchange reveals, is therefore never used.

The device checks every new encrypted link when encryption starts:

- A peer that re-encrypts with a bond it already had at connect passes unchecked.
- Any other link, with or without bonding, must have paired inside the window and, where a passkey is needed, be
  authenticated.
- A link that fails is dropped, together with any bond it stored.

Until the check passes the device ignores console, Improv and firmware writes and sends no console or log output.
Bonds made by Just Works in the first-bond state keep working.

With `passkey`, every new bond needs passkey entry of `ble_passkey`, or of the setup code when `ble_passkey` is
not set. The same flag requirement, link check and attempt limit apply.

If no passkey is available (the setup code cannot be read or stored), the device refuses every new pairing where
a passkey is needed.

### Failed attempts

Each wrong passkey tells the client a few bits of a fixed passkey, so the device counts the pairings that failed on
the passkey comparison (a passkey round or the DHKey check after one). Other failures, such as a refused request,
do not count. After 3 such failures, the device refuses every pairing that needs a passkey and logs an error.

The count belongs to the passkey it was made against and is kept in NVS (`ble_pkfail`, `ble_pkhash`):

| Passkey | How the count clears |
|---|---|
| Setup code | A reboot, `ble pair` from a trusted console, or a new bond after failed attempts replaces the setup code and logs that it changed (not the code); read the new one with `setup-code`. `setup-code new` does the same. |
| `ble_passkey` | A reboot clears the count and keeps the passkey, so each boot allows 3 more attempts against it. A changed `ble_passkey` (after `restart`) also clears it. `ble pair` and new bonds leave the count as it is. |

A new bond with no failed attempts keeps the setup code.

When the count cannot be read or stored, the device also refuses passkey pairing. It retries the write every minute
and on `ble pair`.

## Setup code

The setup code is a random 6-digit number that the device generates when BLE first starts and keeps in NVS
(`setup_code`). It survives firmware updates and is lost only with an NVS erase. The command `setup-code` prints it
on the USB or UART console; every other console (BLE, telnet, MQTT, TLS) refuses it, and the code never appears in
the log. Physical access to the board is therefore needed to read it.

The code is fixed until replaced: someone who records a passkey pairing over the air, or watches it being typed, can
learn it. Replace it with `setup-code new` on the USB or UART console after pairing in an untrusted place. Bonds
stay valid. The device also replaces it after [failed attempts](#failed-attempts), so a code printed on a label is
only good until the first wrong passkey.

A peer that re-pairs with the address of a bonded peer makes the BLE stack delete that bond before the new pairing
runs, even if the new pairing then fails. This costs the bonded client its bond, never access: it pairs again.

## Improv

Builds with `CONFIG_FUGU_WITH_IMPROV` (on by default) offer [Improv Wi-Fi](https://www.improv-wifi.com/) next to the
BLE console, so a phone can send the credentials. It needs the `ble` service running (`svc on ble`, see
[Connecting](../../guide/connecting.md#ble)). A negative `wifi.conf::improv_offline_s` (for example `-1`) turns Improv off: the device then creates no
Improv service and saves its heap. The setting is read when BLE starts, so restart after changing it.

Two clients support it:

- [improv-wifi.com](https://www.improv-wifi.com/) in Chrome on Android or desktop.
- Home Assistant's Improv via BLE integration, which discovers the device on its own.

The device stores the network with `wifi add` semantics and joins it. If the join fails within about 25 s, the
client shows an error and you can retry.

Improv has no authentication of its own. The device offers it only while it is offline, and accepts credentials only
while the BLE [pairing window](#pairing-window) is open. The window takes the place of
the authorization button that Improv expects:

| Condition | Improv state |
|---|---|
| No network configured, or Wi-Fi down for `wifi.conf::improv_offline_s` (default 600 s), and the pairing window open | Authorized; accepts credentials |
| The same, with the pairing window closed | Authorization required; credentials refused |
| Wi-Fi down for a shorter time, or turned off with `wifi off` | Authorization required; credentials refused |
| Wi-Fi connected | Provisioned; credentials refused |

To authorize, restart or power-cycle the device. The window opens when the `ble` service first starts after a boot,
for `ble.conf::pair_window_s` (default 300 s); on a device that boots with BLE off, `svc on ble` opens it then.
`svc restart ble` does not reopen it. While it is open:

- the device offers Improv once Wi-Fi has been down for 20 s, so it does not wait out `improv_offline_s`;
- a device with no network configured is ready for setup right after power-up.

`ble pair` from another console opens the window as well, which is the only way with `pair_window_s=0`. With
`improv_offline_s=0`, Improv stays limited to devices with no network configured, also during the window. With
`ble_security=none` the window is not needed.

The device advertises Improv while it is offered, and for one minute after a successful setup. The
Improv command characteristic uses the same pairing mode as the console
(`ble_security`), so with `justworks` or `passkey` the phone pairs first.
If the device already has a bond, the phone needs the [setup code](#setup-code) for that.
The optional network scan is supported. Identify and hostname commands are not.

## Example

To require a static passkey for every new bond:

```ini title="ble.conf"
enabled=1
ble_security=passkey
ble_passkey=123456
```

From the console, set the key with `set-config` and reboot, because the BLE stack reads it only when it first starts:

```
set-config ble.conf ble_security passkey
restart
```
