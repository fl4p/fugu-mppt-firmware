---
title: portal.conf
sidebar_position: 11.6
---

# portal.conf

`portal.conf` configures the setup portal, which runs as the service `portal`. The portal opens a Wi-Fi access point
that serves the [setup wizard](../../guide/getting-started/setup-wizard.md) from the device, so a phone can set up the
converter without USB, Bluetooth or a network. It exists only in builds with `CONFIG_FUGU_WITH_PORTAL` (off by
default, see [Build options](../../guide/getting-started/build-options.md#feature-flags)). Its keys `enabled` and
`log_level` are the common service keys described in [Service architecture](../services.md#per-service-conf-file).

The following table lists the keys in `portal.conf`.

| key         | unit | type | default | description                          |
|-------------|------|------|---------|--------------------------------------|
| `enabled`   |      | bool | 1       | Start this service at boot           |
| `log_level` | `error`, `warn`, `info` | enum | info    | Verbosity |
| `ap_after`  | s    | int  | 600     | Open the access point after this long without a station connection; 0 = never for this reason. Read when the service starts (`svc rs portal`) |

## Access point

The access point opens when one of these holds and Wi-Fi is not switched off:

- no network is stored
- the station has had no connection for `ap_after` seconds
- `wifi ap on` was given
- a wizard session was open before the last restart

It closes once the station is connected and nobody has used the wizard for 2 minutes (no open connection, no command),
on `wifi ap off`, or when Wi-Fi is switched off. A failed start is retried after 10 s, then at doubling intervals up
to about 5 minutes.

| Setting | Value |
|---|---|
| SSID | the hostname, with `fugu-` in front unless it starts with `fugu`, cut to 32 characters |
| Security | WPA2, password `fugu` followed by the device's 6-digit setup code |
| Address | `192.168.4.1`, channel 1 (the station's channel once it connects), at most 3 clients |
| Wizard | `http://192.168.4.1/` |

The `setup-code` command on the USB console prints the setup code, see [Setup wizard](../../guide/getting-started/setup-wizard.md#connection).

The access point and the station share one radio, so they always use the same channel. When the station connects to
a network on another channel, the access point moves with it, and its clients reconnect. While the wizard is in use
(an open connection, or a command in the last 30 s), the station makes no connection attempts of its own: a scan or
join takes the radio off the channel for seconds. `wifi add` still makes one attempt with the new network.

:::warning
Anyone within range who knows the setup code can join the access point and use the full console, as on USB. A
6-digit code can be recovered offline from a recorded WPA2 handshake. Keep the setup code private, set `ap_after=0`
once the converter is installed, or build without `CONFIG_FUGU_WITH_PORTAL`.
:::

## Heap and Bluetooth

Opening the access point needs 24 KB of free heap, which a device running Bluetooth may not have. With less:

- After `wifi ap on`, or for a wizard session kept across a restart, the device first shuts Bluetooth down, which
  frees about 65 KB.
- When no network is stored, or after `ap_after`, it keeps Bluetooth: Bluetooth is then the setup path or the
  remaining way to reach the device. It logs `AP not opened` and retries later.

Bluetooth also shuts down when the first phone joins the access point. It stays on while a Bluetooth client is
connected, and while the charger takes its BMS values from the [BLE BMS client](bms.md) (`bms_source=ble`); an access
point that lacks the heap then stays closed. Once shut down, everything on Bluetooth (console, Improv, advertised
telemetry, a BMS read from adverts or over a connection) stays off until the next restart, and `svc list` shows `ble`
as stopped.

## Endpoints

The server listens on port 80 of the access point address, without authentication, and closes connections from
outside the access point's subnet. A captive DNS server answers every name with `192.168.4.1`, so phones show the
wizard as a sign-in page. Requests for any other host name (the `Host` header) are redirected, so a page from another
site cannot use the routes, and no reply carries CORS headers.

| Request | Response |
|---|---|
| `GET /` | `200`, the wizard (gzip, about 25 KB) |
| `POST /cmd` | `204`; the body is one console line. Needs the header `X-Fugu` (any value) and `Host: 192.168.4.1`, else `403`. `411` without `Content-Length`, `400` for an empty body, `413` for 1 KB or more |
| `GET /log?from=<n>` | `200`, the console output from byte offset `<n>` on, as a stream that stays open. Without `from`, it starts at the current end. The header `X-Log-Offset` holds the offset of the first byte sent |
| any other `GET`, or one with another `Host` | `302` to `http://192.168.4.1/` |

The device keeps the last 4 KB of console output for `/log`, counted from the boot. An offset older than that starts
at the oldest byte kept, and one beyond the end (from an earlier boot) at the end; `X-Log-Offset` then differs from
`<n>`. One `/log` stream is open at a time: a new one ends the previous. At most 3 connections are open at once.

## Example

```bash
curl -N 'http://192.168.4.1/log' &
curl -H 'X-Fugu: 1' -d 'status' http://192.168.4.1/cmd
```
