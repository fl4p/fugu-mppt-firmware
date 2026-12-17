---
title: ftp.conf
sidebar_position: 11
---

# ftp.conf

The `ftp` service gives access to the littlefs partition, including the config files, over the LAN (port 21). `enabled` and `log_level` are the common service keys (see [Service architecture](../services.md#per-service-conf-file)).

NVS credentials take precedence, and the conf values are the fallback. No console command writes the NVS keys;
they come from a provisioned NVS image. There is no default login: while either credential is unset, the service
does not start; `svc list` shows it failed, and the log says `'ftp' failed: no login, set ftp.conf ftp_user and
ftp_pass` (once, not on every retry).

`ftp_user`, `ftp_pass` and `pasv_port` are read when the service
starts, so `svc rs ftp` applies them (`svc rs http` for the [HTTP endpoint](http.md), which uses the same
credentials). The console masks `ftp_pass` as `***` (see [Secrets](../console.md#secrets)). For connection problems,
see [Troubleshooting](../../guide/troubleshooting.md#ftp).

:::warning
FTP gives read-write access to the whole littlefs partition, including `/littlefs/conf` (calibration, limits, Wi-Fi
and MQTT secrets). Pick a password that is not derivable from the device, such as a random one.
:::

The file accepts the following keys:

| key         | unit | type   | default | description                          |
|-------------|------|--------|---------|--------------------------------------|
| `ftp_user`  |      | string |         | FTP username; required, the service does not start without it |
| `ftp_pass`  |      | string |         | FTP password; required, the service does not start without it |
| `pasv_port` |      | int    | 50009   | Passive data port of the first session; the second uses `pasv_port`+1. Outside 1024..65534 falls back to 50009 |
| `enabled`   |      | bool   | 1       | Start this service at boot           |
| `log_level` | `error`, `warn`, `info` | enum   | info    | Verbosity |

## Example

To set the login:

```ini title="ftp.conf"
ftp_user=<user>
ftp_pass=<password>
```

From the console, set both keys and restart the service:

```
set-config ftp.conf ftp_user <user>
set-config ftp.conf ftp_pass <password>
svc rs ftp
```
