---
title: "Configuration files"
sidebar_position: 0
description: "Hardware behavior and runtime options live in flat key=value .conf files on the device's littlefs partition under /littlefs/conf/, rather than being compiled in."
---

# Configuration files

*Original hand-written note: [doc/Configuration.md](https://github.com/fl4p/fugu-mppt-firmware/blob/main/doc/Configuration.md).*

Hardware behavior and runtime options live in flat `key=value` `.conf` files on the device's
`littlefs` partition under `/littlefs/conf/`, rather than being compiled in. `ConfFile`
(`src/conf/conf.h`) parses them. The source-of-truth image for each board lives under `config/` (e.g.
`config/fmetal`, `config/lab/wokwi_mock`).

## Editing configuration

You can read and change the configuration in these ways:

- `set-config <file>.conf <key> <value>` from the serial, telnet, MQTT, or BLE console edits a value
  in place, without a re-flash.
- `get-config <file>.conf <key>` reads one value back, and `get-config <file>.conf` reads the whole
  file. Secrets (passwords, keys, URIs with credentials) print as `***`.
- `del-config <file>.conf <key>` removes a value.
- FTP works when Wi-Fi is up (2 sessions; passive mode on [`pasv_port`](ftp.md), default 50009, or
  active mode), or use `etc/config-tool/conf-tool.py`.
- The [config editor](../config-editor.md) is a browser page that reads a device's configuration
  over USB serial, Bluetooth or MQTT (or from a file, archive or board preset), shows every key with
  its unit, default and description, and writes only the changes back. It also lists services and
  runs self-tests and measurements. Open the [hosted copy](pathname:///tools/conf-editor.html).
- `./provision.py <board>` writes a whole `config/<board>` image to the littlefs partition.
- `idf.py flash` also writes the build's default image (`config/lab/dry_mock` on the ESP32-S3,
  `config/fugu1/fugu1_esp32` on the ESP32, set by `FUGU_LITTLEFS_SRC` in `CMakeLists.txt`) over the
  device's configuration. `idf.py app-flash` keeps it.

## When changes take effect

`set-config` only rewrites the file (the config editor shows for each change when it takes effect). What applies the new value depends on the file:

- `board`, `sensor`, `limits`, `coil`, `converter`, `charger`, `tracker`, `pprof`, and `vconv` are
  read at boot, so reboot after `set-config`. Console verbs (`vset`, `iset`, `dt`, `pwm-freq`, …)
  change RAM only.
- `wifi.conf` is read when Wi-Fi first connects. `wifi add` stores a network and adds it at once;
  other edits take effect at the next boot.
- For service confs, `svc rs <name>` re-reads the service-specific keys. To change `enabled`, use
  `svc on|off`, and to change `log_level`, use `svc log`. A hand-edited value of either takes effect
  at the next boot.
- A change to `ble.conf` security, passkey, or the device name needs a reboot.

The [Files](#files) table lists this per file.

## Number format

Integer keys (pins, channels, counts, modes) accept `0x` (hex) and `0b` (binary) prefixes, and a
leading `0` makes the value octal: `010` reads as 8, and `08` or `09` fail to parse, so reading that
key fails with an error. Write integers without leading zeros. Decimal keys (volts, amps, seconds with a
fraction) are read as plain decimals, so a leading zero does not change them.

## Table conventions

The tables on the file pages use these conventions:

- **default** is the value the firmware uses when the key is absent. `—` means the key is
  required and board-specific: there is no built-in default, and the value (usually a divider
  ratio, pin, or limit) must come from the board image.
- Channel `255` means absent. The firmware replaces a missing current sensor (`iin` or `iout`) with a
  `VirtualSensor` derived from the other side and a fixed 97 % efficiency.

## Files

Each file has its own reference page:

| File | Contents | Takes effect |
|---|---|---|
| [`board.conf`](board.md) | MCU, I2C bus, ADC wiring, gate driver and dead time, backflow switch, LED and fan, idle power profile | reboot |
| [`sensor.conf`](sensor.md) | channel map, ADC backends, voltage dividers, INA226, noise filters, boot calibration | reboot |
| [`limits.conf`](limits.md) | voltage, current and power cutouts, temperature derate, reverse current, output wire-fault protection | reboot |
| [`coil.conf`](coil.md) | inductance, low-side (synchronous rectifier) timing calibration | reboot |
| [`converter.conf`](converter.md) | topology and mode (PSU, PV emulator), input capacitance, control-loop gains, forced PWM | reboot |
| [`charger.conf`](charger.md) | charge voltages, pack detection, current limits, termination, CV hold and top balancing, partial and holiday charge, pack temperature, BMS source | reboot |
| [`tracker.conf`](tracker.md) | MPPT sweep and scan timing | reboot |
| [`mqtt.conf`](mqtt.md) | broker, TLS, BMS topics, output-current limit topic, console | `svc rs mqtt` |
| [`ha.conf`](ha.md) | Home Assistant BMS source service (build option) | `svc rs ha` |
| [`tele.conf`](tele.md) | InfluxDB UDP telemetry, BLE telemetry stream and advertising, idle interval | `svc rs tele`; `idle_interval_ms` reboot, `adv_ms` `svc rs ble` |
| [`wifi.conf`](wifi.md) | Wi-Fi credentials, roaming, Improv Wi-Fi | reboot; `wifi add` at once |
| [`ftp.conf`](ftp.md) | FTP service | `svc rs ftp` |
| [`http.conf`](http.md) | HTTP config-file service (build option) | `svc rs http` |
| [`portal.conf`](portal.md) | setup access point with the wizard (build option) | `svc rs portal` |
| [`telnet.conf`](telnet.md) | telnet console service | `svc rs telnet` |
| [`tlscon.conf`](tlscon.md) | TLS-PSK console service (build option) | `svc rs tlscon` |
| [`scope.conf`](scope.md) | raw ADC streaming service | `svc on\|off` |
| [`lcd.conf`](lcd.md) | status display service | `svc rs lcd` |
| [`ble.conf`](ble.md) | BLE/NUS console service, pairing window, bond policy, passkey | reboot |
| [`bms.conf`](bms.md) | BLE BMS client service (build option) | `svc rs bms` |
| [`extport.conf`](extport.md) | external comms port service, VE.Direct output (build option) | `svc rs extport` |
| [`sync.conf`](sync.md) | wired and beacon PWM-clock sync | `svc rs bsync`; wired-sync keys reboot |
| [`pprof.conf`](pprof.md) | sampling profiler rate | reboot |
| [`vconv.conf`](vconv.md) | virtual converter plant (simulation builds) | reboot |
| [Examples](examples.md) | Complete configurations | — |
