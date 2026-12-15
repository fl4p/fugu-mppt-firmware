---
title: Host tools
sidebar_position: 8
---

# Host tools

The Python and shell tools under `etc/` and the repo root let you talk to, update, provision, and test devices
from a PC.

Run them from the repo root with a Python 3 environment that has their dependencies. For example, set up a virtualenv:

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install pyserial bleak paho-mqtt zeroconf requests rich tqdm tamp   # + aioesphomeapi for --ble-proxy
```

Keep `aioesphomeapi` out of the ESP-IDF Python environment, because its dependencies break `idf.py`. Tools that call
`idf.py`, `parttool.py`, or `esptool` need a sourced ESP-IDF environment. Initialize the submodules with
`git submodule update --init etc/fugu etc/idf-devtools etc/adcscope`.

The following table lists the tools and their purpose.

| Tool                                                       | Purpose                                          |
|------------------------------------------------------------|--------------------------------------------------|
| [`etc/fugu_console.py`](#fugu_consolepy)                   | Console client over serial, telnet, BLE, MQTT    |
| [`etc/fugu_health.py`](#fugu_healthpy)                     | Read-only health check table                     |
| [`etc/ota.py`](#otapy)                                     | OTA update over Wi-Fi via the MQTT, telnet or serial console |
| [`etc/ota_mqtt.py`](#ota_mqttpy)                           | `ota.py --via mqtt`                              |
| [`etc/ota_ble.py`](#ota_blepy)                             | OTA update over BLE                              |
| [`provision.py`](#provisionpy)                             | Write a board config to the `littlefs` partition |
| [`etc/dump_littlefs.py`](#dump_littlefspy)                 | Read the `littlefs` partition back               |
| [`flash.sh`](#flashsh)                                     | Serial flash with a device name for the ELF archive |
| [`etc/idf-devtools/flash-diff.sh`](#flash-diffsh)          | Incremental serial flashing                      |
| [`etc/idf-devtools/elf_archive.py`](#elf_archivepy)        | Archive build ELFs, decode coredumps             |
| [`etc/scope.py`](#scopepy)                                 | ADC soft oscilloscope (adcscope)                 |
| [`etc/measure_coil.py`](#measure_coilpy)                   | Measure coil inductance and rectifier timing     |
| [`etc/influx_binary_proxy.py`](#influx_binary_proxypy)     | Decode binary/BLE telemetry to InfluxDB          |
| [`etc/e2e-test/run_e2e.py`](#run_e2epy)                    | Host-side end-to-end test runner                 |

## fugu_console.py

`fugu_console.py` is a console client for the firmware's text [command protocol](console.md). It runs one command (`-c`), a batch from
stdin (`--stdin`), or an interactive REPL. With no arguments at all it scans all transports (serial ports, mDNS,
port-forwarded telnet endpoints listed in `etc/nat.env`, local BLE, an ESPHome BLE proxy in `$BLE_PROXY`, and the MQTT
broker in `$MQTT_HOST`) and prints how to connect, without connecting.

The following examples cover discovery, the REPL, single commands, a batch, and a coredump:

```bash
python3 etc/fugu_console.py                                  # discover devices
python3 etc/fugu_console.py -p $ESPPORT                      # REPL over serial
python3 etc/fugu_console.py --ip <host> -c status -c sensor  # two commands, one connection
python3 etc/fugu_console.py --ble --name <name> --stdin < cmds.txt  # batch over BLE
python3 etc/fugu_console.py -p $ESPPORT --coredump get       # pull + decode a coredump
```

`fugu_console.py` accepts the following flags.

| Flag                                  | Meaning                                                                        |
|---------------------------------------|--------------------------------------------------------------------------------|
| `-p`, `--port`                        | Serial port (default `$ESPPORT` or autodetect)                                 |
| `-b`, `--baud`                        | Baud rate, default 115200                                                      |
| `--ip HOST[:PORT]`                    | TCP/telnet                                                                     |
| `--tls HOST[:PORT]`                   | TLS-PSK console (default port 992), key from `--psk`/`--psk-id` or `$FUGU_PSK`/`$FUGU_PSK_ID` (identity default `fugu`); Python 3.13+ |
| `--ble [NAME]`                        | BLE NUS; filter by advertised name with `NAME` or `--name`                     |
| `--name`, `--address`                 | Name substring filter (BLE name or MQTT hostname, default `fugu`), BLE address |
| `--adapter hciN`                      | BlueZ adapter (Linux)                                                          |
| `--ble-proxy HOST[:PORT]`             | BLE via an ESPHome `bluetooth_proxy` (plaintext API, default port 6053); `--proxy-password` (default `$ESPHOME_API_PASSWORD`) |
| `--mqtt [BROKER]`                     | MQTT (bare: `$MQTT_HOST`), with `--mqtt-port`, `--mqtt-user`, `--mqtt-pass` (defaults `$MQTT_PORT`/`$MQTT_USER`/`$MQTT_PASS`, filled from `etc/mqtt.env`); see [MQTT topics](mqtt.md) |
| `--mqtt-readonly`                     | Stream the log, never publish commands (refused with `-c`, `--stdin`, `--coredump`) |
| `-c`, `--command CMD`                 | Run a command and exit; repeatable                                             |
| `--stdin`                             | Run newline-separated commands from stdin (auto when stdin is piped)           |
| `--elf PATH`                          | ELF for [`peek <symbol>`](../development/debugging/peek.md) / `sym` resolution (default `$FUGU_ELF` or newest build) |
| `--tele`                              | With `--ble`: subscribe the telemetry stream and print decoded lines           |
| `--coredump [info\|get\|erase]`       | Inspect, fetch and decode, or erase the stored coredump                        |

With more than one command (`-c` repeated, `--stdin`, or piped stdin), the client heads each reply with
`=== <cmd> ===`; `--stdin` skips blank lines and `#` comments. On every transport the device ends each command's
output with `OK: <cmd>` or `ERR: <cmd>`, secrets masked as `***` ([Secrets](console.md#secrets)). The MQTT log
topic and the telnet log also carry the markers of serial and BLE commands.

Transports and line handling live in the `etc/fugu` package ([fl4p/fugu-py](https://github.com/fl4p/fugu-py)).

### Protected devices

Hostnames listed in `etc/protected-devices` (one per line; `$FUGU_PROTECTED`, comma-separated, overrides the file)
are guarded against unattributed changes. The client sends read-only commands to them as usual. Before a
state-changing command, it confirms the hostname from the device (`hn`). Then it checks that the caller holds the
device's lock, named after the hostname, in the lock script `~/bin/lock.sh`, which is not part of this repository.
Without the lock, or without that script, the client refuses before sending anything, and names the lock and its
current holder.

For other devices, the client refuses a state-changing command only while another caller holds the device's lock.
A free, parked or expired lock, one whose holder has exited, a device without a lock, or a missing lock script let the
command through. A lock taken with `--session` counts as the caller's only when `AGENT_LOCK_SESSION` holds that
session.

Read-only commands are the firmware's read-only console list (`kRoCmds` in `src/console/con_guard.h`) plus the host-side
`peek`, `sym`, `peek-struct`, `coredump info|get` and the `pwr` reads. Everything else is state-changing, including
`+N`, `-N` and unknown commands. A line is read-only only if each of its `;;`-separated commands is.

| Option | Effect |
|---|---|
| `--take-lock` | Acquire the free device lock for this run; it is released on exit, Ctrl-C or error |
| `--lock-note "<why>"` | Note stored with the lock that `--take-lock` takes |
| `--no-lock-guard` | Send without the lock; the command is still recorded |

The lock `ota-<hostname>` also counts, but only for `ota` and `ota-ble`. While another caller holds it, every
other state-changing command is refused: the device is mid-update. In the REPL the check runs on every
line. Each state-changing command sent to a protected device is appended to `elf-archive/console-commands.jsonl`
with the time, device, command (secrets masked as in the firmware log), transport, caller and whether the lock was
held. Unlisted hostnames, for example bench boards, are not guarded.

## fugu_health.py

`fugu_health.py` runs read-only commands (`ip`, `status`, `mem`, `svc list`, `sensor`, `coredump info`) and prints a
verdict table. It never drives the converter. It takes a subset of the `fugu_console.py` transport flags (`-p`, `-b`,
`--ble`, `--name`, `--address`, `--ble-proxy`, `--proxy-password`, `--ip`, `--mqtt BROKER` and the other `--mqtt-*`
flags), plus `--plain` (borderless table) and `--timeout` (per command, default 6 s). It needs `rich`.

## ota.py

`ota.py` updates devices through their console, one after the other, and stops at the first failure. `--via`
picks the console:

| `--via`          | Console                                     | Targets                                                  | Image served from this host when          |
|------------------|---------------------------------------------|----------------------------------------------------------|-------------------------------------------|
| `mqtt` (default) | MQTT console (`cmd_input=1`, see [MQTT topics](mqtt.md)) | `--name`, or `-m` over the hostnames the broker has seen | this host is on the broker's /24           |
| `ip`             | Telnet (port 23, the `telnet` service must run) | `--ip HOST[:PORT]`, or `--name`/`-m` over [discovered devices](#ip-discovery) | the connection is direct (the URL uses this host's address as the device sees it) |
| `serial`         | Serial port `-p` (default `$ESPPORT` or the first USB port), `--baud` | The device on that port                     | the device's `ip` reply is on this host's /24 and, with `--relay auto`, a TCP connect to its port 23 gets an answer |

Otherwise the image is staged on the relay host (`etc/ota-via-relay.sh`); a telnet connection through an ssh
tunnel always uses the relay. The MQTT broker and its credentials come from `$MQTT_HOST`, `$MQTT_PORT`,
`$MQTT_USER` and `$MQTT_PASS` (filled from `etc/mqtt.env`); when the broker is not directly reachable, `ota.py`
opens an ssh tunnel to it.

<a id="ip-discovery"></a>With `--via ip`, `--name` and `-m` pick from the devices found by the `scope` service's
mDNS record (`_scope._tcp`) and the port-forwarded endpoints in `etc/nat.env`.

Before the first device it fetches `origin/main` and refuses to run when its own checkout is older:

- behind `origin/main` in the OTA tooling (`ota.py`, `ota_mqtt.py`, `ota_common.py`, `ota-via-relay.sh`,
  `fugu_console.py`, `migrate_side_keys.py`, `checkout_fresh.py`, `protected-devices`, or the `etc/fugu` and
  `etc/idf-devtools` pins)
- `etc/fugu` or `etc/idf-devtools` checked out at an older commit than the checkout pins, or not checked out
- no `origin/main` to compare with

An image commit behind `origin/main` only prints a warning. When the fetch fails, it compares with the
last fetched `origin/main` and says so.

For each device it:

1. Locks onto the exact hostname (with `--ip` or `serial` and no `--name`, the hostname it reads, which must match
   `-m` if given) and reads `bootinfo`.
2. Runs pre-flight checks: a read-only telnet console (with `ip`, the banner's `Read-only console` line:
   `telnet.conf` `trusted=0` refuses `ota`; set `trusted 1` over `mqtt` or serial and run `svc rs telnet`, or use
   another transport), the device's own lock (held by another caller or parked), image flags, an unconfirmed
   running image, a `-dirty` image, conf keys the new image fails setup on, a calibration, sweep or balance run in
   progress, and the `--check` commands. Conf keys that fail setup (a renamed key, a role key, a sync key still in
   `converter.conf` or `bsync.conf`, a key set under both its old and new name, `wire_protect=2` for an image
   without the wire guard, `bms_source=ha` for one without the Home Assistant BMS source) refuse the OTA even with
   `--yes` and print the `etc/migrate_side_keys.py` fix; a conf file that cannot be read asks first. A `-dirty`
   image is refused for the live converters named in the script unless `--allow-dirty`, or unless the tree it was
   built in has no uncommitted firmware inputs.
3. Serves the image over HTTP (see the table above), sends `ota <url>` and follows the download (retrying a
   failed one with backoff) and the reboot into the new image. The device's `ota: update failed:` line ends the wait and gives the reason (a reboot
   after it, once BLE was released, is expected). An `ERR` to `ota` before any download line is
   reported and not retried when the device logged why between its echo of the command and the `ERR` (read-only
   console, command not found) or the telnet banner said read-only. Over telnet and serial, the reboot ends the link
   and the tool reconnects.
4. With verification on (the default), waits for [`rollback=VALID`](../internals/ota.md#rollback-and-boot-watchdog), watches the new boot's log for faults, and
   diffs the `--check` outputs. A device uptime that grew less than the wall-clock time since `rollback=VALID`
   counts as a restart. With `mqtt`, when the console log it receives has a gap since the new boot (no line for
   60 s, or this host was asleep), it reads the log on the relay host instead (`--relay-log`); a gap there too makes
   the result UNVERIFIED. With `ip` and `serial`, the gap counts from the `OTA Succeed` line, so a
   reconnect that took more than 60 s makes the result UNVERIFIED; after a reconnect, the result notes that lines
   before it were not seen.

Real runs hold the system locks `ota-<device>` and `ota-relay` and record every OTA in
`elf-archive/ota-owners.jsonl`. A run without `-n`, `--name`, `-m`, `--ip` or `--via serial` is refused.

It exits with 0 when updated, already current or a dry run passed, 1 when an OTA or verification failed or was
refused, and 2 on an error before `ota` was sent: no broker, connect failed, wrong hostname or project, no
`bootinfo` reply, an unusable image or ELF, failed staging, or a link lost before `ota`.

```bash
.venv/bin/python3 etc/ota.py --name <hostname> --bin build/fugu-firmware.bin -n   # dry run first
.venv/bin/python3 etc/ota.py --name <hostname> --bin build/fugu-firmware.bin
.venv/bin/python3 etc/ota.py --via ip -m <regex> -n                               # telnet, by discovery
./ota.sh -n --name <hostname>                                                     # idf.py build, then ota.py
```

`./ota.sh` forwards its arguments to `ota.py` and refuses (exit 2) unless they contain `-n`, `-m`, `--name`, `--ip`
or `--via serial`.

`ota.py` accepts the following main flags (`--help` lists the timeouts and the relay and gateway options).

| Flag                        | Meaning                                                                    |
|-----------------------------|----------------------------------------------------------------------------|
| `--via mqtt\|ip\|serial`     | Console transport, default `mqtt`                                          |
| `--name HOST[,HOST…]`       | Exact hostnames, updated in this order                                     |
| `-m`, `--match REGEX`       | Devices whose hostname matches (`re.search`); with `--name`, a check on the named devices |
| `--ip HOST[:PORT]`          | `--via ip`: one device's telnet address                                    |
| `-p`, `--serial-port PORT`  | `--via serial`: the port                                                   |
| `--bin PATH`                | Image, default `build/fugu-firmware.bin` (`build/bootloader/bootloader.bin` with `--bootloader`) |
| `-n`, `--dry-run`           | Connect, read `bootinfo`, run the checks and stage the image; do not send `ota`. Without a terminal or `--yes`, a guard prompt the real run would stop at makes it exit 1 |
| `-f`, `--force`             | Update even when the device already runs the image version (a `-dirty` version never counts as current) |
| `--check CMD`               | Read-only command run before and after, shown as a diff; repeatable        |
| `--no-verify`               | Skip the `rollback=VALID` wait (`--valid-timeout`, 90 s) and log watch (`--watch`, 120 s) |
| `--retries N`               | Retries after a failed download, default 2 (`--retry-backoff`, default `30,90` s). A broker link lost after `ota` was sent is not retried (see `--relink-timeout`) |
| `--relink-timeout S`        | `mqtt`: a broker link lost after `ota` was sent: reconnect for about S s (default 900) and judge the result from `bootinfo`; no reply in time is recorded as `lost` |
| `--relay-log PATH`          | `mqtt`: console log on the relay host that the boot-log watch reads after such a loss, or after a gap in the received log, from the `ota` command on. Unreadable or without that command: the result is UNVERIFIED |
| `--yes`                     | Accept the guard prompts (not the bootloader prompt)                       |
| `--allow-driver-change`     | Push across a gate-driver change or an unverified driver                   |
| `--allow-stale-tools`       | Run although this checkout's OTA tooling is older than `origin/main`        |
| `--allow-dirty`             | Push a `-dirty` image with uncommitted firmware inputs to a live converter |
| `--lock-wait S`             | Wait up to S s for a held device, `ota-<device>` or `ota-relay` lock (default 0: refuse) |
| `--ignore-device-lock`      | Push although another caller holds the device's own lock                   |
| `--broker`, `--port`        | MQTT broker, default `$MQTT_HOST`, `$MQTT_PORT`                            |
| `--bootloader`              | Push a bootloader instead of the app, see below                            |

### Bootloader

`--bootloader` sends `ota bootloader <url>` with a bootloader image. Per device it prints the current
bootloader (the `bootinfo` `bootloader:` line) next to the new one, skips a device that already has it (unless
`-f`), and runs the device-lock check. A device whose running image is not confirmed yet (`PENDING_VERIFY`) is
refused. The device itself refuses unless conversion was stopped with `dc 0`; a power loss during the final copy
bricks it until a serial flash. The push asks first and is refused without a terminal (`--yes` does not accept
it). It takes the same locks and writes the same record as an app OTA. The result is OK only when the `bootinfo`
`bootloader:` line, read from flash after the push, shows the image's SHA-256; otherwise it is FAILED or
UNVERIFIED. The new bootloader runs after the next reset.

## ota_mqtt.py

`ota_mqtt.py` runs [`ota.py`](#otapy) with `--via mqtt` and takes the same flags.

## ota_ble.py

`ota_ble.py` pushes an image over the BLE NUS link, for devices without Wi-Fi. It needs a `CONFIG_FUGU_WITH_BLE`
build with the `ble` service on, `bleak` on the host, and the `esp-ota-ble` host module (from `managed_components/`
after the first build, a local `../esp-ota-ble`, or `$ESP_OTA_BLE_HOST`). If the device already runs the image's
version, it skips the push. Like `ota.py`, it asks before pushing an image whose gate driver differs from the
device's, or when either side can't be determined.

The following command pushes the default image to a named device:

```bash
python -m etc.ota_ble build/fugu-firmware.bin <name>
```

`ota_ble.py` accepts the following arguments and flags.

| Flag / argument                 | Meaning                                                                  |
|---------------------------------|--------------------------------------------------------------------------|
| `bin`                           | Image, default `build/fugu-firmware.bin`                                 |
| `name`, `-n`, `--name`          | Device name or BLE address filter (default `$BLE_NAME`)                  |
| `-f`, `--force`                 | Push even if the version matches (a `-dirty` version never matches)      |
| `-y`, `--yes`                   | Skip the confirmation for an image built without BLE                     |
| `--allow-driver-change`         | Push without asking across a gate-driver change                          |
| `--address`                     | Target BLE address                                                       |
| `--ble-proxy HOST[:PORT]`       | Via an ESPHome `bluetooth_proxy`; `--proxy-password`                     |
| `--xform auto\|raw\|tamp\|delta` | Payload: delta against the running image, compressed, or raw. `auto` picks the smallest supported |
| `--base-dir DIR`                | Extra directory to search for the running image (delta base); repeatable |

See [OTA over BLE](../guide/updating/ota-ble.md) and the [BLE OTA protocol](ble/ota.md).

### Transport selection

`ota_ble.py` accepts the shared esp-ota-ble transport controls. It loads the
host module from the esp-ota-ble component: a local `../esp-ota-ble` checkout beside
the repository, else `managed_components/esp-ota-ble/host` after the first build.
`ESP_OTA_BLE_HOST` overrides both.

`--ble-backend auto` picks the native CoreBluetooth sender on macOS when the Xcode
command line tools are installed, and Bleak everywhere else. It is the default in host
modules that offer it; the component revision pinned in `main/idf_component.yml`
predates it and defaults to Bleak. To force Bleak, pass `--ble-backend bleak`.

The native sender waits for CoreBluetooth's readiness callback. Bleak can only poll
`canSendWriteWithoutResponse`; when that flag stays false on a live link, the push
fails with `CoreBluetooth remained unwritable`.

On Linux, `--ble-backend bumble` takes `--adapter`, `--chunk`, `--ble-interval-ms`,
and `--ble-phy`. `--experimental-hci-packet-size 251` requires Bumble and `--adapter`,
and uses a nonstandard HCI packet size that only some controllers accept.

For prerequisites, restrictions, measurement limitations, and examples, see
[host transports](https://github.com/fl4p/esp-ota-ble/blob/main/doc/host-transports.md)
in the esp-ota-ble repository.

Direct OTA verifies the target digest on the new slot after reboot. The ESPHome
proxy path rejects direct-only flags.

`etc/test_ota_transport.py` tests the transport selection against fake peers; set
`ESP_OTA_BLE_HOST` to the component's `host` directory.

## provision.py

`provision.py` builds a littlefs image from `config/<board>` (or any directory containing `conf/`) with
`littlefs-python` and writes it to the `littlefs` partition with `parttool.py`. It leaves the firmware untouched.
The script is a wrapper for `etc/idf-devtools/provision.py`.

The following commands provision the `fmetal` config over a serial port:

```bash
export ESPPORT=/dev/ttyUSB0
./provision.py fmetal
```

`provision.py` reads the following environment variables.

| Env                   | Meaning                                                  |
|-----------------------|----------------------------------------------------------|
| `ESPPORT`             | Serial port (required)                                   |
| `IDF_TARGET`          | If set, must match `board.conf` `mcu`                    |
| `LITTLEFS_PARTITION`  | Target partition, default `littlefs`                     |
| `LITTLEFS_SIZE`       | Image size, default `0x20000`                            |
| `LITTLEFS_BLOCK_SIZE` | Block size, default `4096`                               |

See [Provisioning](../guide/getting-started/provisioning.md) and [Partition layout](partitions.md).

## dump_littlefs.py

`dump_littlefs.py` reads a littlefs partition over serial and unpacks it to a directory (default `littlefs-dump`),
or unpacks an existing image with `--input`. It accepts these flags: `-p`/`--port` (default `$ESPPORT`), `--partition` (default `littlefs`),
`--input`, `--keep-image PATH`, `--block-size`.

## flash.sh

`./flash.sh <device-name> [idf.py args]` sets `FUGU_DEVICE` so the flash is recorded under that name in the
[ELF archive](#elf_archivepy), then runs `idf.py` with the given arguments (`build flash` when there are none). It
sources ESP-IDF with `idf-export.sh` when `idf.py` is not on the path.

```bash
./flash.sh <name> -p $ESPPORT app-flash
```

## flash-diff.sh

`flash-diff.sh` wraps `esptool write-flash --diff-with` to re-write only the flash sectors that changed since the
last flash through the same port. It takes offsets and files from `build/flasher_args.json`. With no file argument,
it flashes the app. It needs esptool ≥ 5.2, which the ESP-IDF 6.0 Python environment provides.

The following command flashes the app:

```bash
etc/idf-devtools/flash-diff.sh -p $ESPPORT
```

`flash-diff.sh` reads these environment variables: `ESPTOOL_DIFF_CACHE` (default `build/.flash-diff`), `BUILD_DIR`
(default `build`), and `ESPTOOL`.

## elf_archive.py

`elf_archive.py` keeps one zstd-compressed ELF per unique build, deduplicated by the app ELF SHA-256, plus an
`index.jsonl` flash log, so a later coredump can be decoded against the exact build. `idf.py flash`/`app-flash`,
`ota.py` and `ota_ble.py` archive automatically; `ota.py` also archives a failed push (method `ota-<via>-failed`,
skipped by the `--device` fallback), since a rolled-back image may have crashed first. The archive lives in
`$ELF_ARCHIVE_DIR`, else in `elf-archive/` of the main checkout, found from any directory inside the repository; a git
worktree uses the main checkout's archive. Retention keeps the 30 most recently flashed builds (`$ELF_ARCHIVE_KEEP`),
the last 3 builds of every device (`$ELF_ARCHIVE_KEEP_PER_DEVICE`) and the 20 newest stored builds without a log row
(`$ELF_ARCHIVE_KEEP_UNINDEXED`).

The OTA tools also `store` the ELF without a log row when they pick the image, before anything is sent, so the build
decodes even when the push never finishes. `fleet-build.sh` stores each image it builds the same way.

When no archived build matches, `decode` searches the `build/` directories of the repository's git worktrees (and each
`--search DIR`) for the ELF whose SHA-256 is in the dump, archives it as method `found-local` and decodes against it.

The following commands decode a coredump, list the flash log, and extract an archived ELF:

```bash
python3 etc/idf-devtools/elf_archive.py decode coredump.bin             # match by SHA in the dump
python3 etc/idf-devtools/elf_archive.py decode --device <name> core.bin # fallback: latest build for device
python3 etc/idf-devtools/elf_archive.py list
python3 etc/idf-devtools/elf_archive.py find --device <name> -o fw.elf
```

Each subcommand accepts the following flags.

| Subcommand | Flags                                                                               |
|------------|-------------------------------------------------------------------------------------|
| `archive`  | `<device>`, `--method ota\|serial`, `--at ISO`, `--build-dir`, `--elf`, `--bin`, `--version`, `--foreground` |
| `store`    | `--build-dir`, `--elf`, `--bin`, `--foreground` (exit 1 when not stored)            |
| `list`     | `--device`                                                                          |
| `verify`   | `--device`, `--deep` (exit 1 on rows of another build, `LOST` ELFs, `ORPHAN` copies; `--deep` also on a blob that does not decompress to its sha) |
| `find`     | `--device`, `--at`, `--sha`, `-o`/`--out`                                           |
| `decode`   | `<core>`, `--device`, `--at`, `--sha`, `--search DIR`, `--core-format` (default `raw`) |

Set the device name for serial flashes with `FUGU_DEVICE=<name> idf.py flash`. See
[Debugging](../development/debugging/index.md).

## scope.py

`scope.py` launches the [adcscope](https://github.com/fl4p/adcscope) soft oscilloscope (`etc/adcscope` submodule)
against the firmware's `scope` service, which streams raw ADC samples over TCP. It passes its arguments through to
adcscope. The following flags are available.

| Flag                      | Meaning                                                    |
|---------------------------|------------------------------------------------------------|
| `--ip`                    | Device IP, skips discovery                                 |
| `--port`                  | TCP port, default 24                                       |
| `-m`, `--match`           | Connect to the device whose hostname contains this         |
| `--rate`                  | Fallback sample rate, default 2000 Hz                      |
| `--median`                | 5-tap median spike filter                                  |
| `--load DIR`              | Open a saved capture instead of a device                   |
| `--capture SECONDS`       | Headless: record all channels, save, print stats and exit  |
| `--out DIR`               | `--capture` output directory, default `<hostname>/<UTC time>` |
| `--discover-interval`     | Seconds between discovery sweeps, default 3                |

## measure_coil.py

`measure_coil.py` measures the coil inductance without a current probe. It uses Vin, Vout, and Iout at a series of
low duty cycles in DCM, with the output clamped by a battery, and reports the median `L0`. `--ls-sweep` instead holds the high side
and sweeps the low-side count to find the rectifier timing (`rect_offset_ns`, see [Rectifier timing calibration](../internals/rect-cal.md)). The on-device `measure-coil`
command is a port of this script.

:::danger
This drives the half-bridge (`dc`). Keep `--i-max` low and have a current-limited source.
:::

The following command runs 12 duty steps with a 1.5 A current limit:

```bash
python etc/measure_coil.py -p $ESPPORT --steps 12 --i-max 1.5
```

`measure_coil.py` accepts the following flags.

| Flag                              | Default | Meaning                                                       |
|-----------------------------------|---------|---------------------------------------------------------------|
| `-p` / `--ip` / `--ble [NAME]` / `--mqtt HOSTNAME` |         | Transport (one of); `--ble` without a name looks for `fugu`; `--mqtt` uses the broker from `etc/mqtt.env`. A read-only telnet console (`telnet.conf::trusted=0`) refuses `dc`, so the run stops |
| `--fsw`                           | from `pwm-dump` | Switching frequency as realized, Hz                   |
| `--pwm-max`                       | from `pwm-dump` | PWM period in timer ticks                             |
| `--steps`                         | 48      | Duty steps across the DCM band (the ring fit needs ≥ 16 DCM points) |
| `--lo`, `--hi`                    | 0.25, 0.9 | Start/end duty as a fraction of the DCM boundary             |
| `--i-max`                         | 2.0     | Abort a step above this Iout, A                               |
| `--dwell`                         | 3.0     | Settle time per step, s                                       |
| `--bidir`                         |         | Sweep up and down, compare                                    |
| `--plot-every N`                  | 0       | ASCII L plot every N points                                   |
| `--ls-sweep`                      |         | Low-side timing sweep; with `--hs`, `--ls-steps` (24), `--ls-lo` (0.5), `--ls-hi` (1.4) |
| `--apply`, `--apply-margin`       | 12      | With `--ls-sweep`: write `coil.conf` `rect_offset_ns` (and `rect_offset_drv`, the active gate driver, and `rect_offset_cal=1`), keeping a margin in counts |
| `--restore mppt\|off`             | `mppt`  | State when done                                               |
| `--ton-ns`                        | dead time, at least 50 ns | Bound of the high-side on-time offset used for the stated error |
| `--close-bf`, `--no-close-bf`     | close   | Close the backflow switch once forward current flows, as the on-device sweep does. Open, its body diode biases `L` about 4 % high and the high-duty protection trips near 2 A |
| `--yes`                           |         | Skip the confirmation                                         |
| `--save PATH`, `--no-save`        | `measure-coil-runs/<UTC time>-<hostname>.log` | Copy the whole output (header, rows, result) to a file; the default folder is at the repo root and not tracked |

See [Coil Inductance Measurement](../lab/coil-inductance.md).

## influx_binary_proxy.py

`influx_binary_proxy.py` decodes the binary telemetry wire (`tele.conf` `binary=1`, the BLE stream, or the BLE
advertising record) back into InfluxDB line protocol, then prints or forwards it. See
[Telemetry fields](telemetry-fields.md).

The following commands decode UDP telemetry, BLE advertisements, and a BLE stream forwarded to InfluxDB:

```bash
python3 etc/influx_binary_proxy.py --listen 0.0.0.0:8086                     # UDP, decode + print
python3 etc/influx_binary_proxy.py --adv --forward-udp 127.0.0.1:8089         # BLE advertisements
python3 etc/influx_binary_proxy.py --ble <name> --influx http://influxdb:8086 --db <db> --user <u> --password <p>
```

`influx_binary_proxy.py` accepts the following flags.

| Flag                       | Meaning                                                               |
|----------------------------|-----------------------------------------------------------------------|
| `--listen HOST:PORT`       | UDP listen address, default `0.0.0.0:8086`                            |
| `--ble NAME`               | Pull the BLE stream from one device (`--address`: argument is a MAC)  |
| `--ble-all`                | Pull from every device in range; `--scan-interval` (default 30 s)     |
| `--adv`                    | Observe connectionless advertisements; `--verbose` prints each record |
| `--forward-udp HOST:PORT`  | Forward decoded lines as UDP line protocol                            |
| `--influx URL`             | Forward over HTTP; `--db`, `--user`, `--password`, `--precision` (default `ms`); `--insecure` skips TLS certificate verification |
| `--test BLOB`              | Offline decode self-test                                              |

## run_e2e.py

`run_e2e.py` runs the host-side end-to-end tests in `etc/e2e-test/` (see [Automated bench tests](../lab/automated-bench-tests.md)), grouped into clusters by rig requirement, and
reports PASS/FAIL/SKIP. It skips tests whose prerequisites are missing and gives the reason. It exits with 1 on any
FAIL, 2 when nothing ran (all skipped, not with `--dry-run`), and 0 otherwise.

The clusters have the following rig requirements.

| Cluster       | Needs                                                                          |
|---------------|--------------------------------------------------------------------------------|
| `console`     | Any device, console only, non-destructive                                      |
| `mock`        | A mock-ADC build over serial                                                   |
| `destructive` | A bench unit only: deliberately panics, reboots, fuzzes                        |
| `power`       | A real converter with a coil; drives the half-bridge                           |
| `wifi`        | A controllable AP/router                                                       |

The following commands list the tests and run the `console` cluster over serial:

```bash
python etc/e2e-test/run_e2e.py --list
python etc/e2e-test/run_e2e.py --cluster console --serial $ESPPORT
```

`run_e2e.py` accepts the following flags.

| Flag                         | Meaning                                                              |
|------------------------------|----------------------------------------------------------------------|
| `--cluster`                  | `console` (default), `mock`, `destructive`, `power`, `wifi`, `all`   |
| `--serial DEV`, `--telnet HOST[:PORT]` | Device connection                                          |
| `--mock`                     | The connected build is a mock                                        |
| `--include-network`          | Also run NVS/Wi-Fi-mutating console commands (`wifi on`, `hostname`) |
| `--with-fuzz`                | Long fuzzers (destructive cluster)                                   |
| `--list`, `--dry-run`        | List tests / print each test's argv without running                  |
| `--mqtt-host`, `--restart-url`, `--ssid`, `--other-ssid`, `--psk`, `--router`, `--router-wan-ip` | Rig parameters (env: `MQTT_HOST`, `RESTART_URL`, `E2E_*`) |

See [Testing](../development/testing.md).
