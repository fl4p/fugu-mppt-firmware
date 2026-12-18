---
title: "Serial console"
sidebar_position: 3
description: "The console lets you control and inspect the charger while it runs."
---

# Serial console

*Original hand-written note: [doc/Console.md](https://github.com/fl4p/fugu-mppt-firmware/blob/main/doc/Console.md).*

The console lets you control and inspect the charger while it runs. You send text commands over
UART, USB serial-JTAG (or USB CDC), telnet, BLE NUS, TLS-PSK (`tlscon`), or MQTT. Every transport uses the same
string protocol, which also makes the console suitable for automated tests. Console and log output reaches every
connected transport.

The default UART baud rate is 115200. Terminate each command with `\n` or `\r` (new line).
A line typed on the serial, USB, BLE or `tlscon` console holds at most 127 bytes (`tlscon`: 128). A longer
line is discarded, not run, and answered with `ERR: line too long`; the next line works normally.
The firmware confirms a successfully handled command with this line:

```
OK: <cmd>
```

It confirms an unknown, malformed, or out-of-context command with `ERR: <cmd>`
and logs the reason. For an unknown command the reason is a parser error. For invalid
arguments or the wrong context it's the specific rejection message.

## Setup failure

When setup fails (a malformed or outdated conf file, a sensor that does not answer, an invalid converter
mode), the device stays up with the converter off and no control loop, so sensor values read `nan` and the
sample rate `0sps`. The firmware keeps the first error message, which is usually the cause; later errors
tend to be consequences of it. It shows up in these places:

- `bootinfo` and `status` print `setup: FAILED: <reason>`, for example
  `setup: FAILED: pwm_enable_pin and pwm_enable_level require HiLi`.
- The periodic `V=… st=…` status line ends with ` SETUP-ERR`.
- The message is logged again at error level once MQTT is connected, so the MQTT log mirror receives it too.

A freshly installed OTA image is confirmed only once the control loop samples, so after a failed setup
`bootinfo` keeps showing `rollback=PENDING_VERIFY` and, with a rollback-capable bootloader, the next reset
returns to the previous image.

## Secrets

Console output and the command echo reach every log output (serial, telnet, the MQTT log topic, a
`tlscon` session, the retained boot log), so the firmware masks secret values as `***`:

- In the command echo, the `OK:`/`ERR:` marker and command logs, everything after a word that names a secret key
  (contains `pass`, `psk`, `key`, `secret`, `token` or `cred`, any case), after the `:` of `wifi add` (and the older `wifi-add`), and after
  `://` when an `@` follows. `set-config mqtt.conf password hunter2` is acknowledged as
  `OK: set-config mqtt.conf password ***`.
- `set-config` logs a secret key's new and old value as `***`.
- `get-config` prints a set secret value as `***`. Read the plain file over FTP, HTTP or the USB config drive.
- `cat` masks `key=value` lines with a secret key, URI credentials, and the commands above in scripts.

Host tools that wait for the marker compare against both the full and the masked command.

## Trusted consoles

Each transport is trusted or untrusted. A trusted console runs every command.

| Transport | Trusted |
| --- | --- |
| UART, USB serial-JTAG, USB CDC | Yes |
| BLE NUS | Yes with `ble_security` `passkey` or `justworks` (encrypted, bonded); no with `none` |
| MQTT (`cmd_input=1`) | Yes: the broker authenticates; use broker credentials and ACLs on `pv/log/<host>/cmd` |
| TLS-PSK (`tlscon`) | Yes |
| Telnet | No, unless `telnet.conf` `trusted=1` |

An untrusted console runs a line only if every command in it is on the read-only list below. Otherwise the line
fails with `ERR: <cmd>` and a log line naming the reason, `refused: read-only console (telnet.conf trusted=0)` or
`refused: read-only console (ble.conf ble_security=none)`. New commands are not
on the list, so they are refused until added. The `+N`/`-N` PWM steps are refused. A command's aliases (`?`, `hn`,
`ifconfig`, `deadtime`, `fsw`, `getc`, `confhash`, `confcheck`, `service`) are allowed like the command.

| Command | Allowed arguments |
| --- | --- |
| `help`, `status`, `bootinfo`, `uptime`, `mem`, `tasks`, `rt-stats`, `intr`, `ip`, `netstat`, `wire`, `selftest`, `holiday`, `balance`, `sweep-curve`, `dt`, `pwm-freq`, `pwm-dump`, `rtprof`, `conf-hash`, `conf-check`, `conf-staged`, `scripts`, `hostname` | None |
| `sensor`, `get-config`, `ls`, `cat` | Any |
| `heap` | None, `check` or `tasks` |
| `svc` | None or `list` |
| `coredump` | None or `info` |
| `ble` | None or `bonds` |
| `wifi` | None or `ap` |
| `rect-cal` | `status` |
| `ha` | None, or `find` with or without a time |
| `bms` | None or `status` |

## System Commands

These commands manage the network, firmware updates, the clock, and resets.

| Command | Description |
| --- | --- |
| `wifi on`, `wifi off [minutes]` | Enable / disable Wi-Fi (and with it all network services). Disabling Wi-Fi usually increases the control-loop rate. Bare `wifi off` disables for good and clears the stored SSID in NVS; the setting persists across reboots (NVS `wifi_off`) until `wifi on`; `wifi off <minutes>` disables temporarily (RAM only, a reboot re-enables Wi-Fi) and re-enables after the timeout, keeping the stored SSID. Refused during an OTA push over BLE. |
| `wifi` | Print the Wi-Fi state in one line: `wifi: connected rssi=<dBm> ip=<address> ssid=<ssid>`, `wifi: not connected, trying ssid=<ssid>`, `wifi: not connected, no network stored`, or `wifi: off`. The SSID comes last and reads like in `wifi scan`. |
| `wifi scan` | List nearby Wi-Fi networks, strongest first: one `wifi scan: <rssi> <auth> <ssid>` line per network, then `wifi scan: <n> networks` and `OK`. `<rssi>` is in dBm, `<auth>` one word (`NO` for an open network, `OWE`, `WEP`, `WPA`, `WPA/WPA2`, `WPA2`, `WPA2/WPA3`, `WPA3`, `WPA2-EAP`, `WAPI`), and the SSID comes last, as it may contain spaces. Each SSID appears once, with its strongest access point; hidden networks are left out, and the list stops at 20. SSID characters outside printable ASCII read `?`. The scan takes a few seconds, and the console stays responsive meanwhile; a slow console (BLE, TLS) receives the list a few lines at a time before the `OK`. A connected station stays connected. A station that is not connected stops its connection attempts for the scan and retries at once afterwards. Fails with `wifi scan: wifi off`, `busy` while another scan runs, `timeout` after 10 s or `scan failed`; refused during an OTA push over BLE. Untrusted consoles cannot run it. |
| `wifi ap [on\|off]` | Builds with `CONFIG_FUGU_WITH_PORTAL`: bare, print `wifi ap: on ssid=<ssid> clients=<n> url=<url>` or `wifi ap: off`; `on` opens the [setup access point](config/portal.md) and keeps it open while the station is connected, `off` closes it until the next restart. Fails with `portal service not running`. |
| `wifi add <ssid>:<password>` | Store a new Wi-Fi network. With the setup access point open, it also makes one connection attempt at once. Firmware before 2026-12-03 only has the older `wifi-add <ssid>:<password>`, which current firmware no longer accepts. |
| `ip` | Show the local IP address. |
| `hostname [name]` (alias `hn`) | Without an argument print the hostname; with one set it (persisted in NVS, applied on next boot). |
| `ota <url>` | Download and flash a new app image from an HTTP(S) URL. Refused, before anything is stopped, while the running image is still pending verify (`ESP_ERR_OTA_ROLLBACK_INVALID_STATE`, up to about 20 s after an OTA reboot) or Wi-Fi is not connected. Halts the converter and ADC during the update and shuts BLE down for the download (a BLE console link closes). On failure it prints `ota: update failed: <error> at <n> % (<bytes>/<size> B) after <t> s`. When BLE was shut down it then reboots into the running image, without an `ERR` reply; only a console that is connected at that moment sees the line. Otherwise it restores the previous mode and replies `ERR`, and these lines are replayed to a console (MQTT, telnet) that reconnects within 120 s. Works on a board whose setup failed (no control loop, converter never started). |
| `ota bootloader <url>` | Download a bootloader image, verify it and write it to the bootloader region; active after the next reset. Requires conversion stopped with `dc 0`, or a board whose setup failed (no control loop). See [bootloader update](../guide/updating/ota-wifi.md#bootloader-update). |
| `set-time <epoch_ms>` | Set the wall clock without NTP (epoch milliseconds; sets TZ to CET). For BLE-only telemetry; SNTP still runs when WiFi comes up and may step the clock. |
| `tele-mqtt [seconds]` *(needs `CONFIG_FUGU_WITH_TELE_MQTT`)* | Lease the MQTT telemetry stream on `pv/tele/<hostname>` for 1..3600 s (binary wire, uncompressed, see [MQTT topics](mqtt.md#telemetry-stream)); a new lease replaces the remaining time, `0` stops. Requires a set clock, a connected broker, and `tele.conf binary=1` while the `tele` service runs. No argument prints the state, the seconds left and the dropped bytes. |
| `mqtt scan [seconds] [filter ...]` | List the live MQTT value topics matching `filter` (an MQTT topic filter, default `#`; up to 4 filters separated by spaces, for example `mqtt scan 8 +/soc/# +/cell_voltages/max`) with their last payload, collected on a temporary subscription for `seconds` (1..15, default 5). Only topics whose payload the firmware reads as a number are listed (the whole payload, as for a BMS topic); topics under `homeassistant/` (discovery) and `$SYS/` are left out, so they never fill the list. Retained messages arrive at once, so BMS topics usually show up at the start. Prints one `mqtt scan: <topic> = <payload>` line per topic, then `mqtt scan: <n> topics`, and `mqtt scan: truncated at <n>` when it kept the first 48 topics (or ran out of heap first); then `OK`. A topic keeps its first 96 characters, a payload its first 24, and characters outside printable ASCII read `?`. The console stays responsive meanwhile; the `OK` arrives when the time is up and the list is out, which a slow console (BLE, TLS) receives a few lines at a time. Every list line starts with `mqtt scan:`, so a payload never forms a whole `OK: <command>` line. Fails with `mqtt scan: mqtt not connected` without a broker connection, `busy` while another scan runs, `invalid topic filter` for a malformed filter or more than 4, and ends with `mqtt scan: mqtt stopped` and `ERR` when the `mqtt` service stops first, or `mqtt scan: disconnected` and `ERR` when the broker connection drops. The subscriptions end with the scan, except for a filter that equals one of the firmware's own topics (BMS topics, `pv/log/<host>/cmd`), which stay subscribed. While it runs, the firmware's own topic handlers skip retained replays and back-to-back duplicate copies the extra subscription causes. Untrusted consoles cannot run it, because it reveals other devices' broker data. |
| `ha` | Home Assistant BMS source (builds with `CONFIG_FUGU_WITH_HA_BMS`): link state (`idle`, `wifi down`, `connecting`, `auth`, `live`, `auth refused`, `backoff`), address, Home Assistant version, sessions since the service start, renders, seconds since the last render, free stack of its task and the last error; then `charger bms_source=`, and one line per configured entity with its last value and the seconds since then (`never` before the first), with `unit not usable` when its unit does not fit. Without the build option, a bare `ha` fails with `ha: expected find [ms]` (with it, a wrong argument fails with `ha: expected find [ms] or scan [filter]`). See [ha.conf](config/ha.md). |
| `ha scan [filter ...]` | Builds with `CONFIG_FUGU_WITH_HA_BMS`: list the Home Assistant sensors a BMS role could use, from the `ha.conf` `url` with its `token` (`POST /api/template`, plain HTTP, 5 s timeout). A sensor is listed when its state is a number and its unit is V, mV, A, mA, Ah, mAh, °C, °F or K; per-cell voltage entities that end in a cell number (`…cell_voltage_3`) are left out. Up to 4 filters (1 to 48 characters of `a-z`, `0-9`, `_` and `.`) keep only entity ids that contain one of them. Prints `ha scan: <entity> = <state> <unit>` per sensor, then `ha scan: <n> entities` and `OK`; after about 4 KB of lines the list stops with `ha scan: truncated at <n>`. Fails with `ha scan: wifi off`, `wifi not connected`, `busy`, `up to 4 filters`, a bad filter, `ha.conf no url`, another `ha.conf` URL error, `ha.conf token missing or bad`, `connect <host>:<port> failed`, `send failed`, `no reply`, `auth refused: bad token or not an admin user` (HTTP 401: Home Assistant serves `/api/template` to administrators only), Home Assistant's error message, `HTTP <code>`, `read failed` or `reply cut short`. Does not need the `ha` service running. Not on the read-only list: it reads Home Assistant with the stored token. |
| `ha find [ms]` | Look for Home Assistant on the local network over mDNS (service `_home-assistant._tcp`) for `ms` milliseconds (default 3000, clamped to 500..10000). Prints one line per instance, at most 4: `ha find: <name> url=<url> version=<version> host=<host> port=<port>`, then `ha find: <n> found` and `OK`. `<name>` is the announced instance name (Home Assistant uses its location name), `<host>` the announced host name with `.local`, `<port>` the announced service port. `<url>` is the announced `internal_url`, else `base_url`, else `http://<IPv4 address>` with `:<port>` unless the port is 80; a URL counts only if it starts with `http://` or `https://` and contains no spaces or control characters. Never assume port 8123: an installation may announce another one. Values are percent-encoded: a space, `%`, `?`, a control character or a byte outside ASCII reads `%XX` (hex, as in a URL), so every line has the same five space-separated fields and decodes with a URL decoder. A field reads `?` when it was not announced, is empty, or would be longer than its limit (64 characters for the name, 100 for the URL, 24 for the version, 72 for the host). Every line starts with `ha find:`, so an announced value never forms a whole `OK: <command>` line. An answer without an IPv4 address still lists the instance and its announced URL. The console stays responsive meanwhile. Fails with `ha find: wifi off`, `wifi not connected`, `mdns not running`, `busy` while another `ha find` runs, or `query failed`; ends with `ha find: wifi off` and `ERR` when Wi-Fi is switched off first, `ha find: mdns stopped` when Wi-Fi reconnects meanwhile, and `ha find: timeout` when no result arrives 3 s after the time is up. mDNS does not cross routers: a device on another subnet or VLAN does not see Home Assistant, and neither does one where Home Assistant runs in a container without host networking. |
| `tele-ble [0\|1]` *(needs `CONFIG_FUGU_WITH_BLE_TELE`)* | Start/stop the BLE telemetry stream on the NUS TELE characteristic (binary wire, tamp-compressed). Requires the `ble` service running, a connected BLE client, a set clock (`set-time`), `tele.conf ble=1`, and either the `tele` service stopped or `tele.conf binary=1` + `svc rs tele`; no argument prints status + dropped bytes. Host side: `etc/influx_binary_proxy.py --ble` or `etc/fugu_console.py --ble --tele`. |
| `curl [-X M] [-H k:v] [-d data] <url>` *(needs `CONFIG_FUGU_WITH_NETTOOLS`)* | Blocking HTTP(S) request that prints the status line and response body to the issuing console. TLS is verified against the mbedTLS certificate bundle. `-X` sets the method (GET/POST/PUT/DELETE/HEAD/PATCH); `-d` sends a request body (implies POST, defaults Content-Type to form-encoded unless a `-H Content-Type:…` is given); `-H` adds a header (up to 4, `key:value`). Flag values are single tokens without spaces, so use compact JSON. The body is streamed and capped at 16 KB. |
| `ping <host> [count]` *(needs `CONFIG_FUGU_WITH_NETTOOLS`)* | ICMP echo to an IPv4 host/IP (`count` 1–60, default 4; a count out of range falls back to 4). Prints per-reply lines (seq/ttl/time) and a sent/received/loss summary. |
| `nslookup <host>` (alias `resolve`) *(needs `CONFIG_FUGU_WITH_NETTOOLS`)* | Print every IPv4 address the resolver returns for `<host>`. |
| `tcpconnect <host> <port>` (alias `probe`) *(needs `CONFIG_FUGU_WITH_NETTOOLS`)* | Non-blocking TCP connect with a 5 s timeout; reports `open` / `refused` / `timeout` / `error` and the elapsed time. Port-level reachability check for a broker or OTA endpoint. |
| `netstat` (alias `ifconfig`) *(needs `CONFIG_FUGU_WITH_NETTOOLS`)* | STA link + IP config snapshot: ssid/bssid/channel/rssi, ip/gateway/netmask/dns, and MAC. |
| `restart` (aliases `reset`, `reboot`) | Reset the MCU. |

## Control & Diagnostics

These commands control the fan, LED, log levels, and ADC, and inspect sensors, memory, tasks, files, and crashes.

| Command | Description |
| --- | --- |
| `fan <float>` | Fan output, 0–100. Currently on/off only: above 10 it switches fully on. Automatic cooling can replace this setting on the next temperature poll, including in manual PWM and while stopped. |
| `led <RRGGBB>`, `led <RGB>` | Set the LED color in hex or short hex (e.g. `led 33ff33` or `led 3f3`). |
| `sensor` | Dump per-sensor state (last/raw value, current-sensor zero and how many calibrations in a row kept the previous zero because it did not settle, EWM average and std, adaptive-noise-filter stats). Physical sensors add a `ripple:` line with the ripple filter state: notch on/off, its frequency and depth (`notch on f0=100.0Hz -15.0dB`), and the comb on/off with its window length in samples and the sensor's sample rate (`comb on L=4.51 fs=451.0Hz`, L = fs / f0; see `sensor.conf::ripple_filter`). Physical sensors also add a `noise:` line from the last kept [noise fingerprint](../internals/signal-filters.md#noise-fingerprint) window: residual (mean \|v − median\| after notch and comb; `nan` for a stalled channel), despike clips of the samples in the window (`n/a` with despike off and on the NTC), and the window's age (`-1` = none yet). A `Noise fingerprint:` block follows the sensors: current and window `filt_ver`, kept and dropped windows, ring entries lost, the ripple tone (`Hz`, `snr`, steady blocks, `h2/h1` or `n/a`, age) and per decision mode (`slow`, `hold`) σ of dP between 500 ms periods at a held duty, the fraction past the slow-mode threshold, pairs and age. `sensor avg` prints one compact line of EWM averages (`sens: vin=… iout=… …`) for fast polling. The ANF line reads `(stale)` unless the filter is enabled (it is kept off the RT path by default); since `anf on` does not currently work, it always reads `(stale)`. |
| `anf [on\|off]` | **Currently not working:** `anf on`/`anf off` are rejected with `ERR:` (the command is registered without an argument); bare `anf` only prints the state. Intended: enable/disable the per-sample AdaptiveNoiseFilter, which feeds the noise/NSR stats in `sensor`. It's diagnostics-only and off by default to keep it out of the RT sample path; turn it on while inspecting sensor noise, off when done. |
| `mem` | Display heap and PSRAM size (total and free). |
| `heap [check\|tasks\|lows [reset]]` | Per-capability heap report (INTERNAL / DMA / SPIRAM): free, minimum-ever-free, and largest free block (bytes), which shows fragmentation. `heap check` additionally runs `heap_caps_check_integrity_all` and prints `OK`/`CORRUPT`. Builds with `CONFIG_HEAP_TASK_TRACKING` (bench overlay `sdkconfig.d/heaptrack`) also print the INTERNAL allocated bytes and block count, and `heap tasks` lists the internal heap held per owning task (task stacks count to the task that created them), each task's stack block size and stack never used. These diagnostics walk the whole heap and lock the scheduler briefly, so they are not for live converters. Builds with `CONFIG_FUGU_HEAP_LOWS` (bench overlay `sdkconfig.d/heaplow`) record each allocation after which the DMA or INTERNAL minimum free has dropped, including transients inside the heap call such as a realloc that moves: `heap lows` lists the last 24 (uptime ms, DMA and INTERNAL minimum, DMA and INTERNAL free after it, size, caps, task, 4 caller PCs) and counts the allocations it could not check while the flash cache was off, then every allocation of 2048 B or more (count, last 8, same columns), `heap lows reset` lists them and restarts the minimum from the current free (IDF local-minimum monitor, so the min-ever of `heap`, `bootinfo` and telemetry reads from that reset on; the TLS console uses the same monitor, so do not combine the two). |
| `tasks` | FreeRTOS task table: name, state (run/rdy/blk/sus), priority, pinned core (0/1/any), and minimum-ever free stack in bytes (`uxTaskGetStackHighWaterMark`), the value to watch for stack overflows. Complements `rt-stats` (which shows CPU %, not headroom). Safe while converting: the task lists are read in short kernel-lock sections of at most two tasks each, and the stack is counted outside the lock. The last line, `loop gap during command: max <n> us`, is the longest control-loop gap seen while the command ran; it should stay near one sample period. |
| `intr` | Interrupt allocation table per CPU core: interrupt number, priority, type, and the peripheral source using it (reserved, free and CPU-internal lines are left out). Use it to check which core serves a peripheral's interrupt. |
| `bootinfo` | Last reset reason (`POWERON`/`PANIC`/`TASK_WDT`/`BROWNOUT`/…), the setup result (`setup: ok`, or `setup: FAILED: <reason>` with the first error setup hit, see [Setup failure](#setup-failure)), the duration of each setup phase (`setup ms (done at <ms>): init <ms> flash <ms> … log <ms>`), the last panic since power-on (`prev fault: <n> boot(s) ago at <s> s, core <c> pc <addr>, tasks <core 0>/<core 1>: <reason>`, or `none since power-on`; kept in RTC memory, so it survives resets that leave no core dump; the reason is ESP-IDF's panic reason or the abort or assert text, printed as `abort …`/`assert …` so log watchers do not take the old record for a new fault), with `sensor.conf` `vdd_ch` set, the 3.3 V monitor record (`vdd prev boot: avg <mV> at <s> s, min <mV> at <s> s`, then the lowest conversion of each of the last 32 averaging blocks and of each of the last 16 seconds before that boot ended, as `vdd prev boot block mins:` and `vdd prev boot second mins:`, oldest first, in pin mV; `no record` after a power-on, which clears RTC memory, or when the previous boot did not run the channel; then `vdd now: …` for the running boot), the running OTA slot with its rollback verify state (`PENDING_VERIFY`/`VALID`/…), heap free + min-ever + largest block, the network guard state (MQTT downtime, re-inits, guard reboots, reboot hold, last broker refusal; see [Services](services.md#network-watchdog)), uptime/app version, chip model/revision, and the flash JEDEC ID (manufacturer, type, capacity), size and whether flash auto-suspend is built in, and the result of the boot-time flash suspend probe: `supported`, `unsupported(…)`, `untested(…)` or `error(…)`, the suspend latency, the sector-erase time and the raw status registers (after a power-on, USB or external reset the probe programs and erases the last sector of the inactive OTA slot; soft resets reuse the last result), the RT core's takes of the log level lock and the lines it dropped (`log-lock rt:`, see [Log level lock](../development/debugging/real-time-latency.md#log-level-lock)), and the bootloader in flash (IDF version, build date, length, SHA-256 prefix). Check it first to see why the device rebooted and whether an OTA confirmed. |
| `adc-cal` | ESP32-S3 only, read-only. Prints what IDF's ADC1 calibration is built from on this chip: the eFuse calibration version; per attenuation the hardware offset code and the factory point (raw code at 850 mV) that sets IDF's gain; then, per attenuation, IDF's conversion at every 256th code (`mv_idf`), its first-step line (`mv_first_step`) and the fixed curve between them (`curve_mv`). Lines start with `ADCCAL`. |
| `log <tag> <level>` | Set the runtime `ESP_LOG` level for any tag at `error`/`warn`/`info`/`debug`/`verbose`/`none` (`*` = all tags). Generalises `svc log` (which only covers services); e.g. `log wifi debug`. Levels above the compile-time max are silently capped; components other than the firmware itself and `espcoredump` are compiled with info logs off, so they stop at `warn`. |
| `ls [path]` | List a littlefs directory (default `/littlefs`) with sizes, or stat a single file. A relative path is taken under `/littlefs/` (e.g. `ls conf`). |
| `cat <file>` | Print a littlefs text file (relative paths under `/littlefs/`, e.g. `cat conf/board.conf`); capped at 16 KB. |
| `peek <addr> [len]` | Read memory at `<addr>` (hex `0x…`, decimal, or octal). With `len ∈ {1,2,4,8}` (default 4) prints one typed hex value (`peek 0x… = 0x…`); other `len` ≤ 256 prints a hex+ASCII dump. Refuses addresses outside internal RAM / DROM / external RAM / RTC slow+fast RAM / IRAM/IROM / peripheral MMIO (the last two need 4-byte aligned `addr` and `len` for word-bus reads). MMIO is unguarded: a register whose peripheral clock is gated faults the bus, and several registers are read-destructive (UART/I2C FIFO pop, MCPWM capture, `*_INT_ST` latches). The host CLI (`etc/fugu_console.py`) accepts `peek <symbol>[.field…][+offset]` and ships `sym <pattern>` + `peek-struct <symbol>[.field…]`, all resolved client-side against the build ELF (DWARF for member offsets / field decoding), so the device only ever sees a numeric address. |
| `peek-struct <obj>[.field…] [depth]` *(host-only)* | DWARF-typed dump of an object or sub-object: enumerates each member (offset, type, name) and decodes its value (int / float / bool / pointer / enum / char[]). Reads the byte image via chunked `peek` calls. Embedded aggregates expand inline up to `[depth]` levels (default 2, range 0..16); past the budget they print as `<TypeName, N B>` and can be drilled into with a longer dotted path. Static `constexpr` class members are skipped (no storage). |
| `uptime` | Print seconds since boot (monotonic; resets only on reboot) and the running app description (name, version, build date/time, IDF version). |
| `rt-stats` | Print FreeRTOS per-task runtime statistics (sampled over ~2 s), sorted busiest-first, with each task's pinned core and per-core CPU % (a core-pinned task reads 0–100 % of its own core; read saturation off the `IDLEx` row, not the busy task). Tasks created or deleted during the window are listed as `Created`/`Deleted`; if the task walk misses a task, a `(n of m tasks listed)` line says so. The `rt-alloc:` line (also in `bootinfo`) counts heap allocations and frees made by the control-loop task since boot, the increase since the last print and the uptime of the last one; after start-up it should stay constant. With `CONFIG_FUGU_RT_ALLOC_TRACE` the call stacks of the first 8 distinct sites follow. The `loop-rate watchdog <n> Hz` line gives the Vout sample rate below which the loop-rate watchdog counts a window as starved (half the nominal rate, derived at boot; 0 for a virtual Vout). The last line, `loop gap during command: max <n> us`, is the longest control-loop gap seen during the command. The task counters are read in short kernel-lock sections of at most two tasks each rather than with `uxTaskGetSystemState()`, which held the kernel lock for about 2 ms and stalled the control loop; the gap should stay near one sample period. |
| `reset-lag [q]` | Reset the max-lag and flash-stall statistics and print [rtcount](../development/debugging/rtcount.md) timings; `q` skips the print. |
| `scan-i2c` | Run an I²C bus scan. |
| `adc-restart` | Like `adc-reset`, and also clears each sensor's median and moving-average state (the notch filter and the zero-current calibration are kept). |
| `adc-reset` | Stop the converter, reset the ADC hardware where the backend supports it (internal ADC DMA, INA226) and restart the sampling cycle. Tracking resumes after 6 s, or 30 s if the reset failed; manual `dc` mode stays off. Ignored while sampling is paused (OTA). |
| `coredump [info\|get\|erase]` *(needs `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH`)* | Inspect or extract the panic core dump saved to the `coredump` flash partition. `info` (default) reports presence, size, integrity (`check=ok`) and `crashed=<epoch>`, a wall-clock estimate of the crash time, stamped into NVS on the first time-synced boot after a new dump (keyed by the dump's checksum; `0` = unknown/not yet stamped). `get` streams the raw partition image as base64 between `==COREDUMP-BEGIN size=<bytes>==`/`==COREDUMP-END==` markers (mirrors to telnet/MQTT/BLE, so a backtrace can be pulled with no serial); `erase` clears the dump and its NVS stamp. Pull + decode host-side with `etc/fugu_console.py --coredump get` (writes `coredump.bin`), then symbolicate against the exact build's ELF: `etc/idf-devtools/elf_archive.py decode --device <name> coredump.bin` auto-matches by the dump's embedded app-SHA from the flash-time ELF archive (the firmware sets `CONFIG_APP_RETRIEVE_LEN_ELF_SHA=64` so the full hash is stored and the match is unambiguous; a short/zero value would match any ELF and yield a bogus backtrace). SHA-independent fallback: `xtensa-esp32s3-elf-addr2line -e <that>.elf <backtrace PCs>`. |
| `flash-retest` | Clear the stored flash self-test result and restart, so the boot runs the test again (ESP-IDF on ESP32-S3; elsewhere it only restarts). Re-enables auto-suspend after an `error(crash)` without a power cycle. See [Flash-cache-disable windows](../development/debugging/real-time-latency.md#flash-cache-disable-windows). |
| `crash <null\|abort\|stack\|overrun\|erase\|write\|hang\|lwip\|pbuf>` *(needs `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH`)* | Deliberately panic the device to exercise the coredump path: `null` (write to 0x0 → StoreProhibited), `abort` (`abort()`), `stack` (unbounded recursion → stack overflow). `hang` spins on both cores with the interrupt watchdog's level masked, so its handler never runs and the second stage resets the chip without a panic or coredump; it tests the [bootguard](../development/bootguard.md) watchdog PC record and refuses unless conversion is stopped (`dc 0`). `erase` and `write` (ESP32-S3, flash auto-suspend active) call `abort()` from a timer while a sector erase or 16 page programs run on the flash self-test's scratch sector; otherwise they fail with the reason. The reset leaves auto-suspend off until a power-on, a USB reset, new firmware or `flash-retest`. The other three check the heap and lwIP debug options. `overrun` writes 8 bytes past a 16-byte heap block and frees it. Heap poisoning aborts in `free()`; without poisoning the command restarts the device, but the heap may already be corrupt. `lwip` calls an lwIP core function from the console task. `CONFIG_LWIP_CHECK_THREAD_SAFETY` aborts; without it the command fails and the device keeps running. `pbuf` frees a pbuf whose reference count is 0: lwIP aborts, and `CONFIG_FUGU_PBUF_PROBE` first snapshots it into the core dump. `lwip` and `pbuf` need `NETW`. The explicit subtype is required (the console is reachable over MQTT). Bench/test only. |

## Config Commands

Hardware and runtime parameters live in `.conf` files on the device's littlefs partition under
`/littlefs/conf/`. The following commands edit them in place without re-flashing.

| Command | Description |
| --- | --- |
| `board-pins key=value …` | Save board GPIO and enable-level changes together. For example, `board-pins gate=47 gate_on=low bf=40 bf_on=high`. Use `logic`, `hi`, `li`, `in`, and `en` for the driver logic and switching inputs. For a gate/fan swap, use one command such as `board-pins gate=40 fan=47`. An empty value removes the setting. Restart to apply. |
| `set-config <file> <key> <value>` (alias `setc`) | Set a key in a config file and persist it to flash. |
| `del-config <file> <key>` (alias `delc`) | Remove a key; the whole line, including any inline comment, is deleted. |
| `get-config <file> [<key>]` (alias `getc`) | Print a single key, or dump every key if `<key>` is omitted. |
| `conf-hash` (alias `confhash`) | Read-only fingerprint of the configuration: SHA-256 over the `*.conf` files in `/littlefs/conf` (now and as loaded at boot), one hash per file, with secret values redacted. See [Config fingerprint](#config-fingerprint). |
| `conf-check` (alias `confcheck`) | Re-read `charger.conf`/`limits.conf` and warn about keys no loader reads (typos / obsolete, e.g. `cv_min` where the firmware reads `cv_float`) and about old key names that are still read (`charger.conf::ibat_max`, `mqtt.conf::ibat_lim_topic`). Print why a file does not load: a key set under both its old and new name (also in `mqtt.conf`), or a `limits.conf` with a leftover role key, with its side replacement. Same check runs at boot for the parameter confs. Also checks that every conf file setup needs (`board.conf`, `sensor.conf`, `limits.conf`, `coil.conf`, `converter.conf`, `charger.conf`) exists and prints `<path>: missing` for each absent one. Ends with `conf-check failed` (an error reply) when a file is missing or does not load; unknown keys alone are warnings. |
| `conf-stage <file> <key> <value>` | Stage a key edit without touching the live file. The first stage of a file copies it to `<file>.stage` (an empty stage when the file does not exist); every edit then goes to that copy. Prints `Staged '<file>:<key>' = '<value>' (was <old>)`, secret values as `***`. |
| `conf-stage-del <file> <key>` | Stage the removal of a key, as `del-config` on the staged copy. A key that is not in the copy is not an error. Prints `Staged delete '<file>:<key>'`. |
| `conf-staged` | List the staged files, one `staged <file>` line each, then `conf-staged: <n> file(s)`. |
| `conf-commit` | Apply all staged files together. See [Staged config changes](#staged-config-changes). |
| `conf-abort` | Delete all staged files. Prints `conf-abort: <n> file(s) dropped`. |

The following examples set, delete, read, and check keys:

```
set-config coil.conf L0 50e-6
set-config limits.conf lv_i_max 35
set-config charger.conf vout_max 28.5
set-config mqtt.conf broker_uri mqtt://<broker-ip>:1883
set-config charger.conf cv_eoc 3.53
set-config sensor.conf lv_v_filt_len 10

del-config sensor.conf lv_v_filt_len

get-config mqtt.conf broker_uri
get-config converter.conf

conf-check
```

`sensor.conf` and `limits.conf` name their voltage and current keys by board side (`lv_i_max`,
`lv_v_filt_len`); `converter.conf::topo` maps the sides to roles.

### Staged config changes

`conf-stage` and `conf-stage-del` collect edits to several conf files, and `conf-commit` applies them
in one step, so a client never leaves a half-written configuration behind. A file name may omit `.conf`; it must
match `[A-Za-z0-9_-]+.conf`, as on the [USB config drive](../guide/usb-drive.md).

`conf-commit` first checks every staged file, the same checks as the USB drive's commit:

- each line is printable-ASCII `key=value` (`conf-commit: <file> line <n>: <reason>, nothing applied`);
- the charger and limits loaders accept the staged `charger.conf` and `limits.conf`, or the live ones where
  none is staged (`conf-commit: conf rejected, nothing applied` after the loader's own error lines, or
  `<path>: missing`).

A rejected commit changes no live file, keeps the staged files for a fix and ends with `ERR:`. Otherwise it renames
each staged file over its live file, printing `conf-commit: updated <path>` per file, and ends with
`conf-commit: <n> file(s) applied, restart to apply` and `OK:`. A rename is atomic per file. When one fails, the
reply lists `conf-commit: FAILED to update <path>` and `conf-commit: PARTIALLY applied (<done> of <total>), check
the conf files`, drops the staged files not yet applied and ends with `ERR:`. With nothing staged it prints
`conf-commit: nothing staged`. The new values take effect after `restart`.

A staged file is a copy taken at its first `conf-stage`. A later `set-config` or firmware write to the same live
file (e.g. a rect-cal save of `converter.conf`) is overwritten by the commit; `conf-abort` and stage again to
keep it.

The staged files survive until `conf-commit`, `conf-abort` or the next boot, which deletes them.

```
conf-stage charger.conf vout_max 28.4
conf-stage charger.conf cv_eoc 3.50
conf-stage limits.conf lv_i_max 30
conf-staged
conf-commit
restart
```

### Config fingerprint

`conf-hash` lets a host record which configuration a device ran with. It writes nothing. Output:

```
conf-file <name> sha256=<first 16 hex>   (one line per hashed file)
conf sha256=<64 hex> boot=<64 hex|unknown> files=<N>
```

- `sha256` covers the `*.conf` files at the top level of `/littlefs/conf` as they are when the
  command runs. `boot` is the same hash taken when littlefs was mounted during boot. If they differ,
  the files changed since boot. That alone does not mean a restart is pending: `svc on/off`, log-level
  changes and `measure-coil ... apply` write their conf file and take effect immediately.
- The hash appears in console logs, which can be mirrored over MQTT, so secrets are not hashed: an
  unsalted hash of a 6-digit BLE passkey or a dictionary password could be brute-forced offline.
  `wifi.conf` is skipped, and secret values and URI credentials in the other files are replaced
  by `<redacted>` first, as are user names, since the rest of `mqtt.conf` and `ftp.conf` is
  predictable. Changing only a secret therefore does not change the hash.
- The `conf-file` hash is SHA-256 of the file's redacted content. It equals `sha256sum` of the file
  when nothing in it was redacted.
- A read error prints `conf sha256=unknown boot=... error=<reason>` and the command fails.

`etc/conf_hash.py <dir>` computes the same lines on a host (without `boot=`). `<dir>` is a conf
directory, or a profile under `config/` or an `etc/dump_littlefs.py` dump that contains `conf/`.

#### Definition

1. Take the regular files named `*.conf` directly in `/littlefs/conf`, except `wifi.conf`, and sort
   the names bytewise.
2. Split each file at `\n` and redact each line. A line longer than 255 bytes becomes `<redacted>`.
   Otherwise, if the line contains `://` and a later `@`, the bytes between `://` and the last `@`
   become `<redacted>`. Then, if the line, ASCII-lowercased, contains `pass`, `psk`, `secret`,
   `token`, `_key` or `user`, everything after the first `=` that follows that word becomes
   `<redacted>`. For example `broker_uri=mqtt://u:p@host:1883` becomes
   `broker_uri=mqtt://<redacted>@host:1883`, and `# ble_passkey=123456` becomes
   `# ble_passkey=<redacted>`.
3. Feed `<name>` `\0` `<redacted content>` `\0` for each file, in order, into one SHA-256.

## Charger Commands

These commands report the charger state and set battery limits, PSU mode, and PV emulator mode.

| Command | Description |
| --- | --- |
| `status` | Print a charger and battery snapshot; see [`status` output](#status-output). |
| `holiday [auto\|on\|off]` | Holiday ceiling (`charger.conf:holiday_charge`): `on` applies it now, `off` disables it, `auto` (default) follows the detection. Without an argument, prints the state, the mode and the ceiling in effect. Setting a mode fails when `holiday_charge` is 0. The mode survives a software reset, not a power loss. See [Holiday auto mode](../guide/charging/lfp-charging.md#holiday-auto-mode-holiday_charge). |
| `balance [now\|skip]` | Top-balancing run (`charger.conf:balance_interval`): without an argument prints `balance off`, the days to the next run, or `due` with `running`, the deferral reason or `next charge` and the in-band time. `now` makes a run due, `skip` marks it done; both fail when `balance_interval` is 0. See [Top balancing](../guide/charging/lfp-charging.md#top-balancing). |
| `wire` | Print the output wire-fault protection state: mode, level and effective level, trip latch, `wf`, excess power, current cap, the learned baseline (days, learning, `Rc`, offset, `Rb`, `Ro`), each estimate's ΔR and excess power with its freshness, the offset and slope of the offset regression against the baseline, the day warning, the reference current, today's sample counts, the spread of today's output current and whether today counts toward learning. See [limits.conf](config/limits.md#baseline-and-learning). Needs `CONFIG_FUGU_WITH_WIRE_GUARD` (on by default), as does `wire-reset`. |
| `wire-reset` | Clear the wire-fault trip latch, the learned baseline and the open day; learning restarts. The cleared baseline is written to NVS the next time the converter is stopped. |
| `vset <float>` | Set the battery max voltage (`Vbat_max`), range (0, 999]. Marks the setpoint as explicit so the persistent-OV auto-detect will not silently discard it. Refused while `charger.conf::vout_max=auto` has not detected the pack. |
| `iset <float>` | Set this converter's output-current limit (`Iout_lim`, from `charger.conf::iout_max`), range 0–999. With `mqtt.conf::iout_lim_topic` set, the next message on that topic replaces it. |
| `ovset <float>` | Set an independent hard output over-voltage trip limit, range 0–999. 0 clears it (reverts to the derived threshold: `Vbat_max` × 1.5, or × 1.03 with `reverse_current_paranoia`). When set, the OV threshold is min(`ovset`, Vout max) (the `limits.conf` output voltage limit: `lv_max` in a buck, `hv_max` in a boost) regardless of the CV setpoint. Refused when the PSU setpoint is at or above 98 % of the value. |
| <a id="cmd-psu"></a>`psu <float>` | Enter PSU (constant-voltage) mode and set the output voltage setpoint. The limiter chain regulates Vout to the setpoint with CV/CC foldback, without the MPP tracker, periodic sweep or charger-layer battery semantics. Trips use a fast 100 ms auto-retry with escalation to a hard latch after repeated faults. Range-checks against the output voltage limit (`limits.conf::lv_max` in a buck, `hv_max` in a boost). A lower setpoint is approached at `converter.conf::psu_slew_down` (2 V/s default), a higher one and every converter start ramp up from Vout at `psu_slew_up` (5 V/s in a boost, immediate in a buck). `psu` alone prints the setpoint, the ramp, the trip count and the latch state. A buck does not start while the setpoint is at or above about Vin / 1.18 (start-block reason `minpulse-M`, [LS minimum pulse near unity ratio](../internals/ls-min-pulse.md)). |
| `psu off` | Exit PSU mode, return to MPPT tracking. |
| `psu` | Print PSU mode state: setpoint, trip count, escalation/latch state. |
| <a id="cmd-pv"></a>`pv <isc> <voc> [k]` | Enter PV emulator mode: the output follows the panel curve V=f(Iout) with `Voc` at no load and MPP at `k·Voc` (k default 0.8, range [0.5,0.95]). Runs on the PSU machinery (same trips/latch); the setpoint moves along the curve, slew-limited, capped at min(Voc, Vout max) (Vout max: `limits.conf::hv_max` in a boost, `lv_max` in a buck); a boost also holds it at Vin+0.5 or above, so it can only emulate the curve above Vin. Where the curve is steeper than the load line (left of the MPP, and at a shading knee) the Iout limiter follows the curve's current instead; it is capped at Isc; **in a boost, below the Vin floor the body diode passes current firmware cannot limit**, so keep the input supply's current limit low. Re-issuing while active updates the curve in place (no setpoint jump) and clears a trip latch/backoff, which makes it the escape hatch, as with `psu <V>`. A buck does not start while the setpoint is at or above about Vin / 1.18, as with `psu <V>`. |
| `pv scale <s>` | Irradiance knob: re-apply the curve with `Isc = s ×` the last full `pv` command's Isc, s in (0,1.2]. Scales don't compound, and a scale does **not** clear a trip latch or fault backoff. |
| `pv shade <g1,g2,…>` | Turn the curve into a series string of 2..6 equal substrings, each with a bypass diode (0.5 V); `g` scales each substring's Isc, in (0,1], e.g. `pv shade 1,1,0.4`. The P-V curve then has up to one peak per distinct factor, and the Iout limiter follows the string's Isc. `pv shade off` restores the single panel. Needs an active curve; `pv scale` and a re-issued `pv <isc> <voc>` keep the shading. |
| `pv off` | Ramp to 0 duty and enter manual mode (deliberately not the MPPT fallback of `psu off`, since this is a bench source). |
| `pv` | Print PV emulator state: curve params, live setpoint/Vout/Iout, trip state, shading, and the curve's power peaks. |

`vset`, `iset`, `ovset`, `speed`, `fan`, `psu`, `pv`, `dc`, and `bf` parse each numeric argument as a whole token.
They reply `ERR` to anything else and leave the setting unchanged. For example, `ovset abc` doesn't clear the OV
limit, and the firmware rejects `vset 24V` rather than reading it as 24. `ovset` without an argument is also an
error. To clear the limit, use `ovset 0`.

The charger commands change RAM only. To persist a setting, set the matching conf key: `vset` → `charger.conf vout_max`, `iset` → `charger.conf iout_max`, `psu <V>` → `converter.conf mode=psu` + `psu_vout`, `pv …` → `converter.conf mode=pvemu` + `pvemu_isc`/`pvemu_voc`/`pvemu_k`. `ovset` has no conf key. For a persistent hard limit, use the `limits.conf` output voltage limit (`lv_max` in a buck, `hv_max` in a boost).

### `status` output {#status-output}

When setup failed, `status` first prints `setup: FAILED: <reason>`. It then prints the following, in order:

| Part | Content |
| --- | --- |
| Charger state | One of the states listed below |
| Mode time | Time spent in each control mode during the current solar day: `Mode time: off=… sweep=… mppt=… low=… ilim=… derate=… cv=… float=… s` (see [Dashboard](dashboard.md#mode-time)) |
| Effective limits | `Vbat_max`/`Vout_max`; `Iout_lim`/`Iout_max`, the configured output-current limit (from `charger.conf::iout_max`, `iset` or `mqtt.conf::iout_lim_topic`), then the limit in effect; the series cell count `n_cells` (0 while `vout_max=auto` has not detected the pack) |
| Pack current limit | `Ibat_pack_max=<A>A` with `(limiting, ilim <A>A)`, `(engaged, ilim <A>A)` (another limit is lower), `(not limiting)` or `(off, no fresh ibat)`; `Ibat_pack_max=off` when `charger.conf::ibat_pack_max` is unset |
| OV limit | Explicit (`ovset`) or derived |
| Termination line | `v_term`, `cv_float`, `cv_eoc`, `Cbat`, `recharge_dod` |
| BMS feed | `vcell_high` and `ibat`, each with a state and its age, e.g. `(ok, 3s ago)`; then `ahSinceFull` with its source, and `vout_avg` |
| When configured | Depth of discharge since full, charge ceiling, holiday and balance state, pack temperature |
| Power stage | High-side short and backflow switch state (as in `selftest`) |
| PSU mode only | Setpoint, trip count and escalation state |
| PV emulator mode only | The curve |

The charger state is one of:

- `charging`
- `TERMINATED (float)`
- `BLOCKED (pack cold)`
- `PARTIAL HOLD (load-following)`
- `CV HOLD (<s>s, ilim <A>A)`
- `CV HOLD paused, BMS stale (<s>s, ilim <A>A)`
- `CV HOLD balance (<in band>/<hold>s, ilim <A>A)`

While [stale cell data](../internals/bms-feeds.md#stale-near-full) holds the converter off, the state line ends
in `, OFF (BMS stale near full)`.

A BMS feed age reads `never` before the first frame. The `ibat` state is `warmup <n>/8` until 8 frames have
filled its smoothing, then `ok` or `stale/na`. Firmware before the output-current rename printed `Ibat_lim` in place
of `Iout_lim`.

## Manual PWM Commands

These commands set the duty cycle directly, switch between manual and tracking modes, and tune the MCPWM timing.

| Command | Description |
| --- | --- |
| `dc <hs> [ls]` | Set the converter duty cycle directly and switch the charger to manual PWM mode (no tracking, protection still active). A non-zero duty enables sync rectification and the backflow switch unless `reverse_current_paranoia` is set. `dc 0` stops the converter at once instead of ramping the duty down: a ramp below Vout/Vin while the converter is in CCM at power would reverse the coil current and trip `highD-bflowOpen`. The optional `ls` (a non-negative integer) pins the LS on-count instead of automatic diode emulation (bench only, reverse-current risk); the reverse-current guard's LS clamp, any converter stop (protection backoff or duty 0) and `sync off` drop the pin. A buck does not start or restart while Vout is at or above about Vin / 1.18 (LS minimum pulse ratio). |
| `+<int>`, `-<int>` | Relative duty-cycle perturbation step. Available both in manual and tracking mode (to test tracker recovery); refused in PSU/PV emulator mode and while calibrating. **Be careful with large positive jumps:** they can cause extreme current transients that destroy the switches. |
| `mppt` | Switch back to MPP tracking mode (only valid while in manual PWM or PSU mode). |
| `sweep` | Start a global MPP scan / search. Exits PSU mode if active. The sweep starts once the converter may start; until then it waits (night, backoff, a latch). When the start is blocked after the zero calibration, the reply says so before `OK`: `sweep: queued, START blocked: <reason> (Vin=<V> Vout=<V>)`, with the reason of the `START blocked:` log line ([start conditions](../internals/protection.md#start-conditions)). |
| `sweep calfail` | Test hook: like `sweep`, but the next zero calibration fails once (log `Calibration failed, <sensor> forced (test)`), so the converter takes the calibration-failure path. |
| `cin-probe [passes [pass_ms [dv]]]` | Input-capacitance probe. From free MPPT tracking (no sweep, scan, limiter, PSU or manual mode; refused otherwise), the duty ramps so that Vin swings between Vin − `dv` and Vin + `dv` (default 12 % of Vin; kept above the Vin floor and below the last sweep's Voc) for `passes` passes (1–60, default 5). The ramp rate adapts so that each pass takes about `pass_ms` (200–60000, default 1000). The limiters stay active: one that takes over ends the probe, and so does a pass without a turn within 8 × `pass_ms`. Then the duty fades back to its start value and the tracker carries on. The log shows each turn and the end: `cin: done`, `cin: stopped by <mode>`, `cin: no turn`, or `cin: ended by sweep`, `by mode change` or `converter off`. The input capacitance follows from the up/down hysteresis of P(Vin) in the 20 ms telemetry (`etc/cin_probe.py fit`, which needs at least 4 full passes and a median pass swing of at least 8 % of Vin; lower it with `--min-swing` for a probe with a small `dv`). Run it at low power (a few to ~30 W), where the capacitors' share of the power is largest. |
| `sweep-curve` | Print the last sweep's Vin/P curve as `sc:` lines ending with `sc: end` (`sc: none` before the first sweep); during a sweep, the points so far. The points are the filtered Vin and the power less the input capacitors' discharge, the values the MPP is taken from. The header is `sc: t=<epoch_s> n=<points> mpp=<W>,<V> sweeping=0\|1`, followed by `flag=0\|light land=<W>` once the [sweep verdict](../internals/global-sweep.md#sweep-verdict) is in: `light` when the settled landing power (`land`) or a return-pass probe missed the sweep's value. |
| `speed <float>` | Set tracking speed scale, range [0, 10) (default 1.0). |
| `dt [hl_ns [lh_ns]]`, `deadtime …` | MCPWM hardware dead-time, one value per transition: **hl** = ctrl-off -> rect-on (mid-period, hardware RED), **lh** = rect-off -> ctrl-on (period wrap, reserved out of `pwmMax`). Without an argument it prints both, the realized hl gap, and the limits derived from them: `dt hl=200 ns (32 ct, gap 31 ct) lh=100 ns (16 ct) pwmMax=… minLS=… maxHS=…`. One argument sets both; two set them independently. It retunes from the RT core, quantized to the timer tick (6.25 ns at 39 kHz). HiLi + MCPWM gate driver only; an InEn gate driver does its own dead-time. **RAM only**: persist with `set-config board.conf pwm_deadtime_hl_ns <ns>` and `set-config board.conf pwm_deadtime_lh_ns <ns>`, then reboot. The new delay and the duty clamp both latch on a period boundary (`update_dead_time_on_tez`), usually the same one. When a boundary falls between the two writes the intervening period runs the new dead-time against the old comparators, which keeps at least the old LS->HS band. Raising is allowed in any mode, but note it is an *unramped* duty step: at the ¹⁄₃₂ ceiling `maxHS` drops by ~190 counts in one control tick; **lowering either value requires manual PWM** (`dc N` first). Keep a scope on the switch node either way. |
|  | Refusals, all of them shoot-through guards: **retuning only**: if the board booted with `pwm_deadtime_hl_ns=0` the submodule is bypassed, and arming it live would put the LS pin on the HS waveform between the two register writes, so `dt` refuses and you must set the conf key and reboot. **≥ 50 ns realized gap**: the HS generator spends one tick claiming its dead-time path, so the realized hl gap is one tick less than the configured value (1 tick would close it entirely). lh has no such offset and is realized one tick *wider*, since `cmpLS` is capped at `pwmMax-1`. The floor is a typo guard, not a tuned value: it is far below any dead-time we ship, and a gap that clears it is still not necessarily safe for a given FET and gate driver; that is yours to verify on the bench. **≤ ¹⁄₃₂ period** (800 ns at 39 kHz) per value: lh is reserved out of `pwmMax`, and hl pushes `minLS` up by the same amount, since it delays LS turn-on and the bootstrap-refresh pulse has to survive it. |
| `pwm-freq [hz]`, `fsw …` | MCPWM switching frequency, changed **live, without a reboot**. Without an argument it reports the *realized* frequency and the timer period: `pwm-freq 38995.86 Hz period_ticks=4103 res=160000000 pwmMax=4089 hs_off=2499 maxHS=3758 nominal=39000`. `period_ticks` is the source of truth: the requested frequency is rounded to whole ticks, and `bestTiming()`'s own `actual_freq` is an integer divide that truncates. With an argument it sets the frequency from the RT core: the period register and both comparators latch on a period boundary, and the commanded duty is rescaled by `newPeriod/oldPeriod` so the operating point survives the change. This matters on the power-loop rig, where a reboot of the buck collapses the loop. Works in any mode; the tracker's captured MPP and the manual duty target are rescaled with it. **RAM only**: persist with `set-config board.conf pwm_freq <hz>`, so a power cycle returns to a known frequency. MCPWM gate driver only. |
|  | Refusals, each leaving the converter untouched: outside 5–500 kHz; a frequency needing a different timer prescaler (unreachable on a 160 MHz source, where the prescaler is 1 across the whole range, which is also why the dead-time, `rect_offset_ns` and `boot_refresh_ns` stay correct in **ns** across a change); `fsw·L0·0.95` outside (1, 20), the same window the boot assert enforces, so with `coil.conf::L0=80e-6` nothing below ~13.2 kHz is accepted; either dead-band above ¹⁄₃₂ of the **new** period, or the LS minimum above ¼ of it (both bite as the period shrinks, which is what caps the top of the range); wired sync armed (`wired_role`), whose pulse phase is baked in at init; and `bsync` Running, which dithers the same period register at 1 kHz around a nominal it cached at start (`svc off bsync` first). |
| `measure-coil l0\|ls [steps\|hs] [dwell_ms] [f=<Hz>] [sync] [apply]` *(needs `CONFIG_FUGU_WITH_MEASURE_COIL`)* | Measure the coil on-device by driving a DCM sweep in manual PWM. Starts only from a converter stopped with `dc 0` (manual PWM, duty 0, converter off) and ends there; `mppt` resumes tracking. Refused in MPPT or PSU/PV mode, at a non-zero manual duty, while the converter is still ramping down, with a mode change pending, while sweeping or calibrating, during a rect-cal, selftest or BLE OTA, during a protection backoff, with a dead-time change queued, while a start is blocked (`restart`, `hs-short`, `bf-fail`, `conf-save`), without an RT loop, and when the coil current (`Iout` on a buck, `Iin` on a boost) is computed from the other side instead of measured. While it runs, `+N`/`-N`, `dc`, `dt`, `pwm-freq`, `sync`, `bf`, `short-ls`, `sweep`, `rect-cal`, `mppt`, `psu`, `pv`, `ota`, `ota-ble` and `selftest bflow` are refused (their read-only forms still answer), and the bsync service does not start. `l0` sweeps duty (default 48 steps, 1 s dwell, about a minute) and reports the inductance from a fit that removes the switch-node ring ripple (median of the points when the ring is not resolved), and its dependence on the peak coil current. It also fits the on-time offset of the control switch (assuming no current dependence of `L`) and reports `L` corrected for it next to the uncorrected value; it falls back to the uncorrected value when the offset is not resolved (under 16 points, duty span under 2x, error over 80 ns), and an offset whose value plus twice its error exceeds ±400 ns fails the run ([on-time offset](../lab/coil-inductance.md#on-time-offset)). `f=<Hz>` (`l0` only, MCPWM builds) runs the sweep at a lower switching frequency, from 20 kHz up to the current one, which raises the peak coil current at the same `Iout` and so extends the `L(Ipk)` range; the frequency must also pass the `pwm-freq` checks (dead-time, wired sync or bsync), with `fsw·L0·0.95` of at least 0.5 Ω in place of 1 Ω (for a 48.6 µH coil 20 kHz passes, which `pwm-freq` refuses below about 21.7 kHz), and the previous frequency is restored when the run ends, whatever the outcome. Every `l0` row also stops the sweep once its peak coil current, `2·Iout·Vout/(D·Vin)`, exceeds the configured output-current limit. It reads the coil current (`Iout`, on a boost `Iin`) with the converter off before and after the sweep and subtracts that zero. `apply` writes only the uncorrected ring-fit `L`, never the on-time corrected one (one run cannot separate the offset from a current dependence of `L`), and refuses when a trip, shutdown or disable ended the sweep, the zero moved by more than 0.02 A, the fit has under 16 points or no resolved ring, the on-time offset failed, or `L` is not finite within 1 µH–2 mH; the log ends with the value written or the reason ([persistence checks](../lab/coil-inductance.md#on-device-equivalent-measure-coil)). The sweep header shows the rectifier regime (`rect=LSmin+diode` with `reverse_current_paranoia=1`, `rect=sync` without or with `sync`, which on a buck `l0` turns sync rectification on whenever the backflow switch closes, as `ls` does); `ls` holds HS and sweeps the low-side count to find the `rect_offset_ns` timing. On a buck both close the backflow switch (`ls` also sync rectification) only while the converter runs and the zero-corrected `Iout` shows forward current, and open it whenever the converter stops. A protection shutdown ends the sweep at once and keeps the converter off until the run has finished, and every run ends with the backflow switch open, also with `reverse_current_paranoia=0`; a reverse-current clamp of the pinned LS ends an `ls` sweep. `apply` writes the result to `coil.conf` once the converter is off (`L0` takes effect at the next boot, an `ls` result at once). A buck needs `Vin > Vout + 1` (sun/headroom). A boost (`l0` only) runs at night from the battery into the dark PV string: it closes the backflow switch and precharges the output from the dark-string level with a fast step to 1/8 of the maximum duty, which the real-time loop stops as soon as `Vout` is within 3 V of `Vin` (a slow ramp can leave the switch barely on); a step that does not get there within 2 s is ramped down (up to 1 s) and retried, up to 3 times, and the run aborts if `Vout` does not get there or a shutdown ends the precharge, then reads `Iin` in place of `Iout`, stops at `Iin` 5 A or near CCM, and disables the converter when `Vout` exceeds 80 V (or 95 % of `limits.conf::hv_max`) or `Iin` 8 A (or the input-current limit), whichever is lower ([boost converters](../lab/coil-inductance.md#boost-converters)). Port of `etc/measure_coil.py`; see [Coil Inductance Measurement](../lab/coil-inductance.md). |
| `rect-cal [force\|status\|abort]` | Self-calibrate the DCM low-side timing offset (`coil.conf::rect_offset_ns`). Pins the LS at its minimum, ramps HS down to `0.55·Vout/Vin` of the period, waits for DCM and steady readings, steps the LS window across the inductor zero crossing, then fades HS back; the converter keeps delivering (reduced, about 20–35 W) power for up to 60 s. Plain `rect-cal` starts only from DCM at 0.3–4 A output current; `force` starts from any MPPT operating point, including CCM at full power. Both are refused unless the run's [preconditions](../internals/rect-cal.md#preconditions-and-automatic-runs) hold (the reply names the blocking condition). A successful run applies the offset at once and writes `rect_offset_ns`, `rect_offset_drv` and `rect_offset_cal` once the converter has been off for 10 s, or at the next `restart`/OTA, whichever comes first (a `set-config`/`del-config` of a `rect_offset*` key in `coil.conf` before that drops it); a failed one keeps the old value. Any protection action during the run aborts it. Progress and the result go to the log (tag `rectcal`). `status` prints the state, the last failure reason, whether the offset is calibrated on the active gate driver, the active offset, the backstop trigger count, whether a value still waits to be saved (`unsaved`), the last sweep points (`LS:dI/Vin/Vout`: LS count, current against the references in A, the step's `Vin` and `Vout` against its references in 0.01%) and, after a voltage failure, the failing window's deviations, limits and reference voltages. `abort` stops a run and returns the LS to diode emulation. See [Rectifier timing calibration](../internals/rect-cal.md). |
| `short-ls` | Boost only, `Vin` ≈ 0 (e.g. for a controlled output discharge). Switches to manual PWM itself and holds the low side on. |
| `selftest [bflow\|abort\|clear]` | High-side short and backflow switch state, the backflow switch test, clearing their latches, see [selftest](#selftest). |

### selftest

| Form | Description |
| --- | --- |
| `selftest` | Print the [high-side short check](../internals/hs-short-check.md) state (`ok` or latched: all gates off, clamp pending with the seconds Vin has been below 9 V, LS ramp, or LS clamped), whether the idle check runs, its learnt current zero, whether it blocks the start and, with `hs_clamp=1`, whether the clamp is armed. Then the backflow switch state: `ok` or `FAIL LATCHED`, the verdicts and age of the last run, the age of the last blocks pass and whether that makes the switch verified (within 36 h) or unverified; with `board.conf::bflow_bat=0` only `not checked`, plus `FAIL LATCHED, start blocked` while a `bf-fail` is held. `status` prints the same lines. |
| `selftest clear` | Clear a latched high-side short and a latched `bf-fail`, also ones restored after a reboot. Releases the low-side clamp and the backflow switch hold. The start stays blocked until the high-side short check sees a clean sample again, so a short that is still there latches again after 3 s. |
| `selftest bflow` | Test the backflow switch of a buck, in two phases. Takes the converter over in manual PWM and restores the previous mode (MPPT or manual duty) at the end; takes 10–30 s, up to about 3 min on boards with slow sensor filters. Boards with `board.conf::bflow_bat=1` also run it once a day on their own. |
| `selftest abort` | Stop a running `selftest bflow`: the converter stops and the previous mode is restored, without a verdict. |

`selftest bflow` runs each phase the same way. It ramps the duty in diode emulation from 0.97 × Vout/Vin up to the
first CCM operating point with at least 0.3 A forward current. The ramp stops at a duty proven to be forward
(Vout/Vin × 1.02 + 1 %) if CCM is not reached first. The `conducts` phase, and the toggle, may also climb to the duty
the converter ran at before the test; `conducts` goes up to 1/8 beyond it while the forward current stays below
min(5 A, `lv_i_max`/2, the charger's current limit) and Vin keeps its headroom, for at most 60 s. Then it switches to forced PWM (complementary low side) and steps
the duty down until D × Vin is 1 V below Vout:

| Phase | Backflow switch | Pass | Fail |
| --- | --- | --- | --- |
| `blocks` | commanded off 20 ms before switching starts | no sample below −0.3 A, and a minimum of −0.2 A or above | a sample below −0.3 A stops the phase at once: the switch conducts backwards. The `conducts` phase is then skipped |
| `conducts` | on | a sample below −0.5 A appears; the phase stops at once | none by the end: the switch does not turn on |

The −0.3 A and −0.5 A values are trip thresholds, not bounds on the current: one duty count can move the current by
about 1 A on a low-resistance path, so the sample that trips may read well below them.

Each phase prints one line with the current, Vin, Vout, duty and ΔV = Vout − D × Vin at the stop. For a passing
`conducts` phase, ΔV is the voltage at which reverse current appeared. A protection trip, a collapsing input voltage, a
mode change (`mppt`, `psu`) or a latched high-side short aborts the test without a verdict. After a mode change the new
mode stays. The ramp's own aborts, also without a verdict, print as:

| Reason | Meaning |
| --- | --- |
| `no CCM forward current at the duty cap` | still DCM at the highest duty the ramp may reach |
| `forward current above the search limit` | the `conducts` climb past the previous duty met its current limit |
| `CCM search timed out` | that climb took more than 60 s |
| `Vin too low (needs >= 1.2 Vout and Vout + 3 V)` | Vin lost its headroom during that climb, or before a phase |
| `DCM at engage` | back in DCM after the 150 ms wait before forced PWM |

A failed phase latches `bf-fail`, which blocks every start until `selftest clear`, also across a reboot. Details on the
phases and the daily run are under [Backflow switch test](../internals/backflow-test.md).

With an output current sensor that cannot read reverse current, or with Vout below 2 V (no battery), the test runs a
single `toggle` phase instead: forced PWM at a fixed duty, the switch turned off and on 3 times. It prints the mean on
and off readings (current with a battery, D × Vin − Vout without) and the smallest off step. Readings that are not
settled on fresh samples, or a Vout that moves between them, abort the run (no verdict). See
[Toggle variant](../internals/backflow-test.md#toggle-variant).

The test is refused on a boost, without `board.conf::bflow_bat=1`, with a latched high-side short or `bf-fail`, while
bsync owns the PWM period, in PSU mode, while calibrating, sweeping, during a rect-cal, measure-coil or OTA, with a command or dead-time change
pending, during a backoff, with an uncalibrated current sensor, when Vin < 1.2 × Vout or Vin − Vout < 3 V, and when Vout
is between 2 V and 9 V or no battery voltage is known. Below 2 V (no battery) it needs min(Vin/2, 0.8 × Vbat max)
of at least Vout + 5 V and a known Vbat max, and is refused while BMS cell data is fresh or once this boot has seen a
battery (BMS data, or Vout above 9 V with the converter off for 2 minutes; reboot without it). The toggle variant is refused when its settled-reading wait
exceeds 1 s. While it runs, every command that changes the PWM, rectification,
backflow switch or sensors is refused: `+N`/`-N`, `dc`, `sync`, `bf`/`panel`, `short-ls`, `sweep`, `rect-cal`, `dt`,
`pwm-freq`, `mcpwmtest`, `pwr`, `measure-coil`, `ota`, `ota-ble`, `wsync`, `adc-cal`, `adc-restart`, `adc-reset`, `anf`,
`gpio`, `anaw`, `vset`, `ovset`, `vconv`, `sleep` and `speed`, also inside a line split with `;;` and also in their
read-only forms (bare `dt`, `pwm-freq`, `sync`, `wsync`). `mppt`, `psu`, `pv`
and `selftest abort` abort it. The protections it suspends are listed under
[Sub-trip reverse current](../internals/protection.md#sub-trip-reverse-current).

The following commands require manual PWM mode.

| Command | Description |
| --- | --- |
| `sync [on\|1\|off\|0\|forced\|forced!]` | Disable/enable the low-side switch (diode emulation / synchronous rectification). `forced` requests forced-PWM mode. Some protections relax on the *request* (the `Vr-sensor-fail` test, because a board asking for forced PWM is telling you its current sensor is unusable); the diode-emulation behaviour changes only once the gate actually engages: with `converter.conf::fpwm_gate` on, it stays diode-emulating until the duty is above the voltage ratio. `forced!` engages immediately, bypassing that gate. Bare `sync` reports the state and the duty the gate is waiting for, and is the one form that also works outside manual PWM. |
| `bf <0\|1>`, `panel <0\|1>` | Disable/enable the backflow switch. When enabled it allows current to flow from output to input (battery to solar). Requires `board.conf::bflow_enable_pin`. |

## Service Commands

The firmware manages the optional non-RT subsystems as services: `mqtt`, `tele` (telemetry), `ftp`, `http`, `telnet`,
`tlscon`, `lcd`, `scope`, `ble`, `bsync` and `extport`, as far as the build includes them (`svc list` shows them). Each has its own state, log level, and `enabled` flag persisted in its conf file. The following
commands control them.

| Command | Description |
| --- | --- |
| `svc` / `svc list` (alias `service`) | List all services with state, log level and enabled flag. |
| `svc on <name>` | Enable (persist) and start a service. |
| `svc off <name>` | Disable (persist) and stop a service. |
| `svc restart <name>` / `svc rs <name>` | Restart a service (stop then start); re-reads its service-specific keys (not `enabled`/`log_level`; BLE security needs a reboot). Refused for a disabled service (`svc: <name> is disabled, use 'svc on <name>'`). See [When changes take effect](config/index.md#when-changes-take-effect). |
| `svc log <name> <error\|warn\|info>` | Set and persist a service's log level. |

## BLE Commands

These commands need a `CONFIG_FUGU_WITH_BLE` build and, except `setup-code`, the `ble` service running. See
[Pairing window](config/ble.md#pairing-window) and [Bond policy](config/ble.md#bond-policy).

| Command | Description |
| --- | --- |
| `ble` / `ble bonds` | Print the security mode, the pairing window state with the seconds left, the method a new bond needs (`justworks`, `passkey`, or `none` when no passkey is available), and the bonded addresses. The connected peer is marked. In `CONFIG_FUGU_WITH_BMS_ADV` builds also the [BMS advert](../internals/bms-feeds.md#ble-advert-fallback) scan: frames received, valid, rejected (`bad`: tag, version or cell voltage outside 1–5 V; `old`: sample time; `no clock`: dropped before the clock was set), the age of the last valid one, and `in use` or `standby`. |
| `ble pair [seconds]` | Open the pairing window, by default for `ble.conf::pair_window_s` (300 s if that is 0). `ble pair 0` closes it. Once a bond exists, the window accepts only passkey pairing with the setup code. After [failed passkey attempts](config/ble.md#failed-attempts) it also replaces the setup code; with `ble_passkey` set the count stays. |
| `ble unpair <address\|all>` | Delete one bond (`aa:bb:cc:dd:ee:ff`, as listed by `ble bonds`) or all of them. A connected peer whose bond is deleted is disconnected. `all` also returns the device to the first-bond state (Just Works for the next bond); it succeeds with no bonds stored as well. |
| `bms` / `bms status` | Builds with `CONFIG_FUGU_WITH_BLE_BMS`: the [BLE BMS client](config/bms.md). One line with the protocol, address, link state (`off`, `idle`, `scanning`, `found`, `connecting`, `setup`, `connected`), whether the charger uses the values (`used`, or `not used (charger.conf bms_source)`), the signal strength while connected, the counts of samples, bad frames, request timeouts, dropped bytes and connections, and the last error code (NimBLE `BLE_HS_*`, or the HCI reason of the last disconnect). After the first sample a second line: its age, pack voltage, current, cell count with the lowest and highest cell voltage, SoC, remaining and nominal charge, and the temperatures. Fails with `bms: expected status \| scan [s]` on another argument. |
| `bms scan [s]` | Builds with `CONFIG_FUGU_WITH_BLE_BMS`: scan actively for `s` seconds (1–60, default 10), then print one line per advertising device, at most 12: `bms scan: <address> <rssi> dBm <name> svc <uuid>` and the [`bms.conf` types](config/bms.md#protocols) whose GATT service matches the first advertised 16-bit UUID, then `bms scan: <n> device(s)`. The results arrive after the command's `OK`, printed while the `ble` or the `bms` service runs. Fails with `bms: no BLE stack (ble service)` before the `ble` service started once in this boot or after an OTA released the stack, `bms: busy, try again` while the client scans or connects, or `bms: scan failed rc=<n>`. Does not need the `bms` service running. Not on the read-only list: while a scan runs, the client does not reconnect. |
| `setup-code [new]` | Print the 6-digit [setup code](config/ble.md#setup-code), the passkey for bonds after the first. `new` replaces it with a fresh random code first (BLE must be running), which clears the failed-attempt count unless `ble_passkey` is set; existing bonds stay. Only on the UART or USB console, written to that port and not to the log; every other console gets `ERR`. Before BLE has started once there is no code yet. |

## Bench / Diagnostic Commands

:::warning
`gpio`, `mcpwmtest` and `anaw` drive pins directly, bypassing the converter state and every protection. They
refuse pins that `board.conf` assigns (gates, driver enable, I²C, alerts, fan, LED), ADC1 pads (which may carry
internal-ADC sense inputs) and flash/PSRAM pins, and reject malformed arguments. `anaw` is also refused while
the LEDC gate driver is active. Any other free pin is still driven, over every console transport including
telnet, BLE and MQTT. Bench use only.
:::

The following commands print help and inspect or drive hardware on the bench.

| Command | Description |
| --- | --- |
| `help`, `?` | Print the registered command list. |
| `wsync [arm [off]]` | Wired-sync diagnostic: edge rate on the sync pin. `wsync arm` (with `CONFIG_FUGU_WITH_WSYNC`) makes the next boot take a USB sync pad even with a host attached (one-shot, needs a restart); `arm off` clears it. |
| `gpio <pin> <0\|1>` | Configure a pin as output and write it (drives the pin directly). |
| `mcpwmtest <pin>` | Put a 50 % MCPWM test waveform on a pin (drives the pin directly; reboot to re-test). |
| `gpiodump <pin>` | Print a pin's GPIO enable bit, output signal and IO_MUX register (read-only). |
| `mcpwmdump <group>` | Print MCPWM timer 0 registers of a group (read-only). |
| `pwm-dump` | Print the realized PWM frequency, period ticks and comparator positions. |
| `anaw <pin> <0..255>` *(LEDC builds)* | Arduino `analogWrite` on a pin (drives the pin directly). |
| `ota-ble …` *(needs `CONFIG_FUGU_WITH_BLE`)* | Device side of the OTA push over BLE; driven by the host tool, see [OTA over BLE](../guide/updating/ota-ble.md). |
| `rtprof [clear\|all\|flash]` *(needs `CONFIG_FUGU_WITH_RTPROF`)* | Dump the core-1 call-stack sampler's counts of flash-resident return addresses (map them host-side with `etc/rtprof_map.py`); `clear` resets the table, `all` resets it and also counts IRAM/ROM addresses, `flash` does the same as `all` but samples only while a flash operation is running. |
| `rtlog-test` *(needs `CONFIG_FUGU_WITH_RTPROF`)* | Emit test log lines from the control loop, formatted and raw-captured. |
| `pwr …` *(needs `CONFIG_FUGU_WITH_PWR_KNOBS`)* | Runtime power levers for experiments: CPU frequency, power management / light sleep, Wi-Fi power save, listen interval and TX power, BLE advertising interval, telemetry interval; also reports die temperature. Not persisted; a reboot restores the defaults. |
| `vconv [pv\|bat\|sun\|set …]` *(needs `CONFIG_FUGU_WITH_VCONV`)* | Inspect or change the virtual converter simulation; `vconv sun` prints the simulated irradiance (see [vconv.conf](config/vconv.md#sun-and-clouds)). |

## Scripts

These commands exist only in builds with `CONFIG_FUGU_WITH_SCRIPTS` (off by default).

Console scripts are plain text files stored on the device's littlefs partition under
`/littlefs/scripts/`. Each line is a console command, with the same syntax as typing it. Lines starting
with `#` are comments, and the firmware skips blank lines. To add a script, upload it via FTP to
`/littlefs/scripts/` or create it with `script-set`. To view a script, use `cat scripts/<name>`.

The following commands run and manage scripts.

| Command | Description |
| --- | --- |
| `run <name>` | Execute a stored script. Resolves `/littlefs/scripts/<name>` then `<name>.txt`. Each command's output is prefixed with `=== <cmd> ===`. Stops on the first error and aborts. Nesting up to 3 levels deep. |
| `sleep <seconds>` | Delay 0–60 seconds (fractional OK, e.g. `sleep 0.5`). Blocks the console task but not the RT control loop. Mainly for use inside scripts to wait between commands. |
| `scripts` | List all scripts in `/littlefs/scripts/`. |
| `script-set <name> <cmd; cmd; …>` (alias `script`) | Create or overwrite a script from a single line. Commands are separated by `;`. The file is written to `/littlefs/scripts/<name>.txt`. Overwrites if the file exists. |

The following example creates a script, runs it, lists all scripts, and prints the new one:

```
script-set setup_rig set-config board.conf mcu esp32s3; set-config coil.conf L0 50e-6; sleep 2; conf-check
run setup_rig
scripts
cat scripts/setup_rig.txt
```

Scripts have these limitations:

- `;` is the command separator and can't appear in command arguments. For scripts that need `;` in
  values, such as URLs, use FTP.
- Line length is limited to ~199 characters.
- `;;` in a script acts as SimpleCLI's line delimiter and will execute as separate commands.

## Telnet

Use any telnet client to connect on port 23 (the `telnet` service, off by default). No password is required. The
console accepts one connection at a time. It is read-only unless `telnet.conf` sets `trusted=1`, which
`svc rs telnet` applies (see [Trusted consoles](#trusted-consoles) and [telnet.conf](config/telnet.md)). `exit`
closes the connection.

To connect from Home Assistant, follow these steps:

1. Install the "Terminal & SSH" add-on.
2. In the add-on Configuration, add `busybox-extras` to Packages.
3. In the add-on terminal, run `telnet <device-ip> 23`.
