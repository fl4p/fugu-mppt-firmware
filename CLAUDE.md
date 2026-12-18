# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build / Flash / Monitor

This is an ESP-IDF 6.0 (6.0.3) project using `espressif/arduino-esp32` as a component. Target is `esp32s3` (also
supports `esp32`). IDF 5.5 is no longer supported; don't spend effort keeping it building.

`main/idf_component.yml` picks arduino-esp32 >=3.3.12,<4.0.0 (4.0.0 fails configure) and the external `espressif/mqtt`.
IDF driver config structs change fields between releases, so zero-init (`= {}`) and assign instead of listing every
field.

Before any `idf.py` invocation, source ESP-IDF into the shell with the tracked helper. It works from any git worktree
(it finds `../../esp/idf6.0.3` relative to the main checkout via `git rev-parse --git-common-dir`; override with
`FUGU_IDF_PATH=<idf dir>` or `FUGU_ESP_DIR=<dir of idf versions>`). A fresh clone or worktree needs the submodules
first; without them CMake stops with "Submodules are not checked out". In a worktree, git clones some submodules
from the main checkout's `.git/modules` over the `file` transport, which is refused without
`-c protocol.file.allow=always`; `--force` repairs submodules a failed first update left half checked out
(idf-export.sh lists those).

```bash
git -c protocol.file.allow=always submodule update --init --recursive --force   # once per fresh clone/worktree
. ./idf-export.sh          # sources ESP-IDF, sets IDF_TARGET (arg `esp32`, else an exported IDF_TARGET, else esp32s3), sets $ESPPORT to the first USB port unless already set
idf.py set-target esp32s3  # only needed once per build dir
idf.py build               # feature flags live in Kconfig now (CONFIG_FUGU_WITH_*, idf.py menuconfig -> "Fugu MPPT firmware"): BLE/NETW default on, NETTOOLS/MCPWM/VCONV/SPROFILER/MEASURE_COIL/USB_MSC/EXTPORT/HA_BMS/PORTAL/BMS_ADV/BLE_BMS off (EXTPORT = VE.Direct text output, extport.conf; HA_BMS = BMS values from Home Assistant entities, ha.conf + charger.conf bms_source=ha; PORTAL = setup Wi-Fi AP serving the wizard, portal.conf, page etc/config-tool/portal/setup.html.gz from `node etc/config-tool/bundle-portal.mjs`; MEASURE_COIL on in sdkconfig.d/fleet; NETTOOLS depends on NETW; USB_MSC = S3 USB config drive, website/docs/guide/usb-drive.md; BMS_ADV = BMS frames from batmon-ha BLE adverts as MQTT fallback, ble.conf bms_adv_key; BLE_BMS = GATT client polling one JBD/JK/Daly/ANT BMS, bms.conf + charger.conf bms_source=ble). The old WITH_* env vars are rejected. Binary telemetry is a tele.conf setting, not a build flag
idf.py -p $ESPPORT app-flash
./etc/fugu_console.py -p ESPPORT # see cli docs, it supports --stdin and -c
```

`idf.py flash`/`app-flash` automatically archive the build ELF for later coredump symbolication (via the project's
`idf_ext.py`). Name the device with `FUGU_DEVICE=<name> idf.py flash` or `./flash.sh <name>` (see "ELF archive" below).

Extra build directories (variants, tests, review or experiment builds) go under `build/<name>/`, never `build-<name>/` in
the repo root. Note that `idf.py fullclean` of the default `build/` deletes them too.

esp32s3 builds link esp-bootguard (bootloader and app component) from `ESP_BOOTGUARD_DIR`, else
`../../esp/esp-bootguard` of the tree or of the main checkout (via `git rev-parse --git-common-dir`, so worktrees
under /tmp find it). Not found (CI): a CMake WARNING, stock bootloader, and an app without the component, which
must never go to a board with a bootguard bootloader (every software restart counts as a crash there; 2026-12-15 it
parked bench139c in download mode 3 times).

Default build target is `esp32s3`. Classic `esp32`: own build dir and sdkconfig, target from the environment
(`IDF_TARGET=esp32 . ./idf-export.sh` does not stick; `-DIDF_TARGET=esp32` alone clashes with the exported esp32s3):
`. ./idf-export.sh esp32 && idf.py -B build/esp32 -DSDKCONFIG=build/esp32/sdkconfig build`, or prefix each command
with `IDF_TARGET=esp32` in an esp32s3 shell.
Simulated-converter build on the S3 (provision `config/lab/vconv_mock`):
`idf.py -B build/vconv -DSDKCONFIG=build/vconv/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.d/vconv_s3" build`.

The top-level `CMakeLists.txt` invokes `littlefs_create_partition_image(... FLASH_IN_PROJECT)` so the **board config
selected by `FUGU_LITTLEFS_SRC` (`config/lab/dry_mock` on esp32s3, `config/fugu1/fugu1_esp32` on esp32) is flashed
together with the firmware** by `idf.py flash`. To target a different board, either change `FUGU_LITTLEFS_SRC` in
`CMakeLists.txt` before `idf.py flash`, or use `app-flash` and provision the littlefs partition separately (see
below).

**OTA update over Wi-Fi:** `etc/ota.py` (one tool; `etc/ota_mqtt.py` is a shim for `etc/ota.py --via mqtt` with the
same flags). `--via mqtt` (default) talks to the MQTT console, `--via ip` to telnet (`--ip HOST[:PORT]`, or `--name`/`-m`
over the scope-server broadcast + NAT-router scan), `--via serial` to `-p PORT` (default `$ESPPORT`/autodetect).
Targets: `--name a,b` (exact hostnames) or `-m REGEX` (mqtt: hostnames the broker has seen; ip: discovery); with
`--ip`/serial and no `--name` the hostname it reads is the target. A real run without `--name`, `-m`, `--ip` or
`--via serial` is refused. The image is served from this host when the device can reach it (mqtt: this host on the
broker's /24; ip: a URL built from *this* host's IP as the device sees it, an ssh-tunnelled connection uses the relay;
serial: the device's `ip` reply on this host's /24 and, with `--relay auto`, a TCP connect to its port 23 answered), else staged on the relay. Every check, lock and record below runs for every `--via`;
only the broker tunnel, the relink after a lost broker link and the relay-log boot watch are MQTT-only (over
telnet/serial the reboot ends the link and the tool reconnects, checking the hostname; a log gap of 60 s from `OTA Succeed` on is UNVERIFIED). `./ota.sh` builds, then
runs `etc/ota.py` with its args, and refuses to run without `-n`, `-m`, `--name`, `--ip` or `--via serial`. Old `ota.py` flags keep
their meaning (`-m` now picks from the broker's hostnames unless `--via ip`; with `--name` too, the device must match both): `-m REGEX`/`--match`, `-n`/`--dry-run`, `-f`/`--force` (push even if the device already runs the image version;
a `-dirty` version never counts as already there: rebuilds keep it and the image's build time), `--bootloader`,
`--allow-driver-change`.

**Always `-n` first, and `--name <name>` (or `-m`) to target, before OTAing `fry`/`flat`** — they're live converters
and an OTA reboots them into the new image. Confirm versions in the after-table.

**fry/flat image: `etc/fleet-build.sh [rev]`** (default HEAD) builds the production config (`sdkconfig.d/fleet`, IDF 6.0.3)
in a clean, reused detached worktree `../fugu-fleet-wt` (`build/fleet/`), refuses a dirty worktree and a default HEAD
that is behind origin/main (pass `origin/main` or the rev; a named older rev only warns), fetches a submodule pin
the main checkout's module store lacks (the worktree clones submodules from there), and prints the .bin
path, version and sha256. Builds queue on the `lock.sh` lock `fleet-wt` (`FLEET_LOCK_WAIT`, default 1800 s), so two
sessions never build there at once; the .bin there is only stable until the next build, so OTA it right after or
use the copy it also keeps in `build/fleet-keep/<version>-<sha8>/` of the main checkout (bin, elf and a
`fugu-firmware.sdkconfig.json` sidecar bound to the image's sha256, newest 12 kept), e.g. to restore a device later. It
refuses (exit 1) an image whose config lacks `CONFIG_BOOTGUARD_ENABLE=y` (esp-bootguard not found). Never ship a
main-checkout build: it carries other sessions' uncommitted edits.

**OTA over the MQTT console (preferred for fry/flat):** `.venv/bin/python3 etc/ota.py --name fry,flat --bin
../fugu-fleet-wt/build/fleet/fugu-firmware.bin -n`, then without `-n` (`etc/ota_mqtt.py` takes the same args). Devices go one after the other; a failure stops
the rest. It reads the broker and credentials from `etc/mqtt.env` (main checkout's as fallback), tunnels through
`havan-ts` when the broker is not directly reachable, locks onto the exact hostname and runs pre-flight checks (also in
`-n`): a read-only telnet console (`--via ip`, banner `Read-only console`: refused; set `telnet.conf trusted 1` over
MQTT/serial, then `svc rs telnet`, or use another `--via`), the device's own `lock.sh` lock held by another caller or parked, also with a dead holder pid (refused, prints the park reason; `--ignore-device-lock`), the last `fugu` channel messages of the past 72 h naming the device (information only; `channel: unverified` when the log is unreadable), its own checkout behind origin/main in the OTA tooling or with `etc/fugu`/`etc/idf-devtools` checked out
behind their pins (refused unless `--allow-stale-tools`; a stale checkout once lost a failed OTA's ELF), image flags (from the image's sha-matched sidecar, else `config/sdkconfig.json` in its build dir; a copied .bin
without either is gate-driver UNVERIFIED), a `PENDING_VERIFY` running image, a `-dirty` image (refused for fry/flat unless `--allow-dirty` when the tree it was built in has
uncommitted firmware inputs; non-firmware dirt does not block), conf keys the image fails setup on (renamed, moved or role
keys, `wire_protect=2` for an image without the wire guard, `bms_source=ha` for one without HA BMS, from `get-config`; refused even with `--yes`, prints the `migrate_side_keys.py` two-step fix; an unreadable conf
file asks), rect-cal running/unsaved, a sweep or top-balance run
(need `--yes`), the RTC symbol layout vs the running build's archived ELF (UNVERIFIED, never "unchanged", when that ELF
is missing or is another build), bootguard (`bootinfo` `bootguard: on` = a guarded bootloader with the running app's
record layout: an image without `BOOTGUARD_ENABLE`, or with another `BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE`/`_IN_CRC` than
the running build's, from its fleet-keep sidecar, ota-owners record or archived ELF, is refused, `--allow-bootguard-mismatch`
overrides, `--yes` does not; `no record`, `off`, no line or an unknown config print `bootguard: UNVERIFIED`, and `no record`, no line or an unknown layout ask (`--yes` accepts); with
`--bootloader` a guarded bootloader with another reserve than the running app's is refused), the device's previous OTA record, and
`--check CMD` outputs (repeatable, read-only commands, diffed after the OTA). A real OTA holds the `lock.sh` locks
`ota-<device>` and `ota-relay` (refuses when held, `--lock-wait S` queues), stages the image on the relay with
`etc/ota-via-relay.sh` when this host cannot serve it (own staging dir, `<name>-<sha8>.bin`, first free port
9000-9099; `status|stop <token>`), sends `ota <url>` and checks `bootinfo` for the image's version on the other slot
with a reset uptime. Failed downloads are retried (`--retries 2`, backoff 30/90 s; a console refusal of `ota` (read-only or unknown command, before any download line) is not; the device's `ota: update failed:` line ends the wait at once; a broker link lost after `ota` was sent is not retried: it reconnects for up to `--relink-timeout` 900 s and judges `bootinfo`, and the boot-log watch then reads the relay host's `--relay-log` from the `ota` command on (unreadable, or not reaching the end of the watch: UNVERIFIED); no reply: `lost`) with throughput, relay status and
whether the device rebooted (the firmware's 300 s OTA watchdog restarts it). `--verify` (default; `--no-verify`) then
waits for `rollback=VALID` (`--valid-timeout 90`), watches the new boot's log (from the first line after the reboot; the relay log when the received one has a 60 s gap or this host slept; a gap there too: UNVERIFIED) for ADC stall, INA timeout,
loop latency, protection backoff (not the boot's `sweep-no-mpp`, a restored termination's `term-restored` or a stale-BMS-near-full `stale-full`), panic, non-SW reset and reboot lines (`--watch 120`) and prints power before/after. Each OTA is recorded in `elf-archive/ota-owners.jsonl` (who, version,
sha256, git sha, dirty paths, result). Around each transfer the NAT gateway's Wi-Fi TX power gets a timed boost
(`POST /txpower?wifi=20&for=N`), cancelled afterwards by a plain set of the persisted level, also on failure or Ctrl-C
(`--gw`, `--gw-tx-dbm`, `--no-gw-boost`); gateway errors only warn, and after a `kill -9` the boost reverts
on its own. `fugu_console.py --mqtt` (bare = `$MQTT_HOST`)
takes its credentials from the same file, tunnels through `havan-ts` the same way, and returns from `ota` at `OTA Succeed` or a failure line.
It fails when the broker sends no CONNACK/SUBACK, raises when the broker does not route a command back to its own
subscription within 15 s (QoS 0, never retransmitted), waits 10 s for a reply, and resends a read-only command once
when the device never logged receiving it.

**OTAs release the other radio.** `ota <url>` shuts BLE down for the download (`bleConsoleRelease()`, frees the stack
and controller memory) and `ota-ble begin` turns Wi-Fi off unless the user already did (`wifiRelease()`, the `wifi off`
teardown). Neither comes back without a reboot, so after a release every failure, abort or timeout reboots into the
running image. A BLE
console that sends `ota <url>` loses its link; watch the result over serial or MQTT. Both refuse before stopping anything
while the running image is PENDING_VERIFY (`ROLLBACK_INVALID_STATE`, first ~20 s after an OTA), `ota <url>` also
without Wi-Fi, `ota-ble begin` also without a BLE client; `wifi on|off` and Improv Wi-Fi RPCs are refused during a BLE push.

**OTA safety net (rollback + boot watchdog).** `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` makes a freshly-OTA'd image
boot as `ESP_OTA_IMG_PENDING_VERIFY`. The app must confirm itself or the bootloader reverts to the previous slot on the
next reset:

- `lfMarkOtaValid()` (`src/sys/boot_confirm.cpp`, from `loopLF`) calls `esp_ota_mark_app_valid_cancel_rollback()` **only once the RT
  loop is proven healthy** (>20 s uptime + sampler producing samples). Without flash auto-suspend it then waits for
  output < 5 W, for up to 2 h (`OTA_CONFIRM_DEADLINE_MS`); a reset in that window rolls back, and `ota` is refused
  while the image is `PENDING_VERIFY` (check `bootinfo` `rollback=`). A directly-flashed image (state `UNDEFINED`, not
  `PENDING_VERIFY`) is left alone — the confirm is a no-op there.
- A one-shot `esp_timer` **boot watchdog** armed at the top of `setup()` (30 s) `esp_restart()`s if `setup()` never
  finishes. With rollback, that reboot then lands on the previous good slot. (The Task-WDT can't cover `setup()`: it
  watches idle, which a yielding hang keeps feeding, and `loopRT` — the only WDT-coupled task — doesn't exist yet.)

**Caveat that bit us:** rollback is a *bootloader* feature, and an OTA only writes the app — so a device that last got
the rollback bootloader via **serial** is protected, but one that's only ever been app-OTA'd keeps its old (
pre-rollback)
bootloader and will **brick, not revert**, on a bad image. To put rollback on a converter, do a full **serial** flash
(bootloader + app, omitting littlefs to keep its config) once, or push the bootloader over Wi-Fi (below); OTAs after that
self-revert.

**Bootloader OTA (unsafe, no recovery bootloader on S3).** `ota bootloader <url>` (host: `etc/ota.py --bootloader --name
<name>`, any `--via`, default image `build/bootloader/bootloader.bin`; `-n` shows current vs new from the `bootinfo`
`bootloader:` line; device lock, `ota-*` locks and the owner record as for an app OTA; asks first, refused
non-interactively even with `--yes`; success only when the `bootinfo` `bootloader:` line read after the push shows the
image's sha, else FAILED/UNVERIFIED). Refuses unless conversion was stopped with
`dc 0` (manual target 0, converter disabled), the app is confirmed, flash encryption/secure boot are off, no restart
is pending (restart and copy share one claim, `src/sys/restart_req.h`). Stages the
image in unallocated flash after the last partition (never the passive slot), checks chip id, appended SHA-256 (IDF only
checks the 8-bit checksum of bootloaders), flash mode and size; skips an identical image, then erases only the sectors
it needs at 0x0 and reads back (3 tries; on failure `systemRestart()` refuses until a retry succeeds). A reset or power
loss during that copy (~0.5 s) bricks the board until serial reflash.
Dangerous-write protection stays on except around the copy. Test: `test/main_bl_ota.cpp` + `test/bl_ota_qemu.py`. A bricked device (hung in
`setup()` before WiFi/services) can only be recovered by serial — see [website/docs/development/debugging/real-time-latency.md] for the
boot-time stack/cache traps that cause such hangs.

## ELF archive (for coredump symbolication)

`esp-coredump` is SHA-gated: a dump only decodes against the *exact* build ELF (its `app_elf_sha256`, stored in the
`.bin`/coredump but zeroed in the `.elf`). The archiver lives in the vendored **`etc/idf-devtools`** submodule
(github.com/fl4p/idf-devtools — generic ESP-IDF tooling); it keeps that ELF around per flash so a later coredump can
still be symbolicated. `idf_ext.py` at the repo root is a thin shim delegating to it.

- **OTA** (`etc/ota.py`, `etc/ota_ble.py`) archives automatically after each successful push;
  `ota.py` also archives a failed one (method `ota-<via>-failed`, e.g. `ota-mqtt-failed`), since a rolled-back image
  may have dumped. Each copies the image and its ELF when it picks the image (`ota.py` serves that copy and refuses when the ELF
  does not hash to the image's `app_elf_sha256`), so a rebuild of the build dir during the push cannot be archived
  in its place (2026-11-29: fry's 1286 row got the 1289 rebuild's sha).
- **Store at pick time:** the OTA tools `store()` the ELF (blob, no index row) right after the snapshot, before
  anything is sent (not with `-n`; `ota.py` refuses when that fails), and `etc/fleet-build.sh` stores each image
  (exit 1 on failure), so a killed push or a hand-flashed fleet image still decodes.
- **Serial:** `idf.py flash`/`app-flash` archive automatically — the `idf_ext.py` shim snapshots the image before
  the stock flash callback and archives it after a successful flash (so `idf.py flash monitor` still works; archiving
  happens before monitor; a failure only prints a WARNING). The device name comes from `$FUGU_DEVICE`,
  else the serial-port basename. `./flash.sh <device-name> [idf.py args]` is a thin wrapper that just sets
  `FUGU_DEVICE` (e.g. `./flash.sh fry -p /dev/cu.usbmodem1101 flash monitor`).

It stores one `zstd -19` ELF per unique build (~35 MB → ~9.7 MB) under the gitignored `elf-archive/`, deduped by sha,
with an `index.jsonl` flash log (time, device, method, version, sha). Nothing is stored unless the ELF hashes to the
image's `app_elf_sha256` and the image is the version flashed. Compression runs **detached** on a private copy so it
never blocks the flash flow; retention keeps the **30** most-recently-flashed builds (`ELF_ARCHIVE_KEEP`) plus the last **3** builds of every
device (`ELF_ARCHIVE_KEEP_PER_DEVICE`) and the **20** newest stored builds without a row
(`ELF_ARCHIVE_KEEP_UNINDEXED`). The compressor's private copy (`blobs/*.src.tmp`, under an flock) is deleted only once
the blob decompresses to it; a copy left by a failed/killed run is resumed by the next store/archive. The archive is found from any cwd inside the repo. Decode a dump:

```bash
python3 etc/idf-devtools/elf_archive.py decode <core.bin>           # auto-matches the ELF by sha bytes in the dump;
                                                                    # unarchived: searches worktree build/ dirs (--search DIR)
python3 etc/idf-devtools/elf_archive.py decode --device flat <core.bin>  # fallback: latest build flashed to flat
python3 etc/idf-devtools/elf_archive.py list                        # flash history
python3 etc/idf-devtools/elf_archive.py find --device flat -o fw.elf # extract an archived ELF
python3 etc/idf-devtools/elf_archive.py verify [--deep]              # exit 1: rows of another build (list: !), LOST, ORPHAN
```

`find`/`decode --device` refuse such a row instead of returning the other build's ELF.

Only builds flashed *after* this was added are archived; older dumps still need their ELF passed to `esp-coredump`
manually. After a fresh checkout run `git submodule update --init etc/idf-devtools etc/adcscope`.

The submodule is also the single home for the generic ESP-IDF host tools: `etc/idf-devtools/flash-diff.sh`
(incremental `esptool --diff-with` flashing), `rts.py` (serial RTS/DTR reset), `nvs_dump.py` (NVS partition parser),
`peek_symbols.py` (symbol→address — `fugu_console.py`'s `peek`/`sym` import it from there) and `image_layout.py`
(DROM/IROM 64 KB page margins and app partition free space; CI checks the fleet build, `etc/size-variants.sh`
compares config variants with it). Repo-root
`provision.py` is a thin wrapper that execs `etc/idf-devtools/provision.py`.

## Provisioning (board configs)

Hardware behavior (pins, ADC selection, voltage divider ratios, current sense factors, limits, MQTT broker, charger
params, coil inductance) is **not compiled in**. It lives as `.conf` files on the device's `littlefs` partition under
`/littlefs/conf/`. Folders under `config/` are the source-of-truth images:

- `config/fmetal/` — Fugu2 board (the "standard" hardware)
- `config/fugu1/` — original Fugu (ADS1015 or internal ADC variants)
- `config/lab/dry_mock`, `config/lab/wokwi_mock`, `config/lab/dry_int` — bench/sim setups
- `config/psu_12v`, `config/solar-boost` — alternate topologies

To flash a config without rebuilding the firmware:

```bash
export ESPPORT=/dev/cu.usbmodem...
./provision.py fmetal       # builds image with littlefs-python, writes via parttool.py
```

The set of conf files the firmware reads at boot (from `src/setup.cpp::setup()`): `board.conf`, `sensor.conf`,
`limits.conf`, `coil.conf`, `converter.conf`, `charger.conf`, `tracker.conf`, `mqtt.conf`, `tele.conf`, `pprof.conf`.
Each `ConfFile` is a flat key=value parser (`src/conf/conf.h`). Additionally each *service* (see Service architecture below)
reads its own conf file for `enabled` (0/1) and `log_level` (error/warn/info): `mqtt.conf`, `tele.conf` (telemetry),
`ftp.conf`, `telnet.conf`, `lcd.conf`, `scope.conf`, `ha.conf`, `sync.conf` (bsync; it also holds the wired-sync keys).

`set-config <file>.conf <key> <value>` from the serial/telnet/MQTT console edits these in place without re-flashing —
useful when iterating. FTP is also enabled when Wi-Fi is up and a login is set (`ftp.conf` `ftp_user`/`ftp_pass` or NVS; no default; Filezilla; 2 sessions; passive data port `ftp.conf::pasv_port`, default 50009, active mode also works).

**When you add, rename, or remove a `.conf` key**, update all three places together so they don't drift:
the code that reads it, the per-file reference table in `website/docs/reference/config/<file>.md`, and the editor
metadata in `etc/config-tool/conf-editor.html` (`META` + `FILE_KEYS`). `etc/config-tool/scrape_conf_keys.py --check`
(run by the Python tests in CI) fails when the reference table or the editor's key tables miss a key the firmware reads, or
list one it does not; patterns it reads at runtime (`ssid_<name>`) are listed in its `DOC_RUNTIME_KEYS` (`--write`
regenerates the editor tables; `META` descriptions stay by hand).

**Keep docs current.** When a change alters behaviour, a console command, a conf key, a build flag or a workflow that a
page in `website/docs/` or this file describes, update that text in the same commit. Stale docs count as a bug. `etc/check_docs_drift.py` (Python tests in CI)
catches the mechanical part: repo paths that no longer exist, the build-options table vs `main/Kconfig.projbuild`,
the services table vs registered services, and conf keys or modes the firmware rejects as renamed or moved.

## Documentation site

`website/` is a Docusaurus site (GitHub Pages) with its pages in `website/docs/`: five sidebars (`guide/`,
`reference/`, `internals/`, `lab/`, `development/`), autogenerated from folders; order via `sidebar_position`
front matter and `_category_.json`. `doc/` keeps internal notes, plans and reviews, which are not published.
Published pages must be **generic**: no device names (fry/flat/flu/fboost/fbuck), IPs, hosts, credentials or
lab procedures; that material goes to `doc/lab/` (unpublished, but the repo is public, so still no
credentials). Publish a docs change with `etc/docs-publish.sh -m MSG PATH...` (`--from COPY=PATH` in place of a PATH, `--rm PATH` to delete a page): it commits onto origin/main
without touching the shared index, refuses a stale base, builds the site in a clean worktree, pushes and waits for the
deploy. Check by hand with `cd website && npm run build` (fails on broken links, including relative links to
missing repo files). Math (`$…$`, `$$…$$`, KaTeX) and ```` ```mermaid ```` blocks render there.

Published pages are **curated documentation, not research notes**. Keep the research record (search log,
provenance, reviews, source access log) unpublished in `doc/research/` and write the page from it. No "Bottom
line"/TL;DR lead heading, no process sections, no agent transcripts, no Codex/Claude mentions in prose.
Literature-based pages are surveys: scope, findings per topic with `[n]` citations, implications, limitations, and a
numbered References list whose bibliographic data is verified against the sources. Headings and titles are short
noun-phrase labels ("Temperature", "Float and CV holds", "LFP longevity"), not sentences, claims or questions
("Temperature is the first-order calendar factor", "How much does cycling matter?"); dates, conditions and the finding
go in the body. No walls of text: split a long study paragraph into a short setup (who tested what), a table when
3+ comparable conditions have numbers, a list for parallel figures, and a separate paragraph for caveats/limits.
A generic measurement method and its anonymised results ("board B, 83 µH") go on a published `website/docs/lab/`
page, linked from the `internals/` or `reference/` page that uses them; that page keeps at most a short summary table.
Bench-specific steps (which device, host, wiring) go to `doc/lab/`, the capture record to `doc/research/`.
The production build enforces the mechanical part (`website/src/remark/docs-lint.mjs`; the dev server only warns). `website/src/remark/docs-xlink.mjs` flags a page that mentions a topic several times without linking its page: a warning in the build (cached pages are skipped), exit 1 from `cd website && npm run xlink` (all pages; run it before a docs commit). Extend its `TOPICS` table when adding a page. Every doc review, by Codex,
Astra or an agent, includes the criteria "reads as reference documentation, not notes or a transcript" and "no paragraph is a wall of
text".
**Always run the `doc-polish` skill** on every page you write or substantially change under `website/docs/` (new pages, new
sections), before the docs build and the commit.

## Tests

Unit tests live under `test/` and reuse the same firmware build, swapping `main.cpp` for `test/main.cpp` via
`main/CMakeLists.txt`:

```bash
RUN_TESTS=1 idf.py -B build/tests build flash monitor
```

To swap in a single alternate entry point without touching CMakeLists:

```bash
MAIN_SRC=../test/main_ads_rate.cpp idf.py build
```

There's a tiny `test/host-stub/` for host-side compile checks, but the canonical test path is on-target via Unity.

The same suite runs in QEMU without a board (`python3 test/unity_qemu.py`, needs `idf_tools.py install qemu-xtensa`);
CI's firmware workflow runs it (`unity-qemu` job).
`python3 test/fw_boot_qemu.py [--config DIR --expect ok|fail[:TEXT]]` boots the full firmware in QEMU (build dir
`build/qemu-fw`, `sdkconfig.d/qemu`) and checks `bootinfo`'s `setup:` line and no panic/reboot 30 s after setup; default:
dry_mock ok plus two variants that must fail without a crash, no current channel and a sensor setup that fails part way (`fw-boot-qemu` job). Peripherals QEMU lacks (RMT LED,
TSENS, BT) are skipped at runtime via `runningInQemu()` (`src/sys/qemu.h`).

**Pre-push hook:** `etc/pre-push-tests.sh --install` (once per clone; worktrees share it). A push to main then runs,
against the pushed commit on pgx93 (`PREPUSH_HOST`) through `offload` (its checkout first fetches submodule pins the main
checkout's module store lacks, `etc/fetch-submodule-pins.sh`), the host tests whose sources include a changed
file (`host-tests.sh --affected`; built in an Ubuntu 24.04 + clang container, CI's compiler and libstdc++, `PREPUSH_HOST_IMAGE`; 2026-12-15 a missing `<memory>` built on pgx93 and failed CI for 1.5 days) and, when CI's Python workflow would run, the Python suite (with node for the JS checks, as CI); a failure refuses the push
(logs in `/tmp/prepush-<sha8>`, `SKIP_PREPUSH_TESTS=1` skips once). When CI's host tests would run, it also runs on vup (`PREPUSH_SIM_HOST`;
x86 + clang, matches CI where pgx93 and the Mac differ) the mppt-sim scenarios `mppt-sim.sh --affected` selects: none
when the sim neither compiles (`clang++ -MM`) nor reads a changed file, else the quick ones (< 15 s by
`test/host-stub/mppt-sim-times.txt`) plus the long ones of the families the change reaches (`src/charge/` → `cv-hold-*`,
`wx-bms-*`, `wx-cloud-cv*`, `wx-ovl-*`; converter/selftest → none; anything else it compiles, the sim itself, its data or unlistable dependencies → all);
`PREPUSH_FULL_SIM=1` runs all, CI always does; the PASS line names the selection. After a change to
control code or the sim it runs the wx scenarios of that selection at shifted event times (`mppt-sim.sh --shift`, `SIM_TSHIFT`): a scenario that
passes only at some shifts depends on where its events fall on the controller's clock; fix it, or add it to
`SHIFT_FIXED` in `mppt-sim.sh` with the reason. When CI's firmware build would run, it also builds the fleet image on vup
(ESP-IDF 6.0.3 at `~/esp/idf6.0.3`, incremental tree `~/.cache/prepush-fw`) and runs CI's fleet checks
(RT path guard `etc/rt_callgraph.py check`, no TLS client, image layout; the build defaults and limits read from the pushed commit's workflow). A run can take minutes (up to ~10 with the full sim), which can outlast GitHub's push connection:
run `etc/pre-push-tests.sh --check` first (tests HEAD against origin/main), then push. A pass is recorded per tree of the tested paths, so that push, and one after a rebase over commits outside them, does not rerun it. The other firmware builds and the QEMU tests stay with CI.

## Architecture

### Source layout

`src/` holds only `main.cpp`, `util.*`, `app_state.h` and `service.h`; everything else sits in a folder by area:
`control/` (MPPT, tracker, PD controllers, metering), `converter/` (buck, sides, rect-cal, wire guard), `charge/`
(charger, battery, coulomb counter), `conf/` (conf files, NVS store), `console/` (CLI, console, logging, lock guard),
`adc/` (sensors, sampler, I2C), `pwm/` (gate drivers), `math/`, `selftest/`, `sim/` (virtual converter), `rt/` (RT
loop timing, profilers), `sys/` (OTA, restart, heap/flash diagnostics, power knobs), `lib/` (generic containers and
helpers), `tele/` (telemetry, scope, extport), `mqtt/` (client, Home Assistant, alerts), `net/` (FTP, HTTP conf,
telnet, TLS console), `ble/` (BLE console, Improv), `sync/`, `usb/`, `viz/`. Includes are relative to `src/`
(`#include "control/mppt.h"`), or bare within the same folder. New files go into the matching folder, not `src/`.

### Source layout

`src/main.cpp` holds the globals, `loopRT`/`loopRTNewData`, `loopNetwork_task` and `systemRestart`. Its parts, declared
in `src/app_main.h`: `setup.cpp` (`setup()` and its helpers), `lf_tasks.cpp` (`loopLF`, watchdogs, wire guard, status
line, LED), `net/net_loop.cpp` (MQTT guard, Wi-Fi teardown, modem sleep), `sys/idle_profile.cpp`, `sys/boot_confirm.cpp`
(boot watchdog, OTA confirm). The parts compile `-Os` and are listed last in `main/CMakeLists.txt`: an RT inline function
that `rt_iram*.lf` maps by object (`main:`, `sensor_setup:`) must not get its kept copy from a part. After moving code
between these files, diff the IRAM symbol set and run `etc/rt_callgraph.py check`.

### Dual-core task layout

ESP32-S3 cores are split deliberately (see `loopRT` in `src/main.cpp`):

- **Core 1 (RT_CORE)** — `loopRT` task at priority 20. ADC sampling, protection checks, MPPT/PD controllers, PWM
  updates. **Nothing else may run here**: `sdkconfig.defaults` pins Arduino, Wi-Fi/LWIP, MDNS, MQTT, and the esp_timer
  task **and the esp_timer ISR** to core 0 (nothing uses ESP_TIMER_ISR dispatch; see the comment in
  `sdkconfig.defaults`). `loopRT` `assert`s `xPortGetCoreID() == RT_CORE` if config drifts.
- **Core 0** — Arduino `loop()` calls `loopNetwork_task`: UART/telnet console, Wi-Fi reconnect, FTP, telemetry (InfluxDB
  over UDP), MQTT, LCD, `loopLF` (low-frequency status line + LED).

The RT loop never sleeps voluntarily — it blocks waiting for the next ADC sample inside `adcSampler.update()`. Don't add
`vTaskDelay` to the RT path.

### Control-loop pipeline (each new ADC sample)

`src/main.cpp::loopRTNewData` → `mppt.update()` (`src/control/mppt.cpp`):

1. **ADC sampler** (`src/adc/sampling.h` — `ADC_Sampler`) schedules async reads round-robin across channels and
   per-sensor IIR notch + moving median + EWM filters (`src/math/`). `Vout` is always sampled last so the controller
   reacts to it with minimum latency.
2. **Protection** (`mppt.protect`, `mppt.protectLf`) — hard cutouts on Vout OV, Iout OC, Vin UV, temperature;
   `stopAndBackoff(seconds)` disables the converter on violation.
3. **PD controllers** (`src/control/pd_control.h`) — five units: `VinCTRL`, `IinCTRL`, `VoutCTRL`, `IoutCTRL`, `PowerCTRL` (
   thermal derate). The smallest response wins each tick; if negative, MPPT halts and duty decreases proportionally.
4. **MPPT tracker** (`src/control/tracker.h`) — three phases: global sweep (0→max duty, captures peak), fast P&O around the
   captured MPP, then slow P&O. Re-sweep every `tracker.conf::sweep_interval` (30 min) or on major power change.
5. **PWM update** via `SynchronousConverter` (`src/converter/buck.h`) — uses Vin/Vout and coil L to compute when the LS rectifier
   may turn on (diode emulation, CCM↔DCM), with a slow fade-in and reverse-current pullback. `L0` in `coil.conf` is
   undershot by 5% (`InductivityDcBias`) to model core saturation. See `website/docs/internals/diode-emulation.md`.

### Sensor abstraction

`AsyncADC<float>` (`src/adc/adc.h`) is the interface; implementations: `ADC_ADS` (ADS1x15), `ADC_INA226`,
`ADC_ESP32_Cont` (continuous internal ADC DMA), `ADC_Fake` (sinusoidal mock). `setupSensors()` in `src/adc/sensor_setup.cpp` builds the
`Sensor` instances for `vin`/`iin`/`iout`/`vout`/`ntc` from `sensor.conf`: `<chn>_adc` picks the backend, `<chn>_ch`
picks the channel (255 = absent). Hardware profiles name channels by side (`hv_v_`, `lv_v_`, `hv_i_`, `lv_i_`), mapped to
roles by `converter.conf::topo` in `src/converter/conv_side.h` (same for `limits.conf` `hv_max`/`lv_max`/`hv_i_max`/`lv_i_max`);
the old role keys fail setup with their replacement (`etc/migrate_side_keys.py` migrates configs; live boards before the
OTA). `vconv`/`fake` mock channels are fixed by role, so their profiles use the side key of that role under their topo. A
missing current sensor is replaced by a `VirtualSensor` computing it from the other side at a fixed 97 % efficiency. `LinearTransform{factor, midpoint}` scales raw ADC → physical units (auto-derived
from `*_rh`/`*_rl` for voltage dividers).

### Charger / battery termination

`src/charge/charger.h::Li_ChgTerminationCondition` implements the LFP/Li termination line between `cv_min` (e.g. 3.37V/cell
float) and `cv_eoc` (e.g. 3.65V/cell at low current). When a BMS is reachable over MQTT (or Home Assistant, `bms_source=ha`) it publishes the highest cell
voltage; the charger uses that instead of pack voltage / N_cells. If BMS data is stale (>180s,
`VCELL_EXPIRATION_TIME_SEC`), `Vbat_fallback` less `vout_offset_max` is used.

### Service architecture

The optional non-RT subsystems (MQTT, telemetry/InfluxDB, FTP, telnet, LCD, scope) are wrapped as **services** (
`src/service.h`). A `Service` exposes `start()`/`stop()`/`restart()`, reports a `ServiceState` (Running/Stopped/Failed),
has its own log level (its `name()` is the ESP_LOG tag; `setLogLevel()` → `esp_log_level_set`, ERROR/WARN/INFO only),
and an optional `onTick()` driven from `loopNetwork_task` (core 0 only — RT-critical ADC/MPPT/converter on core 1 are *
*not** services). `ServiceManager g_services` holds them; they're registered + started in `setup()`. Per-service
`enabled`/`log_level` persist in the service's own conf file. Wi-Fi stays a precondition (not a service): network
services fail-to-start until Wi-Fi is up, then self-heal on the Wi-Fi-up edge in `loopNetwork_task`. Concrete wrappers
live in their own headers (`src/tele/*_service.h`, `src/viz/lcd_service.h`, `src/sync/bsync.h`); `setup.cpp` only
registers them. `MqttService` *is* the service (`src/tele/mqtt.*`), with a
`preStart` hook wired in `setup()` for the charger/HA coupling. Console: `svc [list]`,
`svc on|off|restart|rs <name>`, `svc log <name> <error|warn|info>`.

### Console & debugging surfaces

Single command dispatcher `handleCommand()` in `src/console/cli.cpp` handles input from UART, USB-CDC, telnet, **and** MQTT (
same string protocol). Notable commands: `+N`/`-N` (PWM step), `dc N` (manual duty, switches to manual mode),
`sweep`, `mppt` (re-enable auto), `psu <V>` (constant-voltage PSU mode), `sync on/off/forced`, `bf 0/1` (backflow switch), `fan N`, `set-config`/`get-config`,
`ota <url>`, `rt-stats`, `sensor`, `status` (charger/battery snapshot), `wifi add ssid:psk`, `restart`,
`iset <A>`/`vset <V>` (output current/voltage limit, RAM only, effective at once; a reboot restores the conf
value; with `mqtt.conf::iout_lim_topic` (old name `ibat_lim_topic`) set, the next message on it replaces `iset`: fry
ran 39 A from it vs `charger.conf::iout_max` (old name `ibat_max`) 100, so read `status` `Iout_lim` (`Ibat_lim` on
older firmware) before and restore that). See `website/docs/reference/console.md`. `etc/check_console_docs.py` (run by the
Python tests in CI) fails when a registered command or alias has no row there, a documented command is not
registered, or its read-only table differs from `kRoCmds`.
Before reporting that the firmware cannot do something at runtime, search `src/console/cli.cpp` (`cli.add*` registrations) and
`console.md` for it; report "not found after searching X", not "no way".

Host-side console client: `etc/fugu_console.py` drives this protocol from a PC over **serial (`-p`),
TCP/telnet (`--ip`), BLE/NUS (`--ble`), BLE via an ESPHome bluetooth_proxy (`--ble-proxy <host>`,
plaintext API/no noise — by `--name` or `--address`), or MQTT (`--mqtt`)** — `-c "<cmd>"` runs one
command (repeat `-c` for several over one connection), `--stdin` runs newline-separated commands
from stdin over one connection (best for scripted/agent use — one connect, replies tagged `=== cmd ===`;
auto-selected when no mode flag is given and stdin is piped, so a heredoc just works),
and the default (a transport but no mode flag) is an
interactive REPL. With no args at all it scans every transport for devices.
**Trials on fry/flat:** a trial or experiment that outlasts the session (a conf trial watched by a timer, a multi-day soak) takes the device lock and parks it: `lock.sh acquire fry "<trial>"`, then `lock.sh park fry "<trial> until <UTC>"`. `ota.py` (every `--via`, and `ota_mqtt.py`) refuses a parked lock even after the parking session has ended; a memory note or channel message alone does not (2026-12-14: an OTA ended a 2-day trial on fry). Other tools do not check parking (`lock.sh acquire` of a lock whose holder pid is dead takes it without printing the park reason), so read `ls /tmp/claude-locks/fry.lock/parked` before taking fry's lock. Locks and the channel log are local to this Mac. At the end, the parking session runs `lock.sh unpark fry` and `lock.sh release fry`; a later session ends it with `lock.sh acquire fry` (takes over the dead holder) and `lock.sh release fry`.

**Lock guard:** state-changing commands (anything not in the firmware's `kRoCmds` list in
`src/console/con_guard.h` plus host-side `peek`/`sym`/`coredump info|get`/`pwr` reads; unknown commands
count as state-changing) to a hostname in `etc/protected-devices` (fry, flat; `$FUGU_PROTECTED`
overrides) are refused before sending unless the caller holds the device lock (`lock.sh mine fry`;
`ota-<dev>` counts for `ota`/`ota-ble` only, and refuses everything else while another caller holds it); to any
other device (bench139c) only while another live caller holds its lock. `--take-lock [--lock-note WHY]` takes it for the run,
`--no-lock-guard` sends anyway. Every state-changing command sent to fry/flat is recorded (masked) in
`elf-archive/console-commands.jsonl` with the same `who` as `ota-owners.jsonl`. `ota.py` uses
`Console` directly with its own `ota-*` locks and is not guarded. The PASS/FAIL/SKIP
command exerciser moved out of the client into the e2e suite
(`etc/e2e-test/test_console_plan.py`, with `--mock`/`--include-network` flags). Transport +
line-console mechanics live in the vendored `etc/fugu/` package (its own repo, `fl4p/fugu-py`):
`transport.py` (`SerialTransport`/`SocketTransport`/`BleTransport`/`EspHomeBleTransport`/
`MqttTransport`), `console.py` (`Console`: line assembly, `command()→Reply`); `fugu.py::FuguDevice`
wraps `Console` with PWM-state tracking.

In-firmware debug: `rtcount(label)` macros (`src/rt/rt.h`) accumulate per-section timings; `sprofiler` is a sampling
profiler (only useful with OpenOCD attached, configured by `pprof.conf::sprofiler_hz`); `scope` streams raw ADC over TCP
for noise debugging.

The scope's host client is **`etc/adcscope`** — a submodule of `fl4p/adcscope`, a device-agnostic
soft oscilloscope extracted from this repo. Run it via `./etc/scope.py` (a wrapper that registers
the NAT/telnet discovery adapter for fry/flat and passes arguments through); the wire format is
`etc/adcscope/PROTOCOL.md`. Capture datasets (`fl4p/fugu-data`) check out at `etc/adcscope/data/`.
Filter-design studies that used to sit beside the client are now `etc/filter-studies/`.

## Conventions that aren't obvious from skimming

- `component_compile_options(-Werror=missing-field-initializers)` and `-Werror=attributes` are on — designated
  initializers must cover every field or you'll fail the build.
- `-fexceptions` is on (`CMakeLists.txt` and menuconfig). Throwing from setup is OK; throwing from the RT loop is not —
  wrap in try/catch and call `stopAndBackoff`.
- `IRAM_ATTR` is required on anything called from the ADC continuous-mode ISR (sdkconfig has
  `CONFIG_ADC_CONTINUOUS_ISR_IRAM_SAFE=y`).
- The firmware compiles as `gnu++20` (`component_compile_options(--std=gnu++20)` in `main/CMakeLists.txt`).
- `FUGU_BAT_V` is passed as a compile definition by `main/CMakeLists.txt`, but no source reads it; the battery
  max voltage always comes from `charger.conf::vout_max`.
- `partitions.csv` defines two OTA slots (`ota_0`/`ota_1`) at ~1.87 MB each plus a 128 KB `littlefs` data partition at
  the end of flash. Don't grow OTA slots without re-checking 4 MB headroom.
- When adding a sensor: register in `setupSensors()`, **`vout` must remain the last sensor added** (lowest latency for
  over-voltage protection).
- **No `<sstream>` / `std::stringstream` / `std::stringbuf`.** The xtensa-esp-elf 14.2 toolchain patches `<sstream>` so
  `basic_stringbuf`'s constructor calls an undefined `basic_stringbuf_nop()` — a deliberate Espressif anti-bloat hook.
  Any TU that constructs a `std::stringbuf` (directly or via `stringstream`/`ostringstream`) will fail to link with
  `undefined reference to 'basic_stringbuf_nop'`. Use `snprintf` / `UART_LOG(fmt, …)` / `std::string` concatenation
  instead.
- `sdkconfig` is gitignored — it's a generated artifact that varies with target + `WITH_*` flags + IDF version.
  Source of truth is `sdkconfig.defaults` (+ `sdkconfig.defaults.<target>` overlay, `sdkconfig.d/ble` when
  `CONFIG_FUGU_WITH_BLE=y`, `sdkconfig.d/usb_msc` when `CONFIG_FUGU_WITH_USB_MSC=y` — layered by the top
  `CMakeLists.txt`); opt-in and variant fragments live in `sdkconfig.d/`. Delete `sdkconfig` to force regeneration
  if it ever looks wrong. An existing sdkconfig wins over
  the defaults, so a changed default is ignored there; configure prints a WARNING listing such keys (mismatches a
  fresh sdkconfig already has are recorded in `<sdkconfig>.fugu-baseline` and not reported).
- if you want to `git revert` but there are local dirty files, do a `git stash` before and `git stash pop` after
- to bring the shared checkout up to origin/main without touching other sessions' uncommitted edits, announce it on
  the `fugu` channel, then `etc/realign-checkout.py -n` and without `-n` (refuses unpushed commits; exit 1 = conflicts
  left, merge results under the printed backup dir)
- **Never ever run `git reset --hard`**
- if you cannot find the `timeout` command, run `brew install coreutils` and try again
- Never copy/mirror an existing `#define` that defines a constant value to another file, just because you cannot include
  the file were it is defined. Look for a header file that both files already include and put it there (e.g. util.h).
- there is a console command `peek`, that allows you to read memory at an address. `fugu_console.py` implements a symbol
  resolver.

# Connecting to devices

You can connect to devices:

- serial port (preferred)
- telnet (discover devices on network with [discover.py](etc/fugu/discover.py))
    - requires '\n' line termination
- BLE (NUS Console)
    - pushing an update over BLE can be unreliable. better to start a local server to serve the image and invoke the
      `ota <url>` command via the ble console. this will work even when the device is behind the NAT. The BLE link
      closes when the download starts (BLE is released), so check the result with `bootinfo` after the reboot.

## A converter went silent: use the BLE backup link

No log line on `pv/fugu_console.log`, no MQTT console reply and no fresh InfluxDB point does **not** mean the
converter is down, and it is not a reason to wait. BLE keeps working when Wi-Fi, MQTT or the heap are gone
(2026-11-14: flat had Wi-Fi and an IP but no MQTT task after its heap ran out; BMS data went stale, the cap fell back
to 26.8 V and it sat at 1 W for 11 minutes until someone looked over BLE). After about 2 minutes of silence, do this
before anything else, and tell Fab what you find:

1. Direct BLE from this Mac: `.venv/bin/python3 etc/fugu_console.py --ble flat -c hostname -c bootinfo -c status
   -c "svc list" -c tasks -c heap` (advertised names `fugu-flat`, `fugu-fry`). Put all commands in one call: every
   connect costs the device several KB of heap, and back-to-back connects can hang.
2. Weak link (RSSI below about -85 dBm, connect or replies time out): go through the ESPHome proxy,
   `etc/fugu_console.py --ble-proxy <host> --name fugu-flat -c ...` with `<host>` from `etc/nat.env::BLE_PROXY`.
   If this Mac has no route to it, tunnel through havan (`ssh -f -N -L 16053:<host>:6053 havan-ts`, then
   `--ble-proxy 127.0.0.1:16053`). If the proxy does not answer either, say so; do not skip step 1.
3. Read before acting: `heap` (free / min-ever), `svc list` (mqtt, tele), `tasks` (is there an mqtt task), `status`
   (BMS data age), the `V=` line. Then recover with the smallest step (`svc restart mqtt`, else `restart`).

fry and flat join `mentha` directly (since 2026-12-06; DHCP, then fry 192.168.1.220, flat 192.168.1.101, not static):
telnet `<ip>:23`, FTP `<ip>:21`. The NAT router .231 (nimble-ble-proxy) still runs, but its SoftAP `pwr-statione` is
off (`GET /nat` `enabled:false`); it stays in their `wifi.conf` as the fallback network, and a converter that loses
its AP roams to another configured one after `switch_delay` (needs firmware from f6afd26d on; older builds stay off
the network until the lost AP returns). Turn the SoftAP back on with `POST http://192.168.1.231/nat?enabled=1`
(header `X-Nat-Confirm: yes`, from havan). There is no BLE path: .231's image is built without the BLE dashboard
(`CONFIG_NBP_BLE_HTTPD` off), so never stop its Wi-Fi (`/txpower?wifi=0`) remotely; that left it dark on 2026-12-08
until a power cycle. While it is on,
fry (.4.2) and flat (.4.4) have static leases there and port maps `192.168.1.231:232`/`234` (telnet), `2142`/`2144`
(FTP; clients must ignore the 192.168.4.x PASV address).

IP addresses can change, so always confirm the hostname in the telnet banner. `etc/nat.env` (gitignored) lists the
NAT endpoints for `fugu_console.py` discovery.

Off the LAN, or when this Mac's agents get "No route to host" for every 192.168.x address (macOS Local Network
privacy for the app hosting the agent, not a network fault; the Tailscale route is not affected), use `--mqtt` (it
tunnels through `havan-ts`) or `ssh -L 12232:<device ip>:23 havan-ts` and `etc/fugu_console.py --ip 127.0.0.1:12232`.
`etc/nat-tunnel.sh up` forwards the NAT ports and only works while the SoftAP is on.

**IMPORTANT: fry & flat are both real power converters connected to solar panels and a battery.
Driving their Half-Bridge must be taken with care!**

Devices with hostnames like `fugu-esp32s3-*` are bench devices, not real power converters.

Confirm the hostname in the welcome message (`Welcome to <hostname> (<ip>)`), as IPs are not static.
Confirm the device ip address with the `ip` command.

# Hardware design (schematic)

The board design is the KiCad 10 project `~/dev/ee/hw/Fugu2` (GitHub `fl4p/Fugu2`, remote `github`). For connectivity
read its committed `netlist.md` (KiCad's own netlist as a digest: nets, parts, DNP, connector pins), never parse
`.kicad_sch` by hand, and run `check` first (`python3 ~/.claude/skills/kicad-design/scripts/kicad_netlist.py check
netlist.md`: 0 fresh, 1 stale, 2 unverified; it reads the working tree, so uncommitted edits there count as stale),
then read its `export`/`parity`/`copper` states.

**fry and flat are not HEAD.** Each has a `board_as_built` record (PCB revision, deviations from the schematic,
attested parts) and a digest of that revision; read both before reasoning about a device's hardware:

| Device | `board_as_built` record                     | Netlist digest of its revision                     |
|--------|---------------------------------------------|----------------------------------------------------|
| fry    | `~/dev/pv/ee/dcdc-tools/boards/fry.yaml`    | `~/dev/pv/ee/dcdc-tools/boards/fry.netlist.md`     |
| flat   | `~/dev/pv/ee/dcdc-tools/boards/flat.yaml`   | `~/dev/pv/ee/dcdc-tools/boards/flat.netlist.md`    |

Both are Fugu2 tag `12vPSUoff-ina226-to220` (5a4b582). Recorded deviations include flat's shunt R26: effective
~1 mOhm (BMS cross-check) vs 0.5 mOhm in the schematic, matching flat's `ina226_resistor=1.0e-3`.

# Device Data

You have access to live and historic device telemetry and logs.
Read device log through `ssh havan-ts tail -f -n 200 pv/fugu_console.log` (`havan.local` fails from agents on this Mac: macOS Local Network privacy).
havan also runs the MQTT broker, the only BMS feed (batmon) and the telemetry relay. Before rebooting it (or the .231
router), take `~/bin/lock.sh acquire havan` and announce on the `fugu` channel; if havan goes silent, check
`~/bin/lock.sh status havan` and the channel first (`~/dev/kb/agent-ops/reboot-a-shared-host-only-under-its-lock.md`).
The telemetry data is at influxdb tm.fabi.me:8086 / db `ha_van` / measurement mppt.
(user `$INFLUX_HA_VAN_USER`, pass `$INFLUX_HA_VAN_PASS` — `.claude/memory/secrets.env`).

```bash
set -a && . .claude/memory/secrets.env && set +a   # loads $INFLUX_HA_VAN_USER/_PASS
curl -sG http://tm.fabi.me:8086/query --data-urlencode db=ha_van \
  --data-urlencode "u=$INFLUX_HA_VAN_USER" --data-urlencode "p=$INFLUX_HA_VAN_PASS" \
  --data-urlencode "q=SELECT * FROM mppt WHERE device='fry' ORDER BY time DESC LIMIT 3"
```

Fields: `Ui`=Vin, `Uo`=Vout, `P`=power, `I`=Iout, `pwm_duty`=HS count, `cv_lim_idx`=active CV
limiter, `lag`=loop latency, `mcu_temp`/`ntc_temp`, `mppt_state`, `P_max_today`=today's peak power (W), every 40th point the charger state:
`vcell`=BMS highest cell (V, absent when stale), `bms_age` (s), `ibat`=BMS battery current (A, + charging, absent when stale), `chg` (0 charging, 1 CV hold, 2 balance hold, 3 partial
hold, 4 cold-blocked, 5 float), `bal`=balance in-band s of a due run, `ah_full`=Ah since full (`status` `ahSinceFull`).
`device` is a tag (`fry`/`flat`).
Measurement `sweep_ascii` holds sweep curves (P vs Vin, 100 bins, ~16 power levels, `row_step` W) backfilled from the
console log's ASCII charts by `etc/sweep_ascii_backfill.py` (from 2026-11-13); P is within `p_err` <= 1.5 row steps
(strict set: `p_err_steps <= 1`). Full-resolution curves go to `sweep`.

Every global sweep curve (since 2026-11-27) is in measurement `sweep` of the same db, written by the havan unit
`fugu-sweep-collector` (`etc/havan/`, which fetches `sweep-curve` after each sweep): tags `device`, `src=fw`; one point per
(V, P) pair, fields `i`, `V`, `P`, point 0 also `mpp_V`, `mpp_P`, `n`, `flag` (`""` clean, `light`) and `land`; time =
sweep end + `i` ms. Lossless copy with the raw `sc:` lines: havan `~/pv/sweeps/<UTC date>.jsonl`. Latest fry sweep:
`SELECT * FROM sweep WHERE device='fry' AND time > now() - 1h` (group by the second: `n` is on point 0).

Charging watch without touching the converters: `.venv/bin/python3 etc/charge_watch.py [--since 30m] [--follow S]
[--hold <balance_hold_s>]` prints the charger fields above per device and flags a cell above `--vmax` (3.55), stale BMS,
silent telemetry, `ota_mqtt` fault lines and the charger's stale-BMS hold-off lines in the havan console log; a failed
read flags too, exit 1 on any flag.

Find battery data in InfluxDB with `batmon()` in
`/Users/fab/dev/pv/bat-impedance/datasets.py` (db `open_pe` on influx.fabi.me:8086, creds in its `influxdb_server.json`), use device="bat_caravan"
(run with cwd = bat-impedance, e.g. this repo's `.venv/bin/python3 -c 'import datasets; datasets.batmon(("2026-11-29 12:00", "2026-11-29 13:00"), num_cells=4)'`)

# Important

- whenever you create a mark-down (.md) or other documentation file, put
  "*this document is an LLM generated placeholder*" in the first line — except published pages under
  `website/docs/`, which never carry it (the docs build rejects it)
- no `#include <>` hints
- **Codex review is the default for load-bearing conclusions.** After writing a `doc/research/` or `doc/lab/`
  record, a simulation or measurement study, or any conclusion about hardware safety, protection or a fry/flat
  hardware/firmware change, launch an independent Codex reviewer without being asked (`codex-review` skill, script
  `~/.claude/skills/codex-review/codex-review launch <scratchpad>/codex-review-<slug> <prompt>`, then its `wait` in
  the background).
  Report your result right away and say the review is running; when it lands, verify each finding against the code
  and data, fix the confirmed ones, rerun what they affect, commit, and tell Fab what changed. Not for routine code
  edits, docs polish or device operations. (2026-12-07: the first boost panel-short write-up overstated the HS
  energy ~3x and inverted the start-up mechanism; only the review caught it.)
- when describing a function, interface or class, describe it with a local scope, not how it is used in the application
- when writing code, focus on low memory usage and small code size. re-use data that is available and when in non-
  time-critical code write a transformation or cast if necessary. think twice before creating a new member variable. if
  you could use a non-accessible (private) member, expose this with a getter. for vendor libraries ask for confirmation
  to change.
- keep code comments at a minimum and short
- if your identity is 'Claude Code, Anthropic's official CLI for Claude', do commits under my name.
- before `git commit ...`, always check for staged files and unstage those changes that are unrelated to what you just
  did.
- a mock-ADC configuration for physical devices is in [dry_mock](config/lab/dry_mock)
    - [wokwi_mock](config/lab/wokwi_mock) is for work with the Wokwi simulator
- in commit messages, try to be short, it's not necessary to point out which functions are called, just an abstract
  summary. for example instead of
  `keep retrying that same network via WiFi.reconnect() for wifi.conf::switch_delay seconds (default 30, 0=off)` write
  `keep retrying that same network for switch_delay seconds`
- The devices print every error (or panic) on the console. Any ADC error is critical and you must report it:
  `ADC stall <n> ms, shutdown`, `Never got a sample! Please check ADC`, `ina22x: <n> timeout!`,
  `Loop latency high (…), shutdown!`. After a panic the device stores a coredump, which you can retrieve with the
  `coredump` command.
- When doing bisect to find a bad commit, work on a shadow repo: create a sub-folder '_shadow_XYZ' and copy the git
  index there and checkout


# Python Interpreter

use `.venv/bin/python3`. It already has `numpy` and `pandas`. If anything is missing, install through `pip`.