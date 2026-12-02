---
name: fugu
description: Build, flash, provision and bring up Fugu MPPT firmware on the fboost/fbuck bench converters — toolchain location, the app-flash-not-flash rule, config profiles, getting BLE on the air, and the console commands that are safe to send while diagnosing. Use whenever a task involves fugu-mppt-firmware, a fugu board (fboost, fbuck, fry, flat, flu, fmetal), the power-loop rig, `provision.py`, or a board that won't appear on BLE — from any project.
---

# Fugu firmware & bench bring-up

Repo: `/Users/fab/dev/pv/fugu-mppt-firmware` (`git@github.com:fl4p/fugu-mppt-firmware.git`).

**The repo's docs are authoritative and maintained — do not duplicate them here.** Published, generic docs
live in `website/docs/` (`reference/console.md`, `reference/services.md`, `reference/config/`,
`lab/power-loop.md`, `lab/coil-inductance.md`, `lab/automated-bench-tests.md`,
`development/agentic-programming.md`, `lab/bench-operations.md`). They carry no device names, IPs or
credentials. The lab-specific detail cut from them lives verbatim in `doc/lab/` (unpublished):
**`doc/lab/bench-operations-lab.md`** (the operational detail behind this file — "Bench Operations" below means
this file), `live-converters.md`, `coil-inductance-fry-flat.md`, `dcm-ringing-boards.md`. Plus root `CLAUDE.md`. This skill is the headline traps and sequence;
when a line here says "details: Bench Operations", the evidence and full recipes are there.

## Maintaining this skill — read before you edit it

**You are expected to update this file when you learn something operational that it got wrong or
does not cover.** A trap that cost you an hour and is not written here is a trap the next session
pays for again.

This file lives at `fugu-mppt-firmware/.claude/skills/fugu/SKILL.md` and is **version-controlled in
the firmware repo**. `~/.claude/skills/fugu` is a symlink to it, so editing it either way modifies
the repo — commit the change (that path alone; other sessions have unrelated work in flight) so it
is reviewable and revertible.

This file is loaded into every fugu session's context, so a wrong line is worse than a missing one:
it turns one session's mistake into durable, confident guidance for everybody. Six rules, not
optional.

1. **Never write a claim you did not verify.** If you inferred it, say so in the text
   ("suspected", "unconfirmed"). If you observed it, say what you observed. A guess stated flatly
   here will be believed and acted on months from now.
2. **Grep the repo's `website/docs/`, `doc/` and the GitHub issues FIRST.** Most "discoveries" here are already
   documented — reverse-current in `measure-coil`, the `enabledDefault` mechanism, `FLASH_IN_PROJECT`
   were each "found" by an agent that had not looked. If a repo doc covers it, link the doc; do not
   restate it.
3. **Operational content only.** Commands, sequences, ordering, traps, where things live. Firmware
   behaviour, electrical findings and suspected bugs belong in the repo's `website/docs/` (generic) or `doc/` (internal) or a GitHub
   issue — not here. If you think firmware has a defect, file an issue and link it from here in one
   line.
4. **Correct in place; do not append.** Fix the wrong sentence. Never add a second line that
   contradicts an existing one, and never add a changelog, "update log" or dated-findings section.
   This is a reference, not a journal — if it reads as a log it has failed.
5. **Re-read the file immediately before editing** — sessions run concurrently, your copy is stale.
6. **Stay under ~200 lines.** Past that, consolidate or move content into the repo docs. An
   unbounded skill stops being read. Deleting something proven wrong is as valuable as adding.

## Before touching hardware

Take a lock (`lock` skill) on every shared resource: **the board by name** (`flu`, `fbuck`,
`fboost`, … — all registered), plus `fugu-rig` / `scope` if a measurement is involved. Lock the
BOARD, not the port: `lock.sh acquire usbmodem1101` is REFUSED (exit 2, "not a registered
resource"), and a port name is the wrong mutex anyway because the node re-enumerates under a new
suffix (see "When the port vanishes") while the board name is stable. Still check which port is
which before flashing — `usbmodem101` and `usbmodem1101` are different boards. One reader per port
— contention kills the other process silently (`lsof /dev/cu.usbmodemXXX` first). **Bench scripts do not lock for you** — `lock.sh list` first,
and a lock held by a *live* pid that is not yours is a stop, not a formality: on 2026-09-05 an
8-hour, 56-point rig campaign ran start to finish while a peer session had held `fugu-rig` since
the previous day, and the data survived only because that peer stayed idle. Several agent sessions
work this repo concurrently; assume a
dirty tree and another session mid-edit: `git diff --cached --name-only` before every commit and
`git log origin/main..HEAD` before every push — both have swallowed/published another session's
work (details: Bench Operations). Never `pkill` a daemon you did not start, and never *start* one
either (`brew services start …` was noticed and objected to).

## Toolchain

ESP-IDF is **not on PATH** and `which idf.py` finds nothing. Enter the env with the repo wrapper (tracked; it finds
`../../esp/idf6.0.3` relative to the main checkout, so worktrees work too; `FUGU_IDF=idf5.5` selects 5.5):

```bash
. ./idf-export.sh          # IDF_TARGET: an already exported one is kept, else esp32s3
. ./idf-export.sh esp32    # classic ESP32 (`IDF_TARGET=esp32 . ./idf-export.sh` does not stick)
```

It `deactivate`s any venv — invoke repo Python tools as `.venv/bin/python3 etc/…` afterwards — and
it exports `ESPPORT` from the **first** `/dev/cu.usbmodem*` match, a coin flip with two boards
attached (this has flashed the wrong board): always pass `-p` explicitly, and `export ESPPORT=` to
the same port, since idf.py refuses a `-p` that differs from `ESPPORT` (`Option "port" ... already
defined`, 2026-10-10). Bare `esptool` can be a
broken PlatformIO shim; `python -m esptool` after sourcing always works. The vendored IDF carries a
local NimBLE patch (`etc/patches/`) that **an IDF update silently reverts** — reapply after bumps.
`idf.py not found` after sourcing means the export failed, not PATH; read its output. A Homebrew `python3`
bump leaves IDF with no env for it (`python_env/idf6.0_py3.15_env ... not found`, 2026-10-28); fix:
`IDF_PATH=~/dev/esp/idf6.0.3 python3 ~/dev/esp/idf6.0.3/tools/idf_tools.py install-python-env`. A build
dir configured under the old env then needs `idf.py fullclean`.

## Build

```bash
idf.py -B build-<tag> build
```

* **Use a separate `-B` build dir.** The shared `build/` may be in use by another session.
* **A clean `git worktree` (to build HEAD without peers' dirty edits) is not self-contained**:
  `dependencies.lock` is gitignored, and the `components/*` submodules need
  `git -c protocol.file.allow=always submodule update --init --recursive --force` (without the `-c`, `etc/fugu` fails
  "transport 'file' not allowed" and aborts the run, which left `components/Adafruit_BusIO` empty and CMake failing
  "Failed to resolve component 'Adafruit_BusIO'", 2026-11-18). With no
  lock, managed components resolve fresh and can be newer than the main tree's (`led_strip` 3.1 vs
  3.0.3, 2026-10-10). Never copy a lock into a worktree that already built: the image boot-looped
  flu in the RMT encoder, most likely app code compiled against the 3.0.3 header linked with the
  stale 3.1 library objects (inferred; a clean rebuild fixed it). Delete `managed_components/`,
  `dependencies.lock` and the build dir together.
* Build options are Kconfig (`CONFIG_FUGU_WITH_*`), **not** env vars — the build errors out if a
  legacy `WITH_*` env var is set. `WITH_NETW` and `WITH_BLE` default **on**; `MCPWM`,
  `MEASURE_COIL`, `VCONV`, `SPROFILER` default **off**. The local `sdkconfig` is **gitignored** and
  regenerable; flags appended to it **vanish on the next regeneration** — this has shipped builds
  missing BLE_TELE and silently pruned bsync (a lost `MCPWM=y` and Kconfig depends-on). Durable
  flags go in `sdkconfig.defaults` or a fragment.
* For a variant without disturbing the shared `sdkconfig`: copy it to scratch, edit, then
  `idf.py -B build-<tag> -D SDKCONFIG=/path/to/sdkconfig.<tag> build`. Multiple defaults fragments
  must be **quoted** (`-DSDKCONFIG_DEFAULTS="a;b"` — unquoted, the shell eats the second one
  silently); `idf.py set-config` does not exist; `SDKCONFIG` as an env var has no effect. That
  path is baked into the dir's `CMakeCache.txt`, so a build dir inherited from another session can
  point at a scratchpad that no longer exists (observed 2026-09-08: `build-flu` → a deleted
  `/private/tmp/claude-503/.../sdkconfig.flu`; the failure mode was not tested, the dir was
  abandoned). `grep '^SDKCONFIG:' build-<tag>/CMakeCache.txt` before reusing an inherited dir — no
  such line means it uses the repo `sdkconfig`.

**Verify features against the built binary, not the config** — the config you think you passed is a
proxy, the binary is the artifact:

```bash
strings -a build-<tag>/fugu-firmware.bin | grep -F "NUS console"        # WITH_BLE
strings -a build-<tag>/fugu-firmware.bin | grep -F "measure-coil L0:"   # WITH_MEASURE_COIL
```

On a running board the same check is one console verb: a feature's command answering
`Command not found` means it is not in the image — no runtime setting fixes that.

## Flash — use `app-flash`, never `flash`

**Identify the target first, and re-verify after every replug** — the port↔board mapping *swaps*
(four observed incidents incl. flashing a foreign S3 — Bench Operations). Cheapest check, no board
touch: `system_profiler SPUSBDataType` prints each S3's **efuse MAC as its USB Serial Number**;
map it to a board by grepping the MAC in `~/.claude/skills/lock/aliases.conf` (`lock.sh resolve
<name>` only echoes a registered name back and rejects a MAC: it identifies nothing); then console `hostname`/banner; `python -m esptool -p PORT chip_id` (resets the board) last.
esptool errors reading like link noise (`Invalid head of packet`, `Corrupt data`, ROM boot-loop)
can mean *wrong device* — check identity before blaming cables.

```bash
./flash.sh <name> -B build-<tag> -p /dev/cu.usbmodemXXX app-flash
```

`flash.sh` just sets `FUGU_DEVICE=<name>` so the archived ELF is keyed by board (else the unstable
port basename — a later coredump decode by `--device` misses). **A bare `./flash.sh <name>` with no
idf.py args runs a full `idf.py build flash`** — always append `app-flash`.

`idf.py flash` also writes the littlefs config partition, and for esp32s3 the CMake default source
is `config/lab/dry_mock` with `FLASH_IN_PROJECT` — a profile with `adc=fake`,
`pwm_deadtime_ns=0`, and PWM pins that do not match a real board. On a live power stage that is a
hazard, and it lands before you can provision.
See **[issue #61](https://github.com/fl4p/fugu-mppt-firmware/issues/61)**. `app-flash` writes only
the app partition and leaves littlefs and NVS alone.

Check the partition table matches **before every flash to a port not just verified** — `bootinfo`
reports e.g. `ota_0 @0x010000 (1828KB)` against the build's `Smallest app partition is 0x1c9000`
(= 1828 KB). esptool does *not* check: it wrote the 1.7 MB fugu app over a foreign S3's 1448 KB
app partition and 216 KB of its data, reporting `Hash of data verified. Done`.
Old images don't have `bootinfo` (they answer `unknown or unexpected command`). Read the table with
`python -m esptool -p PORT read-flash 0x8000 0xc00 pt.bin` and
`$IDF_PATH/components/partition_table/gen_esp32part.py pt.bin`. If it is an older layout (one seen
2026-10-28: 1700K slots, littlefs at 0x36b000, no coredump), app-flash would leave the board on that
table. To migrate it without `dry_mock`, back up the old littlefs and NVS with `read-flash`. Then
`write-flash` bootloader, partition table, `ota_data_initial.bin` and the app from the build dir.
Next, `erase-region 0x3b9000 0x20000` (the new littlefs), run `provision.py <profile>`, and archive
the ELF yourself (`etc/idf-devtools/elf_archive.py archive <name> --method serial --build-dir build-<tag>`),
because raw esptool doesn't archive it. Ask the user which profile to use.

### When esptool can't reset the board

`Failed to connect to ESP32-S3: No serial data received` — and a failed attempt can leave the board
responding to **neither** the app nor the bootloader (silent console, `chip_id` also fails). It is
not bricked; nothing was written. Recover by:

1. retrying — a second `python -m esptool --chip esp32s3 -p PORT chip_id` often just connects; or
2. manual download mode: hold **BOOT**, tap **EN/RESET**, release BOOT; or
3. PID **0x4003** "Fugu MPPT" is a fugu board running a `CONFIG_FUGU_WITH_USB_MSC` image (CDC
   console + `FUGU_CONF` drive): esptool's reset on that port works, but the board comes back as
   0x1001 under a NEW port name, so the first run ends in a serial error and you flash again on the
   new port (`website/docs/guide/usb-drive.md`, verified on flu 2026-10-10);
4. if `system_profiler SPUSBDataType` shows PID **0x4001** (native TinyUSB CDC, e.g. a foreign
   S3 running MicroPython) rather than 0x1001 (USB-Serial-JTAG), DTR/RTS reset cannot work at all:
   send `import machine; machine.bootloader()` to its REPL — it re-enumerates as 0x1001 in ROM
   download mode; then use `--before no_reset` (2026-09-19). Erase the whole chip: its partition
   table is foreign.

The inverse also happens: a board stuck **in** download mode (replugged with BOOT held, or a
hand-rolled DTR/RTS reset holding IO0 — never do that) — esptool works perfectly while the app
never runs, reading as a firmware hang. Recover: plain replug *without* touching BOOT; probe with
`--before no_reset chip_id`, kick to the app with `--before no_reset run`. And a **dead USB serial
≠ dead board**: one answered instantly over BLE — switch transport (Bench Operations).

Some boards set `pwm_sync_pin=44` (= U0RXD) for the wired-sync follower, with `board.conf` noting
"serial-RX console dead on this board" — suspected but unconfirmed as the reason auto-reset is
flaky. Console still works over USB-CDC regardless.

### When the port vanishes

On macOS the S3's USB-JTAG serial node can disappear and re-enumerate with a **different suffix**
within seconds of plugging in (`usbmodem11301` → `usbmodem1101`), so a glob-based `ESPPORT`
autodetect errors "no matches found" or goes stale mid-session. Wait 2–3 s and re-run
`ls /dev/cu.usbmodem*`; if `system_profiler SPUSBDataType` shows the Espressif device but no node
exists yet, `ioreg -l -r -c AppleUSBACMData` → `IOCalloutDevice` is the `/dev/cu.*` path.
(zsh aborts the *whole* command on any unmatched glob — quote patterns, split per-glob;
`2>/dev/null` doesn't help.)

## OTA

**`esp-ota-ble` is NOT pinned: fugu builds whatever is in the sibling working tree.**
`CMakeLists.txt:77` resolves it to `../esp-ota-ble` (and hard-errors if absent), so every commit
below names a state of a tree that OTHER projects edit — node-prototype/farming share it, and
uncommitted work there is in your next build. `git -C ../esp-ota-ble log -1 && git status -s` before
trusting an OTA timing or attributing a change to a fugu commit.

`etc/ota.py` (Wi-Fi; flags in `CLAUDE.md`) refuses non-interactively: dirty images, `WITH_NETW=n`,
`WITH_VCONV=y` — commit or `git stash push -- <paths>` first. Over BLE:
`.venv/bin/python3 etc/ota_ble.py build-<tag>/fugu-firmware.bin -n <name> -y` — **pass the image
positionally**, the default is the shared `build/` that another session may have rebuilt under you —
**detached** (1.76 MB in 64-73 s over direct macOS BLE, measured five times 2026-09-06/09-08) and
**one at a time per radio**. **`--xform delta` cuts that to ~36 s** and is worth using for any
repeat push: it sends a ~4-6 % patch against the image the device is already running (esp-ota-ble
`3f3349b`, measured on flu 2026-09-08 — **wall 62 s -> 21 s** with the host-side scan fix below;
`--xform tamp` sends a 69 % compressed image, ~35 s). Needs `detools` and `tamp` in `.venv` and a byte-exact copy
of the running image: pushes are cached under `~/.cache/esp-ota-ble/images/`, and for the first
delta to a board pass `--base-dir build-<tag>`. `--xform auto` (the default) falls back to raw
when any of that is missing; naming `delta` or `tamp` explicitly does NOT fall back. Ask the
device what it can do with `ota-ble info` (answers `OTAB INFO`/`BASE`/`XFORM`). Delta time is
dominated by the on-device apply, not the patch, so a bigger patch costs almost nothing extra.
Since `76eac0b`/`e2faea2` the host scans with a callback and stops on the first exact-name hit (the
board is seen in 0.3-0.9 s; `discover()` used to burn a flat 15 s every push), so **a raw push is
~42 s and a delta ~19.5 s**. That removed the accidental spacing that used to carry back-to-back
pushes past the 20 s PENDING_VERIFY gate — the tool now retries on
`ESP_ERR_OTA_ROLLBACK_INVALID_STATE` until the window passes, so a fast repeat push costs up to
~20 s extra rather than failing. A delta push is now within ~5 s of a hard floor: erase (6.2 s) and
write (8.5 s) are both flash ops on ONE die, so they serialise and no amount of overlap removes
them, and writing less is not an option because 403 of 433 4 KB sectors differ between two real
builds. Do not expect further BLE-OTA speedups without changing what gets written to flash. A multi-minute push means 20-byte writes, not a slow link: bleak's
BlueZ backend reports MTU 23 until asked, and the same image took 6m33s from farmgw that way vs
1m11s once fixed (esp-ota-ble `040eb62` + `f9f25c08`, 2026-09-08) — that is also the likely
explanation for the unattributed ~9 min seen on 2026-08-19. **farmgw is a second radio** for a
board out of the Mac's range, needing a one-off bond (`bluetoothctl --agent NoInputNoOutput --
pair <mac>`; its default agent fails to register) — 58-73 s, with bleak or with `bluek` as a
drop-in; 6 interleaved runs 2026-09-08 could NOT separate the two stacks (means 61.5 vs 65.1 s
against a 7-15 s within-stack spread), so do not read a stack choice into one fast run. Most of a
push is the host idling on OTAB credits while the device writes flash (46.8 s of 77.8 s in gaps
>5 ms), which is why the host stack barely matters and the chunk size dominates. **Leave >=20 s
between back-to-back pushes**: since `3a0aeba1` the running image is PENDING_VERIFY until
lfMarkOtaValid() confirms it at 20 s uptime, and `esp_ota_begin` refuses until then
(`OTAB FAIL esp_ota_begin ESP_ERR_OTA_ROLLBACK_INVALID_STATE`). The version string is git-describe, so an uncommitted rebuild keeps the old string and
the tool *skips* with a success-looking `☑️ skip:` — pass `-f` when the tree changed without a
commit; a real push prints hundreds of progress lines. A failed/killed push leaves the device
armed: `ota-ble abort` (the verb — docs say `otab`), retry. Post-OTA/`restart` the board is silent
~10–15 s; scan misses and READY timeouts there are retryable. `ota_ble.py` archives the ELF
itself after the new slot verifies (device = BLE name minus `fugu-`, ELF from the image's own
build dir); a `☑️ skip:` archives nothing. **An old receiver is refused**: a board whose
`ota-ble info` answers no `run`/`base` (fboost on `fry-brk1-179`, 2026-10-09: `{'refused': True}`)
fails direct pushes with `image or running receiver identity is unverified`, `--xform raw`
included; that push needed a scratch copy of `ota_ble.py` with the check skipped, and then the
version is yours to verify (`uptime`). **Crossing `48804755` (forced-PWM bring-up gate) on a
board that boots into manual duty with no load is an OV event**: fboost (`target_duty_cycle
0.6138`, unloaded) came up in diode emulation, pumped its output to 85 V and tripped Vout-OV
(2026-10-09); the old image held 26 V in forced PWM. fboost now carries `fpwm_gate=0` and boots
to 25.9 V again; set it (and bring Vout down to ~Vin before a `restart` or OTA reboot, since forced PWM from
duty 0 dumps a charged output into the input) or load the output before such an OTA. **`psu`/`vset`
pinned at `pwm=1`, Vout = Vin − diode** is the Vin floor, not the regulator: `limits.conf::vin_min`
above the source voltage holds the duty down in every mode except manual (fboost had 26 on a
10 V Korad; now 9). **On macOS the transport defaults to `native`**
(`--ble-backend auto`): Bleak's `canSendWriteWithoutResponse` polling stuck false on a live link
and killed 7/7 pushes to fmetal at 0.5–37 % (`CoreBluetooth remained unwritable`, 2026-09-29) while
the device kept re-granting credit; native pushed the same image first try. `--ble-backend bleak`
forces the old path.
`website/docs/guide/updating/ota-ble.md` + Bench Ops.

## Provision a config profile

```bash
. ./idf-export.sh   # else: FileNotFoundError 'parttool.py'
ESPPORT=/dev/cu.usbmodemXXX ./provision.py config/lab/<profile>
```

Builds a littlefs image from the profile dir and writes it via `parttool.py` (so it needs bootloader
entry too — same recovery as above). Profiles live in `config/`: `lab/buck_bench`,
`lab/buck_bench_open_output`, `lab/boost_bench`, `fmetal` (Fugu2 buck), `lab/fmetal_boost`, `lab/dry_mock`, …

`sensor.conf`/`limits.conf` keys are side-named (`hv_v_ch`, `lv_i_factor`, `hv_max`, `lv_i_max`), mapped to roles by
`converter.conf` `topo`. Firmware from the sensor-hv-lv change on no longer reads the old role keys: a leftover one
fails sensor/limits setup at boot. **Before OTA-ing a live board to that firmware, migrate its configs**:
`get-config converter.conf`, `get-config sensor.conf`, `get-config limits.conf` into a log, then
`python3 etc/migrate_side_keys.py live board.log` prints the `set-config`/`del-config` lines to run over BLE/telnet
(`--rollback` prints the inverse; `--topo` if converter.conf was not captured). OTA right after: the old firmware
reboots into no sensors on migrated configs. Offline conf dirs: `etc/migrate_side_keys.py dir <dir>`. A board that
already fails at boot with `... is no longer read; with topo=... use ...` needs the same migration.
`board.conf` `panel_en`/`panel_sd` are now `bflow_en`/`bflow_sd`: an old key without its new one fails setup
(`board.conf: panel_sd was renamed to bflow_sd`). Add `get-config board.conf` to the capture; `live` then prints
step 1 (`set-config board.conf bflow_sd ...`, before the OTA) and step 2 (`del-config board.conf panel_sd`, after it).
The INA226 keys (`ina22x_resistor`, `ina22x_conv_time_us`, `ina22x_ov`, board.conf -> sensor.conf) work the same way:
step 1 only adds the sensor.conf copies, step 2 deletes the board.conf ones once the new image is VALID (firmware before
68a57911 reads them only from board.conf).

Symptoms of **no config partition**: `ls /` fails, `ntc=-273℃`. (`0sps` is *not* a reliable
symptom: a status-line bug — fixed in `6b83991` — produced it from any scripted console session,
and NaN/`0sps` is normal for ~15 s after boot while the sampler calibrates; re-read before calling
an ADC dead.) The conf path is `/littlefs/conf/`, not `/conf/`.

The deployed config **drifts from `config/` in the repo** — `get-config` is ground truth for what
a board runs. That includes `config/dl/<host>/`: those are untracked local dumps with no git
history, so their age is a file mtime and nothing else. The fry/flat ones are from 2026-05-22 and
still carry `coil.conf::rect_offset`, a key the firmware stopped reading on 2026-06-08 (`e6762ce`) —
reading a live-converter setting out of them produces a confident, wrong answer. Read back every `set-config` in the same invocation (a stray `~` framing corruption
has silently dropped writes); `set-config k ""` stores the quotes literally; wifi keys apply only
after `restart`. Read a whole live partition back with `etc/dump_littlefs.py` — it **reboots the
board**. Details: Bench Operations.

`wifi.conf` is gitignored repo-wide (it holds the lab PSK), so **no profile in a fresh clone has
one** and a board provisioned from it comes up with no credentials — set them with
`wifi-add <ssid>:<psk>` over serial/BLE, creds are in the global `~/.claude/CLAUDE.md`, not the repo.
Keys: `website/docs/reference/config/<file>.md`. For the same reason, don't assert on `wifi.conf` in a host test.

`open_output` vs plain `buck_bench` is a real distinction: with the output open Vout floats
toward Vin, so the battery profile's `vout_max=29` trips OV above ~30 V Vin. Only use `open_output`
for genuinely open-output sweeps.

## Get BLE on the air

Three independent things must all be true; each has bitten separately.

1. **`WITH_BLE` in the image.** `svc` won't even list `ble` otherwise, `help` shows no `wifi`/`ble`
   commands, and `tasks` shows no NimBLE host — a `WITH_NETW=0/WITH_BLE=0` build has ~8 tasks
   (`loopRt`, `loopTask`, IDLEs, `Tmr Svc`, `ipc0/1`, `esp_timer`). No runtime setting can fix
   this; it needs a rebuild.
2. **Hostname.** The advertised name is `fugu-` + hostname. Set it: `hostname <name>` → advertises
   `fugu-<name>`. Unset, it defaults to a MAC-derived `fugu-esp32s3-<digits>`.
   **The read-back is cached** — `hostname` still prints the *old* value until reboot, which looks
   like the write failed. It didn't; `restart` and re-check.
3. **The service must be enabled.** It can ship `ENABLED=no`, in which case it never starts at boot
   and the board is silent despite BLE being compiled in:

   ```
   svc                  # NAME/STATE/ENABLED table
   svc on ble           # enables + starts, and persists
   ```

Then **confirm over the air**, not from the log — a `bleak` `BleakScanner.discover()` scan,
matching by **name**: with BLE_ADV telemetry the adv payload has no room for the NUS UUID, so a
UUID-filtered scanner shows nothing while the board is fine. **Scan for 30 s before concluding
anything**: a 15 s `discover()` missed `fugu-flu` outright while a 30 s one found it at RSSI −69,
same room, board fine (2026-09-03) — and it arrives with `adv.local_name` **None** (the name comes
from CoreBluetooth's cache), so a scan that filters on the adv payload's name drops it too. A board
**absent from scans entirely**
is *unpowered* or *held*, not dead — and **the count tells you which**: the rig converters take
their power from the bench PSU, so a Korad at 0 V puts them ALL off air at once, where a held link
only ever hides ONE. Check the supply before you hunt a holder (2026-08-17: "no fugu/NUS devices
advertising at all" was both boards unpowered, and the rpi's `bluetoothctl` was a red herring).
**The converse does NOT hold: a scan HIT does not prove the board is powered.** CoreBluetooth
serves cached peripherals, so an unpowered board still shows up with a plausible RSSI while every
connect fails — measured 2026-09-04, `fugu-flu` "advertising now … rssi -62" through five failed
attempts with `CBError Code=14 "Peer removed pairing information"`, then connecting first try once
the Korad came on (`bootinfo`: `reset reason: POWERON, uptime: 39 s`). Code 14 at CONNECT is the
board being off, not the stale-bond case below; check the supply before reaching for `blueutil`.
Otherwise it is held: `NIMBLE_MAX_CONNECTIONS=1`, and a connected board stops advertising
(or advertises non-connectably) — culprits are another agent's console or the rpi bridge, and the
link lives in bluetoothd (killing the client doesn't free it): `bluetoothctl disconnect <mac>` on
the holder, or `svc rs ble` on the device, restores it. But a peer's holder process being ALIVE is
not proof the links are held — measured 2026-09-06: `bench_session.py --serve` had been up 38 min
advertising that it "holds the links", yet a 30 s scan saw both boards and a console connected
first try. **The mechanism is unidentified**; it is NOT `--idle-park`, which parks the CONVERTERS
(`bench_session.py:618`), nor `--max-hold-minutes`, which caps one requested hold rather than the
daemon's life. So SCAN AND TRY before concluding a peer blocks you, and never kill their daemon on
the strength of `ps`. **A setpoint that will not
HOLD is a contention symptom, and the echo is the cheap test**: `received serial command:` is
printed for every writer (Bench Operations: it never says *which* transport), so a peer's writes
appear in your own console output. 2026-09-06, `dc 2499` on fboost was followed within seconds by
`dc 1` and `vset 72` — a peer serve's `--idle-park` and its `--v-max 72` — and the collapse was
written up twice as a firmware no-load shutdown before anyone read the echo. A WiFi scan-loop against a
missing AP also starves BLE (`wifi off` fixed it). And don't trust the *first* scan after a rename — CoreBluetooth
caches `d.name` across scans; re-scan before concluding the rename failed.

The bench tooling's `--buck-name` defaults to `fugu-fbuck` and `--boost-name` to `fugu-fboost`, so
match those unless you also update the invocation.

A **bonded** Mac failing at subscribe with ATT code 3 ("Writing is not permitted") after a firmware
change that altered the GATT layout is a stale macOS GATT cache, not a firmware bug. The cache is
keyed by BLE address, so renaming doesn't help; the fix is toggling Bluetooth —
`blueutil -p 0 && blueutil -p 1` (`website/docs/guide/updating/ota-ble.md`) — noting `blueutil` is **not installed**
by default on this Mac, and unpairing otherwise needs the GUI (ask the user).

An **unbonded** host is the opposite case, ATT code 5/15 `Insufficient Authentication` on the first
console write — it scans and connects fine, then every write fails. `ble_security` defaults to
`justworks` (encrypted link) and the `buck_bench*` profiles ship no `ble.conf`, so a freshly
provisioned board refuses writes from a Mac it has never paired with. Pair it, or drop the link
encryption: `set-config ble.conf ble_security none` + **`restart`** — `svc rs`/`off`/`on ble` do
NOT re-apply `ble.conf` (props are set once at stack init and the wrapper is not reinit-safe,
`console_ble.cpp`). ATT code 17 "Insufficient Resources" is a third case: NimBLE mbuf starvation
from rapid reconnect cycles — `restart` the board, space out connects. Values and defaults are in
`doc/dev-notes/ble-dev.md`; symptom→cause table in Bench Operations.

## Console

The client (`website/docs/development/agentic-programming.md` has the design; traps in Bench Operations):

```bash
timeout 30 .venv/bin/python3 etc/fugu_console.py -p PORT -c "status" -c "svc" | grep -a -v '^V='
timeout 90 .venv/bin/python3 etc/fugu_console.py --ble --name fugu-flu -c "status"   # BLE form
```

**The BLE name is a `--name` VALUE, not positional.** `--ble fugu-flu` exits 2 with
`unrecognized arguments: fugu-flu` — measured 2026-08-17; `website/docs/guide/telemetry/bthome.md:169` still
shows that broken form. Allow ~90 s: the scan alone costs 10-20 s, so a 30 s timeout kills it.

Not executable — always via `.venv/bin/python3`; always `timeout`-wrapped (it doesn't exit);
`grep -a` (stream has binary bytes). **`^V=` above IS the status line** — drop it to read command
replies, KEEP it (`grep -a '^V='`) to read rig state, which lives nowhere else: `V=Vin/Vout`,
`I=Iin/Iout`, W, both temps, `sps`, `CCM|DCM(H|L|Lm)=` counts, `st=` mode, `lag`, `N`. `status`
alone reports limits and averages, not the operating point. **Take the status line with `tail -1`,
never `head -1`**: a session opens by replaying the board's log ring, so the FIRST matching line is
HISTORY and can predate a reboot. Measured 2026-09-06: a `head -1` read returned
`V= nan/nan … −273℃ … 0sps … DCM(H|L|Lm)= 8|330|330 … N=0` — a previous boot's operating point —
while the live board was at `N=884307` with 1957 s uptime. **The staleness tell is `N` against
uptime**: `N` counts samples since boot (~451 sps), so a small `N` beside a large uptime is a
replayed line. **`tail -1` alone is still not enough.** The last `V=` line can be TRUNCATED
(the capture cut mid-line), so match a fully well-formed pattern and take the last COMPLETE
match — and pull the line and any field off it with ONE expression: two selectors (a
`startswith('V=')` scan for the line, a separate regex for `st=`) can land on DIFFERENT lines
and pair a mode with another line's numbers, with nothing marking the mismatch. A complete,
live-looking line can also still be UNEVALUABLE: `N=0`, `-273℃`, `nan`, `0sps` or a
`st=<mode>,0` (converter not enabled) each say the line describes a board that is not running —
refuse it and retake, never average it in. **None of those tells catches a frozen TEMPERATURE**:
on images before `e246ea8` the two `℃` fields stop updating while `N`, `sps` and every voltage on
the same line stay live, because polling the console faster than 3 s (24 s at `dc 0`) postponed the
only code that refreshes them — [issue #65](https://github.com/fl4p/fugu-mppt-firmware/issues/65),
which silently corrupted three of leg T's measurements. Do not use T1/T2 off a polled status line
as a thermal gate on an un-reflashed board; the fixed image prints `--` instead. The same trap eats section headers: a pattern like
`"pwm-freq "` also matches
`=== pwm-freq ===`, so with `head -N` the header fills a slot the real reply needed. Batched replies interleave with log
output and can
**fabricate** errors (`Command not found` next to the correct reply) — re-send singly before
trusting an `ERR:`, or quiet the board first (`log <tag> error`). A read batched right after a
state-change shows the **pre-change** state — sleep 3–10 s between; ~12 s after `restart`. **`sleep` is capped at
0..60 s and an over-range argument is REFUSED WITH A WARNING, not an error** — `sleep 300`
logs `W main: sleep: 300.00 out of range (0..60)` and sleeps zero, while the reply looks
perfectly healthy; chain `sleep 60` to wait longer, and grep the transcript for
`sleep:.*out of range` rather than trusting the absence of `ERR` (measured 2026-09-05: a 300 s
settle silently became no settle and invalidated a whole sweep). **Anchor that grep on `sleep:`** —
a bare `out of range` also matches fboost's routine `main: dc: out of range [0,4071]`, which fires
22–26× per fade as the ramp saturates against pwmMax (the bound varies with the live limit, e.g.
`[0,3758]`, `[0,1788]`), so an unanchored guard trips on every run. Async
events (trip reasons) only reach a connection open when they fire: trigger + device-side `sleep` +
read in ONE `--stdin` script. `bf`/`dc`/`sync` are silently no-ops outside manual mode — verify in
the status line, absence of `ERR` proves nothing.

**While diagnosing, send only read-only commands.** Safe: `bootinfo`, `tasks`, `uptime`, `status`,
`svc`, `hostname` (no arg), `ls`, `cat`, `get-config`, `rt-stats`, `mem`, `heap`, `ip`,
`pwm-dump` and `pwm-freq`/`fsw` (no arg — realized fsw and `period_ticks`, the only honest source:
the requested `pwm_freq` is rounded to whole ticks and `actual_freq` truncates). **Older images
lack `pwm-freq` entirely** and their `pwm-dump` then prints the REQUESTED frequency, not the
realized one — fboost answers `Command not found` and reports a flat `freq=39000` where flu, same
nominal 39 kHz, reports `freq=38995.86 nominal=39000 period_ticks=4103` (2026-09-06). The tell is
the fields: no `period_ticks`/`nominal=` means the `freq=` is nominal and must be measured, not
read. `dt`/`deadtime`
(no args — the only readout of the live split dead time; `board.conf` can disagree), `wsync`,
`scan-i2c`. `peek` is safe on RAM/DROM
but now also reaches peripheral MMIO, where a clock-gated register is expected to fault the bus
(unconfirmed) and FIFO/`*_INT_ST`/capture registers are read-destructive — check
`SYSTEM_PERIP_CLK_EN0` (`peek 0x600C0018`) before peeking a peripheral: on an MCPWM-build
board LEDC (bit 11) reads 0, PWM0 (bit 17) reads 1 (flu, 2026-08-19).

Ask first before: `bf`/`panel`, `dc`, `sweep`, `mppt`, `sync`, `psu`, `vset`/`iset`/`ovset`,
`pwm-freq <hz>` (with an argument — it retunes the live gate timing), `measure-coil`, `restart`,
`ota`/`ota-ble`, `short-ls`, `adc-restart`, `adc-reset`. **`restart` is
not a way to stop the converter**: `dc` is RAM-only, and a non-zero `tracker.conf::target_duty_cycle`
(`website/docs/reference/config/<file>.md`) re-enters manual PWM at that duty within ~1 s of boot — flu came back
switching at D=0.37 after a `dc 0` (2026-09-03). Read the duty back after every restart, and
after every `dc`: **`pwm-dump`'s `hs_off` is the commanded count verbatim** (confirmed on four
scripted steps, flu 2026-09-04) and is the only confirmation a `dc` landed. The argument is in
**`pwmMax` counts, not a fraction** (`tracker.conf::target_duty_cycle` is the fraction), and
`pwmMax` moves with `pwm-freq` — 4089 at 39 kHz — so a duty count means nothing without the
realized frequency beside it. A bare `bf` or
`dc` takes an argument-less default that changes converter state — this has altered someone's live
test before. Flashing firmware is pre-authorised on bench units; toggling converter state is not
the same thing. **`iset` is RAM-only**: it moves `Iout_lim` (`Ibat_lim` before the rename) *and* `Iout_max` together, and a power
cycle silently reverts both (observed 2026-08-16 — 22 A back to 20 A), so a limit raised for a test
is gone after the next power-up with nothing in the status line saying it changed.

## Coil inductance

`doc/lab/coil-inductance-fry-flat.md` already carries **measured** values from full duty sweeps
(~550 DCM points each): **fry ≈ 79.8 µH** (IQR 16 %), **flat ≈ 50.9 µH** (IQR 11 %). The doc states
the 1.57× difference is two different inductors, not measurement error, cross-checked against a
battery shunt. Check there before measuring anything.

Note `coil.conf::L0=40e-6` in both `buck_bench*` profiles matches **neither** board and is
stale. A wrong `L0` also **stops the board booting** at low `pwm_freq`: `src/converter/buck.h` asserts
`pwm_freq * L0 * 0.95` in (1, 20) during init, so 40e-6 refuses below ~26.3 kHz and 80e-6 below
~13.2 kHz. A board silent after a `pwm_freq` change is this, not a bad flash — read `coil.conf`.

`measure-coil l0|ls [steps|hs] [dwell_ms] [apply]` is an **active duty sweep**, not a passive probe:
it needs `Vin > Vout + 1`, keeps only DCM points, stops on CCM entry / `Iout > min(2 A, Iout_max)` /
protection trip. `apply` writes `coil.conf::L0` — it reports an IQR but does not gate on it, so a
wide-spread result can be persisted. Read the IQR before trusting an applied value.

## Power-loop rig

fboost supplies fbuck's input; the rig recirculates. `website/docs/lab/power-loop.md` and
`dcdc-tools/verifications/vin-sweep/BRIEF-power-loop-rig.md` are the references. Four standing traps:

* **Low duty is the dangerous end.** Below fboost's count, fbuck boosts back into it and the
  reverse-current protection trips. The trip is protection working, not a fault.
* **`--sync forced` or it silently runs DCM**, which `loss.py` assumes away. It's read back from
  firmware and the point is refused on mismatch.
* **fboost must be LOCKED at `dc 2499`** — every pwr-metering ladder was calibrated there and
  preflight refuses otherwise. Set it if it is off (standing operator instruction, 2026-08-14).
  The firmware comes up at 2499 **by itself**, so a `dc 0` reading straight after a shutdown can be
  stale: observed 2026-08-14, preflight refused on "dc 0" and a direct read a minute later showed
  2499 with fresh telemetry. Re-read before concluding the boost is down.
* **Shutdown order: fboost duty DOWN FIRST, then fbuck to zero.** Reversing it unloads a pumping
  fboost into its reverse-current trip. Loaded pwr-metering runs deliberately **end energised** at
  the lowest ladder rung (parking to zero would collapse the loop), so shutdown is a separate
  operator step and the runner says so on every exit.

For bench measurement conventions (ground springs not clips, `--probes`/`--dut`, restarting the
bench daemon after editing `bench/*.py`), see that brief's trap list — it applies to anything run
on this rig.
