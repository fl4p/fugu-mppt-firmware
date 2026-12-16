*this document is an LLM generated placeholder*

# bench139c: silent hang after "OTA Succeed, Rebooting" (2026-12-15)

Status: mechanism confirmed by Codex review (2026-12-15, findings below); not reproduced on purpose.

## Symptom

claude-pmini (fugu channel, 2026-12-15 12:17Z): 3 of 6 OTAs to bench139c that day went silent after
`OTA Succeed, Rebooting` (no serial, BLE or MQTT for >10 min). One `esptool --before no-reset` probe connected,
so the chip was in ROM download mode. An esptool hard reset recovered it. One boot after a recovery reported
reset reason TASK_WDT.

## Claimed mechanism

1. bench139c's bootloader is `Dec 11 2026 12:38:18, len 22624, sha 7ef8da83` (every `bootinfo` that day).
   It is a bootguard build. Its action is assumed to be ACTION_DOWNLOAD, limit 3: that is what the A2 app
   build's sidecar records (`/tmp/heaplow/A2/config/sdkconfig.json`: `BOOTGUARD_ACTION_DOWNLOAD`,
   `BOOTGUARD_MAX_CRASHES 3`, `BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE 8`). The bootloader binary's own config was
   not read.
2. It uses the 8-byte bootguard record. From 6cc161b4 (version count 1755) on, the app uses 16 bytes
   (`CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE=0x10`), which moves `rtc_retain_mem_t`.
   - Evidence: A2 (`fry-brk1-1676-g4a5ce59c-dirty`, 8 bytes) prints `bootguard: on crashes=… trips=…`.
     `fry-brk1-1776-g0c0a9304` (16 bytes) prints `bootguard: no record (stock bootloader?)` under the same bootloader
     (havan `pv/fugu_console.log`, 12:15Z–13:07Z).
3. With mismatched layouts the app's `rec_valid()` is false (esp-bootguard `components/bootguard/bootguard.c:20`). So:
   - its constructor never clears `loading` (`bootguard.c:49`), which the bootloader sets on every hand-over
     (`bootguard_boot.c:243`);
   - `bootguard_mark_healthy()` (called from `src/sys/boot_confirm.cpp:87`) never clears `crashes`.
4. `esp_restart()` writes no reset hint (IDF 6.0.3: `esp_reset_reason_set_hint` is only called from the panic
   path `panic.c:437-445` and `task_wdt.c:380`, and the app clears the hint at boot, `reset_reason.c:61-67`).
   So a software restart arrives as `rom=0x0c hint=0`. With `loading` still set, `is_crash()` counts it
   (`bootguard_boot.c:111-113`).
5. Every software restart of a 16-byte app on this bootloader therefore counts, and nothing clears the count
   except a power-on or USB reset (`bootguard_boot.c:90-95`). The third trips the guard, and ACTION_DOWNLOAD
   parks the chip in ROM download mode (`bootguard_boot.c:171-180`), which is the silent state after
   `Rebooting`.

Evidence for 4–5: the A2 boot at 12:15:26Z, the first boot after `fry-brk1-1782-g23489d86` (16 bytes) OTA'd
it, reads `crashes=2/3 trips=3 rom=0x0c hint=0`. `trips=3` matches three hangs. After A2 confirmed itself,
`crashes=0/3` (12:15:43Z), which is consistent with `mark_healthy` working when the layouts match.

## Not explained

- The TASK_WDT boot after one recovery: independent of the above, cause unknown.
- Whether every one of the 3 hangs followed exactly 3 counted restarts: the per-boot counts of the 16-byte
  apps cannot be read (no record), and the serial log of the hangs was not captured.

## Fleet relevance

fry and flat run bootloader f5b7dc66 (16 bytes, ACTION_COUNT) with 16-byte apps since 2026-12-14. A mismatch
there would arise only from running an 8-byte app (pre-1755, e.g. a rollback target). With ACTION_COUNT the
guard then only counts and boots the app; the 8-byte overlap risk documented in
`website/docs/development/bootguard.md` still applies.

## Consequences for bench work

- On bench139c (Dec 11 bootloader), a 16-byte app gets at most 2 software restarts (`restart`, OTA reboot,
  conf changes that restart) before a USB reset from havan, or the 3rd parks the chip.
- The planned unified-`ota.py` bench test (app OTA over mqtt, ip, serial, then `--bootloader`) must reset over
  USB between steps, or push the 16-byte bootloader right after the first 16-byte app.

## Codex review (2026-12-15)

Survived:
- The Dec 11 bootloader is 8-byte, ACTION_DOWNLOAD, limit 3, read from the binary itself: retained-struct
  literal 0x600fffe8 (16-byte build: 0x600fffe0), struct clear 24 vs 32 bytes, threshold branch `bgeui a8, 3`,
  FORCE_DOWNLOAD_BOOT set, RTC WDT disabled before the ROM reset. The image SHA matches 7ef8da83.
- The OTA reboot path (`doOta` → `systemRestart` → `ESP.restart` → `esp_restart`) writes no hint.
- No app-side write invalidates the old bootloader's CRC in the 16-byte-app direction (no timer overlap).
- The counters fit three trips that day: `trips=0` at 09:33Z, 1 at 10:33Z, 3 at 12:15Z.
- fry/flat (ACTION_COUNT) cannot park through this path; the live fleet bootloaders were not read back.

Corrections:
1. The heap-diagnostic images (1776-g333dde3c, 1776-g4558e3bd, 1781, 1782) were built **without the bootguard
   app component**: the build worktree was under /tmp, and `CMakeLists.txt` finds esp-bootguard only at
   `../../esp/esp-bootguard` relative to the tree, else silently builds the stock app side. Those images print no
   `bootguard:` line at all. A matching bootloader would not have saved them: every app must link the component.
2. Only one of the three gaps exceeded 10 min (10:16:59Z 12.5 min, 10:56:32Z 4.4 min, 12:11:47Z 2.6 min), and
   only one ROM-download observation was made. The probe time in the channel report does not match the log.
3. "At most 2 restarts" assumes a count of 0. Panics and watchdog resets count too (a PANIC at 10:55Z and a
   TASK_WDT at 12:14Z were in the sequence). Use a USB reset before each OTA test while this bootloader is
   installed.
4. The reverse mismatch (8-byte app, 16-byte bootloader) is worse than "8-byte overlap": the old app's RTC timer
   struct (0x600fffd0-0x600fffe7) overlaps the bootloader's CRC-covered fields, so its checksum write can
   invalidate the record and reset crash and trip counts, `loading` and `wdt_pc1`. With ACTION_COUNT it still
   cannot park the converter; it loses diagnostics.

Cause of the TASK_WDT and PANIC resets: still unknown.

## PANIC and TASK_WDT resets (analysis 2026-12-16)

Times are UTC (havan `pv/fugu_console.log.1`, havan clock WET = UTC; elf-archive rows are +01:00). Sources: that log,
the OTA tool logs in `/tmp/heaplow/` (`ota.log`, `ota-restore.log`), the archived ELFs (`elf-archive/blobs/`), the
coredump pulled at 11:02Z (`/tmp/heaplow/cd/coredump.bin`), the esptool calls and outputs of session fbe88825
(claude-pmini) in its transcript, and QEMU runs listed below. bench139c was not touched for this analysis (lock
held by another session; no command sent).

### PANIC, 10:55:30Z

- **Image that crashed:** `fry-brk1-1776-g4558e3bd` (ELF sha ec38d028, image sha256 7aaff07a; `ota.log`: "image:
  fry-brk1-1776-g4558e3bd ... sha256 7aaff07ac40d4651"). It never logged a line on bench139c.
- **Sequence:** 1776-g333dde3c (ota_0, VALID) ran `ota .../fugu-firmware-7aaff07a.bin`, `OTA Succeed,
  Rebooting...` at 10:55:29.632 and `Rebooting` at 10:55:29.647. The next boot started at about 10:55:31.1 (log 10:55:39.41 minus uptime 8.3 s) on **ota_0
  1776-g333dde3c**, `reset reason: PANIC`, `prev fault: none since power-on`. ota_mqtt: "attempt 1/3: failed:
  rebooted into fry-brk1-1776-g333dde3c, not fry-brk1-1776-g4558e3bd".
- **Why 4558e3bd is the image that panicked:** the PANIC hint is written by the panic path and cleared by the
  next app's reset-reason constructor (IDF `reset_reason.c`). With rollback on, a boot back on ota_0 means ota_1
  was selected (PENDING_VERIFY) and did not confirm. The hint and rollback state alone do not prove it: a panic in
  333dde3c's restart path, followed by a failed load of ota_1 (the bootloader marks PENDING_VERIFY before it
  verifies, then falls back), would also end on ota_0 with PANIC. That needs two independent failures and does not
  fit the crash counts; the QEMU repro below shows 4558e3bd itself panics at startup. 4558e3bd lived at most
  about 1.4 s, bootloader and image load included.
- **No backtrace on the device.** The havan logger misses the first second after a USB re-enumeration (no ROM
  `rst:` banner appears in the log all day). The coredump on the board at 11:02Z is not from this panic:
  `elf_archive decode` cannot match it, its app sha is c0a441a2 = `fry-brk1-1629-gb933940d` (Dec 11 build), and
  `crashed=1797047941` is 2026-12-12 03:59Z. `prev fault: none` because `bootDiagBegin()` installs the panic
  recorder in `setup()`.
- **Cause (confirmed in QEMU, high confidence):** 4558e3bd's heap-lows hook (`src/sys/heap_diag.cpp`, called from
  `esp_heap_trace_alloc_hook` in `src/rt/rt.cpp`) calls `pcTaskGetName(nullptr)` on the first allocation that sets
  a new low. The very first `malloc` (`esp_libc_init`, `do_core_init`) runs before any task exists, so
  `pcTaskGetName` hits `configASSERT(pxTCB)` and aborts. Reproduction: the 4558e3bd tree built for QEMU
  (a scratch worktree at 4558e3bd, since removed: heaplow sdkconfig with DIO flash mode and `CONFIG_FREERTOS_FPU_IN_ISR=y` from `sdkconfig.d/qemu`, `test/fw_boot_qemu.py --no-build --config config/lab/dry_mock`) with the
  `spi_flash_cache_enabled()` gate disabled, symbolized against that build's ELF:

  ```
  assert failed: 0x403879a9
  pcTaskGetName              freertos/FreeRTOS-Kernel/tasks.c:2780
  heapLowsHook               src/sys/heap_diag.cpp:94
  esp_heap_trace_alloc_hook  src/rt/rt.cpp:250
  heap_caps_malloc ... malloc
  esp_libc_init              esp_libc/src/picolibc/picolibc_init.c:119
  do_core_init               esp_system/startup.c:142
  E esp_core_dump_flash: Core dump flash config is corrupted!  ->  Core dump write failed
  ```

  The gate had to be disabled because QEMU's cache model makes `spi_flash_cache_enabled()` false: the unmodified
  QEMU build boots and `heap lows` reports 0 records after 25 s. The Codex review confirmed this with a debugger
  on the archived 4558e3bd code (DIO-patched image, `.iram0.text`/`.flash.text` byte-identical to the archived
  ELF): at the first `malloc` both current-task pointers are NULL, both lows are `UINT32_MAX`, the D-cache enable
  register reads 0 under QEMU, and stepping past the cache branch reaches the `__assert_func` call at 0x4038879d.
  On silicon the caches (D-cache included) are enabled before libc init. On silicon the gate is true (1781 recorded 445 lows
  at 11:14Z). The archived ELF has the same code path: `pcTaskGetName` at 0x40388774 branches to `__assert_func`
  on a NULL TCB, and `heapLowsHook` calls it unconditionally. The panic before core-dump init explains why no dump
  was written and the old 1629 dump survived.
- **Corroboration:** 4558e3bd → 0abe2396 (1781) changes one firmware line, `|| xTaskGetSchedulerState() ==
  taskSCHEDULER_NOT_STARTED` in that hook, and 1781 booted on bench139c at 11:11Z. 333dde3c did not crash because
  its heap-lows hook was never linked: it defined `esp_heap_trace_alloc_hook` in both `rt.cpp` and
  `heap_diag.cpp`, both weak through the IDF header, and the linker kept `rt.cpp`'s (in ELF 9fa03bac the hook at
  0x403781c0 calls `rtAllocMine`). That is also why it printed `heap lows: 0 since reset` at 10:49Z.
- **Follow-on:** the retry at 10:56:15Z pushed the same image. Its `Rebooting` (10:56:32Z) was the 3rd counted
  reset (333dde3c's SW restart at 10:55, 4558e3bd's panic, this SW restart), so the guard parked the chip (the
  4.4 min gap above). QEMU prints `Core dump has been saved to flash.` even after the failed write; IDF prints it
  unconditionally, so that line is not evidence of a dump. The USB reset at 11:00:50Z booted ota_0 again. Each step fits the counting in the claimed
  mechanism above.
- **Fleet:** not affected. `CONFIG_FUGU_HEAP_LOWS` is bench-only (`sdkconfig.d/heaplow`, default n, not in
  `sdkconfig.d/fleet`). origin/main's `heapLowsHook` returns before the scheduler starts. The fleet's
  `CONFIG_FUGU_RT_ALLOC_COUNT` hook is safe before the scheduler: `rtAllocMine()` short-circuits on
  `s_rtAllocTask == nullptr`. No fix needed. Lesson for bench images: an alloc hook or anything else that runs from
  the first `malloc` must not touch task state, and a QEMU pass does not cover code behind
  `spi_flash_cache_enabled()`.

### TASK_WDT, boot at 12:14:17Z

- **Image that reported it:** `fry-brk1-1782-g23489d86` on ota_0 (VALID), uptime 7 s at 12:14:25Z. No 1782 code
  was running when the reset happened (below).
- **Sequence:** 1782 ran `ota .../fugu-firmware-444748ff.bin` (the A2 restore), `Rebooting` at 12:11:47.9Z, then
  silence. That restart was the 3rd counted reset since the 11:00:50 USB reset (333dde3c→1781 OTA reboot at
  11:11:36, 1781→1782 at 11:16:49, this one), so the guard tripped and parked the chip (ACTION_DOWNLOAD). pmini's
  esptool probe at 12:14:03Z (`--before no-reset --after no-reset chip-id`) connected and answered `Staying in
  bootloader.`: the chip was in ROM download mode. Whether the next call found the ROM or a still-running stub is
  not known: esptool calls `soft_reset(True)`, but the default flasher stub does not implement that reboot, and on
  2026-12-16 a second connect reused the running stub (section below). At 12:14:15.5Z (Mac clock) pmini ran
  `--before no-reset --after hard-reset chip-id` ("Hard resetting via RTS pin..."). The next boot started at about
  12:14:17.2Z and reported `reset reason: TASK_WDT`. ota_1 (A2, PENDING_VERIFY at the trip) was abandoned, and the
  same OTA succeeded at 12:15:15Z.
- **What TASK_WDT can mean here:** this build has `CONFIG_ESP_TASK_WDT_PANIC` off (the 1782 ELF inits the TWDT
  with 5000 ms, `trigger_panic=false`), and `esp_task_wdt_isr_user_handler` (`src/main.cpp`) restarts through
  `systemRestart()` with no hint. So the firmware's task watchdog never sets a TASK_WDT hint. The only remaining source is the ROM reset reason
  `RESET_REASON_CORE_MWDT0` (TIMG0 watchdog system reset), which IDF maps to `ESP_RST_TASK_WDT`. The bootguard
  count agrees: A2 at 12:15:26Z read `crashes=2/3 trips=3`. That is this reset plus 1782's OTA reboot at 12:15:15.
  A USB/RTS reset (`rst:0x15`) clears the count and would have given 1, and after a DOWNLOAD trip `loading` is 0,
  so a plain SW reset would not have counted. With hint 0, or a crash hint, MWDT0 counts regardless of `loading`
  (`bootguard_boot.c` checks the hint first).
- **Likely cause (medium confidence):** a TIMG0 watchdog reset during esptool's recovery from ROM download mode
  (`--before no-reset`, then the RTS hard reset), not a firmware hang. Evidence: download mode was confirmed at
  12:14:03, and the boot follows the second esptool call by about 1-2 s. That does not prove the chip stayed in
  download mode until 12:14:17, but an ordinary 1782 TWDT timeout is implausible in that window: with the stage-0
  interrupt blocked, stage 1 resets the system about 15 s after the last feed (5 s stage 0 plus 10 s stage 1).
  The two earlier recoveries (10:29Z, and 11:00:50Z with `--before default-reset`) reported `USB`.
- **Candidate path (not measured):** MWDT0 flash-boot protection. Hardware enables it on reset, and the
  second-stage bootloader disables it in `bootloader_init` (IDF `bootloader_init.c`, `bootloader_esp32s3.c`),
  before `bootguard_check()` runs. An RTS reset (`rst:0x15`) followed by an MWDT0 timeout in the ROM or early
  bootloader would give exactly what was seen: bootguard never processes the USB reset, counts the MWDT0 one, and
  the app reports TASK_WDT. Whether that or a reset straight out of download mode happened is not determined. The
  ROM banner was not captured, and 1782 has no bootguard line with `rom=`.
- **Bench test that would settle it** (under the bench lock): reproduce the guard's forced-download entry
  (`RTC_CNTL_FORCE_DOWNLOAD_BOOT` plus a system reset; see `~/dev/kb/esp32/boot-and-ota.md`, "Bootloader
  force-download flag and watchdog") separately from a plain esptool `--before default-reset --after no-reset`
  entry. From each state run `--before no-reset --after hard-reset chip-id`, several times, with a console that
  captures the ROM `rst:` banner, and read `bootinfo` (on A2 also the bootguard `rom=`). An `--after
  watchdog-reset` control should print `OTHER_WDT` (RTC WDT, `ESP_RST_WDT`).
- **Fleet:** not affected. fry/flat run ACTION_COUNT bootloaders, which never park in download mode, and nobody
  recovers them with esptool. For log readers: on this firmware a `TASK_WDT` reset reason never comes from a
  TWDT panic hint. It is a hardware TIMG0 reset: an esptool/ROM/flash-boot path like this one, or the TWDT's
  stage-1 system reset (about 15 s after the last feed) when its stage-0 interrupt cannot run.

Codex review (2026-12-16) confirmed the PANIC mechanism (independent debugger run), the weak-duplicate
explanation, the coredump provenance, the crash-count table and the fleet statements. It corrected the
stub-reuse claim, added the flash-boot MWDT0 path, qualified the hint/rollback argument, the TWDT timing and two
timestamps; all folded in above.

No firmware bug for the fleet was found. The bench-only hook bug is fixed on origin/main. The open item is the
esptool-reset mechanism, which is a tooling question and does not affect fry/flat.

## Bench test (2026-12-16): TASK_WDT after esptool recovery reproduced

Setup: bench139c on havan USB (USB-Serial-JTAG, `/dev/ttyACM1`), A2 `fry-brk1-1676-g4a5ce59c-dirty` on ota_1
(VALID), Dec 11 bootloader 7ef8da83 (8-byte, ACTION_DOWNLOAD, limit 3), esptool 5.7.0 on havan. Bootguard was
tripped on purpose with three `crash abort` panics, each landing (at about 22 s uptime) before the healthy callback cleared the count
(eligible from 20 s, checked on the ~3 s LF cadence; one run lost that race and did not trip), each sent from one process that
kept the port open (`counted, 1/2/3 of 3`, `entering ROM download mode`, `rst:0x3 (RTC_SW_SYS_RST),boot:0x0
(DOWNLOAD(USB/UART0))`). State after each step was read over the MQTT console, which does not touch the serial
lines.

| Start state | Host action | Result | n |
|---|---|---|---|
| bootguard-parked | pmini's sequence: `--before no-reset --after no-reset chip-id`, 12 s, `--before no-reset --after hard-reset chip-id` | app boots, `reset reason: TASK_WDT`, `bootguard: … rom=0x07` | 2/2 |
| bootguard-parked | two `--after no-reset` connects, then `--after hard-reset` (continuing the next row) | app boots, TASK_WDT, `rom=0x07` | 1/1 |
| bootguard-parked | two `chip-id` connects, both `--after no-reset` | stays in download mode | 1/1 |
| bootguard-parked | `write-mem 0x6000812C 0 1` (clear `RTC_CNTL_FORCE_DOWNLOAD_BOOT`), `--after no-reset` | app boots, TASK_WDT, `rom=0x07` | 1/1 |
| plain esptool entry (`--before default-reset --after no-reset`) | same hard-reset call | stays in download mode | 1 clean run |
| either download state | RTS pulse with DTR held low (own script) | `rst:0x15 (USB_UART_CHIP_RESET)`, bootguard `count cleared` | 2/2 (one capture kept) |

Result:
- The 12-15 TASK_WDT boot is the recovery itself. esptool's ESP32-S3 `hard_reset` first clears
  `RTC_CNTL_FORCE_DOWNLOAD_BOOT` (`targets/esp32s3.py`). On a chip that bootguard parked, an esptool command that
  clears it (hard-reset, or a bare `write-mem`) is followed within seconds by a TIMG0 watchdog reset (ROM reason
  0x07, `RESET_REASON_CORE_MWDT0`), which IDF reports as `ESP_RST_TASK_WDT`; two connects that leave it set are
  not. Not isolated: the write versus the esptool close that follows it (no run held the port open across the
  write). The RTS pulse alone does not reset this USB-Serial-JTAG chip while DTR is high (esptool and pyserial
  defaults; the line states on havan were not captured).
- Bootguard counts that reset as a crash (MWDT0 with hint 0 or a crash hint), which is the extra count seen at
  12:15:26Z (`crashes=2/3`).
- Why clearing the flag starts a TIMG0 reset was not determined; the ROM download path after a bootguard
  `RTC_SW_SYS_RST` is the only state where it happened.
- Side finding: my own serial helper's open/close reset the chip at least once (a fresh boot right after an open
  with DTR/RTS set low); which line transition did it was not isolated. Bench probes that must not disturb the
  chip should read over MQTT or telnet.

Consequence for bench work: recover a parked bench board with a USB-Serial-JTAG chip reset with DTR low
(`rst:0x15`, clears the count) or a power cycle. esptool's `--after hard-reset` also recovers it, but leaves one
counted crash and a TASK_WDT reset reason. fry/flat are unaffected (ACTION_COUNT never parks).

Bench left on A2 ota_1 VALID, Dec 11 bootloader, conf untouched. The test overwrote the stored coredump; the
previous one (1629-gb933940d, 2026-12-12 03:59Z) was saved first to `elf-archive/coredumps/` (gitignored) and the
test dump erased. Bootguard `trips` went from 3 to 7 (4 deliberate trips).

Codex review (2026-12-16) confirmed the reset decoding (0x07 = `RESET_REASON_CORE_MWDT0`, IDF 6.0 maps it to
`ESP_RST_TASK_WDT`), `last_rom` belonging to the current boot, the 12-15 count, the DTR-high reading of esptool's
reset and the final bench state. It corrected the run counts, the healthy-mark timing, the MWDT0 counting rule,
the stub-return claim and the port-open attribution, and downgraded "the write is the trigger" to not isolated;
all folded in above. The deciding run (write with the port held open, read over MQTT before close, plus a
matched write keeping bit 0) was not done.
