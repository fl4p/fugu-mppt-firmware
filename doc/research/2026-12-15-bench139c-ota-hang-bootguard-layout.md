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
