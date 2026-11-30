*this document is an LLM generated placeholder*

# flat 2026-11-29: OTHER_WDT, 15 min without samples, CacheError panic

Device: flat, firmware fry-brk1-1282-g06b7e390 (ELF sha af8ff013, version string verified in the archived ELF).
Sources: havan `pv/fugu_console.log` (timestamps UTC), `elf-archive/coredump-flat-2026-11-29T1105-af8ff013.{bin,decode.txt}`,
`elf-archive/{ota-owners,console-commands}.jsonl`, code at origin/main c84aa69b. No command was sent to any device.

## Summary

Three linked events, of which two are understood:

| # | Event | Cause | Confidence |
|---|-------|-------|------------|
| 1 | 10:50:38 reset, `OTHER_WDT` | A fault within ~30 ms of a sweep start, the window in which core 0 writes `/littlefs/stats` with flash auto-suspend active; the panic handler then hung until its 10 s RTC WDT fired | cause of the fault: hypothesis |
| 2 | 10:51-11:05 `Never got a sample` | The RT loop's own `delay(5000)` in the no-sample branch starves the boot calibration; triggered by a slow boot (setup() 19.75 s instead of 7.4-8.0 s) | high |
| 3 | 11:05:48 CacheError panic in ppTask malloc | Heap corruption from a use-after-free race: the firmware's 15-min restart ran `systemRestart()` on the RT core (core 1), which tore down MQTT while loopTask (core 0) was still publishing through it | high |

caches-off mode did not stop the ADC. Nothing relevant changed between 1282 and origin/main, so all three paths are
still present.

## Timeline

| UTC | Log / dump fact |
|-----|-----------------|
| 10:28:20 | OTA 1278 -> 1282 by `fab@fmb-2` (`ota-owners.jsonl`). Boot 10:30:35, `auto: pass erase=120ms ... -> active` |
| 10:30-10:50 | only read-only commands to flat (`bootinfo`, `sweep-curve`, `status`, `heap`); no flat entry in `console-commands.jsonl` on 11-29 |
| 10:40:38.030 | `periodic sweep & sensor calibration`, then `Start sweep`, `Start calibration` ... `Wrote /littlefs/stats` at 610323 ms (32 ms after the sweep at 610291 ms): the normal sequence |
| 10:50:38.023 | `I (1210292) mppt: periodic sweep & sensor calibration`: the last line of that boot. The `Start sweep` / `PWM disabled` lines that normally follow within the same ms, and the stats write at ~+32 ms, never arrived |
| ~10:50:48.4 | new boot (from `setup() done` at 19751 ms, logged 10:51:08.110): 10.3 s after the last line |
| 10:51:08.723 | `E (20479) main: Never got a sample! Please check ADC`, then every 5 s |
| 10:51:38 | `bootinfo`: `reset reason: OTHER_WDT`, `auto: error(crash) ... -> caches-off (cached); lag flash/other 5000972/5001000us (loopTask at 25s)`; no `coredump: new dump` line on this boot |
| 10:51:23-11:05:33 | status lines `0sps`, `N` rises by 5 per 25 s line (1 sample / 5 s); `START blocked: calibrating` |
| 11:00:03 / 11:00:08 / 11:01:43 | iout, vout, vin calibration complete one by one (ntc never) |
| 11:05:48.857 | `E (900609) main: Never got a sample!`: past 900 000 ms, so `systemRestart()` runs right after |
| 11:05:58.981 | new boot, `coredump: new dump`, `bootinfo` later: `reset reason: PANIC`, still `caches-off (cached)` |
| 11:06:04 | `1406sps`, then 1469 sps in caches-off mode; `lag flash/other 660/870us` |
| 17:20:19 | OTA 1282 -> 1295 by `fugu-mppt-firmware-91`; new fwTag reruns the self-test: `auto: pass erase=176ms ... -> active` |

## 1. The OTHER_WDT reset at 10:50:38

Facts:

- `OTHER_WDT` (`ESP_RST_WDT`) on the S3 is the RTC WDT or super WDT
  (`esp_system/port/soc/esp32s3/reset_reason.c:41-47`). The app disables the bootloader's RTC WDT at start
  (`CONFIG_BOOTLOADER_WDT_DISABLE_IN_USER_CODE` unset). Two arms remain: the panic handler arms the RTC WDT for 10 s
  (`esp_system/port/panic_handler.c:217-219`, `CONFIG_ESP_SYSTEM_PANIC_REBOOT_DELAY_SECONDS=0`), and the bootloader
  arms it for 9 s (`CONFIG_BOOTLOADER_WDT_TIME_MS=9000`). A plain hang with interrupts masked would have reset as
  `INT_WDT` (300 ms); a task hang as a `TASK_WDT` panic.
- Gap between the last line and the new boot: 10.3 s, which fits either "panic handler hung 10 s" or "fast reset,
  then bootloader hung 9 s".
- No new coredump was stamped on the 10:51 boot (`coredumpStampIfNew`, `src/console/cli.cpp:1673-1696`, would log
  `coredump: new dump`). The panic handler therefore did not finish a coredump.
- Fault window: after the sweep start was logged and before its follow-up lines and the stats write. Every flat sweep
  start does `rt_defer(... vTaskDelay(10); meter.commit() ...)` (`src/control/mppt.h:1149-1156`), so `/littlefs/stats` is
  written on core 0 about 30 ms after the RT core starts the sweep (seen at every sweep 07:56-10:40 the same day).
- The probe tags `error(crash)` for any non-SW, non-brownout reset that happened while auto-suspend was active
  (`src/sys/flash_probe.cpp:322-326`). The tag says the reset happened while suspend was on; it does not say that
  suspend caused it.
- No external trigger: no OTA, no conf write, no state-changing command to flat between 10:30 and 10:50. Another
  session ran a `set-config labtest.conf` burst on fry at 10:45:48-10:45:52 (`console-commands.jsonl`), not on flat.
- setup() took 19 751 ms on this boot; flat's other boots 11-27..11-29 took 7 388-8 033 ms, and 9 373 ms after the
  11:05 panic. The cause of the extra ~12 s is not in the log: setup's esp_log lines only reach the remote log after
  `enable_esp_log_to_telnet()`.

Ranked hypotheses:

1. **A fault in the flash write with auto-suspend active, after which flash access stayed broken.** The fault falls in
   the stats-write window. The panic handler then failed to write the coredump within 10 s, and the slow setup() on
   the next boot points the same way: the external flash chip is not reset by an RTC WDT or a CPU reset, so an
   erase or program left suspended or busy carries over into the panic handler and into the next boot. The
   self-test only checks erase-suspend (`esp_flash_erase_region` with a concurrent cached reader,
   `flash_probe.cpp:243-281`). Page-program suspend, which every littlefs write uses, is never tested.
   - Confirm on bench139c (same auto-suspend setup): loop sweep start plus stats write, or `set-config` bursts, with
     UART attached to catch the panic text.
   - Read SR1/SR2 (WIP, SUS) as the first thing in `setup()`, before any flash operation, and log it. A set SUS bit
     after an `OTHER_WDT` confirms the carry-over.
   - Force `abort()` during a suspended erase or program on the bench and check whether the coredump completes.
2. **A fault in the sweep-start code itself, independent of flash.** This is unlikely: the same path ran every 10 min
   for days on fry and flat, and in caches-off mode after 11:06. It also does not explain why the panic handler hung.
3. **A hang outside any panic, in a section that had disabled the TG WDTs.** No such code path is known. The INT WDT
   would normally catch a hang with interrupts masked.

## 2. No ADC sample on the 10:50 boot

The ADC and the caches-off mode work. The RT loop stalls itself:

- In caches-off mode on the next boot (11:06), the sampler ran at 1406-1469 sps, so caches-off does not stop the ADC
  DMA or its ISR.
- `src/main.cpp:912-920`: once `timeLastSampler == 0 && nowMs > 20000`, each RT iteration disables the converter,
  logs, and calls **`delay(5000)`**. The RT loop then handles one sample per 5 s. This shows in the log as N +5 per
  25 s status line, and as `lag flash/other 5000972/5001000us`, which is that delay.
- `timeLastSampler` is set only in `loopRTNewData` (`main.cpp:1394`), and calibration withholds NewData. So during
  the boot calibration `timeLastSampler` stays 0, and the trap keeps itself going. Calibration needs hundreds of
  samples: iout finished at 555 s, vout at 560 s, vin at 655 s, ntc never.
- The trigger is timing. The 20 s limit counts from boot, not from `adcSampler.begin()`. With setup() at 19.75 s, the
  RT task (created at the end of setup, `main.cpp:691`) had under 1 s to finish a calibration that normally takes
  about 1.5 s. Normal boots finish setup at 7.4-8.0 s and calibrate by about 9.5 s.
- INA/ADS init and the sampler task are not implicated: samples arrived (Vin 68-69 V, Vout 27.0 V, iout plausible),
  just at the rate the delay allowed.

## 3. The CacheError panic in ppTask malloc

**Faulting access.** `pc` = `epc4` = 0x4038c300 with PS.INTLEVEL 4: the CacheError interrupt is taken after the load
at 0x4038c2fe, `l32i.n a3, a14, 4`. That load is `block_size(block)` in `block_locate_free`
(`tlsf_control_functions.h:618`). `a14 = 0x30cbec84` was loaded from the free-list head
`control->blocks[fl][sl]` at `a9 = 0x3fcbee60`, with the TLSF control at `a8 = 0x3fcbec84`. A valid head is a
0x3fcb.... address. The top byte 0x30 means the free list is corrupt. The load target 0x30cbec88 has no valid
mapping, and the S3 reports that through the cache-error interrupt.

**Not a cache-disabled flash window.** In caches-off mode a flash operation parks the other core in IRAM. The core
doing the operation runs the flash task. Core 0 was running `ppTask`, the Wi-Fi task, so no flash operation had the
caches disabled at that moment.

**Source of the corruption.** The panic happened at 900.6 s uptime: the firmware's own 15-min restart
(`main.cpp:916-917`), called from `loopRt` on core 1:

- `systemRestart()` (`main.cpp:2048-2064`) runs `meter.commit`, `restartCloseTelnet()`, then
  `g_services.stopAll()` on core 1, while `loopNetwork_task` keeps running on core 0.
- Dump: the `mqtt_task` and `teleflush` tasks are gone. Both are in flat's normal task list (`tasks`, 11-28 10:48).
  So stopAll had already stopped MQTT and telemetry.
- Dump: loopTask is in `flush_async_uart_log` -> `mqttLogCallback` -> `esp_mqtt_client_publish`, logging
  `Publish: Losing qos0 data when client not connected`. It is publishing on a client that is being stopped.
- Dump: `loopRt` has an unreadable frame (pc 0x3fcd4840, inside its own stack), the usual sign that a task was
  running on the other core.

The race in code:

- `Service::stop()` calls `onStop()` before it sets `_state = Stopped` (`src/service.h:87-96`).
- `MqttService::close()` stops and destroys the client first and clears `client`, `mqttConnected` and the log
  callback only afterwards (`src/mqtt/mqtt.cpp:208-225`).
- `mqttLogCallback` checks `MQTT.isConnected()` and then uses `MQTT.client` (`mqtt.cpp:121`, `:139`;
  `mqtt.h:38`), from a callback snapshot taken earlier (`src/console/logging.cpp:445`).

Run from two cores, this is a use-after-free on the destroyed client: its api lock, its state and the outbox are
written into freed heap blocks, which corrupts the TLSF free list. The next malloc, a 1700 B Wi-Fi RX buffer, walked
into it.

- Confirm: on a bench build with `CONFIG_HEAP_POISONING_COMPREHENSIVE`, call `systemRestart()` from the RT core while
  MQTT log mirroring carries traffic.

## 4. Status on origin/main and the rest of the fleet

- `git diff 06b7e390 origin/main` shows no change to `src/sys/flash_probe.cpp`, `components/fugu_flash_chip`,
  `src/main.cpp`, `src/mqtt/mqtt.cpp`, `src/console/logging.cpp`, `src/service.h`, `src/conf/store.h`, `src/control/metering.h`, `main/*.lf`,
  `sdkconfig.defaults*` or `sdkconfig.d/fleet`. The 1282..1295 delta is charger and docs only. 5ed46a58 (RT IRAM)
  is already in 1282.
- 1295's `pass -> active` only shows that a new fwTag reruns the self-test (`flash_probe.cpp:323-344`). It is not a
  fix. flat is back on auto-suspend with the same code that was active at 10:50.
- Logs 11-20..11-29, all 11 rotated files:
  - `Never got a sample` and `OTHER_WDT` occur only in this incident.
  - `error(crash)` also appears on fry (PANIC boots 11-24 ~18:03, 11-25 ~21:5x, 11-26 10:2x, 11:1x, 11:36) and on
    bench139c (11-21..11-26, PANIC and INT_WDT). Those resets were not attributed here; the tag only records that
    suspend was active.
- Still possible on main:
  - the no-sample trap after any boot slower than about 18.5 s;
  - the RT-core restart race, both from the 15-min path and from the 60 s ADC-stall restart (`main.cpp:894`);
  - the 10:50 fault, as long as its cause is unknown.

## 5. Firmware protection in this state

- Power stage: safe. The converter was disabled every 5 s and `START blocked: calibrating` held it off, so the state
  cost about 15 min of production at about 570 W.
- Recovery: wrong in four places.
  - The no-sample branch makes its own condition permanent (`delay(5000)` in the RT loop).
  - The ADC-stall watchdog cannot see this state: it excludes `calibrating` and needs `timeLastSampler != 0`
    (`main.cpp:873-876`), so `resetPeripherals()` and the 60 s restart never ran.
  - The only exit is the 15-min restart, and that restart runs the service teardown on core 1 and caused panic 3.
  - Netguard had no reason to act (MQTT was up and the log kept flowing), and the task WDT was fed (delay yields).
    15 min with no usable samples needed no watchdog at all: removing the delay ends the state in about 1.5 s.

## Proposed fixes (not implemented)

1. **No-sample branch** (`main.cpp:912-920`):
   - Drop `delay(5000)` and rate-limit the log line by timestamp instead.
   - Measure the 20 s from `adcSampler.begin()`, not from boot.
   - Treat calibration that runs more than about 10 s as a stall: reset the peripherals and restart calibration,
     then restart the system after 60 s.
2. **Restart from the RT core:**
   - `systemRestart()` on `RT_CORE` should only disable the converter and set a flag (or `rt_defer`). Then
     `loopNetwork_task` runs the teardown on core 0, as the other callers already do.
   - Harden `MqttService::close()`: remove the log callback and clear `mqttConnected`/`_state` before
     `esp_mqtt_client_stop/destroy`.
   - Wait for an in-flight `mqttLogCallback` before destroying the client (for example a publish-in-progress
     counter).
3. **Flash auto-suspend:**
   - Extend the self-test to page-program suspend under the concurrent reader.
   - At the start of `setup()`, read SR1/SR2 and log them. If SUS or WIP is set, send resume (0x7A) and wait for
     WIP=0 before any flash operation.
   - Report an `error(crash)` boot as a warning in the log, not only in `bootinfo`.
4. **Diagnostics:**
   - Log the setup() phase durations (or put them in `bootinfo`), so a 19.75 s setup can be explained.
   - Keep the panic reason or PC in RTC memory, so a panic whose handler hangs (`OTHER_WDT`) can still be attributed.

## Follow-ups

Open after fixes 1 and 2 (Codex round 2 on 1691f77d, R2-F1/R2-F2). Neither blocks the fleet OTA; a whole-device
restart clears both.

- **R2-F1, close() still blocks on the event-loop mutex** (`src/mqtt/mqtt.cpp:242`). A publish can run inside the
  MQTT event handler (CONNECTED → `addLogCallback` → log replay → `mqttLogCallback`, `mqtt.cpp:88`). When that
  publish is stuck, the first `quiescePublish` times out and stop is skipped, but `esp_mqtt_client_unregister_event`
  then waits with `portMAX_DELAY` for the event-loop mutex the stuck handler holds. Fix: retire the client without a
  synchronous unregister (per-generation closing state that makes late events inert); add the event-mutex replay
  case to `test/host-stub/mqtt-service-test.cpp`. `svc off|restart mqtt` has no fallback; `systemRestart()` has the
  RT-core deadline reset.
- **R2-F2, a leaked client stays live** (`src/mqtt/mqtt.cpp:233`, `:240`, `:246`, `:256`). On the timeout path the
  client is neither stopped nor destroyed, and its handle is dropped. Once the stuck publish returns, its task keeps
  reconnecting while `onStart()` builds a second client with the same MAC-derived client ID. Each leak holds at least
  10 KiB (8 KiB task stack at `:186` plus buffers). With `CONFIG_FUGU_WITH_HTTPS`, `_ca` is freed at `:249` while the
  leaked client still points at it (`:201`); the fleet build has HTTPS off. Fix: keep and reap retired clients, or
  refuse the service restart and request a whole-device restart.

## 2026-11-30: bench test of hypothesis 1, page-program self-test, R2-F1/F2

Bench: bench139c (S3 rev 0.2, flash JEDEC `464016`), vconv build of branch `fix-flash-mqtt-ab`, auto-suspend active.

- The bootloader already sends resume (7Ah) and waits for idle on every boot (`bootloader_spi_flash_resume()`,
  `bootloader_flash_config_esp32s3.c`, in v5.5.1, which flat runs, and in v6.0.3). An operation left suspended
  cannot reach the next app boot, so an SR1/SR2 read at the top of `setup()` would always read clean. Not
  implemented.
- `crash erase` (abort from an esp_timer 20 ms into a sector erase): PANIC, core dump `check=ok`. Decode: loopTask in
  `esp_flash_erase_region` → `spi_flash_chip_generic_erase_sector` → `wait_idle`, the erase was running.
- `crash write` (abort 2 ms into 16 page programs), 3 runs: PANIC and a complete core dump each time. loopTask in
  `spi_flash_chip_generic_write`, between two pages, and in `set_write_protect` → `wait_idle`.
- So on this chip a panic during an erase or a program under auto-suspend still writes the core dump; the panic
  handler does not hang. fry and flat carry a different flash (JEDEC `5e4016`), so this does not clear their chip.
  The same two commands on fry or flat would settle it; each panic leaves auto-suspend off until a power-on or a new
  image (the `error(crash)` rule).
- Self-test page-program phase: `prog=pass 22ms stall=290us` on two power cycles (16 pages, readback verified).
- R2-F1/R2-F2: fixed on the branch. A running event handler counts as in flight; a client that cannot be quiesced is
  retired (no unregister, stop or destroy), its late events are ignored, and the next start reaps it or fails until it
  can. Host test `mqtt-service-test`: new `close_with_stuck_handler`, and `close_bounded_with_stuck_publish` now
  checks the refused restart and the reap. Both fail on origin/main (second live client; deadlock in `stop()`).

### 2026-11-30 18:00: the same test on flat (Zbit `5e4016`)

flat on fry-brk1-1329-gd1a3c4ad, at night (0 W), lock `flat` held, announced on the channel.

- Self-test on flat's chip: `prog=pass 42ms stall=286us` on three boots.
- `crash erase` 17:58:38: abort while loopTask polled the sector erase (`spi_flash_chip_generic_erase_sector` →
  `wait_idle`). Next boot about 0.7 s later (setup() done at 9.7 s uptime, 10.3 s after the command). PANIC,
  core dump `check=ok`.
- `crash write` 18:05:15 (after a re-OTA to bring auto-suspend back): abort inside
  `spi_flash_chip_generic_page_program`. Same timing, PANIC, complete core dump.
- Hypothesis 1 in its "panic handler hangs in a suspended flash op" form is refuted on flat's chip: neither a panic
  during an erase nor one during a program delays the reboot or loses the dump. The 11-29 `OTHER_WDT` (10.3 s gap, no
  dump) still has no explanation; the remaining candidates are a hang that disables the TG watchdogs, or a fault
  timing these tests do not hit (for example a panic inside the cache-miss window of an auto-suspend, or on core 1).
- flat was restored to the fleet build 116c1809 of the same commit: auto-suspend active. Its stored core dump
  (crashed=1796061925, 18:05) and the crash-watch events at 17:58 and 18:05 are these tests.
