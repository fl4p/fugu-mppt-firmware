*this document is an LLM generated placeholder*

# Dump-less watchdog resets on fry/flat: what to do at the next one

Status 2026-12-15. Open cause: flat's INT_WDT of 2026-12-05 ~22:50 UTC (no coredump, no `prev fault`).

## In place

- fry and flat run the esp-bootguard bootloader (ce4ae97, sha f5b7dc66, count-only: never parks) since
  2026-12-14 ~16:45Z, app fry-brk1-1755-g6cc161b4 (6cc161b4) or later. Apps must keep
  `CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE=0x10`; an older `0x8` app shows `bootguard: no record`.
- `bootinfo` line `bootguard: on crashes=… trips=… rom=0x.. hint=.. wdt_pc1=0x…`: core 1 (RT loop) PC at the
  latest hardware watchdog reset. `rom=0x08`/`0x07` with `hint=0` = a watchdog the panic handler never served.
- Core 0's PC exists only as the ROM's `Saved PC:0x…` line on the USB console (the ROM prints it, then re-arms
  the recording). Needs the USB logger, see below.
- Bench test: `dc 0`, then `crash hang` on bench139c (refused while converting) -> `wdt_pc1` = `crashHang`.

## When it happens

1. `fugu_console.py --mqtt --name <dev> -c bootinfo` (read-only): note `reset reason`, `rom`, `hint`, `wdt_pc1`,
   `prev fault`, `flash-suspend:`. `coredump info` to rule out a dump.
2. ELF of the build that ran BEFORE the reset (not the current one if an OTA/rollback happened):
   `python3 etc/idf-devtools/elf_archive.py list` -> `find --device <dev> -o fw.elf` (or `build/fleet-keep/`).
3. `xtensa-esp32s3-elf-addr2line -pfiaC -e fw.elf <wdt_pc1>`. Caveats: the reset may have come from core 0 while
   core 1 was healthy; a PC in `panic_handler` means core 1 was serving a panic.
4. Once the USB logger runs: `grep -a -B2 -A4 'Saved PC' ~/pv/serial/<dev>.log` on havan for core 0.
5. Record the result in the crash-root-causes memory and doc/research if it explains the 12-05 reset.

## Still open

- USB from fry/flat to havan for `etc/havan/serial_logger.py` (unit `fugu-serial-logger@<dev>`, README
  `etc/havan/README.md`): waits on Fab's answer on grounding (havan supply vs battery shunt R26) or a USB
  isolator (ADuM3160 class) per line. Use `/dev/serial/by-id/...` (ttyACM numbers change).
- Rollback to an app older than 6cc161b4 brings back the 0x8/0x10 mismatch (no record, RTC timer retain overlap).
