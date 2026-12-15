---
title: esp-bootguard (crash-loop guard)
sidebar_position: 4.5
---

# esp-bootguard

[esp-bootguard](https://github.com/fl4p/esp-bootguard) is an optional second-stage bootloader for the ESP32-S3 that
stops a crash loop. After 3 consecutive crash resets, it parks the chip in ROM download mode. The USB port stays
enumerated, so `idf.py flash` works without holding BOOT and replugging.

Bootguard is a development aid. The firmware runs the same with the stock ESP-IDF bootloader.

## Enable

On `esp32s3` builds, the top-level `CMakeLists.txt` uses the guard when it finds it. It checks these sources in order,
and the first match wins:

| Source | Behaviour |
|---|---|
| `ESP_BOOTGUARD_DIR` (environment or `idf.py -DESP_BOOTGUARD_DIR=…`) | Used; the build stops if the path has no `bootloader_components/` |
| `../../esp/esp-bootguard` relative to the source tree | Used if it contains `bootloader_components/` |
| `../../esp/esp-bootguard` relative to the main checkout | Same; found with `git rev-parse --git-common-dir`, so a git worktree in another directory finds it |
| none of these | Stock bootloader and an app without the guard component, with a CMake warning |

The configure step prints `esp-bootguard: <dir>` when it found the guard. A build without it must not go to a board
that runs a bootguard bootloader (see [Mismatched builds](#mismatched-builds)).

To clone the guard, point the build at it, and flash the bootloader and app, run the following commands:

```bash
git clone https://github.com/fl4p/esp-bootguard
export ESP_BOOTGUARD_DIR=$PWD/esp-bootguard
cd fugu-mppt-firmware
idf.py reconfigure                    # picks up the new component directories
idf.py -p $ESPPORT bootloader-flash app-flash
```

`sdkconfig.defaults` already contains the retained-RTC options the guard needs (`CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC*`).
The guard's own options, such as the crash limit and the action on trip, are under **Boot guard** in
`idf.py menuconfig`.

### Reserve size

The reserve size sets where ESP-IDF places the guard's record and the RTC timer's retained data. Build the bootloader
and the app with the same value: `0x10`, which includes the watchdog address.

A mismatched pair reads `no record`. An old `0x8` app under a `0x10` bootloader also overlaps the RTC timer's retained
data by 8 bytes. That costs time continuity across resets and lets the app's restarts count as crashes.

To change the size on a device, update the app first, confirm it, then update the bootloader. A rollback to an older
app brings the mismatch back.

### Mismatched builds

The bootloader marks every hand-over as loading. The app's guard component clears that mark at startup and clears
the crash count once the boot is healthy. Two kinds of app cannot do either:

- an app built without the component (`CONFIG_BOOTGUARD_ENABLE` unset);
- an app with another reserve size than the bootloader, or another `CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_IN_CRC`,
  which finds no valid record (`bootguard: no record` in `bootinfo`).

`esp_restart()` leaves no reset hint, so under such an app every software restart counts as a crash: `restart`, an OTA
reboot, a configuration change that restarts. Only a power-on or a USB reset clears the count. At the limit, a
bootloader built with ACTION_DOWNLOAD parks the chip in download mode; with ACTION_COUNT it only counts.

The OTA and fleet build tools check for this:

- `etc/ota.py` reads the `bootguard:` line before an app OTA. When the device reports `on`, it refuses an image without
  the component or with another reserve size or CRC setting than the running build. `--allow-bootguard-mismatch` overrides. It
  prints `bootguard: UNVERIFIED` when it cannot tell, for example after `no record` or without the image's build
  config. After `no record`, a missing `bootguard:` line or an unknown record layout it asks before going on
  (`--yes` accepts): such an app may be counting every restart as a crash.
- With `--bootloader`, it refuses a guarded bootloader whose reserve size or CRC setting differs from the running
  app's.
- `etc/fleet-build.sh` refuses an image built without the component.

## Behaviour in the firmware

The guard and the firmware work together as follows:

- Crash resets (panic, watchdogs, failed image load) increment the count. Power-on and a boot the app marks healthy
  clear it. `esp_restart()` leaves it unchanged.
- The firmware marks the boot healthy at the same gate as the OTA rollback confirm: after the uptime threshold and
  once the ADC sampler is producing samples. The rollback confirm may then still wait for low output power; the
  healthy mark does not.
- `bootinfo` on the console prints the guard state: `on`/`off`, crash count, trips, the last ROM reset reason and the
  [watchdog address](#watchdog-address). The limit and the action are build settings of the bootloader, which the app
  cannot read. `no record (stock bootloader?)` means the board runs a bootloader without the guard, or one with another
  [reserve size](#reserve-size). A firmware built
  without the guard component (`CONFIG_BOOTGUARD_ENABLE` unset) prints no bootguard line.
- The fleet build (`sdkconfig.d/fleet`) sets `CONFIG_BOOTGUARD_ACTION_COUNT`: at the limit the guard logs and counts
  the trip, then boots the app as usual. A parked converter would stay off until someone reflashes it.

### Watchdog address

A watchdog that resets the chip before the panic handler runs leaves no core dump. `wdt_pc1=` in the `bootinfo` line is
then the only record of where core 1, which runs the RT loop, was:

- It holds the address core 1's trace unit held at the latest hardware watchdog reset since power-on, `0` when none
  was recorded. ESP-IDF arms that trace unit when core 1 starts; while core 1 is held in reset, it keeps the last
  address.
- The reset may have come from core 0 while core 1 was healthy. If core 1 was serving the panic, the address points
  into the panic code.
- The value stays until the next watchdog reset and belongs to the app that ran then. Resolve it with
  `xtensa-esp32s3-elf-addr2line -e <that build's ELF>`.

Core 0's address at such a reset appears only on the serial console. The ROM prints its trace record as `Saved PC:0x…`
right after the `rst:` line and then restarts the recording, so the bootloader cannot keep it.

`crash hang` on the console provokes such a watchdog reset. It refuses unless conversion is stopped.

## Caveats

Keep these limits in mind when you use the guard:

- An app OTA replaces the app, not the bootloader. The bootloader reaches a board by serial flash or by the
  separate [bootloader update](../guide/updating/ota-wifi.md#bootloader-update) over Wi-Fi.
- A board parked in download mode after a trip waits for esptool. Flash a fixed image, or leave download mode with
  `esptool.py -p $ESPPORT --after hard_reset chip_id`.
