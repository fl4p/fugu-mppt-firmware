---
title: OTA and rollback
sidebar_position: 13
description: "How the ota command stops the converter, how a new image confirms itself or rolls back, and how a bootloader update is checked and written."
---

# OTA and rollback

*Procedure: [OTA updates](../guide/updating/ota-wifi.md), [OTA over BLE](../guide/updating/ota-ble.md). Protocol: [BLE OTA](../reference/ble/ota.md).*

## The `ota` command {#ota-command}

The `ota` [console command](../reference/console.md) stops conversion itself, waits for the output to
de-energize, and halts the ADC during the download; no `dc 0` is needed. A failed download logs
`ota: update failed: <error> at <n> % … old image kept`; if the device does not reboot then, it restores the previous
operating mode (MPPT, manual or PSU). On a device whose setup failed there is no real-time loop; the command then skips the
conversion stop, since the converter is already off.

Before the download the device also shuts BLE down and returns its memory to the heap, since every update ends in a
reboot. A BLE console that sent the command loses its link; follow the update over serial, telnet or MQTT. BLE cannot
be restarted without a reboot, so a failed or timed-out download reboots the device into the image it was running.
BLE is kept while a failed [bootloader update](#bootloader-update) blocks restarts.

A watchdog limits the download to 5 minutes. When it expires, the device restarts into the image it was running.

An `https://` URL needs a build with `CONFIG_FUGU_WITH_HTTPS`; the server must have a certificate from the built-in CA
bundle. See [`https://` OTA](../guide/getting-started/build-options.md#https-ota) for heap figures and the URLs that fail.

The command is refused before anything is stopped while a backflow self-test or a `measure-coil` run is active,
when Wi-Fi is not connected, or while the running image is still *pending verify* (see
[rollback](#rollback-and-boot-watchdog)): an update can start only after the previous one has confirmed itself. Check `rollback=` in the `running:` line of `bootinfo` before updating again.

## Rollback and boot watchdog

The bootloader is built with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, so a new OTA image boots as
*pending verify*. The diagram shows how the image leaves that state:

```mermaid
stateDiagram-v2
  [*] --> Pending: OTA written, reboot
  Pending --> Valid: confirmed
  Pending --> Rollback: reset or setup() hang
  Rollback --> [*]: previous slot boots
  Valid --> [*]
```

The confirmation and the watchdog behave as follows:

- `lfMarkOtaValid()` confirms the image only once the real-time loop is proven healthy: at least 20 s uptime and
  the ADC sampler producing samples.
- Confirming writes flash. Without working flash auto-suspend, that write would stall the real-time loop at power, so
  the confirmation waits until the converter is off or its output is below 5 W, for up to 2 h of uptime; after that
  it confirms at power. The device logs `OTA confirm deferred until output < 5 W (a reset now rolls back)` when it
  defers.
- Until the image is confirmed, a reset rolls back to the previous image, and new `ota` and `ota-ble` updates are
  refused. Check that `bootinfo` shows `rollback=VALID` before resetting or updating again.
- A 30 s boot watchdog, armed at the top of `setup()`, restarts the device if setup never finishes. With rollback,
  that restart lands on the previous good slot.
- Images flashed over serial are not *pending verify*, so the confirmation is a no-op there.

:::danger Rollback needs the new bootloader
Rollback is a bootloader feature, and an OTA writes only the app. A device whose bootloader predates rollback
support will brick, not revert, on a bad image. Serial-flash bootloader and app once (keeping the littlefs
partition), or use the [bootloader update](#bootloader-update), to enable rollback. Later OTAs are then protected.
A device that hangs before Wi-Fi comes up can only be recovered over serial.
:::

## Bootloader update

`ota bootloader <url>` replaces the second-stage bootloader; the [guide](../guide/updating/ota-wifi.md#bootloader-update)
gives the procedure and the risk.

The device refuses the update unless all of the following hold:

- Conversion is stopped with `dc 0` (manual mode, target 0, converter disabled), or the converter is off on a device
  whose setup failed (no real-time loop). The command does not stop the converter itself; it halts the ADC for the
  update and checks again after the download.
- The running app is confirmed (not *pending verify*), and flash encryption and secure boot are disabled.
- No restart is pending. A restart and the copy claim the same flag, so a restart requested during the copy is
  refused, and the copy does not start while a restart is pending.
- The image is fully downloaded and verifies: ESP image magic, chip id, segment checksum, and the appended SHA-256.
  ESP-IDF checks only the checksum on bootloader images, so the firmware checks the hash itself.
- The image fits the bootloader region, uses the same SPI flash mode as the installed bootloader, and does not
  declare a flash larger than the chip.

The image is staged in unallocated flash after the last partition, so the passive app slot keeps its rollback image.
An image identical to the installed one is not written. Otherwise the firmware erases only the sectors the image
needs, copies it, and compares the region with the staged image, retrying the copy up to three times. If all
attempts fail, the command reports it and the firmware refuses to restart until a retried update succeeds; resetting
or powering off the device in that state bricks it. ESP-IDF's
protection against writes to the bootloader region stays enabled except during that copy.

The new bootloader runs after the next reset. `bootinfo` reads the bootloader from flash, so it shows the new image
immediately after the update:

```
bootloader: idf <idf-version> v<desc-version>, <build date and time>, len <bytes>, sha <first 16 hex digits>
```
