---
title: OTA updates
sidebar_position: 1
---

# OTA updates

Devices update their firmware over Wi-Fi by downloading an image from an HTTP(S) URL into the inactive OTA slot.
A freshly updated image must prove itself healthy, or the bootloader rolls back to the previous one.
For devices without Wi-Fi, see [OTA over BLE](ota-ble.md).

## Quick start

From the repository root (ESP-IDF exported, submodules checked out, `pip install requests` once):

```bash
idf.py build
PYTHONPATH=. python etc/ota.py -n              # dry run: discover + show versions only
PYTHONPATH=. python etc/ota.py -m <hostname>   # update devices whose hostname matches
```

`etc/ota.py` discovers the devices, serves `build/fugu-firmware.bin` on port 9000, sends `ota <url>` to each and
prints the versions before and after. `./ota.sh <args>` builds first and refuses to run without `-n` or `-m`. Before
it pushes an image without networking, a simulation build, an uncommitted build or one with another gate driver,
`etc/ota.py` asks for confirmation.

:::warning Live converters
An OTA reboots the device into the new image. On converters connected to panels and a battery, run `-n` first
and scope the update with `-m`.
:::

## Manual update

Serve the image from any HTTP server the device can reach, then send the `ota` command:

```bash
python3 -m http.server 9000 --directory build
```

```
ota http://<host-ip>:9000/fugu-firmware.bin
```

The device stops conversion on its own and reboots into the new image. It shuts BLE down for the download, so a BLE
console that sent the command loses its link; follow the update over serial, telnet or MQTT. `https://` URLs need
a `CONFIG_FUGU_WITH_HTTPS` build. [The `ota` command](../../internals/ota.md#ota-command) describes the download,
its 5-minute watchdog and the refusals.

## Rollback and boot watchdog

After an OTA the new image boots as *pending verify*. It confirms itself once it has been up for 20 s with the
control loop sampling. Without flash auto-suspend it also waits for output below 5 W, for up to 2 h. Until then a reset rolls back to the
previous image, and new updates are refused. Check that `bootinfo` shows `rollback=VALID` before resetting or
updating again. A boot watchdog restarts a device whose `setup()` hangs, which then also rolls back.
[Rollback and boot watchdog](../../internals/ota.md#rollback-and-boot-watchdog) gives the details.

:::danger Rollback needs the new bootloader
Rollback is a bootloader feature, and an OTA writes only the app. A device whose bootloader predates rollback
support will brick, not revert, on a bad image. Serial-flash bootloader and app once (keeping the littlefs
partition), or use the [bootloader update](#bootloader-update), to enable rollback. Later OTAs are then protected.
A device that hangs before Wi-Fi comes up can only be recovered over serial.
:::

## Bootloader update

`ota bootloader <url>` replaces the second-stage bootloader over Wi-Fi, for example to give a device that was only
ever updated by app OTA a bootloader with rollback support. Stop conversion with `dc 0` first, then from the
repository root:

```bash
idf.py build
PYTHONPATH=. python etc/ota.py --bootloader -n -m <hostname>   # current vs new bootloader
PYTHONPATH=. python etc/ota.py --bootloader -m <hostname>      # asks for confirmation
```

:::danger No recovery bootloader
The ESP32-S3 has no recovery bootloader. The final copy rewrites the bootloader region in place; a reset or power
loss during it leaves the device unbootable until it is reflashed over serial. The copy typically takes about half a
second (a few seconds with worst-case flash erase times); run it only with a stable supply.
:::

The new bootloader runs after the next reset; the `bootloader:` line of `bootinfo` shows it right away. Without
`etc/ota.py`, serve the build directory as in [Manual update](#manual-update) and send `dc 0`,
`ota bootloader http://<host-ip>:9000/bootloader/bootloader.bin`, `restart`.
[Bootloader update](../../internals/ota.md#bootloader-update) lists the checks the device runs first.

## Further reading

- [`ota.py`](../../reference/host-tools.md#otapy) and [`ota_mqtt.py`](../../reference/host-tools.md#ota_mqttpy):
  flags, confirmations and the MQTT update path.
- [OTA and rollback](../../internals/ota.md): the `ota` command, rollback and the bootloader copy.
- [Debugging](../../development/debugging/index.md#coredumps): the ELF archive that `etc/ota.py` fills after each
  verified OTA, for decoding coredumps.
- [Partition layout](../../reference/partitions.md).
