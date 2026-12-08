---
title: "OTA over BLE"
sidebar_position: 2
---

# OTA over BLE

Without a network, push the firmware over Bluetooth Low Energy: the host streams the image over the BLE console link,
and the device writes it to the passive OTA slot and reboots. It needs a `CONFIG_FUGU_WITH_BLE` build (the default)
with the `ble` service running. With Wi-Fi, prefer the [Wi-Fi path](ota-wifi.md).

## Quick start

```bash
idf.py build                                                   # ESP-IDF exported, see Getting started
pip install bleak                                              # once
python -m etc.ota_ble build/fugu-firmware.bin <device-name>    # name = hostname, e.g. fugu-esp32s3-XXXXXXXXXXXX
```

If the device does not advertise, run `svc on ble` over serial first. `etc/ota_ble.py` connects, sends the image,
waits for the device to reboot into it and archives the build ELF for coredump decoding. It skips a device that
already runs the image's version (`-f` forces), and asks before it pushes an image without BLE, a simulation image or
one with another gate driver. By default it sends a delta against the running image, or a compressed image, when the
device supports it.

:::warning `-n` differs between the scripts
In `etc/ota_ble.py`, `-n` is the device name. In `etc/ota.py`, `-n` is a dry run.
:::

Without a name the script falls back to `$BLE_NAME`, then to the single `fugu-*` device in range; it refuses to
guess between several. To reach a device out of range, add `--ble-proxy <proxy-ip>` to go through an ESPHome
`bluetooth_proxy`.

## During the push

- Conversion and the ADC stay halted, and the device turns Wi-Fi off until the reboot.
- A failed push (disconnect, 30 s without data, a checksum or image error, `ota-ble abort`) reboots the device into
  the image it was running, unless Wi-Fi was already off before the push. The next push starts from the beginning.
- Before it switches the boot partition, the device checks the SHA-256 of the received payload, the length of the
  rebuilt image and the image's own validation, so a corrupted transfer never boots.

After the reboot the new image is *pending verify*. Check that `bootinfo` shows `rollback=VALID` before pushing again;
see [Rollback](ota-wifi.md#rollback-and-boot-watchdog).

## Common problems

- **`Characteristic 6e400004-… was not found` on macOS.** CoreBluetooth serves a cached GATT table after a firmware
  change that altered it. Toggle Bluetooth (`blueutil -p 0 && blueutil -p 1`) and push again.
- **`OTAB FAIL no-mem`.** The device could not allocate its staging buffer: 256 KB or 8 KB of PSRAM, then 8 KB of
  internal heap.
- **`OTAB FAIL esp_ota_begin ESP_ERR_OTA_ROLLBACK_INVALID_STATE`.** The previous update has not confirmed itself
  yet; `etc/ota_ble.py` waits and retries.
- **Slow push.** A raw image runs at about 13 kB/s with PSRAM and 2–7 kB/s without; a delta or compressed payload is shorter.

## Further reading

- [`ota_ble.py`](../../reference/host-tools.md#ota_blepy): every flag and the
  [transport selection](../../reference/host-tools.md#transport-selection).
- [BLE OTA protocol](../../reference/ble/ota.md): commands, status lines, wire format and limits.
- [GATT layout](../../reference/ble/gatt.md) and [Connecting over BLE](../connecting.md#ble).
- [OTA and rollback](../../internals/ota.md).
