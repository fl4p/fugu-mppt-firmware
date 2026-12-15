*this document is an LLM generated placeholder*

# https:// OTA heap, 2026-12-15

Bench139c (ESP32-S3, simulated converter, Dec 11 bootguard bootloader), images built from 0dc4a5d4 with
`sdkconfig.d/vconv_s3` + `CONFIG_FUGU_WITH_HTTPS=y`, `CONFIG_FUGU_WITH_TLS_CONSOLE=y`,
`CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE=0x8` (bench bootloader), static vs `CONFIG_MBEDTLS_DYNAMIC_BUFFER=y`.
Measurement-only patch (not committed) in `src/sys/ota.cpp`: `heap_caps_monitor_local_minimum_free_size_start()` at
the `ota` command, an `otaheap` log line (free, min, DMA free/min, largest, min largest) before and after the BLE
release, at HTTP connect (after the TLS handshake), every 10 % of the download and at the end; the largest block is
also sampled on every data event. Plain MQTT connected, `charger.conf bms_source=mqtt` for the test (image without
HA BMS), restored to `ha` after. Image served from a temporary branch over raw.githubusercontent.com (deleted).

Images: static 1 860 864 B (sha256 91a94044), dynamic 1 863 280 B (6fb97ecc). `free`, `min` and `largest` read
`MALLOC_CAP_INTERNAL`, `dma`/`dmamin` read `MALLOC_CAP_DMA`; the `BLE released` line is the firmware's own
(`MALLOC_CAP_INTERNAL`). The command allocates about 1.9 KB between the `before` line and the release.

The `min=` field never drops below its value just before the BLE release: the monitor window starts before the
release, so it bounds the handshake from below but does not measure it.

## Raw lines

### https-static-1

```
I (123069) otaheap: before free=44644 min=44644 dma=36880 dmamin=36880 largest=31744 minlargest=31744
I (123076) ota: BLE released, free heap 42760 -> 106236
I (123077) otaheap: released free=104676 min=42760 dma=96912 dmamin=34996 largest=49152 minlargest=31744
I (123857) otaheap: connected free=74544 min=42760 dma=66780 dmamin=34996 largest=31744 minlargest=31744
I (127281) otaheap: pct free=62824 min=42760 dma=55060 dmamin=34996 largest=31744 minlargest=31744
I (130343) otaheap: pct free=61072 min=42760 dma=53308 dmamin=34996 largest=31744 minlargest=31744
I (133153) otaheap: pct free=63096 min=42760 dma=55332 dmamin=34996 largest=31744 minlargest=31744
I (136018) otaheap: pct free=63096 min=42760 dma=55332 dmamin=34996 largest=31744 minlargest=31744
I (139027) otaheap: pct free=61332 min=42760 dma=53568 dmamin=34996 largest=31744 minlargest=31744
I (142003) otaheap: pct free=63096 min=42760 dma=55332 dmamin=34996 largest=31744 minlargest=31744
I (144716) otaheap: pct free=62824 min=42760 dma=55060 dmamin=34996 largest=31744 minlargest=31744
I (147318) otaheap: pct free=61332 min=42760 dma=53568 dmamin=34996 largest=31744 minlargest=31744
I (150023) otaheap: pct free=64860 min=42760 dma=57096 dmamin=34996 largest=31744 minlargest=31744
I (152462) otaheap: pct free=71916 min=42760 dma=64152 dmamin=34996 largest=31744 minlargest=31744
I (152465) ota: Download took 28087 ms (66 KB/s)
I (152839) otaheap: done free=107752 min=42760 dma=99988 dmamin=34996 largest=49152 minlargest=31744
I (152841) ota: OTA Succeed, Rebooting...
```

### https-static-2

```
I (128855) otaheap: before free=44712 min=44712 dma=36948 dmamin=36948 largest=31744 minlargest=31744
I (128862) ota: BLE released, free heap 42828 -> 106340
I (128863) otaheap: released free=104780 min=42792 dma=97016 dmamin=35028 largest=49152 minlargest=31744
I (129671) otaheap: connected free=74640 min=42792 dma=66876 dmamin=35028 largest=31744 minlargest=31744
I (132683) otaheap: pct free=63172 min=42792 dma=55408 dmamin=35028 largest=31744 minlargest=31744
I (135659) otaheap: pct free=63172 min=42792 dma=55408 dmamin=35028 largest=31744 minlargest=31744
I (138552) otaheap: pct free=63172 min=42792 dma=55408 dmamin=35028 largest=31744 minlargest=31744
I (141562) otaheap: pct free=69960 min=42792 dma=62196 dmamin=35028 largest=31744 minlargest=31744
I (144491) otaheap: pct free=64676 min=42792 dma=56912 dmamin=35028 largest=31744 minlargest=31744
I (147385) otaheap: pct free=63160 min=42792 dma=55396 dmamin=35028 largest=31744 minlargest=31744
I (150412) otaheap: pct free=70216 min=42792 dma=62452 dmamin=35028 largest=31744 minlargest=31744
I (153356) otaheap: pct free=63172 min=42792 dma=55408 dmamin=35028 largest=31744 minlargest=31744
I (156232) otaheap: pct free=64924 min=42792 dma=57160 dmamin=35028 largest=31744 minlargest=31744
I (158937) otaheap: pct free=71992 min=42792 dma=64228 dmamin=35028 largest=31744 minlargest=31744
I (158940) ota: Download took 29222 ms (63 KB/s)
I (159308) otaheap: done free=107816 min=42792 dma=100052 dmamin=35028 largest=49152 minlargest=31744
I (159310) ota: OTA Succeed, Rebooting...
```

### https-dyn-1

```
I (126108) otaheap: before free=44680 min=44680 dma=36916 dmamin=36916 largest=31744 minlargest=31744
I (126115) ota: BLE released, free heap 42796 -> 106352
I (126116) otaheap: released free=104792 min=42776 dma=97028 dmamin=35012 largest=49152 minlargest=31744
I (126927) otaheap: connected free=96568 min=42776 dma=88804 dmamin=35012 largest=40960 minlargest=31744
I (130428) otaheap: pct free=67700 min=42776 dma=59936 dmamin=35012 largest=31744 minlargest=31744
I (133410) otaheap: pct free=67700 min=42776 dma=59936 dmamin=35012 largest=31744 minlargest=31744
I (136345) otaheap: pct free=67704 min=42776 dma=59940 dmamin=35012 largest=31744 minlargest=31744
I (139262) otaheap: pct free=74516 min=42776 dma=66752 dmamin=35012 largest=31744 minlargest=31744
I (142129) otaheap: pct free=67704 min=42776 dma=59940 dmamin=35012 largest=31744 minlargest=31744
I (144886) otaheap: pct free=69208 min=42776 dma=61444 dmamin=35012 largest=31744 minlargest=31744
I (147818) otaheap: pct free=67704 min=42776 dma=59940 dmamin=35012 largest=31744 minlargest=31744
I (150569) otaheap: pct free=69208 min=42776 dma=61444 dmamin=35012 largest=31744 minlargest=31744
I (153592) otaheap: pct free=67704 min=42776 dma=59940 dmamin=35012 largest=31744 minlargest=31744
I (156245) otaheap: pct free=93924 min=42776 dma=86160 dmamin=35012 largest=40960 minlargest=31744
I (156248) ota: Download took 28837 ms (64 KB/s)
I (156621) otaheap: done free=107800 min=42776 dma=100036 dmamin=35012 largest=49152 minlargest=31744
I (156623) ota: OTA Succeed, Rebooting...
```

### https-dyn-2

```
I (128643) otaheap: before free=44764 min=44764 dma=37000 dmamin=37000 largest=31744 minlargest=31744
I (128650) ota: BLE released, free heap 42880 -> 106388
I (128652) otaheap: released free=104828 min=42836 dma=97064 dmamin=35072 largest=49152 minlargest=31744
I (129457) otaheap: connected free=96620 min=42820 dma=88856 dmamin=35056 largest=47104 minlargest=31744
I (132429) otaheap: pct free=67748 min=42820 dma=59984 dmamin=35056 largest=31744 minlargest=31744
I (135204) otaheap: pct free=67764 min=42820 dma=60000 dmamin=35056 largest=31744 minlargest=31744
I (138007) otaheap: pct free=67748 min=42820 dma=59984 dmamin=35056 largest=31744 minlargest=31744
I (140964) otaheap: pct free=67760 min=42820 dma=59996 dmamin=35056 largest=31744 minlargest=31744
I (143752) otaheap: pct free=67748 min=42820 dma=59984 dmamin=35056 largest=31744 minlargest=31744
I (146488) otaheap: pct free=74816 min=42820 dma=67052 dmamin=35056 largest=31744 minlargest=31744
I (149268) otaheap: pct free=65740 min=42820 dma=57976 dmamin=35056 largest=31744 minlargest=31744
I (151921) otaheap: pct free=67792 min=42820 dma=60028 dmamin=35056 largest=31744 minlargest=31744
I (154550) otaheap: pct free=67780 min=42820 dma=60016 dmamin=35056 largest=31744 minlargest=31744
I (157015) otaheap: pct free=93976 min=42820 dma=86212 dmamin=35056 largest=47104 minlargest=31744
I (157018) ota: Download took 27508 ms (67 KB/s)
I (157387) otaheap: done free=107872 min=42820 dma=100108 dmamin=35056 largest=49152 minlargest=31744
I (157390) ota: OTA Succeed, Rebooting...
```

