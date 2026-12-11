---
title: Binary size
sidebar_position: 9
description: "This page lists the changes already made to shrink the firmware image and the ones still open."
---

# Binary size

*Original hand-written note: [doc/dev-notes/binary size.md](https://github.com/fl4p/fugu-mppt-firmware/blob/main/doc/dev-notes/binary%20size.md).*

This page lists the changes already made to shrink the firmware image and the ones still open. The 1.87 MB OTA slot
(1,871,872 B per slot, `partitions.csv`) is the hard ceiling for builds with `CONFIG_FUGU_WITH_BLE=y`. Inspect the image with `idf.py size`,
`idf.py size-components` and `idf.py size-files`.

## Size progression

The following table shows how each change moved the bin size and the free share of the OTA slot (BLE on, ESP32-S3).
The `WITH_*` names in it are the former environment flags, now `CONFIG_FUGU_WITH_*` Kconfig options.

| Stage                                                                                       |       Bin size |        Δ |       Free |
|---------------------------------------------------------------------------------------------|---------------:|---------:|-----------:|
| Pre-2026-05-25 baseline                                                                     |  1,803,008 B |      —   |       4 %  |
| + mbedTLS prune (curves / PEM-write / X509-CRL/CSR / SHA-512 / TLS_SERVER / SSL renegotiate) |              |          |            |
| + WiFi SoftAP=n, WPA3 (SAE / SAE-PK / SAE-H2E / OWE) off                                    |              |          |            |
| + Arduino selective compilation + 15 stubbed managed components                             |  1,709,968 B | **−91 KB** |     9 %  |
| + measure_coil gated behind WITH_MEASURE_COIL (default off)                                 |  1,695,936 B |    −14 KB |     9 %  |
| + per-file `-Os` on cold libmain TUs                                                        |**1,669,872 B** |    −25 KB | **11 %** |
| + rtcount `unordered_map` → fixed array (2026-05-30)                                        |              |    −80 KB | 8 %* |
| + `std::filesystem` → POSIX dirent (2026-05-30)                                             |              |    −62 KB | 12 %* |
| + `-Os` on 3 more cold TUs, component info logs off (2026-11-25, production config)         |  1,789,488 B |    −12 KB |  4.4 % |
| + error-name table off, arduino-esp32 logs errors only (2026-11-26, production config)     |  1,781,024 B |    −16 KB |  5.0 % |

Total saved: 133 KB (2026-05-25) + 142 KB (2026-05-30) = 275 KB (~14 % of the OTA slot).

\* The 2026-05-30 Δ values are A/B measurements (same build, change toggled). The absolute bin size is omitted because
that working tree carried other uncommitted changes, so its free % does not continue the 1,669,872 B lineage cleanly.
Re-measure the absolutes once these changes are on a clean tree.

## Done

The following changes predate the dated rounds below:

- Drop `<fstream>` from `src/conf/conf.h`. `std::ifstream` + `std::getline` pulled in `locale_init.o` and the entire
  classic-locale facet table for both `char` and `wchar_t` (`wlocale-inst.o`, `locale-inst.o`, `cxx11-*`). `fopen`/`fgets`
  replace them. Saved ~166 KB.
- Drop `<sstream>` / `std::stringbuf` everywhere. The image doesn't link on xtensa-esp-elf 14.2 without this
  (`undefined reference to 'basic_stringbuf_nop'`).
- `CONFIG_LWIP_IPV6=n`: `~15–20 KB`. The source has no `AF_INET6`/`in6_*`.
- `CONFIG_LIBC_NEWLIB_NANO_FORMAT=y`: `~37–46 KB`. All `src/` format strings were first audited for `%hh*`/`%ll*`,
  which newlib-nano silently misparses.
- `CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_SILENT=y` (`sdkconfig.defaults`): `assert()` still aborts with a backtrace
  and coredump, but without the file/line/expression strings in flash. Estimated `~5–15 KB`, not measured.
- Make sprofiler build-time optional: `~10 KB`. The option is `WITH_SPROFILER=1` (now `CONFIG_FUGU_WITH_SPROFILER`).
  When it is unset, the top-level CMakeLists sets `EXCLUDE_COMPONENTS esp32-semihosting-profiler`.

### Feature pruning

Round of 2026-05-25. Files changed: `sdkconfig.defaults`, `CMakeLists.txt`, `main/idf_component.yml`.

This round pruned unused IDF and Arduino features and fixed the build breaks that the pruning caused:

- mbedTLS prune. The firmware uses TLS only as a client (HTTPS OTA, MQTT over TLS), so this disabled `TLS_SERVER`,
  `SSL_RENEGOTIATION`, `SERVER_SSL_SESSION_TICKETS`, `PKCS7`, `SHA512`, `ECDSA_DETERMINISTIC`, `PEM_WRITE`,
  `X509_CSR/CRL_PARSE`, `PK_PARSE_EC_{EXTENDED,COMPRESSED}`, `ECDH_{ECDSA,RSA}`, `GCM_SUPPORT_NON_AES_CIPHER`, and all
  curves except `SECP256R1`.
- `CONFIG_ESP_WIFI_SOFTAP_SUPPORT=n` and WPA3 (`SAE`, `SAE_PK`, `SAE_H2E`, `OWE_STA`) off. The firmware is STA-only
  and home APs are WPA2. arduino-esp32's `WiFiGeneric.cpp:298` still calls `esp_netif_create_default_wifi_ap()`
  unconditionally, so `main.cpp` has a weak inline stub returning `nullptr` to satisfy the link.
  `CONFIG_FUGU_WITH_PORTAL=y` turns SoftAP back on for the setup portal (`sdkconfig.d/portal`, WPA2 only).
- `CONFIG_ARDUINO_SELECTIVE_COMPILATION=y` with per-library opt-out. RainMaker, Insights, PPP, WiFiProv,
  OpenThread, Matter, WebServer, Zigbee, ESP-SR, SimpleBLE, BluetoothSerial, SD, SD_MMC, SPIFFS, FFat,
  NetBIOS, EEPROM, Ticker and ArduinoOTA are off. Kept: WiFi, Network, SPI, Wire, Update, HTTPClient, FS,
  LittleFS, AsyncUDP, DNSServer, ESPmDNS, NetworkClientSecure, Hash, Preferences and BLE.
- 15 managed components stubbed via `override_path: ../components/_idf_stubs/<name>` in `main/idf_component.yml`:
  `esp_rainmaker`, `esp_insights`, `esp_diagnostics`, `esp_diag_data_store`, `esp_modem`, `esp_rcp_update`,
  `esp_secure_cert_mgr`, `esp-sr`, `dl_fft`, `esp-zboss-lib`, `esp-zigbee-lib`, `esp-modbus`, `libsodium`, `qrcode`,
  `chmorgan/esp-libhelix-mp3`. Kept: `cbor`, `mdns`, `network_provisioning`, `rmaker_common`, `esp-dsp`,
  `led_strip`. Stubbing via `override_path` is needed because `EXCLUDE_COMPONENTS` doesn't apply to the IDF component
  manager's managed deps (see [Codebase specifics](#codebase-specifics)).
- arduino-esp32 REQUIRES patch in the top-level CMakeLists.txt. arduino-esp32's manifest is missing `esp_wifi`,
  `esp_event`, `esp_netif` and `network_provisioning`, even though its public `WiFi.h` → `WiFiType.h` transitively
  includes `esp_wifi_types.h` (and `WiFiGeneric.h` includes `network_provisioning/manager.h` when
  `CONFIG_NETWORK_PROV_NETWORK_TYPE_WIFI=y`, which auto-selects from `ESP_WIFI_ENABLED`). The strict-include checker
  tolerated this until the stubs broke the transitive chain. The build now injects the missing PUBLIC requires via
  `target_link_libraries(${arduino_lib} PUBLIC idf::esp_wifi …)`.
- ESPTelnet REQUIRES esp_wifi. The root cause is the same. Here the component's own REQUIRES list was the cleanest
  place to add it.
- `src/web/server.cpp` (since removed) trimmed from 36 lines of dead WebServer/SPIFFS/ArduinoOTA/AsyncTCP includes around one
  `MDNS.addService(...)` call to 6 lines.

### Measure-coil gating

In the same 2026-05-25 round, `WITH_MEASURE_COIL`, now `CONFIG_FUGU_WITH_MEASURE_COIL` (default off), drops `src/selftest/measure_coil.cpp` (~11 KB), the `measure-coil` console command, and the
`isMeasuring()` guards in `cli.cpp` / `main.cpp`. Together these shrank the image by 14 KB (1,709,968 → 1,695,936 B). It is a bench-only tool ported from `etc/measure_coil.py`. To run
coil sweeps on the bench, enable it with `idf.py menuconfig` (`CONFIG_FUGU_WITH_MEASURE_COIL`) or the `sdkconfig.d/measure_coil` fragment, then
`idf.py build`.

### Per-file optimization

In the 2026-05-25 round, per-file `-Os` on cold libmain TUs saved ~25 KB with no measurable RT regression.
`main/CMakeLists.txt` applies `set_source_files_properties(... COMPILE_OPTIONS "-Os")` to these sources:

- `console/cli.cpp`, the cold parts split out of `main.cpp` (below), `selftest/bflow_test.cpp`, `sync/bsync.cpp`,
  `adc/sensor_setup.cpp`, `adc/noise_fp.cpp`, `console/logging.cpp`, `util.cpp`, `viz/lcd.cpp`, `console/console.cpp`,
  `conf/conf.cpp`, `conf/conf_hash.cpp`, `conf/conf_stage.cpp`, `mqtt/alert.cpp`, `sys/heap_diag.cpp`,
  `sys/boot_diag.cpp`, `sys/no_tls.cpp`, `rt/rt.cpp` and `math/float16.cpp`
- the enabled network sources (`NETW_SRC`: telemetry, mqtt, `sys/ota.cpp`, `net/ha_find.cpp` and the optional telnet, TLS console, scope,
  FTP, HTTP conf, Home Assistant and MQTT telemetry files)
- the BLE sources (`BLE_SRC`: console_ble and the optional BLE telemetry, advertising and Improv files)
- the telemetry core (`tele_core`, `tamp_compress`)
- `measure_coil.cpp`, `usb/*.cpp` and `sys/pwr_knobs.cpp` when enabled

Since then, the top-level `CMakeLists.txt` also compiles the core-0-only components (`bt`, `lwip`, `mdns`, `littlefs`,
`wpa_supplicant`, `mqtt`, the HTTP/TLS stack, `esp_wifi`, `esp-ota-ble` and others, list `FUGU_OS_COMPONENTS`) and
arduino-esp32 with `-Os`. arduino-esp32's I2C, Wire, GPIO, misc and peripheral-manager sources, which the RT loop
calls, stay at `-O2`.

### Component info logs

The top-level `CMakeLists.txt` defines `LOG_LOCAL_LEVEL=ESP_LOG_WARN` for every component except `main` and
`espcoredump`. Their `ESP_LOGI`/`ESP_LOGD` call sites and format strings compile out (about 6 KB): the IDF boot
banner (app version, chip revision, segment list) and the info lines of Wi-Fi, lwIP, DHCP and HTTPS OTA.
Errors and warnings stay, and so does every `ESP_LOGI` of the firmware itself (`main`), which forms the console log.
`espcoredump` is exempt so that the dump-save lines (`Save core dump to flash...`, the coredump stack margin) still
appear on a panic. The `log <tag> info` console command cannot raise a capped component above `warn`.

### Error names and arduino logs

The production config (`sdkconfig.d/fleet`) sets `CONFIG_ESP_ERR_TO_NAME_LOOKUP=n` and
`CONFIG_ARDUHAL_LOG_DEFAULT_LEVEL_ERROR=y`, 16 KB together. Without the name table, ESP-IDF's `esp_err_to_name()`
returns `UNKNOWN ERROR` for every code, so the link wraps it (`-Wl,--wrap=esp_err_to_name`, `src/util.cpp`) to return
the code instead: `err 0x105`, `err -1` for `ESP_FAIL`, and `ESP_OK`. The wrapper covers every caller, IDF components
included, and keeps the last four results in static buffers, so a log line stays readable as long as it formats at
most four codes. arduino-esp32's `log_w` warnings are compiled out; its errors stay.

These files keep `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF`): `main.cpp` (hosts `loopRT`), `mppt.cpp`
(`mppt.update` per ADC sample), and `adc/adc_esp32_cont.cpp` (DMA ISR helpers). The cold parts split out of
`main.cpp` (`setup.cpp`, `lf_tasks.cpp`, `net/net_loop.cpp`, `sys/idle_profile.cpp`, `sys/boot_confirm.cpp`) compile `-Os`.

Identical string literals are merged across translation units: GCC emits them into mergeable sections and the linker
keeps one copy. Until 2026-12-01, `main/CMakeLists.txt` compiled the app with `-fno-merge-constants`, which put each
object's literals in its plain `.rodata`. Every source file using an inline function then carried its own copy of
that function's strings, even when the linker dropped the duplicate code. Dropping the flag saved 12.6 KB on the
fleet build (see [string merging and layout](#string-merging-and-layout)).

`ConfFile` keeps only small accessors inline; its file I/O, parsing and warnings live in `conf/conf.cpp`. That move
saved 15 KB on the fleet build while the flag was still set, 6 KB of it strings. With merging on, moving code out of a
header only saves duplicated inlined code.

### STL template removal

The 2026-05-30 round removed STL templates that no other TU shares:

- Drop `std::filesystem` (`src/main.cpp`, `src/console/cli.cpp`): `~62 KB` (measured 8 % → 12 % free this build).
  Two trivial directory operations (the `main.cpp` conf-dir listing on a bad board.conf and the `cli.cpp` `ls` console
  command) used `std::filesystem::{exists,directory_iterator,file_size}`. `std::filesystem::path` is built on
  `<codecvt>` (wchar UTF-8↔UTF-16), which pulled `locale-inst.o` (the single largest libstdc++ object) and the entire
  wide-char locale, iostream and sstream cascade. The replacement is POSIX `opendir`/`readdir`/`stat`, which the
  littlefs VFS supports. After the swap, `fs_path.o`, `ios.o`, `iostream-inst.o`, `sstream-inst.o`, `codecvt` and
  `wlocale` all went to 0 refs.

  This is the same trap as the earlier `<fstream>`/`<sstream>` bans. One `std::filesystem` use pulls in the locale
  code, so grep for `std::filesystem` to keep it out. The dead `<iostream>` include in `tele/scope.h` has since been
  removed as well.

- Drop `std::unordered_map` from `rtcount` (`src/rt/rt.{h,cpp}`): `~80 KB` (measured 4 % → 8 % free this build).
  The per-section profiler keyed its stats by `const char*` in an `unordered_map`, which instantiated the whole
  hash-table and node-allocator template. Its `operator[]` also heap-allocated on a first-seen key from the RT core, and
  once tripped a TLSF heap assert in the middle of `mppt.update()`. The replacement is a fixed `rtcount_entry[64]` table
  matched by interned-literal pointer and appended via an atomic index. It uses no heap, looks up faster, and drops the
  template code. Most of the saving is libstdc++ hashtable code that no other TU pulls in.

- `ConfFile` `unordered_map<string,string>` + `unordered_set<string>` → flat `vector<pair>` (`src/conf/conf.h`):
  only `~3.4 KB` (measured), much less than estimated. Other TUs already pull in `std::string`, `std::vector` and the
  string-hashing helpers, so only the `<string,string>`-specific hashtable code dropped. Removing a hashtable only pays
  when its key/value types aren't already instantiated elsewhere. The `const char*`-keyed one (rtcount) was unique and
  saved 80 KB, and the `string`-keyed one wasn't.

  The change was kept for the boot-heap benefit. It removes the per-key `malloc` the hashtable did while parsing each
  conf at boot (now a few `vector` reallocs), and a linear scan over ~10–20 keys is fast enough.
  `add()`/`addFast()`/the in-mem ctor now take `std::initializer_list`, so the `{{k,v},…}` call sites are unchanged.
  - `_Rb_tree` (467 map refs in the image) comes from arduino-esp32's BLE (`BLEDescriptorMap`/`BLECharacteristicMap`
    use `std::map`), not from firmware code. BLE needs it, and it cannot be removed without patching the vendor
    library.

### ADC driver gating

From the 2026-10-08 round, `CONFIG_FUGU_WITH_INA226` / `CONFIG_FUGU_WITH_ADS` (default on) gate the INA226 and ADS1x15 backends with their init
self-tests. On boards that use the internal ADC, turning both off saves ~13 KB (1,571,168 → 1,557,424 B, ESP32-S3).

### TLS gating

Also from the 2026-10-08 round, `CONFIG_FUGU_WITH_HTTPS` (default off) gates the TLS client. When it is off, `sdkconfig.defaults` sets
`CONFIG_ESP_HTTP_CLIENT_ENABLE_HTTPS=n` and `CONFIG_MQTT_TRANSPORT_SSL=n`, nothing attaches the mbedTLS CA bundle, and
only `http://` OTA and `mqtt://` brokers work. When it is on, it selects both options and
`CONFIG_MBEDTLS_CERTIFICATE_BUNDLE`, and OTA (`src/sys/ota.cpp`), `curl` and MQTT (`src/mqtt/mqtt.cpp`) verify the
server against the CA bundle. The option adds about 72 KB of flash, most of it the CA bundle.

Since 2026-11-30 a build without the option also drops the mbedTLS client, about 68 KB. `sdkconfig.defaults` sets
`CONFIG_ESP_TLS_CUSTOM_STACK=y`, and `src/sys/no_tls.cpp` registers a stub stack: plain TCP (`mqtt://`, `http://`)
still runs through esp-tls, and a TLS connection fails with `no TLS in this build (CONFIG_FUGU_WITH_HTTPS)`.
`CONFIG_FUGU_WITH_HTTPS=y` appends `sdkconfig.d/tls`, which puts esp-tls back on mbedTLS. The firmware-build CI fails
the production build when the mbedTLS client is linked again.

## Candidates (not applied)

The following options remain open, grouped by how invasive they are.

### Code-level STL bloat

These candidates follow the same pattern as the 2026-05-30 wins: a heavy template that no other TU shares. Find them
with `grep -rn 'std::unordered_map\|std::map\|std::function\|std::filesystem\|std::to_string\|<iostream>\|<sstream>\|<fstream>\|<regex>' src/`,
then check the "Archive member included because of file" section of `build/fugu-firmware.map` to see what each one
pulls in.

- `std::function` (23 mentions in `src/`, 2026-12): unverified, partly invasive. Each distinct signature instantiates a
  type-erasure thunk and a vtable. The ADC `SampleCallback` (`std::function<void(uint8_t,float)>`) is on the RT path, so
  replacing it with a function pointer or template saves both size and time. The `void()`/`float()` ones
  (`enqueue_task`, virtual-sensor reads) are easy swaps to function pointers. Do this opportunistically.
- `std::to_string` (`adc/adc_esp32_cont.h`, `util.cpp`, `mqtt/HAMqttDevice.cpp`, `tele/telemetry.cpp` and a few network files): small now that the locale cascade is gone
  (`to_string` uses `__to_chars`, not locale). Replace it with `snprintf` only if a TU shows up large in size-files.

### Bigger levers

These options need verification before they are applied.

- Global `CONFIG_COMPILER_OPTIMIZATION_SIZE=y`. On the production config (2026-11-25) it saves 88 KB, of which 58 KB
  comes from libmain and 30 KB from the components still at `-O2` (measured with `-DFUGU_MAIN_COPTS=-O2`). Those
  components include the RT-path code that the `-Os` component list leaves out on purpose: `freertos`, the ADC and
  GPIO drivers, the HAL, and arduino-esp32's I2C sources. The safer form adds `-Os` only to core-0-only components
  still missing from `FUGU_OS_COMPONENTS`. mbedtls is not one of them: its libraries already build with `-Os`, and
  adding it again changed the image by 16 B. Before flipping the global default, measure
  `rtcount` numbers before and after, and override `-O2` on `main.cpp / mppt.cpp / adc/adc_esp32_cont.cpp` plus any
  IDF code on the sample-to-PWM path (likely `esp_adc/esp_adc_continuous.c`, parts of `freertos`, the ADC continuous
  ISR).
- `-fno-asynchronous-unwind-tables` saves almost nothing: 320 B on libmain (production config, 2026-11-27). The
  image holds 40 KB of `.eh_frame` in total, 39 KB of it from C++ archives (libmain 21.9 KB, arduino-esp32 10.1 KB,
  nvs_flash 2.7 KB). With `-fexceptions` on, GCC keeps those unwind tables because a throw has to unwind through
  every frame, so the flag only drops tables of C code.
- Disable `-fexceptions` globally and rewire `service.h` / `cli.cpp` / `main.cpp` try-catches as error returns:
  `~60–80 KB` (drops `libstdc++.a`'s 66 KB `.rodata` exception unwind tables). The work is mechanical but invasive.
  Every `throw std::runtime_error(...)` in conf / sensor_setup / buck / mppt construction / ADC init would have to
  become a returned bool or `std::optional`. It is worth doing only after the other options are used up. The
  `.eh_frame` part of that saving is at most the 40 KB above.

### Config options

Measured one at a time on the production config (`sdkconfig.d/fleet`, 1,802,032 B, 2026-11-25):

| Option | Saved | Cost |
|---|---|---|
| `CONFIG_FUGU_WITH_FTP=n` | 15.9 KB | No FTP access to littlefs |
| `CONFIG_FUGU_WITH_LEDC=n` | 11.4 KB | No fan PWM, no `anaw` |
| `CONFIG_FUGU_WITH_SCOPE=n` | 7.9 KB | No ADC scope stream |

Compiling out the IDF info logs (11.5 KB in this series) has since been applied, see
[Component info logs](#component-info-logs). A global `CONFIG_LOG_MAXIMUM_LEVEL_WARN=y` saves 41.6 KB but also compiles
out every `ESP_LOGI` of the firmware, so `svc log <name> info` has nothing left to show.

The two smaller config levers, remeasured with the info logs off (1,794,160 B, 2026-11-26), are both applied now
(see [Error names and arduino logs](#error-names-and-arduino-logs)):

| Option | Saved | IROM |
|---|---|---|
| `CONFIG_ESP_ERR_TO_NAME_LOOKUP=n` | 7.9 KB | moves down a page |
| `CONFIG_ARDUHAL_LOG_DEFAULT_LEVEL_ERROR=y` | 7.8 KB | stays, 928 B shrink margin left |
| both | 16.2 KB | moves down a page, 6.8 KB growth margin left |

DROM could shrink by only 5,104 B there before IROM moves. A cut that removes more rodata moves IROM down a page, and
the next OTA rewrites the whole [image layout](#image-layout) once.

## Measuring variants

`etc/size-variants.sh` builds the base config and each variant into `build/sz/<name>/` and prints the image size, the
change against the base, the free space in the app partition and the [image layout](#image-layout) margins:

```bash
etc/size-variants.sh -j 4 noftp:CONFIG_FUGU_WITH_FTP=n \
    'logsplit:CONFIG_LOG_MAXIMUM_LEVEL_WARN=y,CONFIG_LOG_DEFAULT_LEVEL_WARN=y,COPTS=-DLOG_LOCAL_LEVEL=3'
```

A variant is `name:ITEM,ITEM...`, each item a `CONFIG_*=value` line for an sdkconfig fragment layered on the base
(`--base`, default `sdkconfig.defaults;sdkconfig.d/fleet`) or `COPTS=<options>` for libmain only. `COPTS` sets the
CMake cache variable `FUGU_MAIN_COPTS` (a `;` list), which any build accepts:
`idf.py -B build/x -DFUGU_MAIN_COPTS="-O2;-DLOG_LOCAL_LEVEL=3" build`. Per-file options in `main/CMakeLists.txt`
come later on the command line and still win. `OS=<targets>` puts more CMake targets at `-Os` through the cache
variable `FUGU_OS_TARGETS` (configure fails on a name that is not a target).

## Image layout

The app image keeps rodata (DROM) and code (IROM) in separate flash-mapped segments. esptool places IROM at the first
file offset after DROM that is congruent to its address modulo the 64 KB MMU page, and fills the gap with RAM
segments. Once DROM grows past that page edge, IROM moves a whole page up; once DROM shrinks below the previous edge,
it moves a page down. Either move changes nearly every IROM sector, so the next differential OTA rewrites the whole
image.

`etc/idf-devtools/image_layout.py <build dir>` prints the IROM offset and how far DROM may still grow or shrink:

```
build/fleet/fugu-firmware.bin: 1756576 B (0x1acda0), 115296 B free of 0x1c9000
  IROM at 0x50018 (page 5): DROM len 0x49f7c may grow 24672 B / shrink 40832 B before IROM moves a page
```

The firmware-build CI runs it on every build, warns when DROM is within 4 KB of either edge, and fails the production
build when IROM leaves its pinned offset (`--expect-irom`, currently 0x50018) or less than 32 KB of the
partition is free. When a change moves IROM on
purpose, update `--expect-irom` in `.github/workflows/firmware-build.yml`. `etc/fleet-build.sh` prints the same lines.

### String merging and layout

The linker gathers all mergeable string literals into one pool near the start of DROM. A new or changed string
resizes that pool and shifts the rodata behind it, so more 4 KB sectors differ from the previous build. That churn
only costs time for an updater that skips unchanged sectors, such as the BLE delta-OTA receiver or incremental serial
flashing; an HTTP `ota <url>` writes the whole image anyway.

The app was built with `-fno-merge-constants` to avoid that churn, at the cost of duplicated strings. Measured on
the fleet build of 2026-12-01:

| | Image | One-string edit: sectors changed | DROM growth margin |
|---|---|---|---|
| `-fno-merge-constants` | 1,717,568 B | 51 / 420 | 19.3 KB |
| merging on (current) | 1,704,960 B | 119 / 417 | 36.0 KB |

Merging is on because image size is the tighter limit.

## Finding STL template bloat

A single innocuous STL use can pull in a large libstdc++ object that nothing else shares, and removing that one use
drops the whole chain. Both 2026-05-30 wins (`unordered_map`, `std::filesystem`) were found with these steps:

1. Grep the suspects:
   `grep -rn 'std::unordered_map\|std::map\|std::function\|std::filesystem\|std::to_string\|<iostream>\|<sstream>\|<fstream>\|<regex>\|std::shared_ptr' src/`.
2. Ask the linker why a heavy object is in the image. `build/fugu-firmware.map` has an
   "Archive member included because of file (symbol)" section, which lists each pulled `libstdc++.a(foo.o)` with the
   object and symbol that referenced it. Walk the chain back to the first non-libstdc++ object (a firmware TU). That
   object is the trigger. Example: `fs_path.o ← main.cpp.obj (std::filesystem::path::...)` → `codecvt` → `locale-inst.o`.
3. Confirm the cascade dropped. After the change, `grep -c '<obj>.o' build/fugu-firmware.map` should read `0` for
   the whole chain (`fs_path.o`, `locale-inst.o`, `iostream-inst.o`, `sstream-inst.o`, …). 0 refs ⇒ the member is no
   longer linked.
4. A/B the bin size on the same tree (toggle the change), since absolute sizes drift with other edits.

The largest offenders on xtensa-esp-elf 14.2 fall into two groups:

- Anything that instantiates `std::locale` (`<iostream>`/`<sstream>`/`<fstream>`/`std::filesystem::path` via
  `<codecvt>`). It pulls `locale-inst.o` and the wide-char facet table (~100 KB+).
- Node-based containers (`unordered_map`/`map`/`unordered_set`). They pull hashtable or rb-tree code plus allocator code per
  key/value type.

Prefer `fopen`/`fgets`, POSIX `dirent`, `snprintf`, and flat `vector<pair>` over the STL equivalents.

## Codebase specifics

- `EXCLUDE_COMPONENTS` doesn't reach managed components. It only works for components from `EXTRA_COMPONENT_DIRS`
  and top-level `components/`, because the IDF component manager registers managed deps independently. To exclude
  managed deps from the build, use `override_path` to an empty stub directory.
- Stubs need matching directory names. `override_path` swaps the path, but the resolved component still has to be
  registered under the original name (`espressif__esp-modbus`) because other components reference it in
  `REQUIRES espressif__esp-modbus`. Each overridden component therefore needs its own stub directory.
- `-fexceptions` has to stay global as long as `service.h`'s try/catch is included widely. The cost is the 66 KB of
  unwind data in `libstdc++.a` and the 22 KB in libmain.
- `esp_idf_size` attributes ~185 KB of `.rodata` to `esp_app_desc.c.obj`. This is a tooling artifact: unowned
  `.rodata` is attributed to the first object alphabetically. The actual `.obj` content is ~1 KB. Ignore that row in
  size-files.

## Earlier matrix build

The following table shows the image size for each target and feature combination before the 2026-05-25 changes. The
column names are the former environment flags; `etc/matrix_build.sh` now seeds `CONFIG_FUGU_WITH_BLE` and
`CONFIG_FUGU_WITH_NETW` through a per-variant sdkconfig fragment.

```
  ┌─────────┬──────────┬───────────┬─────────────┬───────────────────┐
  │ target  │ WITH_BLE │ WITH_NETW │    size     │   Δ vs baseline   │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32s3 │ 1        │ 1         │ 1,804,032 B │ baseline          │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32s3 │ 0        │ 1         │ 1,552,432 B │ −252 KB (BLE)     │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32s3 │ 1        │ 0         │ 1,515,776 B │ −288 KB (NETW)    │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32s3 │ 0        │ 0         │ 1,255,136 B │ −549 KB (both)    │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32   │ 1        │ 1         │ 1,790,096 B │ 4% partition free │
  ├─────────┼──────────┼───────────┼─────────────┼───────────────────┤
  │ esp32   │ 0        │ 1         │ 1,534,720 B │ —                 │
  └─────────┴──────────┴───────────┴─────────────┴───────────────────┘
```

Re-run `etc/matrix_build.sh` after the 2026-05-25 changes to refresh this table.
