*this document is an LLM generated placeholder*

# BLE BMS client: first hardware test and heap cost (2026-12-13)

Firmware 0d58ab4a (`CONFIG_FUGU_WITH_BLE_BMS`), bench139c (vconv plant, on havan's USB, in the converter cabinet)
against the caravan ANT BMS `20:A1:11:02:23:45` (ANT-20PHB0TB120A, sw 20PHUB00-211026A). batmon-ha (HA add-on
`local_batmon`) was stopped 15:11:00–15:19:09 CET so the BMS accepted the connection (Fab, this session).

## Function

| Check | Result |
|---|---|
| scan → connect | 2 s, MTU 136 |
| polling (poll_s 2) | 17 samples in 34 s, 0 bad frames, 0 timeouts; 2 B dropped per frame = the `AA 55` trailer (expected since the ANT framing change) |
| values vs batmon's first sample after restart | 26.70 V / −1.60 A / 211.3 of 245 Ah / cells 3.313–3.342 V vs batmon 26.7 V / −1.60 A / 211 of 245 Ah / 3.312–3.341 V. SoC 87 % (BMS field) vs batmon 86.2 % (charge ÷ capacity) |
| current sign | +16.80 A while charging, −1.60 A under load |
| temperatures | both probes absent (NaN); no temperature source declared (review fix) |
| charger feed, `bms_source=ble` | `status`: `vcell_high=3.342V (ok, 1s ago)`, `ibat=-1.56A (ok)`, `ahSinceFull` from the BMS |
| stale path | `svc off bms` at 14:18:38 UTC; 14:21:37 `Cell Voltage n/a, gliding vpPin 27.714V -> 28.400V over 5000ms, then to the fallback` (180 s) |
| `bms scan 8` | `20:a1:11:02:23:45 -61 dBm ANT-BLE20PHUB svc ffe0 jk ant`, plus fugu-fry, fugu-flat and one unnamed device |

## Defect: no notifications while the console's pairing window is open

After a `restart` with `bms_source=ble` the client connected 5 times but received 0 bytes (40 request timeouts;
each link dropped after 30 s without a sample, then 5–20 s retry backoff) until uptime ~302 s, when the boot pairing window (300 s) closed; the next link delivered at
once.

Mechanism: NimBLE drops every received notification and indication on an unencrypted link while the host-wide
`ble_hs_cfg.sm_sec_lvl >= 2` (`components/bt/host/nimble/nimble/nimble/host/src/ble_att_svr.c:3199` notify,
`:3408` indicate). The console's `secApply()` (`src/ble/console_ble.cpp`) sets `sm_sec_lvl` to 4 while the pairing
window is open, new bonds need a passkey (`ble_security=passkey`, or the first-bond latch is set: a bond exists,
the NVS flag `ble_bonded` survived the bonds, or the store is unreadable) and a passkey is usable (`pkReady()`: a
code, not locked out by failed attempts); to `BLE_SM_LVL` (0 in our builds) for the first Just Works bond; and to 1
when the window is closed or no passkey is usable. NimBLE's pairing-request checks (`ble_sm.c:2026`, `:2033`,
`:2120`) read the same field. With `ble_security=none` it stays 0. A BMS link is unencrypted, so on bench139c
(latch set, 2 bonds) the BMS feed is blind during the boot window (`pair_window_s`, default 300 s, 0 = none) and
during every `ble pair` window. The cell data the charger holds expires 180 s after the last sample, so the fallback
starts then; after the window closes, samples resume with the next successful link (retry backoff up to 120 s). The first test run worked only because the window had
closed long before (uptime 823 s).

## Heap

Same config for both images: `sdkconfig.defaults;sdkconfig.d/vconv_s3` + `HA_BMS` + `EXTPORT` (bench139c's hvA2
config), BLE on, BMS_ADV off; built from 0d58ab4a with and without `CONFIG_FUGU_WITH_BLE_BMS`. `heap` command over
MQTT, bytes, free / min-ever:

| Image, state | uptime | INTERNAL | DMA |
|---|---|---|---|
| baseline, after OTA boot | 193 s | 24724 / 17036 | 18520 / 9272 |
| baseline | 752 s | 24724 / 15748 | 16960 / 7984 |
| BLE_BMS, service off, after OTA boot | 211 s | 14988 / 6396 | 7224 / 428 |
| BLE_BMS, service off | 771 s | 16820 / 4600 | 7496 / 428 |
| BLE_BMS, connected (same boot) | ~860 s | 15244 / 4600 | 8732 / 428 |
| BLE_BMS, connected + feeding, after `restart` | 390 s | 15088 / 9900 | 7324 / 2136 |

- Free heap with the service off, matched rows (193 vs 211 s, 752 vs 771 s): INTERNAL −9.7 KB and −7.9 KB
  (9736 B, 7904 B), DMA −11.3 KB and −9.5 KB (11296 B, 9464 B). DMA-capable memory is part of internal RAM on the
  S3, so the two columns must not be added; they need not change by the same amount either (internal regions
  without DMA capability exist).
- Static DIRAM of these two bench builds differs by 5824 B (size report of `build/b139-base` vs `b139-bms`), so
  roughly 2–4 KB of the INTERNAL loss is allocated at runtime. Which component allocates it (NimBLE host
  connection pools, controller with `CTRL_BLE_MAX_ACT` 3 → 5 and scan) was not traced.
- The connection cost is not isolated: between the service-off and connected snapshots of one boot INTERNAL free
  fell 1576 B and DMA free rose 1236 B, within the movement of asynchronous snapshots. Repeated matched off/on
  readings are needed.
- The lowest DMA min-ever, 428 B, occurred in the boot after the OTA (the minimum restarts at each boot, so it is
  not the download itself); its cause is not identified. After a plain restart it was 2136 B at 390 s. For
  comparison, littlefs writes failed on bench139c at a 1.5 KB min-ever (BMS_ADV soak, 12-10).
- fry/flat (fleet) run at 13–15 KB min-ever today. Subtracting a bench free-heap loss from fleet minima assumes
  matching workloads, so this does not prove the option fails there; it shows no demonstrated headroom. Holding it
  off the fleet image until a matched fleet-config measurement is justified.

## Open

- Pairing window vs BMS link (above): needs a design change in the console's pairing policy or an accepted blind
  window.
- Heap: candidates are `CTRL_BLE_MAX_ACT` 5 → 3 (BMS_ADV soak measured ~1.1 KB per step), giving up a separate
  console connection while the BMS link is up, or dropping other features in a BLE BMS build.
- Not tested: JBD, JK, Daly boards; OTA with the client connected; `bms_source` switching at runtime.
