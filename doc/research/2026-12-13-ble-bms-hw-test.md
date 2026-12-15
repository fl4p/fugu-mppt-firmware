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

## Defect: no notifications while the console's pairing window is open (fixed 2026-12-14)

After a `restart` with `bms_source=ble` the client connected 5 times but received 0 bytes (40 request timeouts;
each link dropped after 30 s without a sample, then 5–20 s retry backoff) until uptime ~302 s, when the boot pairing window (300 s) closed; the next link delivered at
once.

Mechanism: NimBLE's regular notification and indication handlers drop the value on an unencrypted link while the host-wide
`ble_hs_cfg.sm_sec_lvl >= 2` (`components/bt/host/nimble/nimble/nimble/host/src/ble_att_svr.c:3199` notify,
`:3408` indicate; the Multiple Handle Value Notification handler at `:3215` has no such check). The console's `secApply()` (`src/ble/console_ble.cpp`) sets `sm_sec_lvl` to 4 while the pairing
window is open, new bonds need a passkey (`ble_security=passkey`, or the first-bond latch is set: a bond exists,
the NVS flag `ble_bonded` survived the bonds, or the store is unreadable) and a passkey is usable (`pkReady()`: a
code, not locked out by failed attempts); to `BLE_SM_LVL` (0 in our builds) for the first Just Works bond; and to 1
when the window is closed or no passkey is usable. NimBLE's pairing-request checks (`ble_sm.c:2026`, `:2033`,
`:2120`) read the same field. With `ble_security=none` it stays 0. A BMS link is unencrypted, so on bench139c
(latch set, 2 bonds) the BMS feed is blind during the boot window (`pair_window_s`, default 300 s, 0 = none) and
during every `ble pair` window. The cell data the charger holds expires 180 s after the last sample, so the fallback
starts then; after the window closes, samples resume with the next successful link (retry backoff up to 120 s). The first test run worked only because the window had
closed long before (uptime 823 s).

### Fix and retest (2026-12-14)

`secApply()` now holds level 4 for the window as before, except while a BMS link is up: then 4 holds only while a
console link is connected and has not passed `encAudit` (`consoleUp && !auditOk`), else 1. The BMS client calls
`bleSecApply()` on its connect and disconnect. Builds without BLE BMS behave as before.

- Pairing enforcement: a Pairing Request arrives only on a connected console link, normally before its audit, so it
  meets level 4. Two exceptions, both refusals (fail closed): a re-pairing on an audited link, and, with the BMS link
  up, a request that arrives before NimBLE delivers CONNECT (`CONFIG_BT_NIMBLE_DEFER_CONN_EVENTS_UNTIL_CONNECT=y`
  holds CONNECT, and with it `onConnect`, until the remote version and features are read, but not SMP). Hosts that
  pair right after connecting (system settings, `bluetoothctl pair`) may need a second try then; ATT-triggered
  pairing is held until CONNECT and unaffected. Found by an independent review of the first version, which keyed
  on the console link alone and refused early requests in every build.
- A BMS that asks for pairing (Security Request, central side) meets the same global checks on its Pairing Response
  (`ble_sm.c:2223`): with no unaudited console link it sees level 1 instead of 4, so a response without MITM or SC
  is no longer rejected for that reason; the association method still follows the flags and IO capabilities. Its
  bond is deleted on ENC_CHANGE (return value unchecked, deletion not verified on hardware).
- Remaining blind case: an unpaired console client that stays connected while the window is open and a passkey
  usable. Nothing drops a plaintext console link, so a nearby central can hold the BMS feed silent until it
  disconnects or the window closes; the BMS client reconnects after `max(30 s, 5 × poll_s)` without a sample, and
  the charger runs on its stale-data fallback 180 s after the last one.
- `consoleUp`/`auditOk` describe one console link. With BLE BMS (`MAX_CONNECTIONS=2`) and no BMS link, two console
  links can coexist (NimBLE clears advertising before it delivers CONNECT, and the advertising recovery can restart
  it); a disconnect of one then clears `consoleUp` for the other, and a BMS link coming up refuses the other's later
  Pairing Request (fail closed). Pre-existing with two consoles: one audited link enables console output to every
  subscriber, as TX has no encryption property. Not reproduced on hardware.

Retest on bench139c (fleet-matched image below with the fix, ANT, batmon stopped 14:21:33–14:28:42 CET, latch set,
2 bonds, `pair_window_s` 300):

| Check | Result |
|---|---|
| boot window, no console client | uptime 100 s, window open 207 s, new bonds passkey: connected, 46 samples, 0 timeouts; `status` `vcell_high` 1 s old |
| unpaired console client (havan hci0, bleak, no pairing) 14:23:44–14:24:31 | samples stuck at 52, timeouts 7 → 13, BMS link dropped after 30 s and reconnected (error 534) |
| after that client disconnected | 64 samples at the next reading (21 s after the reported disconnect, readings not timestamped to the sample); 167 at 392 s |
| early-pairing refusal, passkey pairing with the fix | not tested (no phone or passkey-capable client in range) |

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
- fry/flat (fleet) ran at 12.0–12.2 KB min-ever after 12.5 h on 12-14 (`plans/heap-budget-ble-bms-2026-12-14.md`). Subtracting a bench free-heap loss from fleet minima assumes
  matching workloads, so this does not prove the option fails there; it shows no demonstrated headroom. Holding it
  off the fleet image until a matched fleet-config measurement is justified.

### Fleet-matched config (2026-12-14)

`sdkconfig.defaults;sdkconfig.d/fleet;sdkconfig.d/vconv_s3` (fleet options plus the plant simulator, MCPWM off),
built from 80e9ed35 plus the fix, with and without `CONFIG_FUGU_WITH_BLE_BMS`; bench139c with `bms_source=mqtt`
(the fleet image has no HA BMS), `tele` stopped (on fry/flat it runs). Static DIRAM +5744 B, image +39664 B.

| Image, state | uptime | INTERNAL | DMA |
|---|---|---|---|
| baseline | 215 s | 33228 / 27908 | 25464 / 20144 |
| baseline | 792 s | 32948 / 27272 | 25168 / 19508 |
| BLE_BMS, service off | 215 s | 23800 / 18492 | 16036 / 10728 |
| BLE_BMS, service off | 798 s | 23356 / 18492 | 15592 / 10728 |
| BLE_BMS, feeding (`bms_source=ble`, after `restart`) | 392 s | 23300 / 19024 | 15572 / 11260 |

- Free heap with the service off: −9428 B and −9592 B (INTERNAL), the minimum −9416 B and −8780 B. About 5.7 KB of
  it is static; the rest is allocated at runtime (not traced).
- The connection cost is not isolated: the feeding row comes from another boot with another `bms_source`. Its
  INTERNAL free heap is within 0.5 KB of the service-off rows; its minimum is 532 B higher.
- fry/flat ran at 12.2 / 12.0 KB INTERNAL min-ever after 12.5 h with `tele` on (12-14, heap-budget plan); fry's DMA
  min-ever was 8.0 KB that day. Subtracting this bench loss (8.8–9.4 KB) projects 2.6–3.4 KB INTERNAL and nothing
  left of DMA, assuming the loss transfers to the fleet workload, which is not measured. The fleet gate in that plan
  (min-ever ≥ 10 KB over ≥ 6 h with the feature on) is not met with that image.
- Update 2026-12-15: with BLE 5.0 off, `wifi.conf mdns=0` and stack trim 2 the gate is met for a scanning client, over 5.94 h (205 s short of 6 h). A soak of
  fry-brk1-1776-g0c0a9304 under the fleet workload (tele binary, FTP, telnet, scope, BMS client scanning for an
  absent ANT, a BLE console session every 30 min) held INTERNAL min-ever at 16548 B and DMA at 12384 B, no reboot
  (heap-budget plan, "6 h soak"). A BMS that connects and streams, BLE OTA and Wi-Fi loss were not part of that soak.

## Open

- Pairing window vs BMS link: fixed (above), except an unpaired console client that stays connected. Dropping
  unaudited console links after a timeout would close it but changes how lazily-pairing clients behave.
- Passkey pairing with the fix, and the early-request refusal, not yet tested with a phone.
- Heap: the idle and scanning budget is recovered by BLE 5.0 off and `mdns=0` (above). Still open: a soak with a
  connected, streaming BMS, and `tasks` stack high-water after it.
- Not tested: JBD, JK, Daly boards; OTA with the client connected; `bms_source` switching at runtime.
