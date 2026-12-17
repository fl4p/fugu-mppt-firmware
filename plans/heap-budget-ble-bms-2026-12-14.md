*this document is an LLM generated placeholder*

# Heap budget for a BLE path to the BMS (plan, 2026-12-14)

## Goal

Free enough internal heap on the fleet image that one extra BLE role fits:

- BMS_ADV (passive scan for batmon adverts) costs ~4.5 KB free heap. On bench139c 2026-12-13, its min-ever fell
  from 9.6 to 1.6 KB within an hour.
- BLE_BMS (GATT client to the BMS) costs 8-10 KB free (ANT test 12-13).

Target: recover **≥ 8 KB** of steady free heap. Gate for fleet: min-ever ≥ 10 KB with the BLE feature on, over a
**≥ 6 h** soak. The 25-minute A/B runs understated the tail every time so far (pmini 12-02, BMS_ADV 12-13).

## Where we stand

fry/flat on 1728-g80e9ed35, 12.5 h uptime (2026-12-14, `bootinfo`):

| | free | min-ever | largest |
|---|---|---|---|
| fry | 23.0 KB | 12.2 KB | 13.3 KB |
| flat | 19.3 KB | 12.0 KB | 13.3 KB |

Already done: stack trim round 1 (b315d8e6, about −5 KB); msys_2 24→12 and MAX_ACT 6→3 (999686ec, +3.8 KB);
pmini off; telnet Nagle fix.
Breakdown reference: `plans/heap-breakdown-2026-11-23.md` (BLE ≈ 83 KB heap + 27 KB static, Wi-Fi ≈ 28.5 KB,
mqtt 17 KB, mdns 5.3 KB, tele 4.6 KB, binary wire +3.9 KB).

Unused stack today (high-water free bytes, `tasks`, fry / flat):

| task | stack | never used | candidate |
|---|---|---|---|
| mqtt_task | 8192 | 5560 / 5564 | 7168 (−1.0 KB); a ~6 KB stack overflowed in a transport-error storm |
| sys_evt | 4096 | 3308 / 3304 | 3072 (−1.0 KB); vprintf_mux logs on the caller's stack, see the logging-stack note |
| arduino_events | 4096 | 2904 / 2900 | 3072 (−1.0 KB) via `-DARDUINO_NETWORK_EVENT_TASK_STACK_SIZE` |
| btController | 3584 | 2828 / 2896 | none: IDF refuses less than `ESP_TASK_BT_CONTROLLER_STACK` |
| teleflush | 4096 | 2648 / 2644 | 3072 (−1.0 KB); pmini=1 used more (1692 left) |
| mdns | ~4.35 KB | 2216 / 2328 | see lever 2 |
| nimble_host | 4096 | 1840 / 1852 | 3584 (−0.5 KB) |
| loopRt, loopTask, esp_timer | trimmed in round 1 | 4.3-4.5 / 3.1 / 2.0 KB | leave: rare paths not exercised |

## Levers, in test order

1. **Stack trim round 2, ~4.5 KB.** The rows above. Keep ≥ 1.5 KB over the lowest high-water mark seen, with the
   known heavy paths exercised: Wi-Fi teardown/AP loss for mqtt_task and sys_evt; a tele restart with binary=1 for
   teleflush; BLE console connect plus OTA for nimble_host.
   **Result 2026-12-14 (committed with these sizes):** mqtt_task 7168, sys_evt 3072, arduino_events 3072. bench139c A/B, same
   sequence (HA restart, 2x `wifi off 1`), 47 min each: free 25.5 -> 28.6 KB (+3.1 KB, flat in both runs),
   min-ever 8.2 -> 12.9 KB (one dip each, likely noise). Stack left after the teardowns: 4632 / 2280 / 1876 B.
   teleflush (cut reverted after review, 53b2a3f6) and nimble_host (flat 1056 B free on 11-24) stay at 4096.
2. **mDNS, ~5.3 KB.** Users are host-side discovery (`etc/fugu/discover.py` browses `_scope._tcp`; `ota.py` and
   `fugu_console.py` use it) plus the telnet record. fry/flat are reached by MQTT, fixed DHCP leases and the NAT
   scan, so mDNS may be dispensable on the fleet. Option: a `tele.conf`/`board.conf` switch, off on fry/flat.
   **Fab's call**; measure the gain first.
3. **NimBLE 5.0 support off, unknown gain.** `BT_NIMBLE_50_FEATURE_SUPPORT=y` with `EXT_ADV` off. Variant G ran
   without it (console worked, crash unrelated); its heap share was never isolated.
4. **NimBLE event pool, ~1 KB.** `TRANSPORT_EVT_COUNT` 30 × 70 B. A peripheral needs few; a scanner (BMS_ADV) needs
   more for adv reports. Measure the drop count (`EVT_DISCARD`) under scan.
5. **Incoming ACL pool, ~2.5 KB.** `TRANSPORT_ACL_FROM_LL_COUNT` 34 × 255 B was raised from 24 on purpose, to
   hold a BLE OTA credit window (`plans/ota-radio-release-2026-11-23.md`). Going back to 24 means a smaller
   credit window in `etc/ota_ble.py`. Costs BLE OTA speed; BLE OTA is the fallback path. Test throughput.
6. **teleflush static buffers, 1.5-3.7 KB** held while the service is off, and the binary wire's +3.9 KB.
   Only worth it if 1-5 fall short.

Expected total from 1-4 alone: ~10 KB, with mDNS the largest single item.

## Method

- bench139c, a fleet-config image (`sdkconfig.d/fleet` + vconv + HA_BMS), one lever per image; same sequence per
  run: boot, one `svc off ha`/`svc on ha`, one BLE console connect, then a soak.
- Short screen: median of 8+ `heap` samples at 30 min, A/B against the unchanged image built the same day.
- Levers that pass the screen go together into one image: ≥ 6 h soak with the BLE feature (BMS_ADV or BLE_BMS)
  on, then `tasks` high-water. Gate as above.
- Then fry/flat (lock, announce, `ota_mqtt.py -n` first). Watch Influx `mppt.heap_min` daily for a week.

## Lessons from 2026-12-13

- Hold the bench lock only while you can answer the channel. A 2 h background wait got the lock force-released
  and the baseline soak was disturbed. Sample with a monitor that also surfaces channel messages, or post the
  expected end time and check in.
- Compare at equal uptime and with the same command sequence; one HA restart alone moved min-ever by ~8 KB.

## Open decisions for Fab

- mDNS on fry/flat: **decided 2026-12-15 (Fab): `wifi.conf mdns=0` is acceptable**; set it with the image that has the switch (619a58b1 on).
- Which BLE BMS path is the target, BMS_ADV (needs ~5 KB) or BLE_BMS (needs ~10 KB)? This decides whether
  levers 5-6 are needed at all.

## Results: levers 2-4 and MAX_ACT (2026-12-14, bench139c)

Images: `sdkconfig.defaults;sdkconfig.d/fleet;sdkconfig.d/vconv_s3` + `CONFIG_FUGU_WITH_BLE_BMS` (service off,
`bms_source=mqtt`), all from b0f12120 + the `sdkconfig.d/ble_bms` MAX_ACT change, one variable per image. One OTA
boot each, no console or BLE activity, `heap` 6× at 600-810 s uptime. Base hB: `CTRL_BLE_MAX_ACT=3`, median free
25.1 KB, min-ever 18.3 KB (INTERNAL). Log: `/tmp/heap_ab.jsonl` on the Mac (not kept).

| Image | Change vs hB | Static DIRAM | INTERNAL free | INTERNAL min-ever | DMA min-ever |
|---|---|---|---|---|---|
| hA | `CTRL_BLE_MAX_ACT=5` | 0 | −44 B | +424 B | +424 B |
| hC | `BT_NIMBLE_50_FEATURE_SUPPORT=n` | −3692 B (libbtdm_app IRAM) | +5372 B | +6506 B | +6506 B |
| hD | `TRANSPORT_EVT_COUNT` 30 → 15 | 0 | +1184 B | +2450 B | +2450 B |
| hE | mDNS not started (experiment patch) | 0 | +4904 B | +6060 B | +6060 B |
| hF | only `LE_CODED_PHY=n` | 0 | not run | | |

- MAX_ACT: no idle saving; the controller allocates per activity when one starts. The earlier "~1.1 KB per step"
  came from BMS_ADV soaks with a scan running. BLE BMS images now keep 3 (peak 3 live activities without
  WITH_BLE_ADV, see `sdkconfig.d/ble_bms`).
- BLE 5.0 off: the controller code it drops runs from IRAM, which shares DIRAM with the heap. It also drops the
  2M PHY the console requests after connect (`console_ble.cpp` `ble_gap_set_prefered_le_phy`); BLE OTA is no
  slower without it (below). Coded PHY alone saves nothing. Legacy scan and connect cover the BMS boards.
- Event pool: a non-discardable HCI event that finds no buffer asserts (`esp_nimble_hci.c:321`), i.e. reboots.
  Needs a stress test (BLE tele stream + console flood + BLE OTA) before use; min-ever gain partly noise.
- mDNS off: matches the ~5.3 KB estimate. Host-side discovery (`_scope._tcp`, telnet record,
  `homeassistant.local` lookup) goes with it.
- hC + hE together ≈ +10 KB free, about what BLE BMS costs (−9.4 KB); with stack trim 2 (+3.1 KB) the fleet would
  sit near today's 12 KB min-ever plus a few KB. Not yet combined, not soaked.

## BLE OTA throughput, BLE 5.0 on vs off (2026-12-15, bench139c)

Raw pushes (`etc/ota_ble.py -f --xform raw`) from havan's onboard adapter (hci0, CYW43455, BT 5.0, bonded by
passkey), MTU 247, 244-byte writes, alternating the receiver. Time from `OTAB READY` to the last byte sent.

| Push | Receiver | PHY | Bytes | Time | Throughput |
|---|---|---|---|---|---|
| 1 | hB (BLE 5.0 on) | 2M (`phy: done=1 tx=2 rx=2`) | 1774384 | 43.2 s | 41.1 kB/s |
| 2 | hC (BLE 5.0 off) | 1M | 1790176 | 40.8 s | 43.9 kB/s |
| 3 | hB | 2M requested (line not logged) | 1774384 | 40.1 s | 44.2 kB/s |
| 4 | hC | 1M | 1790176 | 40.7 s | 44.0 kB/s |

No difference: the push is paced by the receiver's credit window (flash writes), not by the PHY. Matches the
earlier flu measurement (2026-09-08, ~37 s either way, comment in `console_ble.cpp`). BLE 5.0 off costs the
console's 2M request only.

Side observations: the device's bond for havan hci1 (`0c:ef:15:47:4a:46`, listed under the A2 image at 09:04Z)
was missing after the MQTT OTA to hB: its first connect at 09:10Z logged `no bond, new bonds need the setup code`,
and `ble` listed one bond. Cause not traced (A2 = 1676 → hB = 1754 image change, or the store). The host tool then
hung in an acked command write for 10 min (bounded since esp-ota-ble ee88a32). Opening bench139c's USB-Serial-JTAG port on havan (Linux) with
pyserial reset the chip, also with DTR/RTS left untouched.

## Combined image hG: BLE 5.0 off + `wifi.conf mdns` switch (2026-12-15, bench139c)

hC's config plus the `mdns` key (this commit), built from e2ad9bbb. Same method as above (`heap` 6× at 620-820 s,
`bms_source=mqtt`, BLE BMS service off), one boot per setting, `restart` between them.

| Image, setting | INTERNAL free | INTERNAL min-ever | DMA min-ever | vs hB free / min-ever |
|---|---|---|---|---|
| hG, `mdns=1` (default) | 30540 B | 24564-25200 B | 16808-17444 B | +5.4 KB / +6.3-6.9 KB (= hC) |
| hG, `mdns=0` | 35540 B | 29616 B | 21860 B | +10.4 KB / +11.3 KB |

mDNS off adds +5.0 KB free and +4.4-5.1 KB min-ever on top of BLE 5.0 off, as hE predicted. Together they cover
the measured BLE BMS cost (−9.4 KB free, −8.8 to −9.4 KB min-ever, fleet-matched config): a BLE BMS image with both
would sit at about today's fleet heap (12.0-12.2 KB min-ever on fry/flat), plus stack trim 2 (+3.1 KB, landed as
4cf53b6b after hG was built). Bench idle only; the 6 h soak with the feature on is still the gate.

Function with `mdns=0`: `ha find` answers `mdns not running`, no `_telnet._tcp` record (zeroconf browse from havan),
telnet runs, `svc on scope` starts without an mDNS error. With `mdns=1`: `ha find` found Home Assistant, havan
resolved `bench139c._telnet._tcp`.

## 6 h soak, combined BLE BMS image (2026-12-15, bench139c)

Image hS, fry-brk1-1776-g0c0a9304: `sdkconfig.d/fleet` + `vconv_s3` + `CONFIG_FUGU_WITH_BLE_BMS`, i.e. stack trim 2,
BLE 5.0 off and the `mdns` switch. Fleet workload: tele on with `binary=1`, FTP, telnet and scope on, `wifi.conf
mdns=0`. BMS client enabled (`type=ant`) towards an absent address, so it scans 10 s and backs off 5-120 s
(`scanning` in 8 of 83 samples); `bms_source=mqtt`. Driver on havan (`~/bleota/soak.py`): `heap`, `bms`, `uptime`
over MQTT every 300 s, plus a BLE console session from hci0 every 1800 s (12 sessions, all answered). Fresh boot at
13:06Z, readings from 69 s to 21395 s uptime (5.94 h uptime, 5.92 h sampled), 83 rows; the driver's `done` row
at 6.0 h carries no reading. Run 1 (12:21-13:04 CET) was cut short when the lock
owner died and is not counted.

| | min | last | median, last 3 h |
|---|---|---|---|
| INTERNAL free | 23268 B | 28428 B | 28300 B |
| INTERNAL min-ever | 16548 B | 16548 B | |
| DMA min-ever | 12384 B | 12384 B | |
| largest INTERNAL block | 17408 B | 18432 B | |

No reboot (uptime rises in every row). The havan console log covers bench139c only from 17:19Z, the last 1.8 h:
no alloc-failure or panic line there; the hours before are unchecked. Min-ever fell in small steps over the first 1.6 h (20.5 → 18.6 KB), then
by 2.0 KB once between the 14:39Z BLE session and the 14:44Z reading (INTERNAL and DMA by the same amount), and stayed
unchanged for the last 4.32 h. Gate (min-ever ≥ 10 KB over ≥ 6 h, feature on): met with 6.5 KB to spare over
5.94 h, 205 s short of the 6 h; accepted as passed (Fab, 2026-12-15). It qualifies a scanning client only.

Not covered: a BMS that actually connects and streams (the client only scanned), BLE OTA during the soak, `tasks`
high-water after the run (bench restored to A2 straight away), Wi-Fi loss. fry/flat already run BLE 5.0 off and
`mdns=0` without BLE_BMS (1794 from 15:00 CET, 1805 from 20:05; `mppt.heap_min` flat 27.1 / fry 27.6 KB at 20:15 CET;
that field is `MALLOC_CAP_DEFAULT`, the soak's figures are INTERNAL, so it does not track this gate directly).
BLE_BMS on the fleet: not yet (Fab, 2026-12-15); their ANT BMS accepts one central, which batmon on havan holds today.
**Parked 2026-12-16 (Fab):** BLE_BMS stays off the fleet image. Reopen with a spare BMS next to bench139c for a
connected-and-streaming run; the fleet pack's BMS is not used for it (one central, held by batmon).
fry/flat 1805 with `mdns=0`: INTERNAL min-ever flat 26.7 / fry 26.8 KB at 4.2 h uptime (00:20 CET), was 13.8 / 15.7.

**Closed 2026-12-17.** fry/flat over 1805 → 1837 → 1851 (2026-12-15 20:15 to 2026-12-17 11:40 CET, two nights and a
morning start, ~55 k telemetry points each): lowest `mppt.heap_min` flat 25.1 KB, fry 24.6 KB (before the levers:
min-ever 13-15 KB). BLE_BMS parked (above); BMS_ADV stays off.
