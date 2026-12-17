*this document is an LLM generated placeholder*

# Holiday auto mode & partial-charge hold: status and handoff (2026-12-17)

## What it does

`charger.conf::holiday_charge` > 0 enables an automatic SoC ceiling when the pack barely cycles
(owner away). Per 24 h window (monotonic clock, starts at boot) the charger computes the mean pack
discharge current while discharging (BMS `ibat` < -0.2 A).

- **Quiet window:** ≥ 80 % `ibat` coverage and mean < `holiday_ibat`. A covered window with < 2 h of
  discharge is judged by Ah (`holiday_ibat` × 2 h) and counts as quiet.
- **Enter:** `holiday_days` (default 3) quiet windows in a row.
- **Exit:** a window mean above `holiday_ibat`, or within the running window after 3 h of discharge
  averaging > 1.2 × `holiday_ibat`.
- **Unevaluable windows** (coverage < 80 %, or a stuck `ibat` reading with ≥ 2 h discharge) pause the
  streak. Two in a row reset it, but only while not on holiday: missing data never ends an active holiday.
- **On holiday (`PARTIAL HOLD`):** the partial-charge hold uses ceiling `holiday_charge` (min with
  `partial_charge` if both set) and releases `holiday_band` below it. Above the ceiling (`ah <= ceilAh`),
  `_holdIbatTarget()` holds `0 A` (clamped to `[0, +1] A`, rising linearly to `+1 A` at `+2.5 Ah` past
  `ceilAh`). Authoritative `vpack_pin` headroom is bounded above the live bus (`<= min(20 mV, 0.1 % · bus)`
  PV-limited trim, frozen while `MpptController::isProbing()`), and a floored shared-bus sibling wakes via
  bounded `Vout ± 0.25 V` tracking + `_wakeIlim` when `ibat_raw` falls below target (`0 W` at night).
  The weekly full charge (`full_charge_interval`) still happens.
- **Override:** console `holiday auto|on|off` (also via MQTT/BLE). `status` prints
  `holiday ON|off (mode) quiet days n/N (gaps g) today: discharging h, mean x/lim A`.
- **Reboot survival:** holiday flag, streak, gaps, override, full-charge age, balance age, and the BMS
  remaining-charge reference + offset at the last full are kept in RTC slow RAM (`ChargerRtc`, 68 B,
  pinned at a fixed address by `main/rtc_pin.ld`). They survive software resets and OTAs, **not** power
  loss or brownout. An implausible restored reference (deficit outside -5 %…100 % of `bat_c`) is dropped.
- `charger.conf` is read only at boot: changing keys needs a `restart`.

Docs: `website/docs/internals/partial-charge-hold.md`, `website/docs/guide/charging/lfp-charging.md`,
`website/docs/internals/lfp-calendar-aging.md`, `website/docs/reference/config/charger.md`,
`website/docs/reference/console.md`.

## Commits

| Commit | Content |
|---|---|
| `bd29156b` | Holiday auto mode, RTC retention, console override, tests, docs |
| `e85b7316` | Missing data never ends an active holiday |
| `64b8498a` | Review fixes: hold's own drain ignored, zero-load days quiet, implausible restored ref dropped, RTC MAGIC v2 |
| `ea0414ec` | Allow global sweep in `PARTIAL HOLD` and `PeakScan` in any hold unless limited |
| `bca044cc` | Clamp `PARTIAL HOLD` `ibat` target to `[0, +1] A` instead of draining `-1 A` above ceiling |
| `1d910367` | Wake floored `!voutAuthority` shared-bus sibling in load-following holds (`_wakeIlim`, night freeze) |
| `c3db7668` | Bound authoritative `PARTIAL HOLD` `vpack_pin` wind-up, freeze during MPPT probes, `PeakScan::takeAtLimit()` |

## Deployed configuration (`fry` and `flat`, checked 2026-12-17)

- `bat_c 245`, `partial_charge 0` (charge to 100 % when in normal use)
- `holiday_charge 0.6` (`98.0 Ah` deficit), `holiday_band 0.1` (releases at `122.5 Ah` deficit = 50 % SoC),
  `holiday_ibat 7`, `holiday_days` default 3
- `vout_offset_max 1.0` on `flat`, default `0.6` on `fry`
- Both converters run `fry-brk1-1851-gfb4c40dd` (`ota_0`, `rollback=VALID`; contains `c3db7668` + `vdd` monitor).

## Why these numbers

From one year of `bat_caravan` BMS data:

- Daily discharged Ah was rejected as the signal: unattended summer days ranged 6.6–13.5 %/day
  depending on cloud cover, overlapping home days.
- Mean discharge current separates better: unattended/away days 1.4–2.0 A, home days p25 2.9 A,
  median 5.1 A (`holiday_ibat` is currently set to `7 A` on `fry`/`flat` while testing).
- 60 % ceiling / 10 % band (Fab's choice): same calendar-aging plateau as 30–50 % (37.5 vs 62.5 %
  storage nearly equal in the literature), below the ~70 % step, about 5 days of base-load reserve.

## Field validation

- **2026-11-22** (first complete 24 h window, 11-21 18:00 to 11-22 09:30 UTC): both converters
  measured `1.85 A` mean over `14.3 h` of discharge, matching `batmon` 1-min Influx (`1.85 A`) on an
  empty van (`0.5–0.7 A` base + hourly `6–7 A` bursts).
- **2026-12-15 to 2026-12-17** (`bca044cc` → `1d910367` → `c3db7668` under `holiday on`):
  - Verified `0 A` battery target above ceiling (`bca044cc`) and shared-bus sibling wake-up (`1d910367`)
    after fixing the floored `!voutAuthority` deadlock and authoritative `vpack_pin` wind-up (`c3db7668`).
  - Overnight `2026-12-16`: `Vout_max` stayed frozen at `26.16–26.17 V` on both `flat` and `fry` (zero
    upward wind-up). At `07:36 UTC`, `-7.9 A` discharge crossed `122.5 Ah` and both cleanly logged
    `partial hold released: 122.5 Ah since full` → `hold end, gliding vpPin ... -> 29.000V`.
  - `fry` completed a full 24 h quiet bucket on `2026-12-16` (`quiet days 1/3`) and preserved
    `ChargerRtc` across the `2026-12-17` `fb4c40dd` OTA (`heap_min` `26.9–27.1 KB`, zero crashes/WDTs).

## Open items (as of 2026-12-17)

1. **Live `flat` vs `fry` split state after brownout (`ChargerRtc` lost on power reset):**
   - Around `2026-12-16 19:05 UTC`, `flat` suffered a `BROWNOUT` reset (3.3 V rail now monitored by
     `vdd_ch` in `fb4c40dd`), wiping `flat`'s `ChargerRtc` in RTC slow RAM while `fry` kept its state:
     - `fry`: `ahSinceFull=160.20Ah (bms)`, `ceiling=60%`, `last full 70.4h ago`,
       `holiday ON (on) quiet days 1/3`, `balance in 8.2d`.
     - `flat`: `ahSinceFull=-4.20Ah (bms)` (`deficitKnown() == false`, no ceiling),
       `holiday off (auto) quiet days 0/3`, `balance in 29.3d`.
   - **Impact:** when the pack charges back up to 60 % (`98.0 Ah` deficit), `fry` will stop in
     `PARTIAL HOLD (60 %)` while **`flat` will keep charging to 100 %**. Setting `holiday on` on `flat`
     alone does not re-enable `PARTIAL HOLD` until `deficitKnown()` is true (`_lastFullUs != 0` or a
     restored `bmsRef`).
   - **Options:** (a) let the next full charge re-anchor `flat` (and re-apply `holiday on` / `holiday auto`
     on both), (b) add a small console seed command to restore `bmsRef` / `fullAgeS` / `balAgeS` on one
     sibling from the other, or (c) checkpoint slow `ChargerRtc` anchors (`bmsRef`, `bmsOff`, full/balance
     ages, `holiday`/`override_`/`streak`/`gaps`) to LittleFS/NVS on infrequent state transitions (full
     latch, daily bucket roll, `holiday` override).
2. **Two chargers decide independently & holiday state is not in telemetry:**
   - 24 h windows start at each converter's boot, and a reset/brownout on one unit desynchronizes them;
     the non-holiday unit then charges to 100 % and overrides the sibling's 60 % ceiling.
   - Expose holiday state (`holiday()`, `holidayOverride()`, `_hStreak`) in MQTT/Influx telemetry so
     transitions and fleet disagreements are visible without polling console `status`.
3. **Silent `PARTIAL HOLD` exit when holiday turns off (`src/charge/charger.h`):**
   - In `_updateHoliday()`, `if (_hEff && !eff) _partialHold = false;` clears `_partialHold` before
     `_updatePartialHold()` runs, suppressing the `partial hold off (...)` log line when exiting via
     `holiday off` or high discharge. `_updatePartialHold()`'s reason ternary (`terminated` / `BMS stale` /
     `full charge due`) also needs a `"holiday off"` / `"ceiling off"` branch once `_updateHoliday()`
     stops pre-clearing `_partialHold`.
4. **End-to-end auto-transition verification on hardware:**
   - `PARTIAL HOLD` regulation, sibling sharing, overnight freeze, and `50 %` release are verified under
     `holiday on`, and `1/3` quiet days accrued on `fry`, but an automatic `3/3` `holiday on:` entry
     (`holiday auto`) and automatic discharge-triggered `holiday off:` exit have not yet been observed
     end-to-end on hardware.

## Deferred / accepted trade-offs

- **Running 24 h window progress in `ChargerRtc` — deferred (2026-12-17):** `restart`/OTA discards the
  in-progress 24 h bucket (`_hStartUs`, `_hCovS`, `_hDisS`, `_hDisAh`) while keeping `_hStreak`. Deferred
  by Fab: on an actual holiday nobody touches or OTAs the chargers.
- **BMS `ibat` stuck at `0 A`:** counts as quiet; worst case the pack is held at 60 % until
  `full_charge_interval` triggers the weekly full charge.
- **Late return:** returning late in an otherwise quiet 24 h window can leave the window mean below
  `holiday_ibat`, delaying exit by up to ~1 day unless the intra-window fast exit (`>= 3 h` discharge at
  `> 1.2 × holiday_ibat`) fires first.

## Operational notes

- `etc/ota_mqtt.py --name <dev> --bin <bin> -n` first, then without `-n`; take the `fry`/`flat` locks
  (`~/bin/lock.sh`).
- Several `set-config` in one MQTT console session: only the first was applied. Send one per connection,
  then read back with `get-config` and run `conf-check`.
