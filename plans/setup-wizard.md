*this document is an LLM generated placeholder*

# Installer setup app (wizard) for the Fugu converter

## Context

People who install a converter have no guided setup today. They have to edit raw `.conf` keys in
`etc/config-tool/conf-editor.html` (hosted on the docs site), on the USB drive, or over the console.
`doc/commerce.md` asks for a streamlined setup without flashing tools, including a phone setup over Wi-Fi AP.

Facts the design rests on:
- **Battery settings:** there is no chemistry key. Cell count = `floor(vout_max / cv_eoc)`. `vout_max=auto`
  detects only 4/8/16 cells, and packs of 5–7 or 12–15 cells are misread and overcharged.
- **Validation:** `set-config` validates nothing. `conf-check` covers only `charger.conf` and `limits.conf`.
- **Applying:** most files need a `restart`.
- **BMS link:** BMS data comes only over MQTT topics (`mqtt.conf`). There is no direct BMS link.
- **BLE default:** BLE (console, Improv) is off on the standard board (`config/fmetal/conf/ble.conf enabled=0`).
- **Reusable code:** `conf-editor.html` already has working Web Serial, Web Bluetooth (NUS) and MQTT transports,
  `get-config` parsing, an `OK:`/`ERR:` push loop, an `APPLY` table (which change needs restart or svc rs)
  and Playwright tests with a fake firmware (`etc/config-tool/test/_fakes.js`).

Decisions (Fab, 2026-12-02):
- Web wizard first, then an on-device AP portal that serves the same wizard.
- LFP only.
- Direct BLE BMS client in the firmware for Daly, JBD, JK and ANT.
- BLE on by default on the standard board.

## Review outcome (Codex, 2026-12-02, medium) and size gate

Folded in below. The confirmed findings were:
- a partial set-config push leaves a durable mix;
- cell count must be confirmed, not inferred from voltage;
- retained overrides (`cv_ceiling`, `vout_max_fallback`, `ibat_lim_topic`) must be reconciled;
- `status` reports cell age 0 when no sample ever arrived, and `conf-check` skips missing files;
- Just Works bonding persists after the window closes;
- the chip ID is public, so it can't be a secret;
- the BMS snapshot needs freshness semantics;
- installation current and temperature policy are missing;
- the GAP owner is gated by console/adv;
- the editor transport is UI-coupled and its push loop continues after errors;
- the HTTP server is station-only;
- a `pin` key would not be masked;
- the float32 `floor(vout_max/cv_eoc)` round trip has to be checked.

Flash gate (fleet build, IDF 6.0.3): central + observer + GATT client + scan, MAX_CONNECTIONS=2, MAX_ACT=4.

| Variant | Flash | Static RAM | Slot free | IROM |
|---|---|---|---|---|
| Raw NimBLE client | +25.6 KB | +3.5 KB | 140 KB | unchanged at 0x50018 |
| arduino `BLEClient` wrapper | +42.9 KB | | | |

**The BMS client uses raw NimBLE.** Runtime heap for the second connection is still unmeasured; measure it on bench139c.

## Phase 1: wizard foundations + hosted wizard

### 1a Firmware: staged conf transaction (finding 1)
- Factor the USB drive's staged commit (`src/usb/usb_dev.cpp` `commit()`: `validConfText`, `<name>.new`
  staging, `confCheck` on the staged paths, rename) into `src/conf/conf_stage.{h,cpp}`. The USB drive keeps using it.
- New console commands:
  - `conf-stage <file> <key> <value>` and `conf-stage-del <file> <key>` copy the file to `<name>.stage` on its
    first touch, then edit that copy with set-config's rewrite.
  - `conf-commit` validates every staged file, then renames them. It prints `OK:` or `ERR:` and the reason.
  - `conf-abort` and `conf-staged` (lists the staged files).
- Commits are per-file atomic. All safety-relevant battery keys live in `charger.conf`, so one rename switches
  them together. Stale `*.stage` files are removed at boot.
- `conf-check` fails when a required boot file is missing (it currently skips it).
- `status`:
  - cell age prints `never` when no sample has arrived;
  - add `n_cells`, the configured `Vbat_max`, and the freshness of the ibat EWMA (warm-up 8 samples).

### 1b Firmware: BLE pairing policy + setup code (findings 5, 6)
- **Setup code:** a random 6-digit code in NVS (`setup_code`), generated with `esp_random` on first boot if
  absent. `provision.py` can write it and print it for a label. The `setup-code` console command shows it on
  USB serial only (physical access) and is refused on BLE, telnet and MQTT.
- **First bond, Just Works:** while the bond store is empty, the pairing window opens at boot (300 s) as today.
  Once a bond exists, new pairings need passkey entry with the setup code; a Just Works request is refused.
  `ble pair` from an already-bonded or USB console still opens the window. `ble unpair all` returns the device
  to the first-bond state.
- **Defaults:** `config/fmetal/conf/ble.conf enabled=1`. Update the docs (connecting, BLE reference, GATT) and the
  editor's `SVC_ON_DEFAULT`.

### 1c Web: transport extraction (finding 10)
- `etc/config-tool/fugu-link.js` is UI-independent: `connect(kind)`, `command(cmd, {timeout}) → {ok, lines}`,
  `getConfig(file)`, `hostname()`, `onLine` and disconnect events.
- The editor keeps its import, UI and continue-on-error push loop in an adapter over it.
- The test harness (`test/_setup.js`) loads `fugu-link.js` explicitly.
- The existing test cases stay unchanged and green.

### 1d Web: `setup.html` wizard
Steps:
1. **Connect:** USB, or BLE using the first bond or the setup code.
2. **Device:** read hostname, version, `topo`, `limits.conf`, `status`. Buck only.
3. **Battery (LFP):**
   - Cell count is a required field, pre-filled from the measured voltage (the confirmation checkbox was dropped
     at Fab's request, 12-02; the hint names other counts that fit and the label hint points to the pack label). Measured
     Vout is only a plausibility check; reject it when it is missing, unsettled or inconsistent with N.
   - Capacity in Ah.
   - Charge current: `min(lv_i_max, value the installer confirms for cable/fuse/battery/aggregate chargers)`,
     with the rating confirmation shown.
   - Preset table for `cv_eoc`/`cv_float`/`tail_c_rate`/`recharge_dod`. Run a float32 round-trip test of
     `floor(vout_max/cv_eoc) == N` for every N in 1..24 and every preset value, in a unit test.
4. **Battery temperature:** pick a source (BMS or MQTT temperature), or attest that the BMS itself blocks cold
   charging. "No telemetry" is shown as distinct from "no protection".
5. **BMS:** none, MQTT topics, or BLE BMS (phase 2).
6. **Network:** optional.
7. **Review:** the full resulting key set per file: set, reset to default (delete), or retained, with the reason.
   It explicitly removes `cv_ceiling`, `vout_max_fallback` and `ibat_lim_topic` unless the installer keeps them.
   Choosing "none" for the BMS removes the BMS topics.
8. **Apply:**
   - `conf-stage` each key, then `conf-commit`. Fail-fast on the first `ERR:`, followed by `conf-abort`.
   - Re-read with `get-config`, then `restart`.
   - Verify: no `setup: FAILED`; `n_cells` and `Vbat_max` equal the intended values; with a BMS, cell age is a
     number < 180 s (not `never`) and ibat is warmed up.
- No mqtt.js on the default path. Target ≤ 20 KB gzipped for the phase 3 embedded bundle. The hosted source stays
  unminified. `etc/config-tool/bundle-portal.mjs` builds the embedded page: fugu-link.js inlined, JS minified by
  terser in one wrapped script, CSS by esbuild, gzip by zopfli, the older-firmware paths dropped (`COMPAT = false`).
  12-08: 24.5 KB gzipped (esbuild + gzip -9: 26.5 KB, 27.3 KB with the compat paths, 28.1 KB unminified source).
  Brotli fails on plain HTTP in Chrome; Roadroller reaches 21.7 KB but needs 150 MB and ~6 s on a slow phone (22.9 KB
  at 8 MB, 3.6 s). The target is not met. Parts gzipped alone: wizard logic 15.6 KB, its message
  strings 2.2 KB, markup 3.6 KB, CSS 3.3 KB, fugu-link.js 3.1 KB. Shorter texts save little; reaching 20 KB means
  fewer steps or features in the portal (Home Assistant, topic picker).
- Hosting: `website/scripts/copy-tools.mjs`, plus a guide page `website/docs/guide/getting-started/setup-wizard.md`
  (doc-polish, `npm run xlink`).
- Hardening: `gen_presets.mjs` skips `wifi.conf` and `mqtt.conf`.

## Phase 2: BLE BMS client (`CONFIG_FUGU_WITH_BLE_BMS`, default off)
1. **Radio ownership (finding 9):**
   - A shared BLE core module owns `BLEDevice::init`, the GAP scheduler and the tick. These are independent of
     the console service, `CONFIG_FUGU_WITH_BLE_ADV` and `adv_ms`.
   - Filter GAP events by connection handle.
   - Release for OTA covers the client; pause it during `otaBleActive()`.
   - The central-role settings go into `sdkconfig.d/ble`, gated by the Kconfig option, not a later overlay
     (overlay order: `sdkconfig.d/ble` is appended last).
2. **`src/ble/bms_ble.*` on raw NimBLE (`ble_gap_disc`/`connect`, `ble_gattc_*`):**
   - The notify callback copies the bytes into a ring with an overflow counter.
   - Frame reassembly and decoding run on the core-0 tick.
3. **Drivers** `src/ble/bms/{jbd,jk,daly,ant}.cpp`, ported from batmon-ha `bmslib/models` (MIT, not the LGPL
   parts).
4. **Snapshot contract (finding 7):**
   - Each field carries its own sample tick and a "new since last delivery" flag. Setters are called only for new
     samples, never to replay cached values.
   - Units: V, A with charge positive, °C, Ah.
   - Invalid or partial frames are dropped and counted. On disconnect nothing is delivered, so the existing stale
     fallback runs.
   - Source switching (MQTT ↔ BLE, at runtime too) unsubscribes or gates the MQTT callbacks, resets the ibat EWMA
     and coulomb-counter BMS reference, and clears the temperature-source state.
5. **`bms.conf`:** `enabled`, `type`, `addr`, `poll_s`, `password` (masked by the existing secret-key matcher;
   finding 12). Keep the code, the reference page and the editor `META`/`FILE_KEYS` in sync.
6. **Console and integration:**
   - `bms scan` and `bms status`.
   - MQTT republish under `pv/<host>/bms/*`, because the BMS accepts only one central.
   - A wizard step for the BLE BMS.
   - Update `bms-integration.md`.
7. **Tests:**
   - Host decoder tests with captured frames.
   - Bench: partial-field loss, runtime source switch, BMS power-off, OTA in both directions, console off with
     BMS on, adv off.

## Phase 3: AP portal (finding 11)
- AP-only startup path for the HTTP server, which today requires `WiFi.isConnected()`. Serve one embedded, gzipped
  bundle containing the wizard and `fugu-link.js`.
- The SoftAP PSK is the setup code.
- `/cmd` requires the setup code (header). It binds to the AP interface only, or requires auth on STA as well.
- Define the AP→STA handoff.
- Budget flash and heap for the existing polled-socket server (it is not `httpd`).

Status 2026-12-08: implemented behind `CONFIG_FUGU_WITH_PORTAL` (default off), not yet run on hardware.
- `portal` service (`src/net/portal.cpp`): WPA2 AP `fugu-<host>`, PSK `fugu`+setup code, captive DNS, HTTP routes
  on the AP address (`GET /` page, `POST /cmd`, `GET /log?from=N` streamed from a 4 KB ring). The PSK is the only
  credential. The server and DNS drop peers outside the AP subnet (lwIP accepts a packet for any local address on any
  interface, so binding alone does not keep LAN hosts out); `/cmd` needs `Host: 192.168.4.1` and an `X-Fugu` header
  (no cross-site form post, no DNS rebinding); no CORS headers.
- Opens with no network stored, after `portal.conf` `ap_after` (600 s) without a station link, on `wifi ap on`, or
  after a restart that ended a wizard session (NVS `portal_ses`, kept across `restart`). Closes when the station is
  connected and the page had no connection or command for 120 s, on `wifi ap off`, or with Wi-Fi off. Station
  reconnects pause while the page is in use (connection, or command in the last 30 s), except the one attempt after
  `wifi add`; a phone merely associated does not block them.
- Wizard: `fugu-link.js` `http` transport (resumes `/log` at its byte offset), `setup.html` portal mode (auto-connect,
  120 s reconnect). The page is committed as `etc/config-tool/portal/setup.html.gz` (25.0 KB) with a source hash that
  configure checks.
- Flash (fleet config): +79.7 KB, of which SoftAP in the Wi-Fi blobs ~41 KB, page 25 KB, code ~9 KB; 37.9 KB left in
  the OTA slot, IROM moves to 0x60018. Heap during a session still to measure on bench139c.
- Review (subagent, 12-08): fixed a DNS stack overflow (512-byte query), a NULL read in the shared HTTP header parser
  (pre-existing, also on the conf server; `GET /\r\n\r\nX Y` crashed it), the session flag cleared by every restart,
  `/log` sending uninitialised heap in a second AP session, LAN reach through the weak host model, cross-site
  `/cmd`, setup code created with RF off, `wifi add` powering the radio under `wifi off`, a full log-callback table
  (now 6, and the AP fails visibly). Host tests 100/100 cover the parser and DNS cases (both fail on the old code).
- Open: bench run (phone joins, wizard completes, restart reconnect, channel move after `wifi add`), heap min-ever,
  Android/iOS captive-portal sheet behaviour. Known limit: a 6-digit PSK can be brute-forced offline from a captured
  handshake (WPA3-SAE would cost ~10 KB more).

## Critical files

- `etc/config-tool/conf-editor.html` (transport functions around lines 2338–2700, `APPLY` ~1058)
- new: `fugu-link.js`, `setup.html`
- `etc/config-tool/test/*` (fakes and transport tests)
- `website/scripts/copy-tools.mjs`, `etc/config-tool/gen_presets.mjs`
- `src/console/cli.cpp` (`conf-check`, new `bms` commands)
- `src/ble/console_ble.cpp`, `src/ble/improv_ble.cpp`, new `src/ble/bms_ble.*`, `src/ble/bms/*`
- `src/charge/charger.h` (`BatteryState` setters, `beginMqtt`)
- `sdkconfig.d/ble`, new `sdkconfig.d/ble_bms`, `main/Kconfig.projbuild`, top `CMakeLists.txt`
- `config/fmetal/conf/ble.conf`, `src/net/http_conf.cpp`

On approval, copy this plan to `plans/setup-wizard.md` in the repo.

## Verification

- **Phase 1:**
  - Playwright tests in `etc/config-tool/test/`: a new `setup.test.js` runs the whole wizard against `_fakes.js`,
    including an `ERR:` mid-push, a `conf-check` failure and N above `lv_max`. The editor suite stays green.
  - Real run on bench139c (a bench device, not fry or flat) over USB and BLE: verify `status` after the restart.
  - `cd website && npm run build` and `npm run xlink`.
- **Phase 2:**
  - Host-stub unit tests for each decoder with captured frames (batmon-ha fixtures or sniffed captures).
  - Size/heap gate numbers recorded in `doc/`.
  - Bench test with a real BMS of each type, if Fab has the hardware. Never on fry or flat while batmon-ha holds
    their ANT link, unless Fab arranges it.
  - Check the stale fallback: power off the BMS → the age exceeds 180 s → Vout glides to `Vbat_fallback`.
  - OTA with the BMS client connected: `bleConsoleRelease` succeeds.
- **Phase 3:** a phone joins the AP, the wizard loads from `/` and completes. Check heap min-ever during the session.
