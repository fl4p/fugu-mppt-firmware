*this document is an LLM generated placeholder*

# Home Assistant as a BMS data source

Status: firmware implemented 2026-12-03, bench-tested on bench139c against the lab HA 2026.11.3 and a scripted fake HA.
`ha scan` and the wizard's "Home Assistant" BMS option implemented 2026-12-04 and bench-tested on bench139c (lab HA,
38-49 entities, filters, 401, connect failure). Open: the 6 h heap soak result.

- `ha scan` uses REST `POST /api/template` (not the WebSocket `render_template` of item 8) on a task of its own
  (`hascan`, 4 KB stack, ~1.75 KB unused), buffers up to 4 KB of lines and prints them from the network loop's tick,
  4 per tick with console pacing. Printing from the task fed the MQTT log mirror faster than lwip drained it
  (min-ever 3 KB internal, 672 B DMA). Each scan leaves a TIME_WAIT PCB for 2 x MSL (120 s): free heap drops ~170 B
  per scan and comes back.
- Wizard: `ha find` fills the address, address and token are written with `set-config` (F6 rule), `ha scan` fills the
  role lists; a cut list gets a second scan for the cell suffixes, then one for up to 4 device prefixes. Pre-selection
  of the source in use (`bms_source=ha`, else MQTT with a cell topic) and a remaining-charge > capacity warning with
  "Use N Ah from the BMS" came in the same change. No cell entity found: the hint says BMS_BLE-HA creates it disabled.

Implementation notes (where it differs from the design below):

- Build option `CONFIG_FUGU_WITH_HA_BMS` (default off; `CONFIG_FUGU_WITH_HA` already names the MQTT discovery), files
  `src/net/ha_bms.{h,cpp}` and the host-testable `src/net/ha_bms_fmt.h`. It selects `WS_DYNAMIC_BUFFER` (−1 KB while
  connected) and gives the no-TLS stub SHA-1 (PSA) and base64 callbacks, without which the WebSocket upgrade fails.
- Template: a Jinja macro, then `<key>=<state>|<unit>|<last_reported epoch>;` per role and `z=<now()>`. `now()`
  re-renders it each minute. HA re-renders once per changed entity (about 4 renders per batmon cycle). The entities
  are one source (see Freshness): live while the newest `last_reported` of any of them is at most `max_age` (60 s,
  max 300) old by HA's `now()`; while live a role is delivered when its `last_reported` moves and repeated every 10 s
  otherwise (`haDeliver`); capacity goes regardless. Bench 2026-12-03: resting pack, cell steady at 3.314 V, cell age
  ≤ 12 s in `ha` and `status` (was 124 s+ with per-entity freshness).
- `states[e].last_reported`, not `expand(e)`: `expand` replaces a sensor group with its members.
- Measured: +23 KB flash (fleet), ~8 KB internal heap while connected (4.5 KB task stack, ≥1.3 KB headroom seen),
  about one 640 B event per second with the lab pack. RT reach set unchanged.
- Bench: server close → `link lost`, reconnect after 5 s; silent server → ping after 30 s, `no pong` 10 s later;
  600 s-old reports → nothing delivered, charger goes stale; refused token → `Failed`, no retries; `wifi off 1` →
  service stopped and resubscribed, no reboot.

## Goal

Read the BMS values the charger needs (highest cell voltage, pack current, capacity, remaining charge, pack voltage,
pack temperatures) from Home Assistant entities, so any BMS that HA knows works: BMS_BLE-HA (patman15),
esphome-jk-bms and syssi's other ESPHome BMS nodes through their HA integration, batmon-ha, and others. It is a third
source next to MQTT topics and the planned direct BLE BMS client (setup wizard plan, phase 2).

## Facts the design rests on

- HA's WebSocket API (`ws://<ha>:8123/api/websocket`): `auth_required` → `{"type":"auth","access_token":…}` →
  `auth_ok`. Then commands with an `id`, results and events on the same socket. Needs a long-lived access token.
- `subscribe_entities` and `subscribe_trigger` send full state objects with attributes. BMS_BLE-HA puts all cell
  voltages into an attribute, so these messages can be several KB.
- `render_template` (`{"type":"render_template","template":…}`) is a subscription: HA re-renders the template on
  every change of an entity it references and sends only the result string. This keeps each message to ~100 B.
- HA sends nothing when a value does not change. The charger treats cell data older than 180 s as stale
  (`VCELL_EXPIRATION_TIME_SEC`, `IBAT_EXPIRE_US`). `last_reported` (HA 2024.3+) changes on every report even when the
  state does not, so a template that references it re-renders per report and carries the real sample time.
- States can be `unavailable` or `unknown`; those are not samples.
- IDF's `tcp_transport` WebSocket transport is already built (`CONFIG_WS_TRANSPORT=y`, via the MQTT client); no JSON
  library is linked today. The firmware has ~138 KB free in the app slot.
- BMS_BLE-HA's README: "Do not rely on the values to control actions that prevent battery damage". Its "highest
  cell voltage" entity is disabled by default.

## Design

### Firmware: `ha` service (`src/net/ha_client.{h,cpp}`, `CONFIG_FUGU_WITH_HA`, default off, on in fleet if it fits)

1. A `Service` (`ha.conf`: `enabled`, `log_level`), started on the Wi-Fi-up edge like MQTT, core 0 only.
2. Connection: `esp_transport_ws` over TCP (`ws://`). `wss://` only if the heap budget allows TLS (measure; MQTT
   and BLE already use most of it); otherwise refuse `wss` with a clear error. Reconnect with backoff (5 s → 60 s).
3. Auth with `ha.conf::token` (masked: the key name contains `token`). Auth failure stops retrying until the token
   changes (`restart` or `svc rs ha`) and logs once.
4. One `render_template` subscription built from the configured entities, one line per role:
   `cell={{ states('sensor.x') }}@{{ as_timestamp(states.sensor.x.last_reported) }}` … Parse the event's
   `result` string with a tiny scanner (no JSON tree): find `"result":"`, unescape `\n`, split lines, `strtof`.
5. Each role feeds the same setters the MQTT handlers use (`batSt` cell high, `updateBatCurrent`, capacity mailbox
   for `bat_c=auto`, remaining charge, pack voltage, temperatures). A sample is new only when its `last_reported`
   advanced; `unavailable`/`unknown`/non-numeric → no sample. Sample time = HA's `last_reported` (SNTP time),
   falling back to receive time if the clock is not set; an age above the existing expiry is never delivered.
6. Source exclusivity: `bms_source = mqtt|ha` (one place, e.g. `charger.conf`); switching resets the ibat EWMA,
   coulomb-counter BMS reference and temperature state (the snapshot contract of the BLE BMS phase).
7. Units: entities in mV or mA (some integrations) are converted by `unit_of_measurement`, read once at subscribe
   via a second template (`{{ state_attr('sensor.x','unit_of_measurement') }}`); unknown unit → role refused.
   Current sign: charge positive; `ha.conf::ibat_invert` only if a real integration needs it (BMS_BLE-HA and
   esphome-jk-bms are charge positive).
8. Console: `ha` (state: connected, HA version, last event age, per-role value/age), `ha scan [filter]` (one
   `render_template` that lists sensor entities with unit V, mV, A, mA, Ah or °C and their state, cut like
   `mqtt scan`, paced output, deferred OK), read-only `ha` in `kRoCmds`, `ha scan` trusted only.
9. Memory: one RX buffer (~1 KB; template results are small), no attribute payloads. Budget and measure heap
   min-ever with BLE + MQTT + HA on bench139c.

### Keys (`ha.conf`)

`enabled`, `log_level`, `url` (`ws://host:8123/api/websocket`), `token`, `cell_max_entity`, `ibat_entity`,
`capacity_entity`, `charge_entity`, `vbat_entity`, `temp_entities` (up to 4, comma-separated). Code, reference page
`website/docs/reference/config/ha.md` and conf-editor `META`/`FILE_KEYS` together.

### Discovery (`ha find`)

HA announces itself over zeroconf as `_home-assistant._tcp.local` (port 8123 by default) with TXT keys
`location_name`, `uuid`, `version`, `base_url`, `internal_url`, `external_url`. The firmware already links IDF's
mDNS component (telnet and scope services register with it).

- Implemented (2026-12-03, `src/net/ha_find.cpp`, `src/net/ha_find_fmt.h`; not validated on hardware): `ha find [ms]`
  (read-only, `ha|find *` in `kRoCmds`; default 3000 ms, clamped to 500..10000) runs
  `mdns_query_async_new(PTR, "_home-assistant", "_tcp", ms, 4)` and polls it with
  `mdns_query_async_get_results(h, 0)` from the network loop, so core 0 never blocks. Deferred reply like
  `wifi scan`, paced for BLE/TLS. Output, one line per instance (answers per interface/IP version merged by
  instance name), then a count and the marker of the command line:

  ```
  ha find: caravan url=http://192.168.1.200 version=2026.11.3 host=<uuid>.local port=80
  ha find: 1 found
  OK: ha find
  ```

  URL = TXT `internal_url`, else `base_url` (each only if `http://`/`https://`, printable, no spaces, ≤ 100
  chars), else `http://<A>` plus `:<SRV port>` unless 80, else `?`. Values are percent-encoded (space, `%`, `?`,
  control and non-ASCII bytes as `%XX`); `?` = absent, empty or over its limit (name 64, url 100, version 24,
  host 72). Errors: `ha find: wifi off|wifi not connected|mdns not running|busy|query failed` then `ERR: <line>`;
  `wifi off`, `mdns stopped` (Wi-Fi reconnect re-inits mDNS) or `timeout` end a running one with `ERR`.
  mDNS is not initialised by the command: `_wifiConnected()` starts it on every connect, so a connected
  station without it means `MDNS.begin` failed, reported as `mdns not running`.
- Not implemented: if nothing answers, also try a plain `homeassistant.local` A query (HA OS default hostname).
- Wizard: the "Home Assistant" option runs `ha find` and fills the URL field (one instance: pre-selected; several:
  drop-down by the instance name, which HA sets to `location_name`). Typing a URL stays possible.
- Port and URL come from the announcement, never an assumed `:8123`: the lab HA (Supervised, `location_name` caravan)
  announces port 80 with `internal_url=http://<ip>` (no port), and nothing listens on 8123 (2026-12-03).
- Limits: mDNS stays on one L2 segment. A converter behind a NAT router or on a separate VLAN/guest network will not see
  HA; the wizard then says so and asks for the URL.
  The lab NAT router (nimble-ble-proxy from b04b011) reflects `_home-assistant._tcp` queries and answers between
  its SoftAP and the LAN, so converters behind it do see HA (checked 2026-12-03 from a client on its SoftAP: the first
  query lacked the A record, repeats were complete). So `ha find` uses the TXT `internal_url` when no IPv4 came back. Docker HA without host networking does not announce either.
- The token still has to be pasted: created in HA under Profile → Security → Long-lived access tokens. HA's OAuth
  login flow would need the HA password typed into the wizard, or a redirect from the https wizard to an http HA
  (mixed content), so it is not worth it.

### Wizard

BMS step gets a third choice, "Home Assistant": URL (from `ha find`) and token (written at once like the broker, same F6 rule: only
on a fresh install or unchanged), then `ha scan` fills the same per-role drop-downs. Exact pre-selection for
BMS_BLE-HA (`…_highest_cell_voltage`, `…_current`, `…_design_capacity`, `…_voltage`, temperature sensors) and
esphome-jk-bms (`…_max_cell_voltage`, `…_current`, `…_total_battery_capacity_setting`, `…_capacity_remaining`,
`…_total_voltage`, `…_temperature_sensor_N`); never index, delta, min or energy entities. Show BMS_BLE-HA's warning
when its entities are picked and say that "highest cell voltage" must be enabled in HA.

## Freshness (measured 2026-12-03, lab HA 2026.11.3, batmon entities `sensor.bat_caravan_*`)

- `render_template` re-renders only on a state change: 5 renders in 120 s for `…_cell_voltages_max`, each with a
  new value, one gap of 58 s.
- For these MQTT-fed entities HA does not record a repeat: batmon published the unchanged cell max every ~12 s
  (`3.456` three times running), but `last_reported` stayed equal to `last_changed` on every entity. So HA gives
  "time since the last change", not "time since the last report". (Whether native integrations such as BMS_BLE-HA
  or ESPHome advance `last_reported` per poll is not checked.)
- Therefore freshness is per BMS, not per entity: the device takes the newest `last_reported` over all configured
  role entities and compares it with HA's `now()` in the same render (no SNTP dependency). Pack
  current changes nearly every frame while charging (16 changes in 70 s), so a live BMS stays fresh while the
  cell max holds still. An idle pack with every value constant goes stale after the expiry and falls back to
  `vout_max_fallback`, the safe side. The cell max alone must never be the freshness source.
- The wizard requires the current entity when HA is the source (it is the liveness signal).

## Risks

- HA becomes part of the termination path; an HA restart or upgrade makes data stale → existing fallback
  (`vout_max_fallback`). Same as MQTT today.
- Template rate limits: HA limits templates over `states` (all entities) to 1/min; templates naming single entities
  are not limited. `ha scan` uses the all-entities form once.
- Token on the device grants full HA access. Recommend a dedicated HA user; never print or log it.
- TLS heap if `wss` is needed.

## Verification

- `ha find` on bench139c against a real HA on the same LAN, and with HA absent (empty list, `OK:`, no leak).
- Host tests: template builder, result scanner (escapes, `unavailable`, mV/mA, clock not set), freshness by
  `last_reported`, source switching. A Python fake HA WebSocket server (auth, render_template, re-render on change)
  for an end-to-end host or bench test.
- Bench139c against a real HA (havan's, or an HA container): BMS_BLE-HA or esphome-jk-bms entities, HA restart,
  token revoked, Wi-Fi loss, heap min-ever, `rt_callgraph` unchanged.
- Never on fry/flat until bench-validated; then a supervised run with MQTT as the comparison source.
