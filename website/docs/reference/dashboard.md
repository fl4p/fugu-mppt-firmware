---
title: Dashboard
sidebar_position: 2.5
---

# Dashboard

[`etc/config-tool/dashboard.html`](https://github.com/fl4p/fugu-mppt-firmware/blob/main/etc/config-tool/dashboard.html)
is a single-page browser dashboard for one or more converters. It connects to them over Bluetooth Low Energy (BLE),
over an MQTT broker, or both, and shows one selector tile per converter and a detail panel for the selected one.

A hosted copy is at [/tools/dashboard.html](pathname:///tools/dashboard.html). The page is one HTML file plus the
telemetry decoder `teledec.js` and its `pmini.js` codec, with no build step. The MQTT transport loads `mqtt.js` from a CDN, pinned to one
version and checked with a subresource integrity hash.

## Layout

The header holds the broker button, **+ Add BLE device** and the colour theme switch. Below it, one selector tile per
converter sits two across; a third or fourth converter adds a row. The selected tile is outlined and owns the detail
panel under the tiles. The detail panel has four tabs, **Overview**, **Battery**, **Diagnostics** and **Console**,
and the **Configure** wrench. The selected converter and the active tab are remembered in the browser; selecting
another converter keeps the tab, so two converters can be compared with one click.

Select **Hide bench devices** under **Converters** to hide bench tiles and exclude their readings from the fleet totals.
It recognizes bench hostnames, including the default `fugu-esp32s3-*` names. This browser remembers the setting. Clear it to see the devices and their latest readings again.

At phone width the tiles stay two across, the tabs move to their own line, and the chart and readings stack.

## Fleet summary

Next to the page title:

- **Solar**: the summed output power of the converters with fresh data and their summed energy for the current solar day. With a valid device clock, the firmware retains the day’s energy and peak power until local midnight (CET/CEST). Without a valid clock it closes the day after six observed hours without usable PV input. A brief gap in voltage readings pauses the timer. If more than 60 seconds pass between confirmed dark readings during that gap, or usable PV returns, the next dark reading starts a fresh six-hour interval. A warm restart preserves the timer when the RTC slow counter survives. After power loss without a clock, timing starts with the first observed dark sample.
- **Battery**: the pack power, from the live output voltage times the BMS battery current (positive while charging),
  with that voltage and current. The current comes from the telemetry field `ibat` while the device sends it, else
  from the `status` reply (every 5 min, see [Console commands used](#console-commands-used)); the newer measurement
  wins. Its age shows from 1 min on. It is dimmed when the BMS reports the current as stale or it is older than 10 min.

## Theme

The page follows the system's light or dark preference. The theme button in the header switches between **Auto**,
**Light** and **Dark** and remembers the choice. The chart panel and the console log keep a dark background in both
themes.

## Selector tiles

Each converter gets a tile, keyed by its hostname:

| Field | Content |
|---|---|
| Header | Hostname and the age of the last data point: "Live · now" (up to 2 s), "Live · 8 s ago", or "Stale · 14 min ago" |
| Power | Output power at three significant digits, in kW from 1 kW |
| Status | Charger state above the control mode |
| Footer | The most severe alert (trip, derate, then warn) with its message, else the energy of the day |

A tile whose last data point is older than three times the usual update interval, or that was restored from the
snapshot, is marked stale: its power and status are dimmed, and the detail panel says when the readings are from.

The charger state comes from the `status` reply: terminated, charging, partial hold, CV hold or blocked, with its
reason. It is green while charging, blue when terminated, yellow in a hold, orange when blocked or when a hold is
paused on [stale BMS data](../guide/charging/bms-integration.md#stale-data-and-fallback), and grey when idle.

When the firmware switches the converter off because the BMS data went stale near full, the state reads, for example,
"terminated (float), off (BMS stale near full)" in orange. The firmware reports "charging" whenever the charger is
not terminated; while the converter delivers less than 1 W, for example at night, the tile shows "idle" instead. The
state is dimmed when the reply is older than 10 minutes or restored from the snapshot.

The mode comes from telemetry. While no control mode is active, the tile shows the status line's word for it
(`start`, `uv`, `manu`, `psu`, `pvs`) instead of "N/A".

## Overview

The **Power vs. input voltage** panel shows the curve of the last MPPT sweep, read with `sweep-curve`:

- **Curve and markers**: the sweep as a solid line, the maximum power point as a diamond, and the live operating
  point as a dot. Hover the chart for the power and voltage of the nearest curve point.
- **Caption**: sweep time, maximum power point, "sweep in progress" and fetch errors. A sweep that the device flagged
  because the sky changed during it ([sweep verdict](../internals/global-sweep.md#sweep-verdict)) is drawn dimmed and
  dashed, and the caption adds "sky changed during sweep".
- **Fetching**: on connect and again after each sweep ends. **↻ Refresh** fetches it on demand, **Run sweep** starts
  a new global sweep and is disabled while a sweep runs.
- **Live curve**: a dashed line built from the telemetry stream in 0.25 V bins of input voltage. Each sample sets the
  power of its own bin and of the existing bins within ±0.5 V. Bins stay for the session (at most 400; the least
  recently updated goes first), parts not updated for ten minutes are drawn faded, and the line breaks where
  neighbouring bins are more than 2 V apart.
- **Power axis**: grows to the highest plotted value and does not shrink until a new sweep curve arrives or
  **↻ Refresh** is pressed, which start it over.
- **Narrow screens**: chart text keeps its size however small the chart is drawn; the power axis then drops its
  `0` label and the `W` unit.

The **Operating point** panel lists input voltage, output voltage, output current, duty (in counts), the `ntc_temp`
board temperature, and today's peak power and energy (`P_max_today`, `E_today`).

The periodic `V=…` status line in the device log also updates power, voltages, current and mode, so a tile stays
current between telemetry points, for example while a device in its idle profile sends telemetry only every
`tele.conf idle_interval_ms`. Within 10 s of a telemetry point the line updates only the mode: its power is the input
side (Vin·Iin, telemetry `P` is the output side) and its Vin a single raw sample.

**Mode time & input trend** is a collapsible panel under the chart; its open state is remembered.

- **Mode time**: a stacked bar with the share of the current solar day spent in each control mode, from the
  `Mode time:` line of the `status` reply (see [Mode time](#mode-time)). The legend lists modes at 0.5 % or more;
  hover a segment for its hours. It is dimmed when the reply is old or restored from the snapshot.
- **Input voltage, last 30 s**: the input voltage of the last 30 s of telemetry (the last sample of each 0.1 s) in
  device-time order, the newest sample at the right edge and the current value in its caption. A sample that arrives
  late takes its place by timestamp; one more than 30 s older than the newest (a device clock reset) restarts the
  trace. The voltage axis is refitted with 25 % headroom on each side and at least 1 V of span, then held until the
  trace leaves it or fills less than a quarter of it. A **P** button, on by default and remembered, adds the output
  power as a dashed line on a right-hand axis, fitted the same way with at least 10 W of span and not below 0 W
  unless the power is. Hidden until telemetry arrives.

## Battery

The **Charger** panel repeats the charger state and lists what the `status` reply reports:

| Row | Source |
|---|---|
| Output cap | Effective `Vout_max` |
| `Vbat_max`, `Iout_lim` | Battery voltage limit and output current limit |
| Highest cell | Highest BMS cell voltage |
| Battery current | BMS battery current |
| DoD / recharge at | Depth of discharge since full against the recharge threshold |
| Charge ceiling | Ceiling in percent |
| Last full | Time since the last full charge and the full-charge interval |
| Pack temperature | Pack temperature range |

A BMS value the device reports as stale is dimmed and marked "stale". The list is dimmed when the reply is older than
10 minutes or restored from the snapshot; the line under it gives the age of the reply.

The **Holiday mode** panel appears when the device reports holiday mode (`charger.conf` `holiday_charge` above 0). It
shows the effective state (on in yellow, or off), the quiet days counted against those needed, and the **auto**,
**on** and **off** mode buttons with the current mode pressed. A button sends `holiday <mode>`. **on** keeps the
holiday ceiling until another mode is chosen, **auto** applies it after the quiet days. The reply updates the panel
at once, a fresh `status` follows, and a refusal goes to the device's log.

## Diagnostics

The **Links** panel has one badge for BLE (only for devices with a BLE link) and one for MQTT, each with its reason
beside it (see [Badge states](#badge-states)), the stream rate and dropped bytes per link, the slower telemetry
fields (`mcu_temp`, `lag`, `heap`, `heap_min`, lifetime `E`, the `Ro`/`Rc`/`Rb` resistances once known), the MQTT
lease state, the telemetry decoder's error and resync counters, and alerts at level `unverified` (the check has no
data, for example the wire guard on a board that does not use it).

The **Alerts & device** panel lists the alerts the device publishes under `pv/alert/<hostname>/<source>`: one badge
per source, coloured by level, with level, message and time beside it. An alert that arrives while the page is open
is also written to the log. Below the alerts sit **Reconnect BLE** (when the BLE link is down), the note after a
handoff to the config editor, and **Forget device…**, which asks first, then removes the device and its snapshot.

## Console

The **Console** tab shows the device console log, including the replies to commands sent from the page, and a
command line that sends a command to the device over the active link. Arrow up and down step through the commands
sent in this session. The log opens at its newest line and follows new lines while scrolled to the bottom;
scrolling up stops following until it is back at the bottom. The periodic `V=…` status lines and the `sc:` curve
dumps are hidden unless **Status lines** and **sc: lines** are ticked.

## Configure

The wrench next to the tabs opens the [config editor](config-editor.md#opening-from-the-dashboard) in a new tab and
reads the selected device's config. Over MQTT (when the broker is connected and the device was seen on it) the link
opens the editor on the same live MQTT connection when the browser supports shared workers and both tools
are served from the same origin. Either tab can close while the other continues. If the shared connection is
unavailable, the editor uses its usual broker login. The link never contains the broker password. Otherwise, over Bluetooth, the link carries the browser's id for the device. The
firmware accepts one Bluetooth connection at a time, so the dashboard releases its own link first; the Diagnostics
tab says so and shows **Reconnect BLE** for when you are done in the editor. A device with neither a broker nor a
Bluetooth device has no wrench.

## Mode time

The firmware samples the control state every few seconds and adds the elapsed time to one of eight buckets. It
counts while the input is up (buck: the `Vin-Vout` start gate passes; boost: `Vin` above `vin_min`) or the converter runs:

- The buckets reset on the same solar-day boundary as daily energy, even while the converter is idle.
- With the input down and the converter off, the buckets retain their values until the day ends.
- The firmware keeps the buckets in RTC memory across a warm restart. A power loss or a failed checksum clears them.

| Bucket | Bar label | Condition |
|--------|-----------|-----------|
| `mppt` | MPPT | Converting, no limiter active, charger neither terminated nor paused: tracking the maximum power point (bulk), or held at a duty limit |
| `sweep` | sweep | Global sweep running. A sweep that waits for its start, for example one queued at night, is not counted here |
| `ilim` | I limit | `IinCTRL` or `IoutCTRL` limits, charger not in a hold (also while charging is blocked by a cold pack) |
| `derate` | derate | `PowerCTRL` limits (thermal derating or `P_max`) |
| `cv` | CV | `VoutCTRL` limits, or `IoutCTRL` while the charger holds (CV hold, balance, partial hold), neither terminated nor paused |
| `float` | float | Charger terminated, or a hold paused while BMS data is stale (the charger holds the float voltage): converter stopped (a full pack not discharging, see [Start while full](../internals/charger.md#start-while-full)), converting below the float voltage, or held by `VoutCTRL` or `IoutCTRL` |
| `low` | low light | Too little light: `VinCTRL` holds `Vin` at its floor because the panel voltage has sagged to it, or the converter waits after a sweep that found no usable maximum power point. Mostly at dusk and dawn, at about 1 W or less |
| `off` | off | Converter disabled with the input up for another reason: backoff after a protection trip, a BMS cutoff or another start block |

Time in manual duty (`dc`) and PSU mode is not counted.

For the limiters, see [Control loop](../internals/control-loop.md).

## Quick start

Web Bluetooth needs a Chromium browser (Chrome, Edge) and a secure context (`https://` or `localhost`). To run the
page from a checkout, serve the folder locally:

```bash
cd etc/config-tool
python3 -m http.server 8000
# open http://localhost:8000/dashboard.html
```

Then do one or both of the following:

- Click the broker button in the header, enter the broker WebSocket URL, user and password, and click **Connect**.
  Every converter that logs to the broker appears as a tile.
- Click **+ Add BLE device** and pick a converter in the browser's chooser. Repeat for each converter.

The broker button shows the connection state: "Broker online" with a green dot, "Connecting…" with a yellow one,
"Broker error" with a red one, or "Broker offline"; hover it for the status text. It opens the broker sheet. While a
session is up, the sheet shows the broker address and user and a plain **Disconnect** button instead of the URL,
user and password fields; the fields return when the session drops or you disconnect. Broker problems (a missing
password, no WebSocket listener, certificate advice, `ws://` on an `https` page) appear as notes in the broker sheet,
and the broker button gets a red "!" while one is pending. A found broker's **Connect** banner and Bluetooth handoff
notes appear above the tiles.
Without Web Bluetooth (another browser, an `http://` page or a file opened from disk), **+ Add BLE device** opens a
dialog that explains why.

The page remembers the broker URL, user and, unless **Remember password** is unticked, the password; with a user but no stored password it does not connect by itself and asks for the password instead. Where the browser supports `navigator.bluetooth.getDevices()`, devices
allowed earlier reappear after a reload. The page tries one connection to each `fugu-*` device without a click; when
that fails, or the browser requires a click, the Diagnostics tab shows a **Reconnect BLE** button instead.

The page also keeps a snapshot of up to 16 converters (the 16 seen most recently) in the browser's `localStorage`:
hostname, links seen, the last telemetry values, the last sweep curve, the last charger state and the BLE device name. After a reload these
tiles appear at once, marked stale, with the age of the values, until live data arrives; on connect the page asks each saved
host on the broker, and each host seen on that broker before, for its `hostname`. **Forget device…** in the
Diagnostics tab asks first, then removes the tile and its snapshot. Log lines, live curve
bins and credentials are not part of the snapshot.

A saved sweep curve is drawn faded, with "(saved)" after its time in the caption. The page asks for the current
curve as soon as the device is seen over MQTT or BLE, and again every 30 s until a reply replaces the saved one.

## Transports

| Transport | Connection | Telemetry source | Requirements |
|-----------|------------|------------------|--------------|
| BLE | One NUS connection per device. The device advertises as `fugu-<hostname>`; each device needs one click in the chooser. | On connect, the page sends `tele-ble 1` and decodes the stream from the telemetry characteristic. When the device refuses because its clock is not set (no Wi-Fi, no SNTP), the page sends `set-time` and tries once more. | Firmware built with BLE telemetry (`CONFIG_FUGU_WITH_BLE_TELE`), `ble` service running. See [Telemetry](../guide/telemetry/index.md). |
| MQTT | MQTT over WebSocket, `ws://` or `wss://`. The hosted `https` page can only use `wss://`. | Messages on `pv/tele/<hostname>`, either published by the device while a `tele-mqtt <seconds>` lease runs (build option `CONFIG_FUGU_WITH_TELE_MQTT`), or republished from the UDP telemetry wire by a host-side relay. | `mqtt.conf cmd_input=1` for commands. See [MQTT topics](mqtt.md#telemetry-stream). |

The page subscribes to `pv/log/#`, `pv/alert/#` and `pv/tele/#`, and sends commands on `pv/log/<hostname>/cmd`. When
a device has both links, BLE carries telemetry and commands, and the page does not lease the MQTT stream for it.

### Finding the broker

When no broker URL is stored and no MQTT client is connected, the page reads the broker from the first device that
connects over BLE:

1. After the BLE enable sequence, the page sends `get-config mqtt.conf` and takes the host from `broker_uri`, plus
   `username` and `password`.
2. It probes WebSocket listeners on that host, one at a time with a 3 s timeout each: `ws://<host>:1885`, `:9001`,
   `:8083`, `:8080`, and last the port from `broker_uri`. The first that accepts a connection (subprotocol `mqtt`)
   wins; the probe closes it at once.
3. On success the page fills in the URL, user and password fields and shows a banner with a **Connect** button. It
   does not connect by itself. The password stays in memory unless **Remember password** is ticked.

Without a listener on any of these ports, a note in the broker sheet says the broker has no WebSocket listener on the usual ports. An
`https` page cannot open `ws://` connections, so it probes `wss://<host>:8884`, `:8084` and `:443` instead and, when
none opens, says so.

### TLS

The hosted `https` copy of the page can only talk to a broker over `wss://`, and the browser must trust the broker's
certificate. A broker on a private network usually has no publicly issued certificate; a small private certificate
authority works: issue the broker a server certificate whose subject alternative names list the IP addresses and host
names clients use, give the broker the certificate and key (Mosquitto: `certfile`, `keyfile` on a `websockets`
listener), and install the CA certificate once on each phone or computer that should open the page. A certificate the
browser does not trust fails silently in the probe. The browser shows no warning for a WebSocket and gives the page
no reason.

Without installing the CA, Chromium browsers can be told to accept the broker's certificate once: open the
listener's address as a page, `https://<broker>:<wss port>/`, and choose "Advanced" and "Proceed". The page itself
stays empty or shows an error, because the listener serves no web page, but the browser remembers the choice for that address and
the dashboard's `wss://` connection then succeeds. Chromium can restrict this one-time exception to the tab. In that case each tool opens its own connection. Install the broker CA to share the connection across tabs. Chrome also asks once whether the page may reach devices on the
local network; the broker is one of them, so allow it. Firefox has no such prompt, and its `about:config` setting
`network.websocket.allowInsecureFromHTTPS` lets the `https` page use a plain `ws://` listener instead.

The dashboard offers this step itself. When a `wss://` connection fails before the broker has answered, a note in
the broker sheet says "Could not open a secure connection to `<host>:<port>`. If the broker uses a private certificate, open it once
and accept the warning, then come back." Its button **Open https://`<host>:<port>`** opens the address in a new
tab. When the dashboard tab gets the focus again, it reconnects once right away; the regular reconnect every 5 s
continues as well. If that fails too, the banner and the button stay, and another immediate reconnect needs another
click. The banner goes away once a connection succeeds.

Before showing the banner, the page opens a bare WebSocket to the broker URL and closes it again. The banner
depends on the result:

| WebSocket check | Banner |
|---|---|
| opens | The broker accepts the WebSocket, but the MQTT connection failed, with the reason if there is one. Check the broker's log. No button. |
| fails, `wss://` | The certificate advice above, with the button. It also covers an unreachable broker and blocked local network access, which look the same to the page. |
| fails, `ws://` | Could not open a WebSocket: check the address, the port and the broker's WebSocket listener. |
| no answer in 5 s | No answer from the broker: check the address and that the broker is running. |

Until the first connection succeeds, the status reads "not connected to `<host>:<port>`, retrying every 5 s".

When the broker rejects the username or password, the status reads "`<host>:<port>` refused the login" with the
broker's reason, and the page stops reconnecting until you press **Connect** again.

A connection that worked and then drops gets no banner. The status says how long it ran, when data last arrived and
the error if there was one, for example "lost `<host>:<port>` after 3 min (last data 65 s ago): Keepalive timeout,
retrying every 5 s". A browser throttles a background tab, so its connection can time out while the tab is hidden.
Such a drop reads "paused in the background, reconnecting", not as an error, and the page reconnects as soon as the
tab is visible again.

The fields can also be prefilled from the page URL: `dashboard.html?mqtt=ws://<host>:<port>&user=<name>`. The page
does not connect on its own then, and never reads a password from the URL.

The config editor's **Open dashboard** link uses the fragment instead:
`dashboard.html#mqtt=<ws url>&user=<name>&device=<hostname>` or
`dashboard.html#ble=<device id>&name=<advertised name>&device=<hostname>`. The page removes the fragment from the
address at once. An MQTT link from a connected editor can also carry a temporary session token in the fragment.
For MQTT the dashboard joins the editor’s live shared connection when available. It can also
connect with a matching saved login or ask for the password. For Bluetooth it
tries the named device with the full set of connect retries (the editor has just released it), and shows a banner
when the browser has not allowed this page that device yet. It selects the device's tile and scrolls it into view
once it appears.

## Console commands used

| Command | When the page sends it |
|---------|------------------------|
| `set-time <epoch_ms>` | Only when `tele-ble 1` or `tele-mqtt` is refused because the device clock is not set, followed by one retry of that command. |
| `hostname` | After a BLE connect, to name the tile. The page waits up to 8 s and asks once more; without a reply it uses the advertised name minus `fugu-`. Also on each broker connect, to every saved host and to each host seen on that broker before (up to 32). |
| `tele-ble 1` | After a BLE connect, to start the BLE telemetry stream. |
| `get-config mqtt.conf` | After the BLE enable sequence, while no broker URL is stored and no MQTT client is connected, to find the broker (see [Finding the broker](#finding-the-broker)). |
| `tele-mqtt 120` | Over MQTT, about 5 s after a device first appears, also when its telemetry already arrives (another client's lease can expire at any time). The page renews the lease every 60 s while the tab is open, on a broker reconnect, and once more when the tab becomes visible again. When telemetry had been arriving and stops for 15 s, the page requests the lease again, at most once per 15 s, while the lease is running, unanswered, or refused for a transient reason; not for relay-fed devices or after a permanent error such as `disabled`. Devices without the command are not asked again. |
| `sweep-curve` | On connect, after each sweep and its verdict, and on the refresh button. Up to two retries, 4 s timeout each. |
| `status` | Next to the first `tele-mqtt` lease request and after the BLE enable sequence, on a broker reconnect, and every 5 min while the page is visible and the device has a link. One request at a time, 6 s timeout, one retry after a timeout. |
| `holiday <mode>` | On the holiday mode buttons in the Battery tab. One request at a time, 6 s timeout, then `status`. |
| `sweep` | On the **Run sweep** button of the chart, which is disabled while the device reports a sweep in progress. |

See [Console commands](console.md) for the replies.

## Badge states

The reason stands beside each badge in the Diagnostics tab. The badge colour shows the state:

| Badge | State | Meaning |
|-------|-------|---------|
| BLE | on (white) | Connected, telemetry stream running. |
| BLE | pending | Connecting, reconnecting, or enabling telemetry. |
| BLE | refused | Connected, but telemetry did not start: the firmware has no telemetry characteristic or no `tele-ble` command, or `tele-ble 1` returned an error such as an unset clock. |
| BLE | off | No BLE link, or disconnected. A **Reconnect BLE** button appears in the Diagnostics tab. |
| MQTT | on (white) | Telemetry lease running (seconds left and dropped bytes beside it), telemetry from a relay, a device without `tele-mqtt` (relay-fed), or log only. |
| MQTT | pending | Requesting a lease. |
| MQTT | refused | `tele-mqtt` returned an error (reason beside it), or the device did not reply. The page retries every 60 s after a missing reply or a transient error (`mqtt not connected`, `clock not set`, `low heap`, `out of memory`), not after other errors such as `disabled`. |
| MQTT | off | Broker not connected, or the device has not been seen on the broker. |

Without telemetry, a device shows the log and the sweep curve but no live values. The MQTT reason then tells why:

- "log only": the device logs to the broker, but no telemetry has arrived on `pv/tele/<hostname>` and no lease is
  requested yet, for example in the first seconds after the device appears.
- "firmware without tele-mqtt (relay-fed)": the device answered `tele-mqtt` with `Unknown command` or `Command not
  found`. Live values appear only once a relay publishes its `pv/tele/<hostname>` topic.
- A `tele-mqtt` error (MQTT refused): the reason from the device, for example `low heap`, or UDP telemetry running the text wire (`tele.conf binary=0`). The page sets the clock itself when the reason is an unset clock.

## Security

:::caution
With **Remember password** ticked in the broker sheet (the default), the broker password is stored in plain text in the browser's
`localStorage` for the page's origin. Unticked, the password stays in memory for the session only, and a stored
password is removed. The URL and user are always stored, as are the device snapshots (no credentials). The dashboard keeps its password under its own
keys, separate from the configuration editor's.

The hosted copy shares its `github.io` origin with every other project page on that host, and script on any of those
pages can read its `localStorage`. Do not tick **Remember password** on the hosted copy; serve the page yourself if the
password should be remembered.
:::

Broker discovery reads `mqtt.conf` over BLE, so the device sends its MQTT username and password over the BLE link,
and the reply also appears in the device's log. Anyone who can connect to the device's BLE console can read these
credentials the same way.

With `cmd_input=1`, anyone who can publish to the broker can control the converter, and the command line in the
Console tab sends any command. Use broker authentication and ACLs, and give the dashboard's broker user only the topics it needs.
