---
title: Config editor
sidebar_position: 2
---

# Config editor

**Open the editor:** [fl4p.github.io/fugu-mppt-firmware/tools/conf-editor.html](https://fl4p.github.io/fugu-mppt-firmware/tools/conf-editor.html)

[`etc/config-tool/conf-editor.html`](https://github.com/fl4p/fugu-mppt-firmware/blob/main/etc/config-tool/conf-editor.html)
is a single-page browser editor for the board `.conf` files. It reads them from a device, an archive or a shipped
board preset, shows each key with its unit, description and default, and then downloads a `.zip` or writes only the
changes back to the device.

After an MQTT read, copy the address bar URL or a file tab’s link to share that device and file. The recipient’s editor reads the device and opens the file. The link includes the MQTT hostname, broker endpoint and username. Each browser uses its own login. If the broker URL contains credentials, a query or a fragment, the link uses the recipient’s saved broker instead.

For a short link, use `conf-editor.html#device=flat&file=board`. This opens `board.conf` on `flat` through the reader’s saved broker, or asks for the broker details on first use. Omit `&file=board` to open the default tab. A file-only link such as `conf-editor.html#board` selects a tab after the reader loads a configuration.

Connected to a device, the editor also shows a [live status strip](#live-strip) and offers three panels: a
[console](#status-and-console) for the device output and commands, [Services](#services) to switch firmware services
on, off or restart them, and [Tests](#tests) to run measurements (MPP sweep, coil inductance), self-tests and
calibrations.

The editor has no build step. Next to `conf-editor.html` it loads three scripts from the same folder:

- `fugu-link.js`, the console link over serial, Bluetooth and MQTT. The editor does not work without it.
- `teledec.js` and `pmini.js`, which decode the sweep curve that the **MPP sweep** entry in the [Tests](#tests) panel
  draws. Without them the entry shows the sweep result as text only.

The hosted copy has all three. The MQTT transport loads `mqtt.js` from a CDN; the other paths work offline.

## Quick start

Web Serial and Web Bluetooth need a Chromium browser (Chrome, Edge) and a secure context (`https://` or
`localhost`), so serve the file locally:

```bash
cd etc/config-tool
node gen_presets.mjs        # board presets for "Start from a preset" (generated, not committed)
python3 -m http.server 8000
# open http://localhost:8000/conf-editor.html
```

The start screen offers three choices: **Connect to a device**, **Open a file** and **Start from a preset**. Each
one expands in place to show its buttons.

To read, edit and write back a device config over USB, follow these steps:

1. Open **Connect to a device**, click **USB serial** and pick the port. The editor sends `hostname` and one
   `get-config <file>` per known file, then opens the editor.
2. Edit values. A changed field shows "was: … revert" under it, and the file list shows a change count.
3. Click **Review changes** in the top bar. The sheet lists every change as old → new.
4. Click **Push N changes to `<hostname>` over USB serial**. The editor sends each command and waits for its
   `OK:`/`ERR:` reply.
5. Optionally, click **Download .zip** in the same sheet to keep a copy.

`set-config` persists each value to the file on flash. Most files need a reboot before a key is applied. See
[When changes take effect](config/index.md#when-changes-take-effect) for details.

## Sources

| Source          | Button                                           | Notes                                                                 |
|-----------------|--------------------------------------------------|-----------------------------------------------------------------------|
| `.zip` archive  | **Choose .zip**, or drop it on the start screen  | Stored and deflate entries                                            |
| Folder          | **Choose folder**, or drop it on the start screen | e.g. a `config/<board>` folder                                       |
| Board preset    | **Start from a preset**, then **Load**           | A `config/<board>` shipped with the firmware; see [Board presets](#board-presets) |
| USB serial      | **USB serial**                                   | Web Serial at 115200 baud; the port stays open between read and push, so the device is not reset |
| Bluetooth (NUS) | **Bluetooth**                                    | Web Bluetooth, Nordic UART service; the OS may prompt for pairing     |
| MQTT            | **MQTT broker…**                                 | WebSocket broker URL (`ws://` or `wss://`); needs `mqtt.conf` `cmd_input=1` |

Over Bluetooth, a host without a bond pairs at the editor's first command (see
[Connecting: BLE](../guide/connecting.md#ble)). If that command is still waiting after about 2 s, the status line
asks you to accept the pairing request. On Android the request drops into the notifications after a few seconds and
times out after about 30 s; if the link then drops, the error message lists a missed or timed-out pairing request
among the causes.

Once a config is loaded, the **Open** menu in the top bar offers the same device and file sources, plus
**Start screen**. From there a "Back to …" link returns to the loaded config.

Files other than `*.conf` in an archive or folder are kept and written back unchanged.

### Board presets

**Start from a preset** loads one of the board configs under `config/`, so you can edit a known board without a
device or an archive. The list comes from `presets/index.json`, which `etc/config-tool/gen_presets.mjs` generates by
mirroring every `config/<board>/conf/*.conf` except `wifi.conf` and `mqtt.conf`, which hold
credentials; device captures under `config/dl/` are skipped. The `presets/` tree is a build artifact and is not committed, so
re-run the script after a config change. The website build regenerates its own copy into `static/tools/presets/`.

### Overlay on a device read

Loading a source replaces the previous config, with one exception: after a live device read, opening a `.zip`,
folder or preset overlays it onto the device values instead. Every value that differs shows up as a pending change,
so you can review what a stored config would alter before pushing it.

- A file included in the overlay fully replaces that file. Keys it omits are cleared.
- Files it doesn't include are left untouched.
- The editor jumps to the first file with a change, and the top bar shows `<device> ← <source>`.

To drop an archive or folder for an overlay, go to **Open** → **Start screen** first.

If the loaded config has changes that were neither pushed nor saved, the editor asks before a load replaces them.
For a device read it asks after you pick the device. Leaving or reloading the page with changes also asks first.

### MQTT scan

**MQTT broker…** remembers the last broker URL and username. Leave **Remember password in this browser**
checked to reuse the password for that broker and user. Clearing the checkbox removes the saved password.
Press Enter to scan, or to read the selected device when you open the dialog from the dashboard.
**Scan for devices** subscribes to `pv/log/#` and the retained presence topics `pv/dev/+`. It also
probes the hosts remembered for that broker with the `ip` command.

The list shows every `<hostname>` seen publishing or present and marks those whose presence is `offline`. It keeps
listening while the dialog is open and reconnects every 3 s if the broker drops. Pick a device to read its config.
See [MQTT topics](mqtt.md).

### Connection failures

Every failure message names the broker as `<host>:<port>`, says how far the connection got and what to try next.

When the broker rejects the username or password, the dialog says "`<host>:<port>` refused the login" with the
broker's reason. Other refusals give the reason and the MQTT return code.

A browser gives no reason when a WebSocket fails. A broker certificate that the browser does not trust, an
unreachable broker and a denied local network access prompt all look the same, and for a WebSocket the browser shows
no certificate warning. So after a failure the editor opens a bare WebSocket to the broker URL and closes it again:

| WebSocket check | Message |
|---|---|
| opens | The broker accepts the WebSocket, but the MQTT connection failed, with the reason if there is one. Check the broker's log. |
| fails, `wss://` | Could not open a secure connection, with the certificate advice below. |
| fails, `ws://` | Could not open a WebSocket: check the address, the port and the broker's WebSocket listener. |
| no answer in 5 s | No answer from the broker: check the address and that the broker is running. |

For a `wss://` broker that fails the check, the dialog shows:

> Could not open a secure connection to `<host>:<port>`. If the broker uses a private certificate, open it once and
> accept the warning, then come back.

**Open https://`<host>:<port>`** opens the broker's address in a new tab. Choose **Advanced** and then
**Proceed** there. An empty page or an error page follows, because the listener serves no web page. Chrome may also
ask whether the editor may access devices on the local network; allow it, or the connection fails as well. When you
return to the editor tab, it repeats the scan (or the **Read `<hostname>`** of a
[dashboard link](#opening-from-the-dashboard)) once. If that fails
too, the message and the button stay, and the editor retries again only after another click. See
[Dashboard: TLS](dashboard.md#tls) for setting up a broker certificate.

If the broker drops a scan that was listening, the status says how long the connection ran and when data last
arrived, and the scan reconnects every 3 s. If the connection to a device that was read drops, the status says the
same, and the next push reconnects. A drop while the editor tab is in the background is not shown as an error.

### Opening from the dashboard

**Configure** (the wrench next to the tabs of the selected converter on the [dashboard](dashboard.md)) opens the editor in a new tab and reads that device's config at
once. The device travels in the URL fragment, which the browser does not send to the web server:

| Link | Fragment |
|------|----------|
| MQTT | `conf-editor.html#mqtt=<ws url>&user=<name>&device=<hostname>` |
| Bluetooth | `conf-editor.html#ble=<device id>&name=<advertised name>&device=<hostname>` |

A connected dashboard can include a temporary MQTT session token in the fragment.
The editor removes the fragment from the address as soon as it reads it, before connecting, so reloading the tab or
using a bookmark of it does not read the device again. The link is a read like any other: with unsaved changes
loaded, the editor asks first, and nothing is pushed.

- **MQTT**: when both tools run on the same origin and the browser supports shared workers, the editor joins
  the dashboard’s active broker connection. This works even if you chose to keep the broker password in memory.
  Either tab can close while the other continues. If the shared session is unavailable, the editor uses its
  usual broker login. The link never contains the broker password.
- **Bluetooth**: the editor opens the device through `navigator.bluetooth.getDevices()`, the devices this site was
  allowed earlier, without the device chooser. The firmware accepts one Bluetooth connection at a time, so the
  dashboard drops its own link before it opens the editor. If the device is not among the allowed ones, the browser
  lacks `getDevices()`, or the device does not accept the connection (another tab or client still holds it, or it is
  out of range), the status line says so and the start screen opens **Connect to a device**: click **Bluetooth** and
  pick it in the chooser.

## Layout

The top bar shows the source name and the connection state. The state always refers to the device a push would go
to: "Connected to `<hostname>` over MQTT" with a green dot while that link is open, "Disconnected from
`<hostname>` over MQTT" once it is closed, "Connecting …" during a read, and "Not connected" when there is nothing
to push to. While that link is open, a [live strip](#live-strip) follows it.

The right side of the top bar holds the **Open** menu, the **Console** toggle, the **Services** and **Tests** buttons
and the primary button: **Review changes** with a count, or **Save a copy** when nothing has changed.

The file list on the left has one entry per conf file, in three groups:

| Group             | Files                                                                                   |
|-------------------|-----------------------------------------------------------------------------------------|
| **Hardware**      | `board`, `sensor`, `limits`, `coil`, `converter`; a wrong pin, divider or limit can damage the converter |
| **Settings**      | All other files the source contains                                                     |
| **Not on device** | Files the firmware reads but the source lacks. Fill a key to create the file; untouched, it is not written |

A changed file shows an amber dot with its number of changed fields.

Each file page starts with the file name, its path, "N of M keys set" and a one-line note on what the file
controls. The keys follow, grouped by shared prefix (`i2c_`, `ina226_`, …) into groups that start collapsed. A collapsed
group that holds changed or invalid keys shows an amber dot with their count. At the bottom sit **Show all N keys**
(see [Short view](#short-view)) and the folded sections **Add a key** and **Show `<file>` as text**.

On a narrow screen the file list becomes a horizontal strip with small group labels, rows stack, and the review,
console and services sheets open from the bottom. The page follows the system light or dark setting.

### Live strip

While the editor is connected to the device it read, the top bar shows one line of live status: input power, input
and output voltage, the operating mode, the age of the last status line and a link to the dashboard. The values come
from the periodic `V=… st=…` status line in the device log (every 3 s while converting, every 24 s while stopped) and
from the status line every command prints. The strip only listens; it sends no commands.

| Part | Shows |
|------|-------|
| Dot | Green while the last status line is fresh; grey after 10 s without one (30 s while stopped or under 0.5 W) |
| Mode | MPPT, Sweep, CV, CC, CP, manual, PSU, PV sim; **stopped** (waiting to start) and **undervoltage** in amber |
| Dashboard link | Over MQTT, **Open dashboard** opens the dashboard on the same broker in a new tab. Over Bluetooth, **Release link & open dashboard** closes the editor's own link first, because the device takes one Bluetooth connection at a time. A later push reconnects once the dashboard has released the link. Over USB serial there is no link. |

The strip never changes the height of the top bar. When space is short it drops, in this order, the voltages, the
age, the dashboard link and the mode (in a stopped state it keeps the mode and drops the power), and on a narrow
screen it may hide altogether.

## Short view

Each file opens in a short view. It shows the keys that are set, changed, or commonly edited (such as `mcu`,
`pwm_freq`, the side limits, `L0`, `topo` and the charge targets). **Show all N keys** at the bottom of the page
lists every key the firmware reads from that file, except unset keys that the current settings make unused (see
[Dependent keys](#dependent-keys)); N counts exactly the rows it shows. Group headings then show how many of their
keys are set. **Show fewer keys** switches back. The choice is kept per file.

## Keys

Each row shows these elements:

- The key name. Its tooltip names the type (`byte`, `long`, `float`, `string`) and the `ConfFile` getter the firmware
  uses. Clicking it focuses a text field; it never toggles an on/off switch.
- A one-line description, followed by the default value where the firmware has one. Click the description or focus
  the field to read the full text. A key without curated metadata says "No description".
- The value: a text field, a dropdown for keys with a fixed set of values, or an on/off switch for bool keys. The
  unit follows the field.
- A **×** button on hover, which removes the key from the file.

An unset key shows `<not set>`. A changed row gets an amber bar and border and a "was: … revert" line under the
field. Click it, or press Enter on it, to restore the loaded value.

A `float`, `byte` or `long` field is checked the way the firmware's `ConfFile` getters parse it. A value that fails
gets a dashed border and a message under the field:

- `float`: a decimal number with an optional sign, dot and exponent (`0.5`, `-1e-3`), or `inf` or `nan`. A comma, a
  trailing letter or a value beyond the float range fails.
- `byte`, `long`: decimal, lowercase `0x` hex or lowercase `0b` binary. A leading `0` means octal, so `08` fails and
  `010` reads as 8. A sign forces decimal, so `-0x10` fails. A `byte` must be 0–255, a `long` must fit in 32 bits.

The check warns but does not block. The value is still saved, and a push asks once more before it sends an invalid
value.

If a file sets a key more than once, the editor shows one row with the last value, the one the firmware uses. An edit
rewrites every occurrence.

### Unset and empty values

- Clearing a field, or ×, deletes the key on push. `0` is a real value.
- An existing empty value (`key=`) is kept if untouched, but an empty value can't be written.
- In a downloaded `.zip`, a hand-emptied existing key stays as `key=`. Use × to drop the line.

### Dependent keys

Some keys only matter for a certain value of another key. The editor follows these rules from the firmware:

| Keys | Rule |
|------|------|
| `pwm_driver_logic` (board) | Required, `HiLi` or `InEn`. The firmware has no default and stops on another value |
| `pwm_in` (board) | Required with `InEn` |
| `pwm_en` (board) | Required with `InEn` |
| `pwm_hi`, `pwm_li` (board) | Read with `HiLi`, both required |
| `pwm_enable_pin`, `pwm_enable_level` (board) | Optional HiLi control pin. Assigning a pin requires an enable level |
| `psu_vout` (converter) | Read with `mode=psu`, required |
| `pvemu_isc`, `pvemu_voc` (converter) | Read with `mode=pvemu`, required |
| `pvemu_k`, `pvemu_slew`, `pvemu_iout_span`, `pvemu_shade` (converter) | Read with `mode=pvemu` |
| `psu_vout`, `pvemu_*` (converter) | Not read while tracker.conf `target_duty_cycle` is between 0 and 1, which overrides `mode` |
| `hs_clamp` (board) | Needs `bflow_bat` on (any non-zero value) |
| `bflow_enable_pin`, `bflow_enable_level` (board) | Assign a GPIO and select the level that turns the backflow switch on |
| `bflow_bat` (board) | Needs a backflow switch pin |
| `bflow_bat`, `hs_clamp` (board) | Need converter.conf `topo=buck` |

A key that is not read under the current value is hidden while it is unset, also under **Show all**. If it has a value
or a pending change, it shows faded with "not used with …", so you can remove it. A required key that is empty
always shows, with an amber "required for …" note, and its group opens. A missing condition shows as "needs …". The
notes warn but do not block. An unset `mode` counts as `mppt`, its firmware default; an unset or unknown
`pwm_driver_logic` leaves the pins as they are.

Changing a controlling value updates the rows at once and opens the group with the keys it brings in. A rule that
depends on another file applies when you open that file's tab.

### Gate driver inputs

In board.conf, choose `pwm_driver_logic` in the **Gate driver** block. The editor shows the inputs for that logic and identifies which input switches and which rectifies for the selected converter topology.

| Logic | Buck: switches / rectifies | Boost: switches / rectifies |
|-------|----------------------------|-----------------------------|
| InEn  | `pwm_in` / `pwm_en`        | `pwm_en` / `pwm_in`         |
| HiLi  | `pwm_hi` / `pwm_li`        | `pwm_li` / `pwm_hi`         |

Choose the logic from the driver's input truth table. A pin marked EN can accompany either two independent gate inputs or a single PWM input.

| Driver inputs | Behavior | Example |
|---|---|---|
| HiLi with active-high EN | HI and LI control their respective outputs when EN is high. EN low turns both off. | [TI UCC27282, DRC package, Table 7-3](https://www.ti.com/lit/ds/symlink/ucc27282.pdf#page=16) |
| HiLi with active-high DIS | INA and INB control their respective outputs when DIS is low. DIS high turns both off. | [TI UCC21330, Table 7-3](https://www.ti.com/lit/gpn/UCC21330#page=21) |
| HiLi with two inputs | HI and LI control the outputs separately. Setting both low turns both off. | [TI LMG1210, independent input mode, Table 1](https://www.ti.com/lit/gpn/LMG1210#page=15) |
| InEn | With EN high, PWM high selects the high side and PWM low selects the low side. EN low turns both off. | [TI LMG1210, PWM input mode, Table 1](https://www.ti.com/lit/gpn/LMG1210#page=15) |

For a HiLi driver with an EN input, set `pwm_enable_pin` to its GPIO and choose **high** for an active-high enable input. Choose **low** for an active-high DIS input. A driver with only HI and LI needs neither setting. The backflow switch uses the same convention. A configured GPIO 0 is a pin assignment.

## Review and push

**Review changes** opens a sheet with every change, grouped by file:

- Each change reads old → new, or → *removed* for a cleared key. An invalid new value is underlined and its warning
  repeated.
- **Undo** reverts that change. Clicking a key name jumps to its field.
- With a device to push to, each change says when it takes effect: "now", "after restarting mqtt", "after reboot",
  or "when next used". `ftp_user` and `ftp_pass` add that they are ignored while credentials are stored in NVS,
  `lcd.conf` `addr` that it applies only while no display has been found, and the `vconv.conf` keys of the [simulated converter](../development/simulation.md) that `vconv set`,
  `vconv pv` or `vconv bat` changes them at once, in RAM only. The
  footer sums it up, for example "Takes effect after: restarting mqtt, reboot".
- An amber list above the files warns about dependent keys a change breaks (see [Dependent keys](#dependent-keys)),
  and about switching off a service that carries a console: `mqtt` (a charger that gets its [BMS data](../guide/charging/bms-integration.md) over MQTT then
  falls back to its stale-cell voltage cap), `ble`, `telnet` or `tlscon`. Switching off `ha` warns that a charger
  with `bms_source=ha` loses its BMS data and falls back to the same cap.
- **Commands sent to the device** unfolds the exact command list.

The sheet footer holds the save actions:

| Action                         | Result                                                                                   |
|--------------------------------|------------------------------------------------------------------------------------------|
| **Download .zip**              | `<source>-edited.zip` if anything changed, else `<source>-backup-<YYYY-MM-DD>.zip`. Non-`.conf` files from the source are carried over unchanged |
| **Push N changes to `<hostname>` over …** | `set-config <file> <key> <value>` per added or edited key, `del-config <file> <key>` per cleared key. A service's `enabled` and `log_level` go as `svc on <name>` or `svc off <name>` and `svc log <name> <level>` ([services](services.md)) instead, unless the firmware does not have that service: then they go as `set-config` and take effect after a reboot. Only changed fields are sent |

The push button appears only when the loaded config was read from a device, and names that device. It stays
available after a file or preset is overlaid onto that read. A config loaded from a file or preset alone has no
push target; read the device first and then open the file over it. If a connect to another device fails, the
loaded config and its push target stay with the device it was read from. The push reopens a closed connection
without asking for the port or device again. With no changes, the sheet offers **Download backup .zip** instead.

A push starts from this button without a second confirmation, unless a value is invalid: then a dialog lists the
invalid values and asks again. The console opens and shows each command and its reply. A field the device
confirmed with `OK:` loses its change mark, and fields that failed stay marked. A service switched on by the push
that fails to start counts as failed, with the firmware's reason.

The editor sends one command sequence at a time: while a push, an apply step or a Services action runs, the push
and apply buttons, the Services controls and the console input are disabled.

### Applying a push

The firmware writes a pushed key to its file but does not apply it. When it takes effect depends on the file:

| Change | Takes effect |
|--------|--------------|
| `enabled`, `log_level` of a service (mqtt, tele, ftp, http, telnet, tlscon, lcd, scope, ble, bsync, extport, ha) | Now: sent as `svc on`, `svc off` or `svc log`, which also save the file |
| mqtt.conf | After `svc restart mqtt` |
| tele.conf | After `svc restart tele`; `adv_ms` after `svc restart ble`; `ble` the next time the stream is started; `idle_interval_ms` after a reboot |
| ftp.conf | After `svc restart ftp`; `ftp_user` and `ftp_pass` also after `svc restart http`, which uses the same login |
| http.conf, tlscon.conf, telnet.conf, lcd.conf, extport.conf, ha.conf | After restarting that service |
| sync.conf | Beacon keys after `svc restart bsync`; `wired_role`, `wired_phase_deg` and `wired_phase_ns` after a reboot |
| Everything else, and a cleared `enabled` or `log_level` | After a reboot |

Switching off the service the editor is connected through (mqtt over MQTT, ble over Bluetooth) is sent as
`set-config` and takes effect after a reboot, so the push keeps its connection.

After a push in which every command succeeded, the console shows what is still needed, with a button for each step:
**Restart mqtt** and so on, or only **Reboot device** when a reboot is due, since it covers the restarts. A failed
push shows no buttons. The buttons only act on the device that was pushed to; reading another device hides them,
while reading the same device again keeps them.

A restart starts a service even when it is switched off. So a service that is off, after the push or later, gets
no **Restart** button; the console says the change applies when that service is turned on. Before it restarts a
service, the editor reads `svc list` again and stops if the service has been switched off meanwhile.

**Reboot device** asks first: the converter stops converting, reboots, and the editor's connection drops. If the
push switched off the service the editor is connected through, the dialog says instead that this connection does
not come back after the reboot and that you need another connection. Restarting the service the editor is
connected through also asks first, and drops the connection.

A step counts as done only when the device confirms it, and only then does its button go:

| Step | Confirmed by |
|------|--------------|
| Reboot device | The device's `Rebooting` line; the editor then closes the connection |
| Restart of another service | `OK:` without a failed-start message |
| Restart of the service the editor is connected through | `OK:`, or the link going down (presence message over MQTT, dropped Bluetooth link), and the service listed as Running afterwards |

Without that confirmation the status reads "sent, not confirmed", the button stays, and you can check in
**Services** or read the device again. A failed start shows the firmware's reason.

The sheet is a modal dialog: Tab stays inside it, Esc closes it, and focus returns to **Review changes**. Esc also
closes the **Open** menu and the console.

:::warning
Pushing edits `board.conf`, `sensor.conf` and `limits.conf` on a running converter. Wrong pin, divider or limit
values can damage hardware. Check the change list in the review sheet before you push.
:::

## Status and console

Progress and errors appear in the top bar next to the connection state, or under the choices on the start screen. A
spinner runs while the editor connects and reads the config. If some files did not answer in time, the status line
lists them, and they appear under "Not on device".

**Console** opens a side panel below the top bar (a bottom sheet on a narrow screen) with the live device output and a command field that writes to the active connection.
It renders the firmware's ANSI log colours, shows `ERR:` replies in amber, and follows new output unless you have
scrolled up. See [serial console](console.md).

## Services

**Services** opens a panel with the firmware's services (see `svc` in [serial console](console.md)), read with
`svc list`. It is available only while the editor is connected to the device the config was read from. Each row
shows the service name, its state (green dot for Running, grey for Stopped, amber for Failed) and its status
detail, with three controls:

| Control   | Command                        | Effect                                                         |
|-----------|--------------------------------|----------------------------------------------------------------|
| Log level | `svc log <name> <level>`       | Saved in the service's `.conf` file and applied at once        |
| Restart   | `svc restart <name>`           | Stops and starts the service; off while the service is switched off, which the firmware refuses too |
| On/off    | `svc on <name>` or `svc off <name>` | Saved in the service's `.conf` file and started or stopped at once |

The list is read again after each action and with the refresh button. A rejected command shows the firmware's
reason, and a service that fails to start after **On** or **Restart** shows why. A command without a reply reads
"sent, not confirmed". The loaded `<name>.conf` follows a saved on/off or log level, unless that field has an unsent
edit. A restart here also removes the matching **Restart** button from the console.

Stopping or restarting the service the editor is connected through (`mqtt` over MQTT, `ble` over Bluetooth)
drops that link, so the editor asks first. The device cannot send its `OK:` over a link it just stopped. A stop
therefore counts as confirmed only when the link visibly goes down: an `offline` presence message over MQTT, or the
device dropping the Bluetooth link. Otherwise the panel says the command was sent but not confirmed. After a stop
the top bar shows the device as disconnected either way; turning the service back on needs another connection.
After a restart the editor waits for the device to answer again and checks that the service is Running.

Stopping `mqtt` also asks first, because a charger that gets its BMS data over MQTT loses it and falls back to
its stale-cell voltage cap.

## Tests

**Tests** opens a panel that runs measurements, self-tests and calibrations on the device, one at a time. Like
**Services**, it is available only while the editor is connected to the device the config was read from. On first
open it sends `help` to learn which commands the firmware build has, and probes `measure-coil` with no arguments if
`help` does not list it; tests the build lacks are hidden and named at the end.

| Test | Group | Command | Asks first |
|------|-------|---------|------------|
| Protection self-checks | Status | `selftest` | no |
| [Low-side timing calibration](../internals/rect-cal.md) | Status | `rect-cal status` | no |
| Output wire guard | Status | `wire` | no |
| ADC calibration (eFuse) | Status | `adc-cal` (ESP32-S3 builds) | no |
| MPP sweep | Measurements | `sweep`; **Read last sweep** sends `sweep-curve` | yes; not for reading |
| Coil inductance (L0) | Measurements | `measure-coil l0` (`CONFIG_FUGU_WITH_MEASURE_COIL`); **Save L0** sends `set-config coil.conf L0 <value>` | yes; not for saving |
| Coil DC bias | Measurements | `measure-coil l0`, then `measure-coil l0 f=<Hz>` | yes |
| Backflow switch | Self-tests | `selftest bflow`, abort with `selftest abort` | device name |
| Clear latched faults | Self-tests | `selftest clear` | device name |
| Low-side timing (rect-cal) | Calibration | `rect-cal [force]`, abort with `rect-cal abort` | yes; device name with `force` |
| Low-side timing from a coil sweep | Calibration | `measure-coil ls [apply]` | yes |

### Status block

The panel opens with a **Status** block. Each time the panel opens, the editor reads the four read-only status
commands in turn (`selftest`, `rect-cal status`, `wire`, `adc-cal`) and shows one line per check, for example
"OK, nothing latched" or "offset 500 ns, idle". A dot before the value rates it:

- green: the check is fine;
- amber: it needs attention (an uncalibrated or failed low-side timing, a raised wire guard level, a refusal or no
  reply);
- red: a latched fault or a tripped wire guard;
- grey: unknown.

ADC calibration and a switched-off wire guard have no dot: they only inform. Click a line to see the device's raw
output and, after a refusal or no reply, the reason; such a line opens by itself when the reason arrives. The block
shows when it was last read, and its refresh button reads it again. Nothing that drives the converter runs until you
click.

### Running a test

The entries outside the Status block are folded to a title and a one-line description. Click the line to unfold the
entry. It shows what the test does to the converter where the description does not say (for example "Drives the
converter · writes coil.conf"), the option where there is one, the risk, what the test needs, how long it takes and
which command it sends, then its buttons, its last result and the device output.

A folded entry hides all of these, so a test starts only from an unfolded entry. Starting a test unfolds its entry,
and a new result or a note that the test's state is unknown unfolds it once; after that the entry stays as you leave
it.

Before one of these tests starts, the editor reads `selftest` and the status line, then asks. The question names the
device, says what happens (for example that the converter is taken over and conversion stops for about a minute) and
states whether the converter is delivering power now and how much. The most invasive tests need the device name typed
in. A refusal shows the firmware's reason as it printed it. Apart from the coil tests' wait for `dc 0`
([Coil measurements](#coil-measurements)), nothing is retried.

Two tests check the `selftest` reply before they ask. **Clear latched faults** sends nothing when no fault is latched,
and its question names the latched one ([high-side short](../internals/hs-short-check.md), backflow switch failure). **Backflow switch** stops before
the question while a backflow switch test is already running on the device, for example its daily run.

While a test runs, a thin progress bar sits below the buttons. The coil measurements fill it from the sweep the
firmware prints:

- the L0 run as "step i of n" over its duty band;
- the DC-bias run the same for each of its two passes ("pass 1 of 2: step i of n", half the bar each);
- the low-side run as a percentage of its low-side window.

The bar fills up when the sweep stops early, and shows "stopping the converter …" while `dc 0` ramps the converter
down. The other tests print no progress, so their bar only moves back and forth.

The test's output appears in the unfolded entry, and **Abort** appears on the entry's line where the firmware has an
abort command (`measure-coil` has none). Folding a running entry hides the output; its line then says "running …" and
keeps **Abort**. The result is a short summary:

- Protection self-checks: the latched faults and the backflow switch state, with this boot's last test verdicts.
- Backflow switch: PASS, or FAIL with the failing phase (every start stays blocked until the latch is cleared), or no
  verdict naming the check that did not finish. One line per phase follows, for example "Blocks: passed (0.00 A at
  D 0.370, Vin 68.7 V)" or "Conducts: not reached" for a phase that never measured, then the firmware's reason as a
  sentence (an unknown reason is shown as printed). A run of the
  [toggle variant](../internals/backflow-test.md#toggle-variant) shows one "Toggle (…)" line with the mean on and off
  readings and the smallest off step instead. The raw lines stay under **Device output**.
- Coil inductance (L0): the coil inductance in µH with its fit, error estimate and the firmware's "on-time corrected"
  or "uncorrected" tag, or the reason there is no result. When the firmware marks the value as not for `coil.conf`,
  the result is amber and names its reason, for example "L error over 3 %".
- Coil DC bias: the coil's inductance at low current and the currents where it is 10 % and 20 % lower.
- Low-side timing: the calibrated low-side offset, or the reason the calibration failed.
- MPP sweep: the maximum power point of the sweep, with its power-over-voltage curve.

`rect-cal` and `measure-coil ls apply` save `rect_offset_ns` only once the converter has been off for a while, so read
the device again later to see it.

If the connection drops or a test does not end in time, the panel reports its state as unknown and offers a check
(`selftest`, `rect-cal status`, `sweep-curve`, or `uptime` for the coil tests) instead of a result. While a test runs, service actions and pushes
wait; while a push or a service command runs, tests wait. See [serial console](console.md#selftest) for the
commands and their refusals.

### MPP sweep

The **MPP sweep** entry has two buttons. **Read last sweep** fetches the curve of the device's latest sweep without
driving the converter. **Run sweep** asks first, sweeps, then fetches the new curve. Either way the entry draws power
over input voltage with the maximum power point marked, and the caption says when that sweep ran.

A sweep still in progress shows the points so far. A sweep the firmware flagged because the light changed while it ran
is drawn dashed. Without a sweep since boot there is no curve to draw, and with fewer than three points the entry says
so instead of drawing one.

If a limiter (output voltage, input or output current, or power) ended the sweep early, the result reads "Stop point"
instead of "MPP" and names the limit and its setting: the point shown is where the sweep stopped, not the panel's
maximum. The firmware's stop line names the controller closest to its limit, even when the sweep simply reached the
end of the duty range (or the input-voltage floor), and such a sweep is a normal full-range one. The entry therefore
counts a limiter as the cause only when its reading at the stop reached about 98 % of its setting.

A sweep only runs once the converter can start. At night, during a protection backoff or with a latched fault, the
firmware keeps the sweep waiting until it can. When the device's status says the converter is stopped or in
undervoltage, **Run sweep** says so before sending anything, with the firmware's reason and the input and output
voltages, and **OK** queues the sweep anyway. A queued run ends at once with "Sweep queued: the converter can't start
(…)" instead of waiting for a result; the curve is there after the sweep has run (**Read last sweep**).

### Coil measurements

The firmware runs `measure-coil` only from a converter stopped with `dc 0`. When the device is tracking (MPPT),
**Run** on the coil entries stops charging with `dc 0`, retries while the converter ramps down (up to 10 s), runs
the measurement and sends `mppt` afterwards in every outcome: a result, a failure, a timeout or a lost link. The entry
ends with "Resumed MPPT." or, in amber, why MPPT was not resumed. A device already at `dc 0` is measured as it is and
left there. In PSU or PV mode or at a manual duty the editor stops nothing: the entry shows the firmware's refusal.

On a boost converter both coil entries run backwards, from the battery into the PV string, and need the panels dark:
run them at night with the string connected. The firmware disables the converter above 80 V or 8 A battery
current ([boost converters](../lab/coil-inductance.md#boost-converters)). Before the sweep the firmware precharges
the output by switching, with the backflow switch on. If Vout does not follow Vin (the switch not conducting) or a
shutdown hits the precharge, the run ends with that reason.

The coil entries draw their sweep as the rows arrive, with the device output folded below the chart.

The **Coil inductance (L0)** chart plots the inductance of each DCM row over the coil's peak current,
Ipk = (Vin − Vout)·D / (fsw·L) with the row's own L (Vin·D / (fsw·L) on a boost), the formula of the firmware's
uncorrected fit. Rows below the fit's current floor are grey. The raw rows are small faded dots joined in step order by a faint
line: on a board with DCM switch-node ringing each duty step catches the ring at another phase, so they swing ±10 %
or more in a sawtooth that the firmware's ring fit corrects. Once the run ends, the chart adds the fit:

- its current bins as points with error bars (thin: noise, wide: offset bounds);
- the fitted slope as a dashed line over its range;
- the result as a bold line "L = … (ring fit)" or "L = … (median, ring not resolved)";
- the device's `coil.conf` L0 and, dashed, the converter model's 0.95·L0 (the fixed DC-bias allowance).

When the firmware applies its on-time correction it prints two fits. The bins and the slope come from the uncorrected
one: one run cannot separate the on-time offset from an L(Ipk) slope, so the corrected fit folds the slope into the
offset. The value to save is the uncorrected one too.

When the fit resolves a drop, the chart also draws the incremental inductance a datasheet DC-bias curve shows,
L_inc = L(0)·(1 + 3k·I) from the fitted slope k, labelled "incremental (DC bias)": a DCM row measures an
energy-weighted value that falls a third as fast
([Peak-current dependence](../lab/coil-inductance.md#peak-current-dependence)). Under the chart the verdict reads,
for example, "L drops ≤ 2.2 %/A up to 2.2 A; incremental L at 2.2 A: 47.7 µH (−7.3 % vs 0 A)" or "No drop resolved
up to 1.8 A, so no incremental L".

The **Coil DC bias** entry runs the L0 sweep twice: at the normal switching frequency, then at the lowest frequency the
firmware accepts, 20 kHz or, for a small `coil.conf` L0, the first 500 Hz step with fsw·L0·0.95 above 1 Ω. The lower
frequency drives about 1.4 times the peak current through the coil at the same output current. Both passes share one
chart, the second pass's marks square, with a legend naming each pass's frequency.

A curve is fitted through the ring-corrected bins of both passes (each pass's result where it has no bins) and drawn
from 0 A with the incremental inductance it implies. The fit treats the inductance as even in the current (flat at
0 A), with 1/L quadratic in the flux, plus a quartic term where that fits clearly better. Rows sit at the firmware's
peak current; the curves use the current the fit implies, a little higher for a saturating coil.

The result reads, for example, "50.6 µH at low current; 10 % lower at 4.0 A, 20 % lower at 6.2 A" or "no 10 % drop
up to 5.9 A", for the incremental inductance; the secant inductance (flux over current) and each pass's frequency and
peak current follow below. A first pass without a value ends the run. A refused second pass, firmware that ignores
`f=` (it then repeats the normal pass, which the chart leaves out) or a failed frequency change keep the first pass's
result, in amber, and say why. A frequency the firmware could not restore is named with the `pwm-freq` command that
fixes it.

The **Low-side timing from a coil sweep** chart plots the output current over the low-side count (CCM rows grey),
with the ideal and automatic low-side counts and the peak marked.

The coil inductance run leaves `coil.conf` as it is. Next to **Run** the entry shows the device's current `L0` (read
with `get-config coil.conf` when the entry unfolds) and, after a run with a value, the measured one with the
difference, for example "Current L0: 50.9 µH · Measured 50.34 µH (−1.1 %)". **Save L0 to coil.conf** is enabled only
then: it writes the value as the firmware prints it (`5.034000e-05`), reads `coil.conf` back and the loaded
`coil.conf` follows. A run without a value to save (a failure, a zero current that moved during the sweep, or another
reason the firmware gives for "not for coil.conf") leaves it disabled. The converter reads `L0` at boot, so the new value takes effect after a restart; a save during conversion
is a flash write like any other `set-config`.

## conf-tool.py (FTP)

[`etc/config-tool/conf-tool.py`](https://github.com/fl4p/fugu-mppt-firmware/blob/main/etc/config-tool/conf-tool.py)
is a command-line companion to the editor. It needs the `ftp` service on the device. The tool performs these steps:

1. Discovers devices on the LAN.
2. Downloads `/littlefs/conf` over FTP.
3. Diffs it key-by-key against a local config folder and lets you pick which values to take.
4. Uploads the merged files after confirmation.

A typical invocation looks like this:

```bash
etc/config-tool/conf-tool.py --hosts '<hostname-regex>' --local-conf config/fmetal \
    --user <user> --password <password>
```

| Flag             | Default       | Meaning                                                   |
|------------------|---------------|-----------------------------------------------------------|
| `--hosts`        | `.+`          | Regex matched against discovered host name or IP          |
| `--local-conf`   |               | Local config folder to diff against; omit to only download and view |
| `--dl-dir`       | `etc/config-tool/dl` | Where downloaded configs are stored                       |
| `--remote-conf`  | `conf`        | Remote subdirectory                                       |
| `--user`, `--password` | `user`, `password` | FTP login. The defaults do not match a device without FTP credentials, which uses the chip ID as password; see [`ftp.conf`](config/ftp.md) |
| `--timeout`      | `4.0`         | FTP timeout, s                                            |
| `--view`         |               | Also print the downloaded files                           |
| `--no-upload`    |               | Diff and merge, never upload                              |

## Maintaining the metadata

Key lists, types, defaults and descriptions live in tables inside the HTML (`FILE_KEYS`, `TYPE_KEYS`, `DEFAULTS`,
`META`, `FILE_META`). When a firmware conf key is added, renamed, or removed, update these tables and the matching page
under [Configuration files](config/index.md) together.

`etc/config-tool/scrape_conf_keys.py` reports drift between `ConfFile::get*()` calls in `src/` and the editor
tables:

```bash
python3 etc/config-tool/scrape_conf_keys.py            # drift report
python3 etc/config-tool/scrape_conf_keys.py --write    # rewrite FILE_KEYS, TYPE_KEYS, DEFAULTS, FILE_DEFAULTS
python3 etc/config-tool/scrape_conf_keys.py --check    # exit 1 on drift, 2 on a getter it cannot resolve (CI)
```

It resolves every getter to its `.conf` file from the code and fails on any it cannot, so a key is never silently
missing from the tables. `--check` also fails on a `META` description for a key no getter reads.

[`etc/config-tool/spec.md`](https://github.com/fl4p/fugu-mppt-firmware/blob/main/etc/config-tool/spec.md) specifies
the full behaviour.
