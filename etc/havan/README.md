*this document is an LLM generated placeholder*

# Fugu collectors on havan (sweep curves, near-point probes)

`sweep_collector.py` stores every MPPT sweep curve into InfluxDB at full resolution. It listens on
`pv/log/+`; when a device logs `Stop sweep` or `sweep verified|flagged:` it sends the read-only
command `sweep-curve` to `pv/log/<host>/cmd` (8 s after `Stop sweep`, 2 s after the verdict line,
5 s timeout, 2 retries, again later while `sweeping=1`) and parses the `sc:` reply like
`etc/config-tool/teledec.js`. Replies triggered by anyone else (dashboard) are stored too. It sends
no other command.

Each curve goes first to a JSONL archive, `~/pv/sweeps/<UTC date>.jsonl` (one object per curve:
`device, recv_ts, t, n, mpp_V, mpp_P, sweeping, flag, land, points [[V,P],...], raw [sc: lines]`;
incomplete replies carry `complete: false, reason`), then to InfluxDB `ha_van`, measurement `sweep`:

- tags `device`, `src=fw`
- fields `i` (pair index in the reply), `V`, `P`; point 0 also `mpp_V`, `mpp_P`, `n` and, once the
  sweep has a verdict, `flag` (`""` clean, `light`) and `land` (W). No verdict: no `flag`/`land`.
- time = sweep end `t` (s) + `i` ms; receive time when `t=0`.

A curve already stored (same device and `t`, from the archive of the last 2 days) is skipped; if
it now carries a verdict that the stored one lacked, point 0 is rewritten (for `t=0` curves at the
first fetch's timestamp base, kept as `base_s` in the record).

The archive is the source of truth. A writer thread does the Influx writes, so an unreachable
Influx never delays a fetch: a failed write is retried every 60 s before anything newer, a 4xx
reply is logged and not retried. Each finished write appends `<record id> ok|rejected` to
`~/pv/sweeps/<UTC date>.written`; at start, archived records of the last 7 days without a mark are
queued again. Re-import by hand (idempotent, same timestamps; marks the records when the file is in
`--archive`):

```bash
cd ~/pv && ~/miniconda3/bin/python3 sweep_collector.py --env ~/.config/fugu-sweep-collector.env --replay sweeps/2026-11-27.jsonl
```

Only one collector may use an archive directory (`.lock`, flock). Test run beside the unit, no
commands sent and nothing written to Influx:

```bash
cd ~/pv && ~/miniconda3/bin/python3 sweep_collector.py --env fugu-tools/mqtt.env --archive /tmp/sweeps-test --no-send --no-influx --log -
```

## Install / update

Runs as the systemd unit `fugu-sweep-collector` in `~/pv` (like `fugu-mqtt-console-log`), MQTT
client id `fugu-sweep-collector-<hostname>-<random>`, log `~/pv/sweep_collector.log` (1 MB x 3). MQTT
credentials from `~/pv/fugu-tools/mqtt.env` (broker `MQTT_COLLECTOR_HOST`, default localhost);
Influx credentials from `~/.config/fugu-sweep-collector.env` (mode 0600, never commit):
`INFLUX_URL`, `INFLUX_DB`, `INFLUX_USER`, `INFLUX_PASS`.

```bash
scp etc/havan/sweep_collector.py havan-ts:pv/
scp etc/havan/fugu-sweep-collector.service havan-ts:/tmp/ && ssh havan-ts 'sudo mv /tmp/fugu-sweep-collector.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now fugu-sweep-collector && sudo systemctl restart fugu-sweep-collector'
```

Tests: `.venv/bin/python3 -m pytest etc/test_sweep_collector.py`.

## Console on havan

`~/pv/fugu-tools/fugu_console.py` is a wrapper that runs `etc/fugu_console.py` from a sparse checkout
of this repo in `~/pv/fugu-src`, which holds only `etc/*.py`, `etc/fugu`, `etc/idf-devtools` and
`src/console/con_guard.h` (about 4 MB), with `etc/mqtt.env` linked to `~/pv/fugu-tools/mqtt.env`. The user
timer `fugu-src-pull.timer` pulls it daily at 03:20 and updates both submodules. Run it with
`~/miniconda3/bin/python3` (paho v2); the system python's paho is too old. havan has no `lock.sh`, so
commands to fry or flat need `--no-lock-guard`: take the lock on the Mac first. The copy from May 2026 that
it replaced is kept as `fugu_console.py.old-20260522`.

## USB serial console logger

`serial_logger.py` logs a USB-Serial/JTAG console (ESP32-S3) to a rotating file
(`~/pv/serial/<name>.log`, 5 MB x 5) with UTC millisecond stamps. A partial line is flushed after
0.5 s, with `##partial` appended, so a panic that stops mid-line still lands. When the port vanishes
or re-enumerates, it is reopened. Stdlib only.

It never sets DTR/RTS. The S3 resets when RTS is on while DTR is off. Measured on a bench S3 (12-13):

| Access | Resets? |
|---|---|
| Logger open/close, SIGTERM, `kill -9`, USB re-enumeration | no |
| Plain pyserial open/close | no |
| pyserial with `dtr=False; rts=False` before open | yes |
| pyserial `s.dtr=False` after open | yes |

So never point miniterm or a pyserial tool that sets one line at a time at a converter's port.
With no reader attached, the loop latency stayed the same. The first line after a reconnect can be
two lines run together: the chip drops part of its buffer while nobody reads.

One unit per device, with the port in `~/.config/fugu-serial/<name>.env` as
`PORT=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00`:

```bash
scp etc/havan/serial_logger.py havan-ts:pv/ && ssh havan-ts 'mkdir -p ~/pv/serial ~/.config/fugu-serial'
scp etc/havan/fugu-serial-logger@.service havan-ts:/tmp/ && ssh havan-ts 'sudo mv /tmp/fugu-serial-logger@.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now fugu-serial-logger@<name>'
```

Stop the unit before you flash over that port (esptool needs it exclusively). Tests:
`.venv/bin/python3 -m pytest etc/test_serial_logger.py`.

## Plotting

`etc/sweep_surface.py DEVICE [YYYY-MM-DD] [--png] [--open]` draws one UTC day of `sweep` (with `sweep_ascii` where
the collector has none) as an interactive 3D surface P(Vin, time); hover shows each sweep's time. On top: the operating
point (`mppt`, 10 s means), the peak-scan probes from the console log's `scan: P` and `scan: all` lines and the near probes from
`~/pv/near/` (both read over ssh from `--log-host`, default `havan-ts`; `--no-log` skips them).

# Dashboard copy in Home Assistant

HA serves a plain-`ws://` copy of the browser tools at `/local/fugu/` (files in
`/var/lib/homeassistant/homeassistant/www/fugu/`). `etc/havan/sync-ha-dashboard.sh [-n] [REV]` copies the files the
docs site publishes (the list in `website/scripts/copy-tools.mjs`) from REV (default origin/main) and checks that HA
serves each one byte for byte; `-n` only compares. Run it after a dashboard change reaches main. Browsers cache
`/local/` files, so hard-reload the page afterwards.

# Near-point probe collector

`near_collector.py` keeps every `scan near:` line, the log-only probes at `Vin ± scan_near_v`
(`tracker.conf`). It listens on the same `pv/log/+` mirror and appends one JSON object per probe to
`~/pv/near/<UTC date>.jsonl`:

```json
{"device": "flat", "recv_ts": "2026-11-27T15:12:34Z", "v0": 57.4, "minus": 0.939,
 "plus": 1.003, "ref_before": 366.4, "ref_after": 368.6, "drift": false, "near_only": true,
 "raw": "I (328017) mppt: scan near: ..."}
```

A probe that was out of range is written as `n/a` by the firmware and stored as `null`; `drift` marks
the two reference measurements differing by more than 1 %, and `near_only` a probe that ran with no
candidate maximum. It sends no commands (read-only) and writes nothing else.

Why it exists: the probes are not in InfluxDB, so the only other copy is `~/pv/fugu_console.log`,
which rotates — the >=300 W sample count stayed at one or two a day and a conclusion drawn from one
day's file changed the next. With this running, analyse the archive instead of the log.

Runs as the systemd unit `fugu-near-collector` in `~/pv`, log `~/pv/near_collector.log` (1 MB x 3),
same MQTT credentials. It logs each stored probe and a stats line every 30 min.

```bash
scp etc/havan/near_collector.py havan-ts:pv/
scp etc/havan/fugu-near-collector.service havan-ts:/tmp/ && ssh havan-ts 'sudo mv /tmp/fugu-near-collector.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now fugu-near-collector'
```

Tests: `.venv/bin/python3 -m pytest etc/test_near_collector.py`.

# Unattended measure-coil runs (`coil_night.py`)

`coil_night.py` runs `measure-coil` steps on havan, next to the broker, so a client machine that sleeps or
loses its tunnel cannot leave a converter in manual duty 0. Each `--step HOST:CMD`, in order:

1. Skips when it is past `--deadline` (UTC `HH:MM`, its next occurrence after the start) or the device's
   status line shows the panel side at or above `--max-vin` (default 10 V), or no status line arrives
   within 60 s. Nothing is sent then.
2. Sends `dc 0` (acknowledged by the device's `received serial command` line, 15 s, 3 tries), then the
   command once (30 s for its acknowledgement; a resend would start a second run).
3. Prints the `measure-coil` lines until `measure-coil: done`; `--step-timeout` (480 s) without it, an
   abort line, `ERR: <cmd>` or a `done` without a result line (`L = `, `peak LS`) counts as a fault. The
   firmware prints `done` after a refusal such as `need Vin>Vout+1` too.
4. Sends `mppt` until a status line shows the device out of `MANU`. The firmware refuses `mppt` and prints
   no status line while a measurement runs, so this keeps trying for 20 min; `RESTORE FAILED` after that.

Boost runs (battery into the dark panel side). At night `Vin` is below the battery, so a buck
`measure-coil l0` is refused. `--boost HOST[=PRECHARGE]` runs HOST's steps in boost:

- Before HOST's first step, once the dark check has passed: `set-config tracker.conf target_duty_cycle 0`,
  then `set-config converter.conf topo boost`, each only after the previous one printed `OK:`. Then
  `restart`. The hold goes first, so a reboot in boost always comes up at manual duty 0, never in a sweep.
  The step continues only after the boot line `setup() done` (90 s), the first valid status line (the
  sensors are calibrated then) and a `get-config` read-back of both keys.
- Before each step, PRECHARGE (e.g. `psu 28`, about 1.5 V above the battery) is sent if one was given,
  until it prints `OK:` (3 tries, 10 s apart).
  The step waits up to 30 s for a status line with the panel side 1 V above the battery. Use it on a
  board whose firmware precharge does not close the backflow switch.
- After each consecutive run of HOST's steps, or on any fault or exit, `topo` is set to `buck`, the hold
  is deleted, the device restarts, and both keys are read back. Only then does it get `mppt`. These
  are fixed values: a device that had its own `target_duty_cycle` loses it.
- A failed revert is retried for 20 min, then reported as `RESTORE FAILED ... still be in boost
  topology`, and not retried again in that run.

Panel-side voltage calibration (`--step HOST:vincal [d0 d1 step]`, boost hosts only, with a precharge such as
`psu 28`). It refuses unless the panel side, read after `dc 0` has opened the backflow switch, is at most 2 V below the
battery (closing the switch charges it through the coil, not from a dark string's few volts), and bare `pwm-freq` reports the
timer period (`period_ticks`, the duty's denominator: an error there goes 1:1 into the result; `dt` refuses on an
MCPWM board with its dead-time module bypassed). It sends `ovset 60`, `bf 1`, `sync forced!` (engaged from the first ramp count; plain `forced` waits for D above
Vbat/Vpanel while the diode-emulating boost pumps the open panel side in DCM to the dark string's knee, 59 V at
D = 0.10 on one board), then
raises the manual duty from 0.10 to 0.50 (by 0.05, d1 at most 0.6). After each step bare `sync`
must report forced PWM `on (ungated)` at the duty it sent (within 0.0015, which also catches a wrong period), then averages three `sensor avg` reads; any reading outside battery
18..32 V, panel side 0..65 V or not finite ends the sweep. In forced CCM at low current
Vbat/Vpanel = (1 - c)/k - D/k, so the slope gives the panel/battery reading ratio k whatever the duty offset c; it is
the panel gain only when the battery side has been checked against a meter. A step is not sent when the panel side
could exceed 58 V at it: a steady-state prediction from the last reading for a duty offset up to 0.03 (the first step
from the battery voltage, for k up to 1.1). It is a heuristic in front of the `ovset 60` trip, not a bound on
transients; the firmware ramps a manual duty change by pwmMax/512 per ADC sample. Converter trips while the
precharge runs (its PSU overshoot retry, the boost input-open guard) are logged and accepted once the precharge holds;
a sensor or system fault there (ADC stall, INA timeout, loop latency, panic) refuses. From the precharge's end on, any
fault line refuses the calibration or ends it at once, without resending a command. Cleanup sends `dc 0` first (an immediate stop), then `sync off`, `ovset 0` and `bf 0`; when `dc 0` fails it
leaves forced PWM, `ovset 60` and the backflow switch alone (`sync off` at a nonzero duty would boost-pump the open
panel side) and the topology revert's restart clears them. The fit is rejected for a non-negative slope, k outside
0.9..1.1 or an uncertainty above 0.003. The result line is
`vincal: k=... (panel/battery reading ratio ...%), c=..., path drop <= ...%, ...; ... hv_v_gain x ...`. A resistive
drop between the two voltage taps scales like k, so the line gives a bound for it rather than a correction. If the
broker link drops mid-sweep the converter keeps its duty (the firmware has no lease on manual drive). In the dark the
panel side then sits near Vbat/(1 - D); at dawn the string becomes a source and only the firmware protections
(averaged reverse current below -1 A, the OV trip) stop the converter, which does not clamp the string's own voltage.

The marker lists hosts that are still flipped (`boost=fry`). `--watchdog` and `--boot-check` revert
those as well.

A fault (TRIP, shutdown, ADC stall, timeout, latency, Vout-OV, panic, abort, refusal) cancels the remaining
steps. Devices whose restore did not complete get `mppt` again on exit, also after an exception or SIGTERM
(the first SIGTERM during that final restore lets it finish; later ones are ignored). The `--marker` file
(default `~/pv/coil-night/run.state`, persistent) holds `running <pid> <hosts>` during the run and `ok` only
when no step faulted and every device was restored. `--watchdog HOSTS` with the same marker sends `mppt` to
`HOSTS` unless it says `ok`, and leaves a run alone whose `running <pid>` process is still alive. A havan reboot kills the run and its transient timers; `coil-night-boot.service`
(installed once, runs 60 s after the user manager starts, which `Linger=yes` makes happen at boot) calls
`--boot-check ~/pv/coil-night`, which restores the hosts of every marker there left at `running`. Tests:
`python3 etc/havan/test_coil_night.py`.

Install once:

```bash
scp etc/havan/coil_night.py havan-ts:pv/ && scp etc/havan/coil-night-boot.service havan-ts:.config/systemd/user/
ssh havan-ts 'systemctl --user daemon-reload && systemctl --user enable coil-night-boot.service'
```

Schedule the run and two watchdogs as transient user timers, times in UTC. Put the watchdogs after the
deadline plus one step and its restore (about 40 min):

```bash
ssh havan-ts
D=2026-12-01; P=$HOME/miniconda3/bin/python3; S=$HOME/pv/coil_night.py; E=$HOME/pv/fugu-tools/mqtt.env
M=$HOME/pv/coil-night/$D.state
systemd-run --user --on-calendar="$D 00:30 UTC" --unit coil-night-$D -p TimeoutStopSec=45min \
  $P $S --env $E --marker $M --deadline 04:00 \
  --boost 'fry=psu 28' --boost flat \
  --step 'fry:measure-coil l0' --step 'fry:measure-coil l0 f=21500' --step 'flat:measure-coil l0'
for t in 04:45 05:30; do
  systemd-run --user --on-calendar="$D $t UTC" --unit coil-night-wd-$D-${t/:/} $P $S --env $E --marker $M --watchdog fry,flat
done
journalctl --user -u "coil-night*$D*"                         # output
systemctl --user stop coil-night-$D.timer coil-night-$D.service  # cancel: restores, keeps the watchdogs
```

# pmini trial watcher (`pmini_trial.py`)

One reading per call of a trial device (pmini=1) and a control device (pmini=0): `heap`, `svc list`, `tasks`,
`bootinfo` and `tele.conf pmini` over MQTT, appended as JSON lines to `~/pv/pmini-trial.jsonl`. The trial device
goes back to `pmini 0` plus `svc restart tele` when its INTERNAL min-ever drops below 10240 B, its DMA min-ever
below 4096 B, the console log (and its `.1` rotation) shows a `heap: alloc failed` line of it since `--start` (the post marks one
within 15 min after an `ota:` line of that device as confounded by the OTA), or 3 calls in a row
cannot read it (an unreadable console log counts as one). After `--until` it posts a PASS/FAIL verdict on the
`fugu` channel (lowest min-ever of each device; PASS also needs the trial's DMA min-ever within 3072 B of the control's; INTERNAL includes the 8 KB RTC RAM that
pmini's scratch prefers, DMA does not) and
writes `~/.cache/pmini-trial.done`; later calls do nothing. `--dry-run --fake FILE` tests the rules without a
device. Run it from a systemd user timer every 30 min (`pmini-trial.service`/`.timer`, written at install).
