*this document is an LLM generated placeholder*

# fugu_crash_watch

Follows the fleet console log (written by `mqtt_console.py`; lines without the `time device:` prefix continue the
previous line's MQTT payload) and reports per device:

- reboots (the esp_log ms counter in `I (N)` lines goes back by > 60 s): it then runs `bootinfo` (read-only) and
  reports a reset reason other than SW (POWERON/EXT as warning), or `reset-unknown` when bootinfo fails 3×
- reboots it did not see live: each device's last counter is saved to `state.json` every 30 s; after a watcher
  restart (e.g. the host's own power cycle) the first counter more than max(60 s, 1 %) behind the saved one plus the
  time since is a reboot ("not seen live"), checked with `bootinfo` the same way (not across the 49.7-day counter wrap)
- `coredump: new dump` (then pulls it with `fugu_console.py --coredump get` after 60 s into `coredumps/<dev>-<UTC>/`;
  a failed pull, e.g. while another client streams the same dump, gets up to `FCW_PULL_TRIES` (3) attempts
  `FCW_PULL_RETRY_S` (120 s, +0-25 % jitter) apart, each appended to `pull.log`; pulls of one device never overlap,
  a newer dump stops the retries of an older one, and a dump from a failed pull is kept as `coredump.bad.bin`)
- ADC stall, `Never got a sample`, `ina22x: N timeout!`, `Loop latency high`, abort/assert/pbuf lines
- no log line for `FCW_SILENCE_S` (default 300 s), and when lines come back

A panic induced with the `crash <type>` console command is recorded at level info in `events.jsonl` only, never sent
to GlitchTip: the abort line (within 5 s), the `reset-PANIC` (when `bootinfo`'s uptime fits the induced boot), that
boot's `coredump: new dump` (within 60 s of the reboot, once) and its pull, also a failed one. The mark is the
`crash: inducing '<type>' panic NOW` line with a reboot within 90 s, or, since a quick panic can lose that line, the
`received serial command: 'crash <type>'` line with a reboot within 20 s. An `OK:`/`ERR:` reply, a `crash ...` warning
or a read-only refusal clears it, and so does a new boot. Any other reset reason after it (e.g. OTHER_WDT, a hang while
saving the dump), `reset-unknown`, and every other signature stay errors.

Events go to `events.jsonl` and, with `FCW_DSN` set, to GlitchTip (one issue per device + signature, 10 min dedup). GlitchTip
emails alerts only for projects on a team with members (the alerting projects use `mail-alerts`).
A reset other than SW (not an induced panic), and `reset-unknown`, are also posted to the agents' `fugu` channel:
`FCW_CHANNEL` is the command that reads the message on stdin (default the watcher's own Python running `~/dev/vibe/skills/channel/scripts/channel.py
send fugu crash-watch --stdin`, empty = off). The post carries the `vdd prev boot`/`vdd now` lines of that `bootinfo`
and, with `FCW_SEGLOG=<device>:<path>`, the last line of a scope capture's segment log for that device.
With `FCW_SEGLOG` set it also posts when that log has no segment line of >= 60 s (`<UTC> rc=N dur=Ns ...`, judged by the
line's own time, so a loop of failed short segments still counts) for `FCW_SEGLOG_STALL_S` (1200 s), once, and when a
good segment comes back; a last line containing `capture end` (written by the capture at its planned end) silences it.
Decode a pulled dump on a machine with the ELF archive: `python3 etc/idf-devtools/elf_archive.py decode <coredump.bin>`.

Install (user unit, needs linger): copy `fugu_crash_watch.py`, `fugu_console.py`, `fugu/`, `protected-devices`,
`idf-devtools/peek_symbols.py` and an `mqtt.env` under `<dir>/etc/`, and `src/console/con_guard.h` under
`<dir>/src/console/` (without it the console's lock guard treats `bootinfo` as state-changing and refuses it), put `FCW_DSN=...` in `<dir>/env`, then a
`systemd --user` service running `python3 -u <dir>/etc/fugu_crash_watch.py` with `EnvironmentFile=<dir>/env`,
`Restart=always`.
Tests: `python3 test_crash_watch.py` (induced vs real panics, channel posts, missed reboots, no network). Test the matcher by hand: `FCW_DIR=/tmp/x FCW_CONSOLE=<stub> FCW_BOOT_DELAY_S=0.1 FCW_TEST_WAIT=2 python3 fugu_crash_watch.py --test < sample.log`.
