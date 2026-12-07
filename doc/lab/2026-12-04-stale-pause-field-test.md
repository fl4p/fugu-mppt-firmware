*this document is an LLM generated placeholder*

# Stale-pause field test, flat, 2026-12-04

Goal: run bdb81214's stale pause once on hardware. During flat's CV hold, cut flat's BMS feed by stopping its MQTT
service; fry keeps the normal hold as control. Expected: pause at +180 s, the pin at `vout_max_fallback -
vout_offset_max` during the pause (since 9864cb44; flat 26.8 - 1.0 = 25.8 V), resume on fresh cell + ibat, pause time
not counted toward `cv_hold_max_s`.

## Preconditions

- flat in a CV hold (`chg=1`, `status` "CV HOLD (...)"), at least 5 min in, cell <= 3.51 V; fry also in its hold.
- `lock.sh acquire flat` (no other holder), announce on `fugu` (one line: start, then one line: done).
- No OTA running or planned on fry/flat (`lock.sh list`, ota-* locks).
- Telnet up: flat is on mentha (DHCP, last 192.168.1.101; the NAT SoftAP is off since 12-06, so not
  `etc/nat-tunnel.sh`): `--ip <ip>`, or `ssh -L 12234:<ip>:23 havan-ts` and `--ip 127.0.0.1:12234` (check
  `hostname`). BLE `--ble flat` as fallback.

## Steps (T = `svc off mqtt`)

1. Telnet, one session kept open to watch the log: `status`, `svc list` (mqtt Running).
2. T: `svc off mqtt` over telnet (it persists `enabled=0`; the net guard does not restart it).
3. T+180..200 s: expect `cv hold paused: BMS data stale`; `status` "CV HOLD paused, BMS stale (...)"; output
   `Vout_max` 25.80 V in `status`, flat's output drops to ~0 (fry carries the bus); telemetry `chg=1`. Note `cvHoldS` (status seconds) during the pause: must not grow.
4. T+480 s: `svc on mqtt`; confirm `svc list` mqtt Running/connected.
5. Within ~15 s of fresh cell + ibat: hold resumes (log line, `status` "CV HOLD (...)" without "paused"),
   hold seconds continue from the pre-pause value.
6. Watch until both units terminate by tail; record cell max during the resume (re-entry overshoot).

## Abort / restore

- Any time: `svc on mqtt` (telnet, else BLE). Hard deadline T+600 s (pause expiry at T+780 s latches without a
  full mark, also safe).
- Cell >= 3.53 V or ADC/INA/latency error: `svc on mqtt` at once, stop.
- Telnet and BLE both lost: the pause still expires at T+780 s (latched). MQTT then stays disabled until
  someone runs `svc on mqtt`; flat holds `vout_max_fallback - vout_offset_max` (25.8 V) meanwhile. Escalate to Fab.
- Done check: `svc list` mqtt enabled yes / Running; havan log shows flat again; `lock.sh release flat`.

## Record

Results go to doc/research/2026-12-02-cv-hold-stale-pause.md (field test section).
