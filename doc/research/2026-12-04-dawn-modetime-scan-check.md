*this document is an LLM generated placeholder*

# Dawn check 2026-12-04: mode time and scan log on fry/flat

Read-only. Console: `status` + `bootinfo` over MQTT at 11:00 UTC from `fugu-mt2` (detached at origin/main 3694fc2f).
Log: havan `pv/fugu_console.log` + `.1` (12-02 22:07 .. 12-04 11:00 UTC; timestamps are UTC). InfluxDB `ha_van/mppt`.
No state-changing command, OTA or lock.

## Running image

| | fry | flat |
|---|---|---|
| app | fry-brk1-1473-gf48932fa | fry-brk1-1473-gf48932fa |
| rollback | VALID | VALID |
| uptime at 11:00 | 53322 s (boot 12-03 20:12 UTC) | 63268 s (boot 12-03 17:26 UTC, the 1473 OTA) |
| reset reason | SW | SW |
| prev fault | none since power-on | none since power-on |
| heap free / min-ever | 22868 / 9084 | 22976 / 9832 |

The 1471->1473 OTAs ran at 17:21 (fry) and 17:26 (flat) on 12-03, not after dark. fry then had 10 commanded
`restart`s between 18:46 and 20:11 UTC: the scheduled vincal run (topo boost and back, announced on `fugu`
by fugu-mppt-firmware-ef35). Each `restart` appears in the log as `received serial command: 'restart'`.

## (A) Mode time

`status` at 11:00:24 / 11:00:28 UTC:

```
fry : Mode time: off=27 sweep=78 mppt=12352 low=750 ilim=0 derate=0 cv=0 float=0 s   (sum 13207 s = 3.67 h)
flat: Mode time: off=21 sweep=78 mppt=12691 low=600 ilim=0 derate=0 cv=0 float=0 s   (sum 13390 s = 3.72 h)
```

Earlier reply in the log, 10:13:42 / 10:13:46: fry sum 10405 s, flat sum 10587 s. Both grew by exactly the
wall time between the two replies (fry 2802 s in 2802 s, flat 2803 s in 2802 s).

Dawn, from the log: both had `START blocked: Vin-Vout` until about 07:15. Influx 5-min means show Ui crossing
Vout (~26 V) between 07:00 and 07:15 on both.
- flat: first `Start sweep` at 07:15:20. The counter zero, back-computed, is 07:17:18.
- fry: `idle profile off (start)` at 07:17:18, `Converter enabled` at 07:17:56. The counter zero, back-computed, is
  07:20:17.

| # | Check | Result | Evidence |
|---|---|---|---|
| 1 | Counters restarted overnight | **PASS** | The sums are 3.7 h, about the time since this morning's start. Yesterday's buckets (12-03 11:20: fry sweep=47757 mppt=13215 ..., later cv/float/ilim) are not in them: cv=0, float=0, ilim=0 today. |
| 2 | sweep small | **PASS** | sweep=78 s on both after 16 (fry) / 14 (flat) `Start sweep`s today. Logged durations: fry 11 full sweeps, 73.0 s total, plus 5 `no MPP` dawn attempts. flat 11 full sweeps, 84.9 s total, plus 2 attempts. |
| 3 | Counters kept across the 12-03 evening OTA with PV up | **UNVERIFIED** | The OTAs (fry 17:21:44, flat 17:25:59) ran while the input was still up: Influx Ui at 17:20 was fry ~39 V and flat ~41 V against Vout 26.6 V, at about 0-6 W. But the log has no `Mode time` reply between 16:03 (flat) and 12-04 10:13, so nothing before and after the OTA can be compared. The diff 1471..1473 does not touch `ModeRtc`/`s_mode` (only mppt.cpp +12/-7 and no_tls.cpp), so the RTC magic and layout match and keeping was possible. It was not observed. |
| 4 | Sum <= wall time since dawn input | **PASS** | fry: 13207 s against 13386 s since 07:17:18 (-179 s). flat: 13390 s against 13508 s since 07:15:20 (-118 s). The gap is the dawn `sweep-no-mpp` backoffs: while the converter is off and `vinStartOk()` is false, nothing is booked. |

Check 3 is covered by an earlier observation. On 12-03 flat rebooted at 15:54:31 UTC (the second, redundant OTA push
of 1471; reset reason SW, PV up). At 16:02:38, with uptime 487 s, `status` showed `off=6 ... float=901 s`, and at
16:03:26 `float=949 s` (48 s in 48 s). The ~420 s above uptime were counted in the previous boot
(15:45:07-15:54:31) and carried over the reboot in RTC. That is the keep path, on hardware, across a SW reset with PV up.

The night vincal restarts on fry did not keep yesterday's counts into today. The new day started from zero
at fry's start.

## (B) Scan log

| Check | Result | Evidence |
|---|---|---|
| `scan: all` follows `scan: P` | **PASS** | Today until 11:00: fry 30 `scan: P` / 30 `scan: all`, flat 28 / 28. Each pair is on the same device. Largest gap is 0.154 s. No orphan `all` line and no `P` line without its `all`. |
| Well-formed | **PASS** | Every token matches `^\d+\.\dVx\d\.\d{3}$`. Pair count per line: fry 5x1, 23x2, 2x3; flat 5x1, 23x2. It always equals the `N probes` of its `scan: P` line. |
| `etc/sweep_surface.py` attaches the list | **PASS** | `sweep_surface.py <dev> 2026-12-04 --log-host havan-ts --png` (MPLBACKEND=Agg), rc=0 for both. fry: 10 sweeps, 57 scan probes, 3 scans ended early, 76 near probes. flat: 11 sweeps, 51 scan probes, 1 ended early, 79 near probes. Cross-check with `probes()`: each probe marker matches one pair (V, ratio, +-3 s) of an `all` line (fry 57/57, flat 51/51). None is missing and no marker is a best-probe stand-in. |

Example:

```
2026-12-04 07:53:37,089 fry: mppt: scan: P 11.2->10.9 W at 57.5V, 2 probes, best x0.844 at 46.8V
2026-12-04 07:53:37,134 fry: mppt: scan: all 37.5Vx0.659 46.8Vx0.844
```

## Errors since 12-03 18:00 UTC

**PASS, none.** fry and flat logged no `ADC stall`, `Never got a sample`, `ina22x ... timeout`,
`Loop latency high`, panic/Guru/abort/backtrace, brownout, WDT, or non-SW reset. The only reboots are the 10
commanded fry `restart`s of the vincal run (18:46-20:11). `bootinfo` on both: `prev fault: none since power-on`,
netguard 0 re-inits.

Artifacts (not kept): /tmp/ss/{fry,flat}.{html,png}.
