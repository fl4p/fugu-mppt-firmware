*this document is an LLM generated placeholder*

# Stale-BMS hold-off field test, fry + flat, 2026-12-11

Firmware: both on `fry-brk1-1629-gb933940d` (contains 5fb03edd..bfb78450 stale-full hold-off, 3509b49b restored-latch
fix, eb8400f3 late-frame bulk cap). BMS_ADV fallback off in this image, so pausing batmon removes every cell source.

Method: `sudo docker pause app_local_batmon` on havan for 360 s with an auto-unpause on havan; no command sent to
fry/flat. Locks fry+flat held, announced on `fugu`.

## Test A: near full while charging (11:15 UTC)

Start condition: both charging (bulk, ~530 + 610 W), highest cell 3.457 V (>= cv_eoc 3.50 - 0.05), pack-wide.

| UTC | Event |
|---|---|
| 11:15:21 | batmon paused (last frame vcell 3.456-3.457) |
| 11:16-11:17 | late-frame bulk cap (eb8400f3) engages: fry 455 -> ~210 W at 27.5 V, flat ~580 W at its 26.70 V reading |
| 11:18:20 / :21 | flat / fry: `BMS cells stale near full (vcell 3.456): converter held off`, `backoff 4s [stale-full]` (179 s after the last frame) |
| 11:19-11:21 | both ~0 W (fry -0..4 W, flat -2 W); bus 26.7-26.8 V, pack carries the load |
| 11:21:21 | batmon unpaused |
| 11:21:57 / :59 | fry / flat: `stale-full hold-off ended: cells fresh` (36 s: batmon start-up) |
| 11:22-11:23 | both back to ~520 / 600 W; cell 3.335 V (first fresh frame, at rest) -> 3.436 V |

Result: PASS. Engaged at the 180 s staleness limit on both units, held 0 W for the whole gap, released on the first
fresh cells. No overshoot: cell max after the resume 3.436 V. The late-frame cap bounded the 180 s before it.

The shared feed gap also showed up as one late-frame event on fry, flat and bench139c together (11:15:50Z, bms_age max
396 s); the havan late-frame watch (fb247175) counted it as field confirmation of eb8400f3.

## Test B: restored latch after a soft reset (deferred to the next full charge)

Not run on 12-11: holiday mode was turned on at about 11:35 UTC (60 % ceiling, PARTIAL HOLD from then, both restarted by 11:42 UTC),
so neither unit terminated. The next full charge is due about 12-17 (`full_charge_interval` 7 d); Fab chose to
wait for it rather than force a full charge. Sim cover meanwhile: all 9 `cv-hold-stale-*` scenarios pass on b933940d,
including `cv-hold-stale-restore` and `-reboot`.

The 12-10 run (both terminated after an OTA reboot) did not hold off: the restored latch was dropped for stale data
before the hold-off ran (fixed in 3509b49b).

Retest sequence (2026-12-13 correction: a restart *while stale* exercises the RTC-retained hold-off of
`cv-hold-stale-reboot`, not the 3509b49b path):

1. Both units report float (`charge_watch` `float`), cell data fresh. Take the `fry` and `flat` locks, announce on `fugu`.
2. `restart` flat while BMS data is fresh; wait for `termination restored (full …s ago)` (first fresh cell frame).
3. About 60 s later pause batmon on havan for 540 s with an auto-unpause on havan.
4. Pass: at about pause + 180 s flat logs `restored termination released: BMS data n/a` and, in the same second,
   `BMS cells stale near full (…, terminated): converter held off`; fry holds off on its normal latch; both near 0 W
   until the unpause, then `stale-full hold-off ended: cells fresh`. Fail: flat converts after the release.
5. Release the locks; record the log lines here.

Scheduled 2026-12-13: havan Paseo a34500d0 runs this sequence unattended every 30 min 10:00-14:30 UTC on 12-15..12-24
once both units report float with fresh cells (gate lock `testb-gate`, done file `~/.cache/testb-restored-latch.done`
on havan), and records the result here. Both units terminated on 12-13 (CV hold ~15:10, float ~15:40 UTC) and again on 12-14 (~13:40 UTC, from the 12-15
`last full 23.2h ago` line), so the next full charge is due ~12-21 13:40 UTC (`full_charge_interval` 7 d).
The schedule is havan Paseo `5f932822`. A partial hold (chg 3) does not qualify: the restored latch needs a unit
terminated at the reset (`_termRestore`), and partial hold is not terminated. 12-15: CV hold 12:29-13:09 UTC, then
partial hold at the 60 % ceiling, no termination; all ten slots deferred.

12-15..12-24: no slot qualified (no full charge until 12-24; at the 14:30 UTC slot both were in CV hold at 3.501 V,
float came later). Re-armed 2026-12-25 for the next full charge (~12-31): havan Paseo `fb8a72db` (12-30..31) and
`fc833dbb` (01-01..08), every 30 min 10:00-15:30 UTC, same sequence and done file.
