*this document is an LLM generated placeholder*

# fry under partial shade: wrong-peak loss and a low-power scan fix (2026-12-02)

Data: fry and flat, 2026-11-24 .. 12-02. Sources: havan console log (`mppt:` lines, all 11 rotated files,
`scan: P`, `Start sweep`), InfluxDB `ha_van/mppt` (1-s means of P, Ui, Uo, mppt_state min/max), `ha_van/sweep`
(full curves since 11-27). Scripts in `fry-shade-1202/` (`fetch.py`, `analyze.py`, `snapshots.py`, `plot.py`).
No location data in any file; sun azimuth comes from `etc/site.env` locally (pvlib), no irradiance service was queried.

## Result

| window (sun azimuth) | what happens | wrong-peak loss, clear + MPPT only |
|---|---|---|
| afternoon (> 211 deg, from ~14:35 UTC) | hump crossovers every ~10-20 min (63 -> 53 -> 42 -> 31 V); the 5-min peak scan finds each within one scan period | 1.6 Wh (bound 3.2) on 12-02, 1.9 Wh (3.8) on 11-30 in the covered part; about 2 Wh/day, **0.07-0.15 % of the day** |
| morning (< 136 deg, ~08:25-08:55 UTC) | beam reaches some substrings while the tracked full-string peak stays at 20-40 W; a 34-49 V peak grows to 2-3.5x | before the rising-light scan: 23 Wh (bound 46) on 11-26, 18 Wh (35) on 11-27 = 0.7-1.0 % of the day; with it (11-28, 1800-s sweeps): **0.6 Wh**, caught by the rising-light scan at 08:39:57 |
| midday (control) | single peak | 0.24 Wh over 5 h covered (0.01 %) |
| flat (control) | single peak except its last ~30 min | 0 wrong-peak snapshots in 6.9 covered hours |

The afternoon shade, which motivated the check, costs little: the partial peak scan (`scan_interval` 300 s,
60-s re-scan when a probe comes within 6 %) already moves to the new global peak within one scan period. A shorter
scan or sweep interval would cost about what it recovers (below).

The morning shade cost 18-23 Wh/day before the rising-light scan (8c6c7acd, 11-27, in the fleet from image
1254). That scan covers it when the power at the tracked peak rises 15 % above its post-sweep reference. The one
clear shaded morning since with the 1800-s interval, 11-28, shows it working (figure, panel b): the 08:26 sweep saw
a single 68 V / 31 W peak; at 08:39:57, at 35.8 W (+19 % over the 29.9 W landing), a rising-light scan ran its near
probes and moved to probe the lower peak (Vin 47 V in that second). The probe's power raised `power_smooth` above
2 x 31.5 W, which fired the power-doubled sweep one second later (64.5 W at 34 V). The loss before it is 0.6 Wh
(snapshot estimate; the lower peak's growth between 08:26 and 08:40 is not measured, a linear bound is ~3 Wh).

Candidate fix F1 (not landed; patch `fry-shade-1202/f1-low-power-scan.patch`): below 5 % of `p_max`, a scan due by
its period counts as a rising-light scan when the power is at or above the reference. Sim: wx-shade-rise with the
shaded substrings as dark as at the sweep goes 48.9 -> 98.9 % of GMPP; all 205 other default scenarios unchanged.
In the field it would only shorten the wait for the 15 % rise: at most the 0.6 Wh (bound ~3 Wh) of 11-28, against
up to 0.5 Wh/day of extra scans and 0.05-0.1 Wh regressions in four sim variants. No observed morning has the
tracked power staying flat while the lower peak grows (the case F1 fixes); diffuse light on the shaded substrings
rose 19-80 % on all three. The net gain is not clearly positive, so the source change was reverted.

![fry examples](2026-12-02-fry-shade-tracking.png)

*(a) 12-02 afternoon: three scan moves (green) follow the global peak from 57 to 43 V, to 67 V, to 34 V.
(b) 11-28 morning: no scan below 50 W after the 08:26 sweep until the rising-light scan at 08:39:57 (+19 %),
whose probe at 47 V fired the power-doubled sweep (64.5 W at 34 V; the tracker held 36 W at 73 V).*

## Method

### Snapshots (main estimate, `snapshots.py`)

Every peak scan and every sweep measures, within seconds, whether another peak beats the operating point:

- scan: the logged best-probe ratio `x` (probes sit on other peaks; near probes are not counted), when above 1;
- sweep: median P 25-35 s after the sweep start over P 12-2 s before, when the landing Vin is more than 5 V from
  the pre-sweep Vin (another peak); otherwise 1 (the rest is P&O offset).

Loss in the interval A -> B before a snapshot B on a wrong peak (ratio g, power P0 at B):

- A on the right peak (a sweep landing, a scan that moved or found nothing better): estimate P0 (g - 1) dt / 2
  (gap growing from 0), bound P0 (g - 1) dt;
- A also wrong (a scan that saw x > 1 but did not move): the mean of both gaps times dt.

An interval counts only if at least 90 % of its seconds are in MPPT state (mppt_state 4: no CV/CC charger limit),
90 % clear (below), no reboot in between, at most 35 min long.

Clear sky: flat's 1-min median power over its clear-sky plane-of-array irradiance (pvlib Ineichen, flat's fitted
plane from `doc/research/pv-orientation/fit.json`) lies within 5 % of its linear trend over +-5 min, with at most
2 minutes missing or limited, and at least 0.75 x that day's 90th percentile. In flat's own dusk shade (sun azimuth
> 232 deg) a minute takes the clear status of the 30 min before. flat sees the same sky, so clouds and haze drop
whole intervals; fry's partial shade does not enter the test.

### Bracketing sweep curves (cross-check, `analyze.py`)

Each second is assigned to the hump of the sweep curve before and after that holds its Vin; r = MPP / hump peak.
This agrees on where the tracker sat (same episodes), but near dusk the curve changes within minutes: the 12-02
16:08 curve gave the 42 V hump 64 W while the tracker drew 180 W there at 16:00. Ratios from the next sweep then
overstate the gap 2x and more, so this method is not used for the Wh numbers.

### The rough check in the task (0.956 vs 0.997)

That ratio mixes clouds, scan probes and limiting into the 2-min window. Example 11-30 14:44: the scans at 14:41-14:43
read 294 -> 271 W, 168 W, then 305 W (clouds); the 14:43:12 scan had already moved (x1.104), the sweep a minute
later confirmed the 54 V peak. In the clear-only snapshots the afternoon gap is the 0.1 % above.

## Afternoon detail (fry)

| interval end (UTC) | kind | ratio | Vin -> better peak | P0 [W] | loss est (bound) [Wh] |
|---|---|---|---|---|---|
| 11-30 15:44 | sweep | 1.07 | 70 -> 42 V | 208 | 0.48 (0.96) |
| 11-30 16:01 | scan, moved | 1.17 | 47 -> 69 V | 161 | 0.45 (0.90) |
| 11-30 16:07 | scan, moved | 1.57 | 75 -> 34 V | 77 | 0.97 (1.94) |
| 12-02 15:41 | scan, moved | 1.13 | 58 -> 44 V | 215 | 1.01 (2.02) |
| 12-02 16:01 | scan, moved | 1.05 | 44 -> 67 V | 178 | 0.28 (0.56) |
| 12-02 16:05 | scan, moved | 1.09 | 73 -> 34 V | 149 | 0.31 (0.62) |

Covered: 12-02 1.49 h of ~2.2 h shaded afternoon (437 of 543 Wh; OTA reboots at 15:21 and 16:27 and a manual sweep
at 16:08 cut intervals), 11-30 0.38 h (clouds), 11-24 .. 11-29 and 12-01 none (clouds, or the battery full and the
charger holding CV). Each crossover was on the wrong peak for at most one scan period (5 min), about 2.5 min on
average; three per afternoon on 12-02. Including cloudy intervals, all 9 afternoons sum to 9.1 Wh (bound 16.7).

The 2026-11-30 return-pass fix shows in the field: the shaded dusk sweeps on 12-02 (16:08, 16:27) landed on the
31 V MPP.

## Morning detail (fry)

| morning | sweep interval | tracked power before the crossover | caught by | loss est (bound) |
|---|---|---|---|---|
| 11-26 | 1800 s, no rising-light scan yet | 28 -> 39 W (+34 %) | power-doubled sweep 08:47 | 23 Wh (46) |
| 11-27 | 1800 s, no rising-light scan yet | 15.6 -> 28 W (+80 %) | sweep 08:42 | 18 Wh (35) |
| 11-28 | 1800 s, rising-light scan | 29.9 -> 35.8 W (+19 %) | rising-light scan 08:39:57, its probe fired the power-doubled sweep 08:39:58 | 0.6 Wh |
| 11-29 | 600 s trial | 58 -> 70 W, above 50 W | sweep 08:51 | 0.04 Wh (cloudy) |
| 11-30 | 600 s trial | 64 W, then falling to 49 W | sweep 08:41 | 1.2 Wh (mostly cloudy) |
| 12-01 | 1800 s | flat ~42 W, overcast | no crossover | 0 |
| 12-02 | 1800 s | battery full, CV hold until 10:23 | - | - |

The 600-s trial ran on fry from a reboot at ~09:17 on 11-28 to 11-30. One clear shaded morning has run with the
rising-light scan and the 1800-s interval (11-28); it triggered at +19 %. 11-26 and 11-27 would have triggered it
too; 11-30 would not (power fell, cloudy).

## Root cause in the tracker

`PeakScan::update()` (`src/control/peak_scan.h`) starts a scan only above 5 % of `p_max` (50 W on fry), or above
1 % in rising light (power 15 % above the reference `pLo`, the sweep's MPP or later scan levels). Outside rising
light the current bound also drops every lower candidate: `m s iEnv < P (1 + margin)`, with `iEnv` the largest
current seen since a dim sweep, far below the beam-lit substrings' current. In the morning shade the tracked
full-string peak is limited by the shaded substrings. Until its power rises 15 %, neither condition holds, no scan
runs, and the lower peak's gain is lost; the power-doubled re-sweep watches the same tracked power. On 11-28 that
wait was 14 min. If the shaded substrings stayed dark (power flat), only the next periodic sweep would move the
tracker; this is the sim's `wx-shade-rise-dark` case, not seen in the field data.

In the afternoon the tracker sits at 100-400 W, every periodic scan runs, and the probes find the crossover within
one period. The residual loss is the time to the next scan.

## Options

| option | expected gain | cost | verdict |
|---|---|---|---|
| shorter `sweep_interval` (600 s trial 11-27 .. 11-30) | a few Wh on shade days | ~0.4 % of yield, ~9 Wh/day on fry (`sweep-gap/README.md`) | rejected 11-30, stays |
| `scan_interval` 150 s in the afternoon | ~1 Wh/day (half the residual) | ~30 extra scans x ~0.04 Wh at 200-400 W, ~1.2 Wh | break-even, not done |
| 60-s re-scan from a probe within 10 % instead of 6 % | 12-02 15:36 (x0.933) would have moved ~4 min earlier: ~0.5-1 Wh on such days | every 0.90-0.94 probe adds a scan (~0.04 Wh) | below 0.05 %, not done |
| **periodic scan below 5 % `p_max` counts as rising light while P >= reference** (F1) | <= 0.6 Wh (bound ~3) on a morning like 11-28; ~25 Wh only if the tracked power stayed flat (not observed) | <= 12 scans/h below 50 W, ~0.03 Wh each; < 0.5 Wh/day | not clearly positive; patch kept, not landed |
| any periodic scan below 5 % `p_max` in rising-light mode (F3) | also 11-30-like mornings (power falling) | sim: 2 extra scans at dusk, wx-dusk -0.16 / -0.37 pts | not done; the dusk floor was introduced on purpose (11-17 study) |

Sweep cost for reference: 72 mWh per sweep on fry (0.12 % of yield, `tracker-loss-1127`); scan cost in the sim
56-125 J per scan at 20-30 W with 4-5 probes, 11-130 J at 200-400 W (11-17 study).

## Candidate fix F1 (not landed)

Patch: `fry-shade-1202/f1-low-power-scan.patch` (applies to 99a8a79e; source, sim scenario, tracker doc page).
`src/control/peak_scan.h`, `PeakScan::update()`:

```cpp
const bool rise = pw > riseK * pLo || (per && pw < pMin && pw >= pLo);
```

A scan due by its period below `pMin` (5 % of `p_max`) runs as a rising-light scan (no current bound, floor 1 %)
when the power has not fallen below the reference. Falling light (dusk, a cloud) keeps the old behaviour. A
rising-light scan that ends steady with nothing within 2 margins raises the reference, so the periodic ones stop
once the power stops rising. No conf key; the patch also updates `website/docs/internals/mppt-tracker.md` (Rising light).

New sim scenario `wx-shade-rise-dark` (default list): wx-shade-rise with the two shaded substrings held at the
sweep's light (gS 0.03); `== RISE` PASS when harvest >= 95 % of GMPP. Known-bad check: the old rule fails it
(48.9 %, 0 scans).

### Simulator results (Mac unless noted; harvest % of GMPP / scans / wrong-peak s)

| case (`SIM_RISE`, noise) | base | F1 |
|---|---|---|
| wx-shade-rise-dark (0.03,0.24,0.03) | 48.9 / 0 / 1557 | 98.9 / 5 / 58 |
| same, fry noise / flat noise / fry noise ofs 91 | 48.9 / 48.9 / 48.9 | 98.6 / 98.9 / 98.5 |
| shaded getting darker (gS 0.027) | 46.9 / 0 / 1562 | 98.6 / 5 / 62 |
| shaded +10 % (gS 0.033) | 86.8 / 3 / 770 | 98.9 / 5 / 53 |
| unshaded only to 0.12, shaded flat | 71.5 / 0 / 1314 | 98.7 / 6 / 114 |
| slow ramp 3540 s, shaded flat, fry noise | 66.2 / 0 / 1387 | 98.2 / 6 / 187 |
| frozen at 300 s, shaded flat, fry noise | 78.9 / 0 / 1605 | 98.6 / 5 / 106 |
| wx-shade-rise default, no noise / fry / fry ofs 37 / ofs 91 | 99.0 / 99.0 / 98.9 / 98.9 | 99.0 / 98.8 / 99.0 / 98.8 |
| wx-shade-rise, flat noise | 99.1 / 5 / 27 | 98.9 / 5 / 86 |
| wx-shade-rise slow (3540 s), fry noise | 99.1 / 6 / 19 | 98.7 / 6 / 127 |
| freeze case (0.03,0.068,0.04,60,300), fry noise | 99.5 / 2 | 99.4 / 6 |
| wx-shade-gen lifting shade at 40 W (`2,0.6,l`), p6 | 99.55 / 2 | 99.46 / 5 |

The small losses (0.1-0.4 pts, 0.05-0.1 Wh) come from a periodic scan that runs just before the crossover and
takes the slot in which the old rule would have waited for the 15 % rise.

With `pv_substrings=6` (fry's config) and no or fry/flat noise: wx-dawn, wx-dusk, wx-low, wx-low-slow, wx-mid,
wx-cloud, wx-sun-fry, wx-ramp-fry, wx-sweep-rise, wx-shade-gen `a` at 40 W: identical to base (harvest to 0.01 pt,
scan counts). Full default list (206 scenarios, pgx93 via `offload`, base and F1 built from the same tree): exit
codes, harvest and every PASS/FAIL line identical except `wx-shade-rise-dark` (base FAIL, F1 PASS).

### Build

Fleet config (`sdkconfig.defaults;sdkconfig.d/fleet`, IDF 6.0.3, `build/fleet-shade/`): builds clean.
`fugu-firmware.bin` 1707840 -> 1707904 B (+64); `.iram0.text` +80 B (the update is inlined into the RT loop),
`.flash.text` -8 B.

## Caveats and open points

- F1 is untested on hardware. Worth revisiting only if a clear charging morning shows the tracked power flat below
  50 W while a sweep later finds a lower peak 1.5x or more above it (`scan:` absent between ~08:25 and 08:55 UTC).
- One clear morning (11-28) with the current rule; the 15 % rule caught it after 14 min. How long that wait is on
  other mornings is unknown. 11-30-like mornings (tracked power falling) stay uncovered, with or without F1.
- Why the 08:39:57 scan's own move was not logged: the power-doubled sweep started while it probed and superseded
  it; read from the 1-s telemetry (Vin 47 V in that second), not from a scan line.
- Clear-sky test from flat's power: thin haze passes it; flat's dusk shade uses the status of the 30 min before.
- Covered time is short: 1.95 h of afternoon and 2.7 h of morning across 9 days; most afternoons were cloudy or
  charger-limited.
- Snapshot ratios are lower bounds of the gap at that moment (probes sit 3 % off the peak voltage); the estimate
  assumes the gap grows linearly from the previous snapshot.
- Console log timestamps are taken as UTC; they line up with the telemetry sweep dips to the second.
