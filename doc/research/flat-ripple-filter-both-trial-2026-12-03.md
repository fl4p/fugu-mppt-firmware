*this document is an LLM generated placeholder*

# flat `ripple_filter=both` trial: 2026-12-03 vs 2026-12-02

Read-only check, done 2026-12-03 ~15:30 UTC. No device writes.

## Setup

- flat: `set-config sensor.conf ripple_filter both` + `restart` at 2026-12-02 16:31 UTC. Boot log shows comb on for
  the 458 Hz and both 1479 Hz channels, off for the 229 Hz channel. Same lines again 12-03 11:48. `ripple_filter=both`
  is read back after every OTA through 12-03 12:14, `topo=buck` too (flat was switched to boost and back at
  12-02 18:27 and 20:21, in the dark).
- fry: `ripple_filter=both` since 11-24. It is the control.
- Confound, near-probe move 614360d7: in images 1408 and later. fry got it 12-02 20:07, flat 12-02 20:12. Both later
  went to 1444 (12-03 10:28/10:32) and 1448. flat also got 1458 (12-03 12:14). Every 12-03 point therefore runs a
  different tracker image from 12-02.
- `, all ...` scan text (d38d6cfa/d7d542e3, both in 1408 and later): present on 12-03 (flat 8/8 `scan: P` lines,
  fry 23/23), absent on 12-02 (flat 0/7, fry 0/31).
- Weather and load:

| | P_max_today | Energy | MPPT time (surface max ≥ 50 W) |
|---|---|---|---|
| flat 12-02 | 652 W | 3262 Wh | 5.9 h (10:23–16:30) |
| flat 12-03 | 592 W | 1529 Wh | 2.6 h (07:58–10:32) |
| fry 12-02 | 550 W | 2618 Wh | 6.1 h |
| fry 12-03 | 528 W | 1116 Wh | 1.8 h |

  From ~10:40 on 12-03 both converters were mostly in CC/CV (battery full). The 12-03 tracking data is a morning
  ramp; the 12-02 data is midday. Energy is not comparable.

## Results

| Metric | flat 12-02 (notch, before 16:31) | flat 12-03 (both) | fry 12-02 | fry 12-03 |
|---|---|---|---|---|
| Sweep roughness, median \|d2P\|/Pmax (sweeps ≥ 100 W) | 1.86 % (0.90–2.73, n=17) | 1.36 % (0.93–2.46, n=7) | 0.28 % (0.18–0.43) | 0.23 % (0.18–0.31) |
| Same, 450–650 W sweeps only | ~1.95 % | ~1.6 % | | |
| flat/fry roughness ratio | 6.6× | 5.9× | | |
| Ro fit residual at 18–20 A span | 212–276 mV (11–14 mV/A) | 208–236 mV (11–13 mV/A) | 26–41 mV | 22–34 mV |
| Ro fit accepted | 0/17 | 0/15 | 12/20 | 10/17 |
| Tracking, P-weighted, 250–450 W | 98.5 % (dV −2.0 V) | 99.7 % (dV +0.1 V) | 99.4 % | 99.6 % |
| Tracking, P-weighted, 450–700 W | 97.6 % (dV −2.2 V) | 99.3 % (dV 0.0 V) | 99.9 % | 99.9 % |
| 15-min bins with op 4–7 V below the MPP | 9 of 25 | 0 of 11 | | |
| `scan near ... moving` | 0 (old image) | 4 | 0 | 1 |
| `scan: aborted/reset/timed out` | 0 | 4 | 0 | 7 |

Notes:

- Tracking ratio = surface P at the 10 s operating Vin / surface max, MPPT mode only, sweep gap ≤ 45 min.
  dV = operating Vin − surface-max Vin, median.
- flat 12-02 16:31–16:54 (filter on, 0.4 h, dusk, two sweeps right after the restart) gives 82 % and is left
  out: too short and in fading light.
- All 11 early-ended scans on 12-03 are `aborted ... in near` at 64–74 V while the battery limit was active (from
  10:41 on). They come from the CC/CV handover, not from the filter.
- fry 12-03 100–250 W: 89 % at dV +15 V (09:00–09:30, the right-hand local peak until the 09:42 sweep). That is the
  known wrong-peak issue, on the control.
- Surfaces: `etc/sweep_surface.py {fry,flat} {2026-12-02,2026-12-03} --png` (written to
  `/tmp/sweep-<dev>-<day>.png`). Analysis scripts: `/tmp/rfa/`.

## Verdict

- **Tracking on flat improved.** At matched power it rose from 97.6 % to 99.3 % (450–700 W) and from 98.5 % to
  99.7 % (250–450 W). The steady −2 V offset and the 4–7 V downhill walk-offs of 12-02 are gone.
- **The sensor-noise metrics barely moved.** Sweep roughness fell ~15–25 %, within the sweep-to-sweep scatter, and
  flat is still ~6× rougher than fry. The Ro fit residual per amp is unchanged, and every flat fit is still
  rejected. The comb does not remove what makes flat's P readings noisy: its missing Vout sense RC is
  broadband, not 100 Hz.
- **Attribution is open.** The near-probe move (614360d7, 4 moves on flat on 12-03) and four newer images landed
  in the same window. 12-03 also has only 2.6 h of morning MPPT, against 6 h at midday on 12-02. The absence of
  walk-offs between probes favours a calmer P&O. The unchanged noise metrics favour the near probe.
- **Recommendation:** keep `both` on flat. No regression was seen. There were no ADC stall, INA timeout, latency or
  panic lines on either device on 12-02/03. flat's only protection backoff besides `sweep-no-mpp` was one
  `minpulse-M` at 12-02 17:27, at dusk. The aborts are the CC/CV handover. Re-check after 1–2 days with midday MPPT hours. Only a notch-only day on the same image
  would separate the two causes, and that is a device write, so it is Fab's call.

## Clean-day re-check (12-04 to 12-07)

Read-only check, done 2026-12-07 ~18:00 UTC. No device writes.

### Setup

- flat stayed on `ripple_filter=both` from 12-02 16:31. Evidence: `Conf 'sensor.conf:ripple_filter' = 'both'`
  read back 12-04 12:46, 12-06 12:28 and 15:11, comb lines `comb on` 12-04 12:09 and 12:55. The only flat
  `set-config` with `ripple_filter` in `elf-archive/console-commands.jsonl` is the 12-02 16:31 one. fry is `both`
  throughout, as the control.
- Window 10:00–15:00 UTC on every day, so the light is matched (450–700 W sweeps). Only MPPT-mode time counts for
  tracking. Windows cut for restarts and OTAs:
  - 12-04 13:00–15:00. flat restarted at 12:35 and took the OTA to 1487 at 12:49. Before that it ran 1473 with the
    mistuned Vin notch (INA rate 1689 sps vs 1473), fixed in 293ec814.
  - 12-06 10:00–12:30. OTAs at 12:35 (1489) and 15:20 (1500).
  - 12-05 and 12-07 have no reboot in the window. 12-05 22:50 was a night boot.
- Notch days: 11-28, 11-29 (from 11:00, after the morning `Never got a sample` boots), 11-30, 12-01 and 12-02
  (before the 16:31 switch).
- Charger holds: flat spent 0.6 h (12-05) and 1.9 h (12-07) of the window in CC. That only reduces the MPPT hours.
- Firmware: every "both" day runs the near-probe move (614360d7, from 1408) and later tracker images. Every
  notch day runs the older tracker. The tracker change and the filter change cannot be separated.
- Method: as in the 12-03 section. Roughness = median |d2P|/Pmax per sweep from Influx `sweep`. Ro fit residual
  from the firmware's `Ro fit ... res X mV span Y A` lines. Tracking = surface P at the 10 s operating Vin / surface
  max, sweep gap ≤ 45 min. The script reproduces the 12-03 table exactly (flat 12-02: 1.86 %, 212–276 mV,
  97.6 %/98.5 %).

### Results

| Metric (10–15 UTC) | flat, notch (5 days) | flat, both (4 days) | fry, same notch days | fry, same both days |
|---|---|---|---|---|
| Roughness, sweeps 450–700 W, median (IQR) | 1.95 % (1.62–2.44, n=43) | 1.67 % (1.43–2.02, n=14) | 0.32 % (0.27–0.37) | 0.31 % (0.26–0.33) |
| Ro residual at 17.5–20.5 A span, mV/A | 11.3 (10.9–14.5, n=12) | 11.0 (10.6–11.5, n=5) | 1.5 (0.9–6.6) | 1.4 (1.0–1.8) |
| Ro fits accepted | 0/43 | 0/15 | 28/42 | 17/17 |

The flat roughness drop is −14 % (Mann–Whitney p = 0.13). fry, as the control, moved −3 %.

Tracking, P-weighted, 450–700 W (hours of MPPT in brackets):

| Day | flat | dV | fry |
|---|---|---|---|
| 11-28 notch | 96.2 % (3.5 h) | −2.0 V | 99.8 % |
| 11-29 notch | 97.1 % (0.2 h) | −2.0 V | 97.9 % |
| 11-30 notch | 97.7 % (2.1 h) | +1.7 V | 99.8 % |
| 12-01 notch | 96.6 % (1.1 h) | −1.0 V | 99.8 % |
| 12-02 notch | 97.6 % (4.5 h) | −2.2 V | 99.9 % |
| 12-04 both, 13–15 | 97.8 % (1.3 h) | 0.0 V | 99.7 % |
| 12-05 both | 99.3 % (2.8 h) | +0.1 V | 99.7 % |
| 12-06 both, 10–12:30 | 99.4 % (1.7 h) | +0.2 V | 99.9 % |
| 12-07 both | 97.5 % (0.3 h) | −0.4 V | 98.9 % |

No ADC stall, `Never got a sample`, INA timeout, loop-latency or panic line on flat 12-04 to 12-07. The only early
scan ends are `scan: aborted ... in near` at the CC handover.

### Verdict

- **Keep `both` on flat.** Four days on several images show no regression.
- **Filter effect on noise: small and not significant.** Roughness is down 14 % against 3 % on fry (p = 0.13).
  The Ro residual per amp is unchanged (11.3 vs 11.0 mV/A), and every flat Ro fit is still rejected. flat stays
  about 5–6× rougher than fry, so the dominant noise is broadband (missing Vout sense RC), not the 100 Hz ripple
  that the comb removes.
- **Tracking gain: still not attributable.** On the two clean full-light days (12-05, 12-06) flat tracked at
  99.3–99.4 % with dV ≈ 0, against 96.2–97.7 % and a steady −1 to −2 V offset on the notch days. The gain persists,
  but every "both" day also runs the near-probe move and the newer tracker. 12-04 afternoon (97.8 %) and 12-07
  (97.5 %, 0.3 h) are short or partial.
- **Confidence:** high that `both` does no harm. Low that the filter itself caused the tracking gain. Only a
  notch-only day on the current image would separate the two, and that needs a device write.

## Notch control day (12-09)

Read-only check, done 2026-12-10 ~10:30 UTC. No device writes.

### Setup

- flat: `set-config sensor.conf ripple_filter notch` + `restart` at 12-08 18:50 UTC, read back as `notch` after
  every later boot (18:54, 19:51, 19:59, 23:53). It then took two OTAs that evening: 1558 (18:56) and
  1589-g2789fc27 (20:00). Its last boot before the day was 12-08 20:00:50. The uptime counter runs unbroken to
  81 010 s at 12-09 18:31, so there was no reboot or OTA on 12-09 before the revert.
- Revert: the havan timer `flat-ripple-revert` set `both` at 12-09 18:31:12 and restarted (`setup() done`
  18:31:31, log: "reverted to both, restarted"). The log cannot show the filter mode itself, because `notch` and
  `both` print the same `ripple notch ->` lines and neither prints a comb line. The conf read-back is the evidence.
- fry: `both`, on the same image 1589 (booted 12-08 21:26, no reboot on 12-09). It is the light and firmware
  control.
- Light and holds, 10:00–15:00 UTC: sweeps of 520, 566 and 598 W (flat) and 450–514 W (fry) up to 11:17, all
  with `chg` = 0. Both converters entered a CV hold (`chg` = 1) at 11:37 and float (`chg` = 5) at 12:09, ~57 % of
  the window's charger points; flat averaged 533 W in 11:00–12:00 and 55–170 W per hour after 12:00. There was
  no sweep after 11:17, so with the 45-min sweep-gap rule only 10:00–11:15 counts for tracking: 1.3 h (flat),
  1.0 h (fry). flat also spent 0.5 h of the window in CC. The day is usable for tracking, but only for one morning
  block, about as long as 12-04 (1.3 h) and 12-06 (1.7 h).
- Firmware confound: 12-09 runs 1589. That image adds two tracker changes over the "both" days (3afc334a slow
  mode exits on a 2 % Vin move, 2789fc27 reseeds the slow-mode Vin average). The "both" days ran 1487
  (12-05), 1487 (12-06 to 12:30; 1489 came with the 12:35 restart), 1500 (12-07) and 1541 (12-08). Every "both" day and 12-09 have the near-probe
  move. The old notch days have neither.
- Method: as in the clean-day re-check, re-implemented in `/tmp/notch-eval/` on `etc/sweep_surface.py`. It
  reproduces that section's pooled roughness (flat 1.95 % n=43 and 1.67 % n=14, fry 0.32/0.31 %) and its
  tracking for 12-02, 12-05, 12-06 and 12-07 exactly. 11-28 comes out 97.9 % here vs 96.2 % in the table above;
  the cause was not found, and it does not change the old-notch range much. The old-notch Ro values (11-28 to
  11-30) could not be rechecked: the uncompressed logs start 11-30 23:17. The 12-06 window holds 4 Ro fits (the
  12:36 fit is after the OTA), so the "both" pool in the table above is 0/14, not 0/15.

### Results

| 10–15 UTC | flat filter, image | flat tracking 450–700 W (MPPT h), dV | flat roughness, median (n) | flat Ro mV/A at 17.5–20.5 A, accepted | fry tracking | fry roughness (n) |
|---|---|---|---|---|---|---|
| 11-28 to 12-02, pooled | notch, old tracker | 96.6–97.9 % per day, −2.2 to +1.7 V | 1.95 % (43) | 11.3 (n=12), 0/43 | 97.9–99.9 % | 0.32 % (39) |
| 12-05 | both, 1487 | 99.3 % (2.8 h), +0.1 V | 1.90 % (6) | 11.2 (1), 0/6 | 99.7 % | 0.33 % (6) |
| 12-07 | both, 1500 | 97.5 % (0.3 h), −0.4 V | 1.50 % (1) | 11.5 (1), 0/1 | 98.9 % | 0.23 % (1) |
| 12-06 to 12:30 | both, 1487 | 99.4 % (1.7 h), +0.2 V | 1.70 % (4) | 10.9, 10.6, 0/4 | 99.9 % | 0.29 % (3) |
| 12-08 | both, 1541 | 99.0 % (2.3 h), 0.0 V | 1.63 % (5) | 11.8, 11.0, 0/5 | 99.9 % | 0.26 % (4) |
| **12-09** | **notch, 1589** | **99.6 % (1.3 h), −0.2 V** | **1.96 % (3)** | **11.5, 11.0, 0/3** | 100.0 % | 0.26 % (2) |

- Tracking in 15-min bins: 12-09 gives 99.4–99.8 % (5 bins, median 99.5 %). The old notch days give a median
  97.97 % (49 bins in the clean-day windows, 11-29 from 11:00; 85–99.8 %; Mann–Whitney p = 1e-4). The "both" days 12-05/06/08 give 99.5 % (27 bins; p = 0.39).
  Bins are autocorrelated and the five 12-09 bins come from one morning, so the p-values overstate the
  evidence; p = 0.39 does not show equal performance.
- dV on 12-09 was −2.0 and −2.1 V in the 10:15 and 10:30 bins, the size of the old notch-day offset, but the
  ratio stayed at 99.4–99.5 %. The P(V) curve is flat there, so those offsets cost little.
- Roughness 12-09 vs the four "both" days: p = 0.36 (vs both days + 12-08: p = 0.26). fry did not move (0.26 %
  on both 12-08 and 12-09).
- No ADC stall, `Never got a sample`, INA timeout, loop-latency or panic line on flat on 12-09. Its
  `sweep-no-mpp` backoffs are at dawn (07:19–07:27) and dusk (17:28–17:32), outside the window.

### Verdict

- **Tracking: the gain stays on notch, on this morning.** On notch with image 1589, flat tracked at 99.6 % (bins
  99.4–99.8 %), level with its "both" days (99.0–99.4 %) and above every old notch day (96.6–97.9 %). So on the
  current tracker the comb is not needed for ~99.5 % tracking. The likeliest reading is that the gain came from
  the tracker changes (near-probe move and later images), not from the comb, but this run does not prove it: the
  12-09 image has two more tracker changes (Vin drift, slow mode) than any "both" day, and they could have taken
  over a benefit the comb gave on older images. Light, curve shape and time of day also differ. What the comb
  contributed on the older images stays unidentified. Confidence in the attribution: low to moderate. The
  ~0.5-point headroom above 99.5 % is arithmetic for this metric and morning, not a bound on the comb's effect.
- **Roughness: the comb may help a little, unproven.** flat's 12-09 roughness (1.96 %, n=3) matches its old notch
  median (1.95 %) and sits above the "both" days (1.5–1.9 %, pooled 1.67 %), while fry stayed flat. That fits the
  earlier −14 % drop with `both`, but n=3 and p = 0.36 do not support it on their own. The Ro residual (11.0–11.5
  mV/A, 0/3 accepted) is unchanged in every mode.
- **Keep `both` on flat** (restored 12-09 18:31). It costs nothing measurable and may slightly reduce sweep noise.
  A tracking benefit is no longer an argument for it.
- **Limits:** one partial day; no sweep after 11:17 (CV hold 11:37, float 12:09), so no midday or afternoon
  data; sweeps n=3; the light is a December morning (sweep maxima 520–598 W vs 510–640 W on the "both" days).
  A full notch day on image 1589 or later, ideally alternated with a `both` day, would firm up both questions.

## Decision (2026-12-11)

Trial closed. flat and fry stay on `ripple_filter=both`. The notch/both alternation is not run: the comb does no
harm, and on current images tracking no longer depends on it.
