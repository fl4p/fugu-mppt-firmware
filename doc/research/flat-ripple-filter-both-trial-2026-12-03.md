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
| Ro fits accepted | 0/45 | 0/15 | 28/42 | 17/17 |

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
