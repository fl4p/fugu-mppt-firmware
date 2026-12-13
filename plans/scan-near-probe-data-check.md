*this document is an LLM generated placeholder*

# Near-point probe: field data check (DONE 2026-12-07: offset real on flat 12-02, fixed since 12-03)

## Question

Does flat sit below its Vmpp at ≥300 W? The 30-day study put a possible loss of ~22 Wh/day there; the
review of `doc/research/2026-11-24-mppt-tracking-at-limit.md` left it unresolved.

## State (2026-11-27)

- Probe v2 on origin/main as ba83c76c; fry and flat have run it since 11-24 ~17:20 UTC. Check `bootinfo`
  for the build they are on — they are reflashed by other sessions often, so do not rely on a pinned version here.
- Log line, one per periodic or triggered scan:
  `scan near: v0 X V, -2.0V xA, +2.0V xB, ref Pa->Pb W[, drift][, near only]`
  - ratios are against the start power interpolated between before (Pa) and after (Pb)
  - `drift`: Pa and Pb differ by more than 1 %, light changed; exclude
  - `near only`: periodic scan with no distant candidate (bright, full string); these are the ≥300 W samples
  - an out-of-range probe is written `n/a` (no `x`); a regex requiring `x` drops those lines silently
- Calibration (unit test): op point 3 V below Vmpp gives +2V x1.013; at Vmpp both sides ~x0.99.

### Read the archive, not the log

Since 2026-11-27 `fugu-near-collector` on havan subscribes to `pv/log/+` and appends every probe to
`~/pv/near/<UTC date>.jsonl` (one JSON object per probe; `n/a` stored as `null`). Source and deploy recipe:
`etc/havan/README.md`, `etc/havan/near_collector.py`, tests `etc/test_near_collector.py`.

**Analyse the archive.** `~/pv/fugu_console.log*` rotates (~10 MB per file), so older samples vanish and a
count taken from it changes from one day to the next — that is what made two earlier readings of this
question disagree. The archive is durable and is now the source of truth.

## Findings so far (do not re-derive)

- 11-26, flat, every probe at ref ≥300 W: +2V ratios 1.040, 1.005, 0.965, 1.003, 0.971, 0.986, 0.956 —
  **straddling 1** (>1 in 3 of 7; the two non-drift samples 1.003 and 0.986). No consistent below-Vmpp.
  Below 300 W the ratio is also mostly < 1, so there is no power-dependent sign change either.
- An earlier "2 of 2 > 1" rested on a 09:21:56 sample that had rotated out of the log, and on n=2. Beware n=2.
- The CV explanation is refuted: at those samples `cv_lim_idx` was absent and `Uo` 25.5-25.9 V, below the
  26.8 V float target (`cv_float 3.350 x 8`). `cv_lim_idx` is absent for flat across 11-26, so it is not a
  usable discriminator.
- The tracker's own `MPP duty` comparison (n=562, mean −1.2 counts) is self-referential — a low MPP estimate
  makes the gap look small — so it cannot settle the question either way.
- Probe rate (the collector's first 18 h, 11-27 15:03 → 11-28 09:07 UTC): fry 28 probes, flat 8. flat is ~4× rarer
  because its probes ride the return pass after a sweep (it is CV-limited); fry's ride the ordinary periodic scan.
  flat had **0** clean ≥300 W samples in that window. Expect the clean ≥300 W count to grow by roughly one every few
  clear days, not one per day — a run that finds one or two is not a broken check.

- **11-30 run (archive 11-27..11-30, 297 probes):** flat 5 clean ≥300 W samples (1 on 11-28, 4 on 11-30),
  +2V 1.009, 0.942, 0.954, 0.889, 1.006: median 0.954, 0 > 1.01, both sides < 1 in 2 of 5. Mixed → wait.
  fry control: 62 of 69 both < 1. Drift and probe cost are not a problem. Details in the research note.
  Next run: when flat has ≥ ~12 clean samples; it needs a sweep or normal tracking to probe (step 5).

- **12-02 run (archive 11-27..12-02):** flat 28 clean ≥300 W samples (23 on 12-02), +2V median 1.015, 18 > 1.005,
  16 > 1.01, −2V median 0.949; fry 137, +2V median 0.980, 0 > 1.01. **Decision: offset real on flat.** Morning case:
  v0 46.7 V at ~510 W vs sweep MPP ~54 V, +2V x1.02–1.04 for 13+ min. Caveat: the +2V move can reset the LS and
  bias flat's readings (vout-droop.md). Next (in progress): tracker mechanism in `src/control/tracker.h`, Wh/day,
  sim-tested fix (candidate: the scan acts on a consistent near-probe gain). Results go to the research note.
- **12-03 run (1408+, near move live, clear until CV hold at 10:55 UTC):** flat 22 clean ≥300 W, +2V median 0.966,
  1 > 1.01, both sides < 1 in 19; 4 moves (2 at ≥300 W, each followed by both < 1); fry 1 move, none unneeded.
  flat landings −0.4 % at 500–650 W (was −5.7 %), 0 limiter aborts. **flat now sits at its peak**; one day only.

- **12-07 run (archive 11-27..12-07, 1021 probes): closed.** flat since 12-04 (1f2b4fce era): 179 clean ≥300 W,
  +2V median 0.987, −2V 0.986, both < 1 in 71 %, on every day 12-04..12-07; fry unchanged (0.980 / 0.989).
  Offset fixed; plan done. Table in the research note.

- **12-12 (slow-mode Vin band, 1660):** flat 21 clean ≥300 W, +2V median 0.996, −2V 0.984, both < 1 in 12;
  6 moves (5 at ≥300 W, all +, ≤1.9 %); fry 13 clean, 1 move at 179 W. No walk-off at the 09:05 cloud edge; section in the research note.
- **12-13 (slow-mode Vin band, partly cloudy, 1672/1693):** flat 53 clean ≥300 W, +2V median 0.987, −2V 0.987, both < 1
  in 41; 10 moves (6 at ≥300 W, all −, ≤1.8 %); fry 42 clean, 9 moves all < 300 W. No walk-off at ~25 edges per unit;
  section in the research note.

## Check (after 3+ clear days of archive)

1. `ssh havan-ts 'cat ~/pv/near/*.jsonl'`; keep `device == "flat"` with `min(ref_before, ref_after) >= 300`
   and `drift == false`. Say which UTC days the archive covers and how many clean samples there are.
2. Per converter: n, share with +2V > 1.005 and > 1.01, share with −2V > 1.005, medians. Same for fry as control.
3. Count `drift` and `near_only` samples: if most bright samples drift, the 1 % threshold or the probe timing
   needs a look.
4. Probe cost: near-only runs every `scan_interval` (300 s), ~0.6 s each; check no rise in tracking loss.
5. The probe needs a sweep on flat: `PeakScan::update()` runs from the return pass after a sweep (`src/control/mppt.cpp:305`)
   or normal tracking (`:363`, requiring `controlMode == None`). flat is CV-limited when it is, so its probes ride
   the return pass. flat does sweep at high power; a manual `sweep` also works but briefly drops a live converter
   to ~0 W — only with Fab's go-ahead, and take the lock:
   `etc/fugu_console.py --mqtt --name flat --take-lock --lock-note "..." -c sweep`.

## Decision

- +2V consistently > 1 (most clean samples, median ≥ ~1.005) on flat only: the offset is real. Look at the tracker's
  reversal rules and the 5 %-Vin rules in `src/control/tracker.h`, estimate Wh/day from the ratio, plan a sim-tested fix.
- Both sides < 1 in most clean samples: flat is at its peak; close the question and update the research note.
- Mixed or too few clean samples: wait for more days.

Record the result in `doc/research/2026-11-24-mppt-tracking-at-limit.md`, then mark this plan done.
