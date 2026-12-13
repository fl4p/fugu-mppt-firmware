*this document is an LLM generated placeholder*

# Filter auto mode, step 2: offline optimum in mppt-sim (2026-12-07)

Step 2 of `plans/filter-auto-mode.md`. Closed-loop sim only, no device touched. Branch
`worktree-agent-a9ce8ea066c9fd8e7`; data, plans and scripts in `doc/research/filter-auto-sim-2026-12-07/`.

## Verdict

The gate is met on one profile only, and the fingerprint rule does not carry to the held-out family.

- Fleet-like noise (fry, fry-wander, flat, flat-wander, fry + 0.26 V bus ripple steady or drifting): no knob change
  inside the time bounds gains more than +0.01 pp total energy. The fleet config (ripple both, -15 dB, Q 20,
  despike 8, filt_len 20) is the optimum among its one-knob neighbours to within the seed spread (0.02-0.03 pp).
  The firmware default notch + despike 0 was not among them; see Default head-to-head. Longer spans only lose
  (fry: 1.5x -0.11, 2x -0.17, 4x -0.46 pp).
- fry-inv (fry's June capture with a 2 kW inverter on the bus): Vout/Iout span 1.5x (30, 99 % settling 201 ms at
  512 sps) gains +0.91 pp at 250 W (sd of the paired gains 0.13, of the fleet seeds 0.11), +1.19 pp at 500 W
  (sd 0.28 / 0.33) and +17 pp in the cloud series (sd 4.3 / 4.1), with no trip or limiter regression (wx-ovl-sun/ctl
  PASS, cv-hold inside the fleet's 5-seed envelope). With the larger sd: 0.91 - 2 x 0.13 = 0.64 and
  1.19 - 2 x 0.33 = 0.53 pp, both >= 0.3 pp: **the gate condition holds for fry-inv** (OAT, 3 seeds).
  It holds only with the sim's default noise scaling (Iout residual x Iout/Iout_capture). With the residual not
  scaled (exp 0) the same knob gives -0.16/+0.07 pp at 250/500 W and +0.96 pp in clouds in the OAT (3 seeds), and
  +0.07/+0.10/+1.27 pp in the full grid (its 2 seeds); all inside 2x the spread.
  Depth and Q do not matter there (top 8 of 29 full-grid configs within 0.07 pp; all of them are span 1.5x).
- The rule "span 1.5x when the fast-mode crossing rate at the fleet config is above 20 %" picks span 1.5x for
  every inverter profile (their crossing rates are 40-88 %, the fleet-like ones 0-7 %). On the held-out family
  pv8a-inv it loses 0.48 pp (exp 1) and 1.61 pp (exp 0); on var-inv (exp 0) it loses 3.40 pp with 6 limiter
  regressions. No fingerprint field measured here separates fry-inv (helped) from pv8a-inv / var-inv (hurt).
- Ripple mode by tone presence: every profile has a tone the detector holds (SNR >= 15 for 100 % of the time,
  heater/var-inv 33-53 %), and notch alone loses on almost every family (flat -1.4, china-inv -3.2, pv8a-inv -2.3,
  heater/var-inv exp 0 -6.4/-8.4 pp). The rule degenerates to "always both", which is the fleet config.

Recommendation: do not start step 3 as planned (a fingerprint-driven auto). The one gain is a span change on one
inverter capture whose sign flips on other inverter captures and with the noise model. If inverter installations
matter, the next step is a physical model of inverter ripple on the converter's shunt (the exp 0/1 question below)
and more inverter captures, not an auto mode. Step 1 stays as diagnostics.

## Default head-to-head (2026-12-08)

The grids above compare against the fleet config only: the OAT varied one knob away from both + despike 8, and the
full grid left notch out. Neither ran the firmware's built-in default, `ripple_filter=notch`, `despike=0`
(`src/adc/sensor_setup.cpp`). This run compares the two directly, with the mixed points as controls.

Setup:

- Configs: notch+d0 (firmware default), both+d8 (fleet), both+d0, notch+d8. All at depth -15 dB, Q 20, filt_len 20.
- Families: all 11 profiles, the 5 inverter profiles again with exp 0, and fry+bus-lowc (fry+bus-steady with the
  plant's C_out cut to 47 uF, a tenth).
- Scenarios: wx-sun at 3 powers, wx-cloud, wx-cloud-cv, wx-ovl-ctl, wx-ovl-sun, cv-hold-pair and cv-hold-ripple.
  Every scenario ran 3 seeds (ofs 0 / 3.1 / 6.7).
- Size: 1836 runs, sim `188f4ef7` (binary sha256 `9d32dd5db4fa…`, recorded in every row). Inverter exp-1 families,
  fry, fry-wander, var-inv@exp0 and heater-inv@exp0 ran on pgx93 (972 runs). flat, flat-wander, fry+bus-*,
  fry-inv@exp0, china-inv@exp0 and pv8a-inv@exp0 ran on vup (864 runs). Each family stays on one host.
- Plan, analysis and data: `plan_h2h.py`, `analyze_h2h.py`, `h2h.jsonl.gz`.

The reviewer's single run reproduces: china-inv@exp0, wx-cloud, ofs 0, both+d8 gives 94.502 % here too.
notch+d0 gives 95.35 % (the review had 95.13 %, which is within the expected cross-host difference).

Mean of the paired gain, both+d8 minus notch+d0, over each family's energy conditions. "Wins" and "losses" count
the conditions whose mean minus (plus) 2 x max(sd of the paired gains, sd of the notch+d0 seeds) stays above
(below) 0:

| family | both+d8 - notch+d0, pp | wins | losses | both+d0 | notch+d8 |
|---|---|---|---|---|---|
| fry | +0.03 | 2/7 | 1/7 | +0.02 | +0.00 |
| fry-wander | +0.02 | 3/7 | 1/7 | +0.03 | -0.00 |
| flat | +1.39 | 3/7 | 0/7 | +1.40 | +0.00 |
| flat-wander | +1.42 | 3/7 | 0/7 | +1.42 | +0.03 |
| fry+bus-steady | +0.06 | 2/7 | 1/7 | +0.06 | +0.07 |
| fry+bus-drift | +0.31 | 3/7 | 0/7 | +0.30 | +0.27 |
| fry+bus-lowc | +0.11 | 4/7 | 1/7 | +0.11 | +0.11 |
| fry-inv | +4.51 | 2/7 | 0/7 | +3.52 | +4.01 |
| fry-inv@exp0 | +0.74 | 0/7 | 1/7 | -0.88 | +0.98 |
| china-inv | +4.00 | 4/7 | 0/7 | +4.04 | +0.79 |
| china-inv@exp0 | +1.33 | 2/7 | 1/7 | -1.01 | -1.25 |
| pv8a-inv | +4.40 | 2/7 | 1/7 | +4.25 | +0.90 |
| pv8a-inv@exp0 | +9.47 | 4/7 | 0/7 | +9.29 | +2.62 |
| heater-inv | +0.17 | 2/7 | 0/7 | +0.53 | +0.43 |
| heater-inv@exp0 | +9.09 | 5/7 | 0/7 | +9.14 | +2.70 |
| var-inv | -1.64 | 2/7 | 1/7 | -2.23 | -0.03 |
| var-inv@exp0 | +7.89 | 3/7 | 0/7 | +7.19 | -0.22 |

Per condition, both+d8 minus notch+d0, in pp (mean, with the 2-sd margin in brackets):

- **fry, fry-wander:** -0.05 to +0.05 in sun, cloud and overload. The only win is wx-cloud-cv, +0.21 (+0.14) and
  +0.20 (+0.07). The fry losses are 0.02 pp at sun 500 W, where the seed sd is 0.00.
- **flat, flat-wander:** wx-cloud-cv +9.5 (+9.2), overload +0.1, otherwise +-0.05. The gain comes from the ripple
  mode, not from despike: both+d0 is also +9.5 and notch+d8 is +0.02.
  - Under the Vout cap, both+d8 holds plant Vout higher: 5.2 s above cap + 20 mV (max 60 mV) against 0.16 s
    (max 22 mV) for notch+d0. The cap-limited harvest is very sensitive to that, because the sim battery is stiff:
    a few tens of mV of Vout change the CV current by amperes.
  - The gain is not harvest above the cap: the cap-compliant figure keeps +9.48 of the +9.54 pp. It disappears
    when only the limiters read the signal before the comb (split config: +0.08 pp). See Review 3. On a real pack
    the size of the CV gain scales with the battery's resistance.
- **fry+bus-\*:** overload +0.2 to +0.45 (win), sun 500 W +0.04 to +0.72, wx-cloud-cv -0.46 on steady and lowc
  (margin -0.78, not a loss beyond the spread), +0.47 on drift. C_out 47 uF changes nothing material.
- **Inverter families:** mostly large gains, carried by the comb (both+d0 is close to both+d8, notch+d8 much
  smaller). Examples: china-inv wx-cloud-cv +16.1; pv8a-inv wx-cloud-cv +57; fry-inv sun 500 W +12.0 (sd 7.7, no
  win). Where it loses:
  - pv8a-inv (exp 1) overload: ovl-ctl -16.7, ovl-sun -32.5. Both+d8 trips Iout-OC 11-18 times per run (med3 up
    to 1.09 x Iout_max, OVL FAIL), where notch+d0 trips 0-11 times. It is the comb again: both+d0 is -32.4 and
    notch+d8 is -5.1. With exp 0 the same family gains +1.5 and +2.4 in overload.
  - var-inv (exp 1) sun 70 W: -16.6. Both+d8 trips less (4-5 against 16-17 times) and is off less (22 s against
    82 s), but tracks far from the MPP: 734 s tracking with 0 s in slow mode, 11.8 of 17.5 Wh (notch+d0: 14.7 Wh).
  - china-inv@exp0: sun 70 W -7.3 (sd 4.2, one seed 54 against 91 %), wx-cloud -1.7 (margin -3.5).
  - heater-inv (exp 1): sun 70 W -2.8, ovl-sun -1.35. These runs are trip-dominated (see above).
- **Limiters, all families:** both+d8 raises the plant Iout-over integral in wx-ovl-* on every fleet-like family
  (flat ovl-ctl 0.31 -> 7.5 As, fry ovl-sun 6.3 -> 8.6 As). The time above the deadband stays 0-0.15 s and the
  max 0.16 A on flat, so the plant is held at the limit (8 As over 600 s is ~14 mA mean), not overshooting.
  Notch+d0 holds it lower; the split config shows both come from what the limiter reads (Review 3). On fry+bus-* it is
  larger: ovl-sun 12.5 s above the deadband against 5.5 s, with a lower max (2.8 A against 3.6 A). Every fleet-like
  OVL verdict passes with both configs.
- **cv-hold:** CVHOLD passes 3/3 for both configs on fry, fry-wander, flat and flat-wander. On the inverter
  families the pass counts move both ways (pv8a-inv 3/3 against 1/3 and 0/3, china-inv pair 1/3 against 3/3,
  var-inv pair 2/3 against 3/3). fry+bus-* fails 0/3 with every config (next section).

Answer: yes, with one exception. Both+d8 is the better general-purpose default than notch+d0.

- It is never materially worse on the fleet-like profiles (fry +-0.05 pp).
- It is clearly better where a CV limit is active on flat (+9.5 pp in wx-cloud-cv), under bus ripple in overload
  (+0.2 to +0.45 pp), and on 4 of the 5 inverter captures with either noise scaling.
- The gain comes from the comb (ripple both). Despike 8 adds nothing measurable on the fleet-like profiles: both+d0
  is within 0.03 pp of both+d8 there. On the inverter families despike 8 is the better choice with exp 1
  (fry-inv +1.0, var-inv +0.6 pp over both+d0).

Where notch+d0 wins:

- pv8a-inv with the exp-1 noise scaling in overload, where the comb lets Iout-OC trip on noise.
- var-inv exp 1 at 70 W.
- china-inv exp 0 at low power and in clouds (inside a 4 pp seed spread).

All three are inverter replays whose trip behaviour the review already marks as a noise-model artefact. The
pv8a-inv overload result is the one to keep in mind: on an installation with a large inverter, both + the
Iout-OC term trips more than notch alone in this model.

The extra Iout-over-limit integral of both+d8 at the limiter is a hold at the limit (mean ~14 mA above it) on the
fleet profiles, where notch+d0 holds the plant below it. It is larger in time under bus ripple. Neither breaks an
OVL verdict. The cause is what the limiters read (Review 3), not a DC offset of the comb: the comb has DC gain 1
(`src/math/ripple_comb.h`) and a delay of half a ripple period (5 ms at 100 Hz).

## Sim changes (Part A)

Commits `330efb04`, `e8316dec` (test/host-stub/mppt-sim.cpp; existing `==` lines unchanged):

- `== ENERGY` (wx runs): PV harvest over the whole run from t = 0 (boot sweep, off, sweeps, scans, limiter, wrong
  peak all included) and from `statsFrom`, both % of reachable GMPP and % of the cap-limited energy; seconds per
  mode (off/sweep/scan/limit/wrong/track/slow); trips; plant Vout over the Vout cap and plant Iout over
  min(lv_i_max, charger Iout_max()) as time above a deadband (20 mV; 0.1 A + 2 %), max and integral.
- `== CVFILT` (cv-hold runs): unit 1 output Wh/Ah, cell time over cv_eoc and cv_eoc + 15 mV, unit 1 Iout over its
  limit, trips.
- `# filters` line: ripple mode, notch Q/depth, despike, every EWM span and its 99 % settling time at the tick rate.
- `SIM_DPN=t` (the step-1 fingerprint in the sim): tracker output held from t, fast mode for half the rest, slow
  mode for the other half; `== DPNOISE` gives sigma_dP0 (std of consecutive period averages at a fixed duty), the
  share of periods passing the tracker's own threshold, and the ripple detector's SNR.
- Knob overrides already existed: `SIM_CONF=sensor.conf:ripple_filter=…,notch_depth=…,notch_q=…,despike=…,
  <side>_filt_len=…` (appended after SIM_NOISE's filt_len 20, so they win; the `# filters` line confirms).
- `test/host-stub/filter-grid.py`: offload driver (one result file per job, resumable, family-to-host pinning via
  `FA_FAMS`) and the parser.

Review fixes, commit `188f4ef7` (used by the head-to-head only; the OAT, full and DPN grids predate it):

- `== ENERGY` also prints the safety stats from t = 0 (`from 0: trips, Vout over cap, Iout over limit`), the same
  interval as the whole-run energy. The older fields start at `statsFrom` while the whole-run energy starts at 0,
  so the OAT regressions did not see trips or overshoot during the boot sweep. Approximation, unchanged: the sim
  steps in 20 ms chunks, and Vout over cap counts the chunk's per-cycle maximum for the whole chunk, so time and
  integral are upper bounds. Iout over limit uses the chunk mean.
- cv-hold fixture: the pack current was reconstructed as (Vbus - emf) / R from the plant's Vout. The plant models
  the bus ripple (`vbat_ac_*`) as an EMF in series with that R, so the ripple turned into a pack current of
  ripple / R (0.26 V / 37 mOhm, about 7 A peak) and into the cell reading (x r0, about 15 mV). The fixture now
  subtracts the plant's ripple EMF (`VirtualConverter::getVbatNow()`, a sim-only getter). Runs without bus ripple
  are unchanged.
- `filter-grid.py`: the resume key includes the sim binary's sha256, and each row records it. `analyze.py`: a run
  missing a metric its scenario needs is a regression ("unevaluable"), a missing settling line raises, an empty
  baseline raises, and one seed has an undefined sd, which fails the gate. Before, missing fields counted as 0 or OK.

## Method (Part B)

Baseline: no fry/flat config dirs exist in `config/`; the fleet config is the plan's documented sensor.conf
(ripple both, notch_depth -15, notch_q 20, despike 8) with filt_len 20 on all channels (what SIM_NOISE sets).

Families: the nine SIM_NOISE profiles (all exist), plus fry with 0.26 V spiky 100 Hz plant bus ripple, steady and
drifting +-3 Hz / 60 s (SIM_RIPPLE_DRIFT=3,60). Each profile runs at its capture's ADC rate (fry/inverter
profiles 512 or 451 sps on wx-sun-fry; flat profiles 1469 sps on wx-sun-flat), so the replay is sample for sample.
The five inverter profiles also ran with SIM_NOISE_EXP=0 (family `<name>@exp0`, see limits).

Scenarios: wx-sun-fry at 70/250/500 W (flat: 70/300/600 W), wx-cloud, wx-cloud-cv, wx-ovl-ctl (3 seeds),
wx-ovl-sun (2), cv-hold-pair and cv-hold-ripple (1 seed per config, fleet config 5 seeds for the envelope).
Seeds are SIM_NOISE_OFS 0 / 3.1 / 6.7 s (and 1.3 / 9.9 for the cv-hold fleet envelope).

Grid reduction:

1. OAT around the fleet config, every family and scenario: ripple notch/comb, depth -10/-20, Q 10/30,
   despike 0, span 1.5x/2x/4x on all channels and on the power pair (Vout/Iout) only. 5056 runs.
2. Focused full grid on the families the OAT showed sensitive (fry-inv, fry-inv@exp0, china-inv,
   heater-inv@exp0) plus fry as control: depth x Q x span of the power pair (1, 1.25, 1.5) at ripple both and
   despike 8, plus comb and despike 0 at span 1.5 (29 configs), wx-sun 250/500, wx-cloud, wx-cloud-cv, 2 seeds.
   1160 runs (a 108-config version was cut after 730 runs, 3 h at the measured rate; those runs are not used).
3. Decision noise (SIM_DPN) at 250/500 W (flat 300/600) for every family and OAT config: 1344 runs.

Gate arithmetic per condition (family x scenario x power): mean paired gain over seeds minus 2 x max(sd of the
paired gains, sd of the fleet harvest across seeds) >= 0.3 pp, total energy = whole-run harvest % of the
cap-limited energy. Regression: more trips than the worst fleet seed, Vout/Iout overshoot integral above
1.25 x the worst fleet seed + margin, an OVL or CVHOLD verdict lost, cell over cv_eoc + 15 mV longer or its peak
2 mV higher than any fleet seed.

Hosts (one per family, never mixed in a comparison): pgx93 for fry, fry-wander and the inverter families (also
the full grid of fry, fry-inv, fry-inv@exp0); vup.fabi.me for flat, flat-wander, fry+bus-* (and the full grid of
china-inv, heater-inv@exp0). Offload tag `fugu-filterauto-sim`. About 1200 jobs failed during a network outage
and were rerun (the driver keeps no result for a failed job).

## Time bounds

99 % settling of the two-pole EWM, 6.64 (span + 1) / 2 samples:

| span | 451 sps | 512 sps | 1469 sps |
|---|---|---|---|
| 20 (fleet) | 155 ms | 136 ms | 47 ms |
| 25 (1.25x) | 191 ms | 169 ms | 59 ms |
| 30 (1.5x) | 228 ms | 201 ms | 70 ms |
| 40 (2x) | 302 ms | 266 ms | 92 ms |
| 80 (4x) | 595 ms | 525 ms | 183 ms |

The Iout bound (250 ms) allows at most 1.5x on the INA226 boards (fry, the inverter captures); 2x and 4x are
reported but out of bounds. On flat (1469 sps) 4x is inside the bounds and loses 0.04-0.06 pp.

## Results per profile

Total-energy gain of the best in-bound config over the fleet config, OAT (mean over the energy conditions), and
the fingerprint rule's choice (span 1.5x on the power pair):

| family | best in-bound | gain pp | rule gain pp | fleet seed sd pp | gate |
|---|---|---|---|---|---|
| fry | fleet | 0 | -0.11 | 0.02 | no |
| fry-wander | despike 0 | +0.01 | -0.11 | 0.03 | no |
| flat | depth -20 | +0.01 | +0.01 | 0.03 | no |
| flat-wander | depth -10 | +0.01 | +0.01 | 0.03 | no |
| fry+bus-steady | notch | +0.01 | -0.11 | 0.03 | no (1 regression) |
| fry+bus-drift | comb | +0.01 | -0.11 | 0.02 | no |
| fry-inv | span 1.5x pair | +2.96 | +2.96 | 0.73 | **yes** (sun 250, sun 500, cloud) |
| fry-inv@exp0 | span 1.5x pair | +1.44 | +1.44 | 1.33 | no |
| china-inv | Q 10 | +0.27 | +0.06 | 0.46 | no |
| china-inv@exp0 | depth -20 | +2.22 | +0.02 | 3.81 | no |
| heater-inv | span 1.5x pair | +1.08 | +1.08 | 0.79 | trip-dominated, see below |
| heater-inv@exp0 | Q 10 | +0.24 | +0.08 | 0.88 | no |
| pv8a-inv (held out) | fleet | 0 | -0.48 | 0.39 | no |
| pv8a-inv@exp0 (held out) | depth -10 | +0.14 | -1.61 | 0.37 | no |
| var-inv | span 1.5x all | +3.88 | +3.60 | 0.72 | trip-dominated |
| var-inv@exp0 | fleet | 0 | -3.40 | 1.47 | no (6 regressions) |

The full grid agrees: fry +0.00 (fleet best), fry-inv +4.9 on its four conditions (span 1.5x, any depth/Q),
fry-inv@exp0 +0.55, china-inv +0.57 (depth -20, Q 10, span 1.25x), heater-inv@exp0 +0.85 (span 1.25x, carried by
one cloud seed); none of the last three passes the gate.

heater-inv and var-inv with the default scaling are not usable as evidence: their fleet runs collapse to
1.6-15 % harvest at 500 W on 25-50 Iout-OC and reverse-current trips, because the captured heater/inverter
current swings (taken at ~4 A) are scaled x4.6 at 18 A. A longer span gains there by tripping less, i.e. by
desensitising the Iout-OC 1.15x term; that is the hazard the plan's bounds exist for, not a gain.

Limiter and trips: no in-bound config of the fleet-like families regresses. The cv-hold Iout-over integral is
trajectory noise (fry fleet: 22-84 As across five seeds), so single-seed cv-hold deltas are judged against the
five-seed fleet envelope. Under 0.26 V spiky bus ripple (fry+bus-*) every config, the fleet config included,
fails CVHOLD (cell 3.53 V, 60-90 s over cv_eoc + 15 mV); no filter knob changes it.

Part of that came from the fixture, which turned the bus ripple into pack current (fixed in `188f4ef7`, see Sim
changes). The failure survives the fix:

- fry+bus-steady, cv-hold-pair, fleet config, ofs 0, on the Mac: before the fix, cell peak 3.536 V and 98 s over
  cv_eoc + 15 mV. After the fix, 3.524 V and 64 s, still FAIL (entry peak > cv_eoc + 15 mV).
- A probe build that also removes the ripple from the toy unit 2's Vout reading still peaks at 3.518 V and fails.
  The rest of the overshoot therefore comes from unit 1, the real firmware, reacting to the ripple.
- Head-to-head, 3 seeds on vup: fry+bus-steady/drift/lowc fail 0/3 with every config. Peaks are 3.519-3.525 V and
  25-60 s over cv_eoc + 15 mV. Plain fry passes 3/3 with every config at 3.508-3.511 V.

The CV-hold entry under bus ripple still needs its own look. It is a charger question, not a filter-knob one.

## Decision noise (the fingerprint)

sigma_dP0 and crossing rate at the fleet config, 500 W (flat 600 W), 3 seeds:

| family | fast sigma W | fast cross | slow sigma W | slow cross | span 1.5x: fast / slow sigma |
|---|---|---|---|---|---|
| fry | 0.43 | 2.6 % | 0.32 | 11.8 % | 0.29 / 0.31 |
| flat | 0.54 | 4.5 % | 0.26 | 10.9 % | 0.45 / 0.26 |
| fry+bus-steady | 0.49 | 3.8 % | 0.41 | 27.8 % | 0.32 / 0.40 |
| fry-inv | 5.1 | 77 % | 15.8 | 96 % | 4.0 / 15.7 |
| fry-inv@exp0 | 1.5 | 51 % | 4.7 | 88 % | 1.2 / 4.6 |
| pv8a-inv@exp0 | 1.4 | 44 % | 1.8 | 84 % | 1.0 / 1.7 |
| var-inv@exp0 | 9.4 | 55 % | 35.5 | 90 % | 7.7 / 35.0 |

- The span reaches the fast mode only. A slow-mode period averages 500 ms of samples, which already exceeds every
  in-bound EWM settling time, so 1.5x moves slow-mode sigma by 1-3 %. Slow-mode crossing on clean fry at 500 W is
  12 %, against the absolute 0.5 W threshold (sigma 0.32 W); the plan's candidate rule ("shortest span whose
  sigma_dP0 keeps the slow-mode crossing below 5 %") has no solution inside the bounds, on any profile.
- The inverter profiles have more decision noise in slow mode than in fast mode: their residual is dominated by
  content below 1 Hz (load steps, heater switching), which no in-scope knob filters.

## What the sim does not model

- Sensor noise is replayed residuals: the plant does not see the inverter's ripple or load steps (except the
  fry+bus-* families), so a real bus disturbance that also moves Vin at a fixed duty is absent.
- How Iout noise scales with the converter's current is a model choice: default exp 1 (residual x
  Iout/Iout_capture) or exp 0. Neither is right for inverter ripple on the shunt; the captures were taken at 4-5 A.
  exp 0 also puts the full ripple on the shunt with the converter off, so every exp-0 inverter run has 1-3
  `calib-fail` trips that a real board would not. The one gate pass depends on this choice.
- Seeds are offsets into looped captures 7-218 s long (china-inv 7 s, pv8a-inv 16 s): the seed spread is a phase
  spread of the same noise, not independent realisations.
- The plant steps once per ADC tick; noise rates are those of the scope captures (re-derived for the inverter
  profiles from the 100 Hz line); INA226 conversion behaviour is not modelled beyond LSB quantisation.
- Iout-OC, reverse-current and calibration-noise protections are the real code, but they react to replayed noise;
  trip counts in the inverter families are as much a noise-model artefact as a filter result.
- Results differ between Mac, pgx93 and vup; every comparison here is within one host.
- "Uncapped" for wx-cloud in the earlier review means no active Vout cap; the plant always has its output
  capacitor (470 uF). A reduced output capacitor was run once, fry+bus-lowc (47 uF), and changes nothing material:
  the plant cycle-averages the converter, so C_out only sets the bus-ripple corner (R_bat x C_out = 36 mOhm x 470 uF = 17 us, 1.7 us at 47 uF).
  An absent C_out and a spiky DC load as a current source are not modelled. The spiky bus ripple (shape 2) is the
  closest case: a Thevenin voltage disturbance on the bus.
  It ran at 37-233 Hz on 2026-12-11 (section "Off-frequency bus load").

## Plan items found wrong or not done

- "span 1x/2x/4x of conf" vs the plan's own bound: with filt_len 20 the 250 ms Iout bound allows at most about
  1.8x at 512 sps and 1.6x at 451 sps; 2x and 4x are out of bounds on fry and the inverter captures. Graded 1.25x
  and 1.5x instead.
- The candidate span rule targets slow-mode crossing, which the span cannot change (see "Decision noise").
- "notch vs both by tone presence": every capture carries a steady tone, and notch alone loses everywhere, so the
  tone does not select anything.
- The tracking-ratio script `/tmp/trk/track_sm.py` was to move into `etc/` in step 2; it is not in `/tmp/trk`
  (only `ab.sh`, `det.py`, `hourly.py`), so it was not moved.

## Files

- `doc/research/filter-auto-sim-2026-12-07/cases.py`, `plan_oat.py`, `plan_oat2.py`, `plan_cvseed.py`,
  `plan_dpn.py`, `plan_dpn2.py`, `plan_full.py`: the job sets.
- `analyze.py` (OAT gains, gate, regressions), `analyze_full.py` (full-grid ranking).
- `oat.jsonl.gz`, `dpn.jsonl.gz`, `full.jsonl.gz`: one row per run (case, config, host, parsed metrics).
- `plan_h2h.py`, `analyze_h2h.py`, `h2h.jsonl.gz`: the default head-to-head (rows carry the binary sha).
- `plan_h2h_inv2500.py`, `h2h_inv2500.jsonl.gz`: the head-to-head on the 2.5 kW inverter profiles.
- `plan_rev3.py`, `analyze_rev3.py`, `rev3.jsonl.gz`, `lsb_fit.py`: Review 3 (cap-compliant energy, trip causes,
  split config, Iout scope-unit fit).
- Re-run: `offload build-sim <tree> BIN`, then `FA_FAMS=… test/host-stub/filter-grid.py run <plan> BIN RESDIR
  --host H`, `filter-grid.py table RESDIR OUT.jsonl`, `analyze.py OUT.jsonl`.

## Own inverter at 2.5 kW (2026-12-08)

The default head-to-head again, on two new profiles from the fleet's own inverter: the 60 s adcscope captures
`fry/inverter2500w-midday-20261204T120627Z` and `flat/…` (same moment, ~2.5 kW AC load, battery discharging
50-75 A, PV 565 W on fry and 637 W on flat).

Profiles (`inverter_profiles.py`, commit `01f33b20`):

- Checked first: no clipping (each channel's extremes occur 1-9 times), no dropped samples (no phase step of the
  100 Hz line between 64-sample blocks, the smallest that one lost sample would cause is 0.43 rad on flat and
  1.2 rad on fry; largest isolated step 0.17-0.25 rad). The INA226 channels' line wanders +-0.3 % (fry) and
  +-0.7 % (flat), the ESP32 Vin channel +-0.03 %: the INA226's own clock drifts, the inverter does not. Kept in the
  profile.
- Rates from the 100 Hz line as for the other inverter profiles: fry Vin 461, Vout/Iout 512 sps; flat Vin 461,
  Vout/Iout 1468 sps (the scope labelled 1449). The script's line search (0.15-0.33 cycles/sample) missed flat's
  line at 0.068; entries with telemetry now search +-15 % around the line the scope's rate implies.
- Scaled to the InfluxDB `mppt` means over the capture (not the 60 V / 26.5 V convention): fry Ui 62.60 V,
  Uo 25.54 V, I 22.14 A; flat 53.73 V, 24.83 V, 25.65 A. flat's Uo reads 0.3-0.9 V low while converting, so its
  Vout scale is ~2 % high.
- Iout_capture (the SIM_NOISE_EXP reference) = the converter's output current from telemetry: fry 22.14 A,
  flat 25.65 A. The battery's 50-75 A discharge is not the converter's current and does not enter.
- The Iout scale comes from telemetry too (`noise_profile.py --iout`, A per scope unit). The scope sends the INA226
  current register / 3, whose LSB follows each board's shunt and range: 15.4 mA per scope unit on fry, 7.5 mA on
  flat here, against the 3.2 mA (`I_LSB`, 35 A range) the older profiles assume. That is the firmware change of
  2026-11-23 (`13023313`, CAL 2048: current LSB 2.5 uV / R, x 3 for the scope = 15.0 mA at 0.5 mOhm, 7.5 mA at
  1 mOhm), not an error in the older profiles: captures before it ran the 35 A range. Corrected in Review 3; an
  earlier version of this paragraph said the fry profiles were built ~4.8x too small, which was wrong.

| profile | Vin rms | Vout rms | Iout rms | Iout rms / Iout_capture | 100 Hz share (Vin / Vout / Iout) |
|---|---|---|---|---|---|
| fry-inv2500 | 482 mV | 150 mV | 0.91 A | 4.1 % | 100 / 99 / 100 % |
| flat-inv2500 | 303 mV | 153 mV | 0.30 A | 1.2 % | 100 / 52 / 95 % |
| fry-inv (June, 2 kW) | 315 mV | 147 mV | 1.21 A (`I_LSB` units) | 22 % | 99 / 100 / 99 % |
| fry (fleet) | 46 mV | 18 mV | 0.10 A (`I_LSB` units) | 3.8 % | 87 / 86 / 94 % |

Residuals after the 0.3 Hz high-pass; share = power within +-1 Hz of the line over the power above 3 Hz. flat's
Vout has 23 % of its variance at 0.3-5 Hz. The tone is a pure 2x-line sine; no harmonic carries more than 1 %.

Setup: plan `plan_h2h_inv2500.py`, the same 4 configs (depth -15, Q 20, filt_len 20), 7 energy and limiter
conditions plus cv-hold-pair and cv-hold-ripple, 3 seeds (ofs 0 / 3.1 / 6.7), exp 1 and exp 0. fry-inv2500 on
wx-sun-fry at 512 sps, flat-inv2500 on wx-sun-flat at its 1468 sps. fry-inv and fry-inv@exp0 ran again as the
control. 648 runs, all on vup (pgx93 dropped ssh connections), sim at `65850230` (binary sha256 `23f49aa8225e…` in every
row), tag `fugu-filterauto-inv2500`. Data: `h2h_inv2500.jsonl.gz`, analysis `analyze_h2h.py`.

Mean paired gain over notch+d0 across the 7 energy conditions (wins / losses beyond 2 sd as above):

| family | both+d8 - notch+d0, pp | wins | losses | both+d0 | notch+d8 |
|---|---|---|---|---|---|
| fry-inv2500 | +0.08 | 3/7 | 1/7 | +0.08 | +0.01 |
| fry-inv2500@exp0 | +0.23 | 3/7 | 0/7 | +0.22 | +0.15 |
| flat-inv2500 | +1.85 | 3/7 | 0/7 | +1.85 | +0.00 |
| flat-inv2500@exp0 | +1.83 | 1/7 | 0/7 | +1.84 | -0.01 |
| fry-inv (control) | +5.28 | 4/7 | 0/7 | +4.83 | +4.90 |
| fry-inv@exp0 (control) | +0.74 | 0/7 | 1/7 | -0.88 | +0.98 |

The controls match the 2026-12-08 head-to-head (+4.51 and +0.74 on pgx93 at `188f4ef7`).

Per condition, both+d8 minus notch+d0 (2-sd margin in brackets):

- **fry-inv2500:** wx-cloud-cv +0.56 (+0.42), ovl-ctl +0.05, ovl-sun +0.09 (wins); sun 70/250/500 W -0.02 to +0.02;
  wx-cloud -0.15 (-0.25), the one loss, 0.15 pp. With exp 0, sun 70 W +1.17 (+0.49) and cloud-cv +0.54.
- **flat-inv2500:** wx-cloud-cv +12.8 (+11.6) with both scalings; everything else -0.10 to +0.08. The gain is the
  comb again: both+d0 gives the same, notch+d8 0.
- **Seed spread:** small. notch+d0 sd is 0.00-0.06 pp on fry-inv2500 and flat-inv2500 except flat cloud-cv (0.58)
  and fry exp-0 sun 70 W (0.32). fry-inv's is 0.2-15 pp (sun 500 W: 77.9 % +- 15.1).

Trips, limiters, CV hold:

- No trip in any exp-1 wx run (sun, cloud, cloud-cv, overload) of either new profile, either config. Corrected in
  Review 3, which reran the cv-hold runs with the causes logged: every cv-hold-ripple run trips once on both
  profiles (all configs, all seeds, both scalings), and flat-inv2500 cv-hold-pair trips once in 2 of 12 exp-1 runs
  (seed 6.7, notch+d0 and both+d0); each of these is `sweep-no-mpp`, the backoff after a sweep that finds no MPP
  (the boot sweep with the pack at the cap), not a protection trip. The exp-0 runs on fry-inv2500 add 1-2
  `calib-fail` per run with every config (the calibration-noise trips with the converter off, see the limits below).
- No Iout-OC trip anywhere on the new profiles. wx-ovl-ctl and wx-ovl-sun pass 3/3 with both configs; med3 peaks
  1.03-1.10 x Iout_max for both+d8 against 1.04-1.08 for notch+d0. In June's fry-inv control, both configs trip
  in ovl-sun (OVL 1/3 both+d8, 0/3 notch+d0) at 1.15-1.23 x.
- Iout over the limit: both+d8 doubles the integral at the limiter (fry-inv2500 ovl-sun 4.6 -> 10.0 As, ovl-ctl
  4.0 -> 8.3; flat-inv2500 2.3 -> 8.6 and 1.9 -> 7.3 As) at 0.1-0.2 s above the deadband: the plant held at the
  limit, as on the fleet profiles, where notch+d0 holds it below (Review 3). The ovl-sun max on fry-inv2500 is 3.15 A against 1.77 A.
- Vout over the cap, flat-inv2500 wx-cloud-cv: both+d8 8.2 s above cap + 20 mV, max 103 mV, against 0.7 s and
  37 mV. That is the same pattern as flat in the earlier head-to-head and goes with the +12.8 pp.
- CV hold: every config passes 3/3 on both new profiles, except notch+d0 on fry-inv2500 cv-hold-ripple (2/3; the
  failing seed is ofs 3.1). Cell peaks 3.506-3.514 V; none over cv_eoc + 15 mV for any time.

Against fry-inv (June, 2 kW):

- The December ripple is about the same in volts (Vout 150 against 147 mV), but its Iout residual relative to the
  converter's current is 4.1 % against 22 %. With exp 1 the June profile puts ~5x more Iout noise on the loop at
  the same current. That makes June's large gains (+5.3 pp, sun 500 W +20 pp at 15 pp seed sd) and its ovl-sun
  trips a much harsher case than the current installation.
- On the December profiles both+d8 is neutral on fry (+0.08 pp) and wins only where a CV cap is active, as on the
  fleet profiles.

Conclusion for this installation: both+d8 as the default holds. It is never materially worse (worst condition
-0.15 pp), gains in CV-capped cloud (+0.56 on fry, +12.8 on flat), and passes every OVL and CV-hold check; its only
trips are the `sweep-no-mpp` backoffs every config has in cv-hold. The
Iout-OC trip caveat (pv8a-inv in overload) does not appear: no Iout-OC trip on either new profile with either config or
scaling. What remains is the doubled Iout-over-limit integral at the limiter (the plant held at the limit rather
than below it) and the higher Vout over the cap on flat in cloud-cv; Review 3 shows the CV gain survives a
cap-compliant energy figure.

## Review 3 (2026-12-09)

A third review raised four points. Each was checked against the code and data, the sim was extended where needed,
and the limiter scenarios were rerun.

Run: plan `plan_rev3.py`, analysis `analyze_rev3.py`, data `rev3.jsonl.gz`. 1065 runs on vup (0 crashed), one
binary (sha256 `a4f8ec0cbce4…`, sim and firmware at `c0e86755` of this branch), tag `fugu-filterauto-review3`:

- wx-cloud-cv, wx-ovl-ctl and wx-ovl-sun, 3 seeds (ofs 0 / 3.1 / 6.7), 21 families: fry, fry-wander, flat,
  flat-wander, fry+bus-steady/-drift/-lowc, the 5 inverter profiles and fry-inv2500/flat-inv2500, each inverter
  profile also with exp 0 (945 runs).
- cv-hold-pair and cv-hold-ripple on fry-inv2500 and flat-inv2500, both scalings, 3 seeds (120 runs).
- 5 configs: the head-to-head's four plus "split" (below).

All aggregates are the mean over the 3 seeds; gains are paired by seed against notch+d0.

### Energy metric and the Vout cap

Confirmed as a metric flaw, refuted as the source of the gains.

- The flaw: `hc_whole` = PV energy / cap-limited energy, where the denominator per 20 ms chunk is
  min(GMPP, Vcap (Vcap - vbat) / rbat). The numerator is all PV power, also while the plant delivers more than the
  battery takes at the cap. Reproduced: flat-inv2500 cloud-cv, both+d8 +12.79 pp, Vout above cap + 20 mV
  0.46 -> 5.47 s, integral 0.020 -> 0.316 Vs.
- New figure on the `== ENERGY` line (existing fields unchanged): cap-compliant harvest. Each chunk's PV power is
  scaled by min(1, I_ok / I_mean), with I_mean the chunk's mean plant output current and
  I_ok = min((Vcap - vbat) / rbat, Iout limit). Output current above what the battery takes at the cap, or above
  the CC limit, earns nothing. Same denominator, so it reads as % of cap-limited like `hc_whole`.
- Why current: the sim battery is an EMF behind rbat, so a mean Vout cap is a battery-current cap, and the
  current ratio maps the excess back to PV power at the chunk's own efficiency. It is a mean-value criterion:
  plant Vout ripple above the cap within a chunk is not charged (upper bound below).

| family | scenario | both+d8, pp published / cap-compliant | split, cap-compliant |
|---|---|---|---|
| flat | wx-cloud-cv | +9.54 / +9.48 | +0.08 |
| flat-wander | wx-cloud-cv | +9.51 / +9.45 | +0.05 |
| flat-inv2500 | wx-cloud-cv | +12.79 / +12.73 | -0.04 |
| flat-inv2500@exp0 | wx-cloud-cv | +12.88 / +12.81 | -0.10 |
| fry | wx-cloud-cv | +0.27 / +0.25 | +0.16 |
| fry-inv2500 | wx-cloud-cv | +0.56 / +0.55 | +0.09 |
| fry+bus-steady | wx-cloud-cv | -0.46 / +0.03 | +0.28 |
| fry+bus-lowc | wx-cloud-cv | -0.47 / +0.02 | +0.21 |
| fry+bus-drift | wx-cloud-cv | +0.47 / +0.64 | +0.63 |
| flat | wx-ovl-sun | +0.13 / +0.09 | -0.00 |
| fry-inv2500 | wx-ovl-sun | +0.09 / +0.06 | -0.01 |
| china-inv | wx-cloud-cv | +17.72 / +17.70 | -3.06 |
| pv8a-inv | wx-cloud-cv | +57.46 / +57.46 | +14.19 |

- The gains survive. In 60 of the 63 conditions the cap-compliant gain of both+d8 is within 0.07 pp of the
  published one. The exceptions are fry+bus-steady/-lowc/-drift cloud-cv: the published small loss of both+d8
  (-0.46/-0.47) was notch+d0 being credited for current above the cap; cap-compliant it is +0.02 to +0.64.
- Summed over the 21 families: cloud-cv +265.7 -> +266.6, ovl-ctl +4.6 -> +4.5, ovl-sun -0.9 -> -1.2 pp.
- Upper bound for a peak criterion: if every chunk with the plant's per-cycle Vout peak above cap + 20 mV earned
  nothing, flat-inv2500 both+d8 would lose at most 5.47 s of 900 s at no more than the cap-limited power, about
  0.6 pp of its +12.8 pp.
- So both+d8 did not gain by charging above the cap; notch+d0 held the plant below it (split config below).

Limiter envelope from t = 0, mean over the seeds (Vout: s above cap + 20 mV / Vs above cap; Iout: s above
limit + 0.1 A + 2 % / As above limit):

| family | scenario | notch+d0 | both+d8 | split |
|---|---|---|---|---|
| flat | wx-cloud-cv | V 0.24 / 0.016 | V 5.99 / 0.322 | V 0.23 / 0.018 |
| flat-inv2500 | wx-cloud-cv | V 0.46 / 0.020 | V 5.47 / 0.316 | V 0.24 / 0.011 |
| fry | wx-cloud-cv | V 5.73 / 0.470 | V 6.34 / 0.552 | V 5.82 / 0.474 |
| fry-inv2500 | wx-cloud-cv | V 5.55 / 0.406 | V 5.93 / 0.470 | V 5.59 / 0.399 |
| flat | wx-ovl-sun | I 0.18 / 0.71 | I 0.15 / 8.44 | I 0.16 / 0.67 |
| flat-inv2500 | wx-ovl-sun | I 0.15 / 1.85 | I 0.11 / 8.61 | I 0.18 / 1.95 |
| fry | wx-ovl-sun | I 0.19 / 5.95 | I 0.17 / 8.52 | I 0.18 / 5.81 |
| fry-inv2500 | wx-ovl-sun | I 0.15 / 4.26 | I 0.18 / 10.00 | I 0.20 / 4.40 |
| fry+bus-steady | wx-ovl-sun | I 5.87 / 93.0 | I 13.08 / 152.5 | I 5.79 / 93.2 |
| fry+bus-drift | wx-ovl-sun | I 20.52 / 107.4 | I 13.15 / 153.2 | I 19.79 / 107.2 |

The fry+bus-* cloud-cv runs show ~410 s "above the cap" with every config: the plant Vout carries the 0.26 V bus
ripple and the per-cycle peak criterion counts it. The full tables (all 5 configs, OVL verdicts, med3 peaks) come
from `analyze_rev3.py rev3.jsonl.gz`.

### Trips in the 2.5 kW runs

Confirmed. "No trip in any exp-1 run" was false; the sentence is corrected above. The sim now appends the trip
causes to `== ENERGY` and `== CVFILT`.

- cv-hold-ripple trips once in every run: both profiles, all 5 configs, all seeds, both scalings.
- flat-inv2500 cv-hold-pair trips once at seed 6.7 with notch+d0 and both+d0 (exp 1), and at seed 0 with every
  config (exp 0).
- All of these are `sweep-no-mpp`, the backoff after a sweep without an MPP with the pack at the cap. The
  fry-inv2500 exp-0 runs add `calib-fail` (x2 in cv-hold, x1-2 in every wx run), the same for every config.
- No `Iout-OC`, `Vout-OV` or reverse-current trip in any 2.5 kW run. CVHOLD passes 3/3 everywhere except notch+d0
  on fry-inv2500 cv-hold-ripple (2/3), as before.

### Iout scale of the older profiles

Refuted for the fleet-like profiles; the study's own claim about them was wrong.

- `lsb_fit.py` fits telemetry I against the scope's iout in 1 s bins for the captures that carry
  `telemetry.json` (the 2026-11-18 dusk captures):

| capture | slope, mA/unit | r | offset, A |
|---|---|---|---|
| fry 16:29 (0.45 A) | -3.22 | -0.994 | +0.541 |
| fry 16:41 (0.14 A) | -4.19 | -0.88 | +0.658 |
| flat 16:39 (0.28 A) | +3.20 | +0.987 | -0.004 |

- `I_LSB` = 3.20 mA. fry's negative slope is the reversed branch (0.54 A zero offset, see the 11-18 study); the
  0.14 A capture is dominated by plant motion.
- The 15.2 mA "from the dusk capture" in the 2.5 kW section was the ratio of the means, 0.447 A / 29.3 units, which
  the 0.54 A offset dominates at 0.45 A. The slope is the scale.
- The LSB changed on 2026-11-23 (`13023313`): the 35 A range became CAL 2048, current LSB 2.5 uV / R. With the
  scope's /3 that is 15.0 mA/unit at 0.5 mOhm (fry) and 7.5 mA at 1 mOhm (flat). The 2.5 kW captures (12-04) gave
  15.37 and 7.49 mA from the means. flat matches; fry's +2.4 % is the same zero offset at 22 A
  ((22.14 + 0.54) / 22.14 = 1.024).
- So the 2.5 kW profiles are scaled consistently: Iref is the telemetry current, the residual uses the measured
  A/unit (fry's ~2.4 % large).
- fry, fry-wander, fry3-wander, flat, flat-wander (2026-11-15) and the dusk profiles (11-18) predate the change and
  ran the 35 A range, so `I_LSB` is their scale. The 11-15 captures are not on disk: this rests on the 11-18 fits
  and the firmware history (`ina22x_range`, default 35, from 2024-12 to 2026-11-23). Not rebuilt; no exp-0 rows
  change.
- fry-inv (June) and the csv inverter captures (var-, china-, pv8a-, heater-inv) have no telemetry and, except
  fry-inv, no recorded board. Their absolute A scale cannot be determined. At exp 1 it cancels (Iref from the same
  LSB); their exp-0 rows keep an unverified absolute Iout scale.

### Limiter Iout regression and the split config

The comb DC-offset explanation is removed: the comb has DC gain 1 and a delay of half a ripple period
(`src/math/ripple_comb.h`, 5 ms at 100 Hz).

Split config (`SIM_RIPPLE_SPLIT=1`, sim-only switch; experiment, not for landing):

- `src/adc/sampling.h`: a `PreCombTap` per V/I sensor that has a comb, with its own median-of-5, despike scale and
  EWM, fed with the notch output before the comb.
- `Sensor::limMed3()`/`limEwm()` return the tap when it exists, else the normal med3/EWM. They are read by
  VoutCTRL, IinCTRL, IoutCTRL, the Iout-OC med3/EWM terms and the sim's OVL maxima. MPPT, power and everything
  else keep the comb output.
- RT cost without the switch: one null-pointer test per sample and per limiter read. With it: a second median-5,
  despike test and 2-pass EWM per V/I sample.

Result: the split recovers neither part.

- Its energy equals notch+d0's: flat cloud-cv +0.08 against +9.54 pp for both+d8, flat-inv2500 -0.04 against
  +12.79. The inverter cloud-cv gains are mostly gone (china-inv -3.06, var-inv -2.12, heater-inv -10.70; pv8a-inv
  +14.19 of +57.46).
- Its limiter envelope also equals notch+d0's (table above): the overload Iout-over integral is back at
  0.7-4.4 As, Vout over the cap at 0.2-0.3 s on flat.
- So the CV energy gain and the doubled Iout-over integral are one effect. With the comb in front of the
  limiters they hold the plant at the limit; with notch only, below it. The time above the deadband stays
  0.1-0.2 s in both, so neither is an overshoot.
- Not separated: whether the notch-only reading sits high (residual ripple through the median, and the
  limiters' min-selection acting on its peaks) or the comb's 5 ms delay lets the plant sit higher. The sim does
  not log the reading's mean error.
- Where the split helps: pv8a-inv (exp 1) overload trips drop from 14-17 per run (both+d8) to 6-9 (notch+d0:
  0.3-4), and ovl-sun passes 2/3 like notch+d0 (both+d8 0/3). heater-inv cloud-cv trips 1 against 32, but at
  -10.7 pp.

Caveat: the sim adds the measured ripple to the readings only; the plant Vout is ripple-free except in the bus
cases. On a real installation the inverter's 100 Hz ripple is partly real bus voltage. A limiter that regulates
the mean (comb) then lets the battery terminal peak above the cap by the ripple amplitude; the notch-only
limiter, acting on peaks, does not. Whether the cap applies to the mean or the peak decides whether this gain is
real on hardware.

## Off-frequency bus load and the raw Iout-OC trip (2026-12-11)

Two open points of the default question: a spiky load at a frequency the 100 Hz notch and comb are not tuned to,
and the pv8a-inv overload trips. Binary from origin/main a5e3306c plus a sim log line for the Iout-OC readings;
432 runs on pgx93, 0 crashed. Plan `plan_offfreq.py`, data `offfreq.jsonl.gz`, table `analyze_offfreq.py`.

### Off-frequency spiky bus load

Setup: the fry (512 sps) and flat (1469 sps) profiles plus 0.26 V spiky bus ripple (shape 2, a real plant bus
disturbance) at 37, 50, 100, 120, 150 and 233 Hz; wx-sun (250 / 300 W), wx-cloud, wx-cloud-cv, wx-ovl-sun; 3 seeds;
notch+d0 against both+d0 and both+d8. 120 Hz sits inside the adaptive notch band, 37/50/150/233 Hz outside it. 1 kHz
was dropped: the plant advances the ripple phase per PWM cycle, but the readings are point samples without the
INA226/ADC conversion averaging that would attenuate it, so the result would mostly show the sim's aliasing.

Cap-compliant gain of both+d8 over notch+d0, pp, mean of 3 seeds:

| profile | scenario | 37 Hz | 50 Hz | 100 Hz | 120 Hz | 150 Hz | 233 Hz |
|---|---|---|---|---|---|---|---|
| fry | wx-sun | -0.04 | +0.11 | +0.06 | -0.04 | -0.01 | -0.02 |
| fry | wx-cloud | -0.11 | -0.21 | -0.02 | +0.01 | +0.26 | +0.21 |
| fry | wx-cloud-cv | +3.23 | +10.15 | -0.03 | +5.46 | +2.56 | +1.69 |
| fry | wx-ovl-sun | +0.23 | +0.41 | +0.39 | +0.66 | +1.23 | +1.95 |
| flat | wx-sun | -0.01 | -0.03 | -0.02 | +0.01 | -0.06 | -0.03 |
| flat | wx-cloud | +0.10 | +0.15 | +0.11 | +0.11 | +0.23 | +0.17 |
| flat | wx-cloud-cv | +16.06 | +12.62 | +10.55 | +11.74 | +11.74 | +16.02 |
| flat | wx-ovl-sun | +0.62 | +0.82 | +0.77 | +0.67 | +1.33 | +0.92 |

- No condition-mean loss beyond -0.21 pp (fry 50 Hz wx-cloud, worst seed -0.28). both+d0 is within 0.12 pp of
  both+d8.
- 0 trips in all 432 runs; every wx-ovl-sun verdict passes (108/108; the verdict means no Iout-OC trip in the
  episode, not an envelope check).
- The comb also helps off 100 Hz. It is not fixed there: its length is fs / notch frequency, and the adaptive
  tracker (80-140 Hz) locks onto an in-band harmonic of an out-of-band fundamental (one flat 37 Hz run: notch
  100 -> 110.7 Hz, the 3rd harmonic). The comb then rejects that harmonic family and smooths the rest as a ~9 ms
  moving average. The grid does not keep the tuning history, so this is shown for that run only.
- The CV gains are the mean-vs-peak effect of Review 3 again, now with real bus ripple: under both+d8 the plant
  Vout peaks reach 215-314 mV over the cap (about the ripple amplitude), and 370-420 s of 900 are in 20 ms chunks
  whose per-cycle maximum is above cap + 20 mV (an upper bound of the time actually above it). Notch+d0 keeps the
  peaks lower where the ripple is off-tune (flat 37 Hz: 9 s, 50 Hz: 64 s) and loses 13-16 pp. Consistent with the
  limiter holding the mean at the cap, but not shown: the sim does not log the reading's mean error, so mean bias
  of the notch-only reading and the comb's delay are not separated (as in Review 3).
- Overload: the plant Iout-over integral (chunk means, see below) rises with the comb, at most 4.6 As
  (notch+d0) against 19.5 As (both+d8) in 600 s, i.e. about 0.03 A mean over a 35 A limit; time above the
  deadband 0-0.3 s, largest chunk-mean excursion 3.3 / 3.0 A (transients) for the two configs.

Sim metric fix (review finding): the Iout-over statistic read the plant's last PWM-cycle average at each 20 ms
chunk end, although its comment said chunk mean. With 100 Hz bus ripple a 20 ms chunk is two ripple periods, so
that sample sits at a fixed ripple phase and is biased. It now uses the chunk mean output current (the charge
integral the cap-compliant harvest already uses). The rerun of all 432 runs leaves every energy figure
unchanged; the first run's overload integrals (up to 160 As) were about 10x too high. Review 3's Iout-over
figures used the old sample: in the replay families the plant has no ripple, so the bias is small there; the
fry+bus-* rows carry it. The Vout statistic is unchanged (per-cycle maximum over the chunk, an upper bound).

Review 3's fry+bus-* rows rerun with the chunk mean (2026-12-13, main 4a5ce59c, 3 seeds, pgx93;
`plan_rev3bus.py`, `rev3bus.jsonl.gz`). Plant Iout over the limit in wx-ovl-sun, time above the deadband / integral
over 600 s at the 35 A limit, seed mean:

| family | notch+d0 (old) | notch+d0 | both+d8 (old) | both+d8 |
|---|---|---|---|---|
| fry+bus-steady | 5.87 s / 93.0 As | 0.14 s / 4.5 As | 13.08 s / 152.5 As | 0.20 s / 12.2 As |
| fry+bus-drift | 20.52 s / 107.4 As | 0.25 s / 14.0 As | 13.15 s / 153.2 As | 0.15 s / 12.3 As |
| fry+bus-lowc | - | 0.19 s / 4.6 As | - | 0.20 s / 12.1 As |

- The ordering holds on steady and lowc: the comb roughly triples the integral, about 0.02 A mean above the limit.
  On drift notch+d0 is no better (the adaptive notch tracks the drifting ripple less well).
- wx-ovl-ctl: 3.6-11.9 As, 0 s above the deadband, largest chunk-mean excursion 0.67 A.
- No trip in any of the 108 runs (wx-cloud-cv, wx-ovl-ctl, wx-ovl-sun; despike 0/8 x notch/both).

### pv8a-inv overload trips

The sim now prints the Iout-OC reading. pv8a-inv wx-ovl-sun, seed 0, both+d8: all 17 trips are the raw-sample term
(`last > 1.5 x Iout_max`, `src/control/mppt.cpp:1692`): Iout 52.5-58.0 A while med3 is 28.7-37.0 A and the EWM
29.9-35.2 A. med3 and EWM never reach their 1.25x / 1.15x terms. The plant Iout never exceeds the limit by more than
0.064 A (chunk-end sample, before the metric fix above).

- The filters do not touch `last`. The comb only lets the converter reach the 35 A limit, where the replayed
  spikes (about +20 A) cross 1.5x; notch+d0's noisy limiter holds it lower (EWM max 0.96 x), so the same spikes
  stay under 52.5 A.
- The spike size depends on the noise model: exp 1 scales the residual by Iout / Iref, Iref 4.43 A for this
  profile, so about 7.9x at 35 A. At exp 0 the same profile does not trip, and neither do the 2.5 kW own-inverter
  profiles (Iref 22 A) at either scaling. Which scaling matches a real installation is not known (the capture's
  absolute current scale is unknown, section "Iout scale of the older profiles").
- For an identical sampled current the 1.5x term is filter-independent, but the filter sets the operating point
  and so the exposure: at the limit, single-sample peaks above +50 % trip; below it they may not. The sim shows
  this interaction; whether real high-current raw samples have such peaks needs hardware data (a scope capture
  of Iout at high current on an installation with a large inverter).

### Default

With limits regulated on the mean, `ripple_filter=both`, despike 0 wins or ties on every off-frequency
condition (worst -0.21 pp) and on the fleet-like profiles; despike 8 adds nothing measurable here. It is not
better everywhere: pv8a-inv exp-1 overload keeps its regression (notch+d0 45.4 % with 0 trips against 12.3 % with
17-19 trips), through the raw-sample term above. Open before changing the default: high-current raw Iout samples
on hardware with a large inverter; the sim's stiff battery inflates the CV gain.

## Default changed to both (2026-12-11)

Fab chose mean-regulated limits; `ripple_filter` now defaults to `both` (despike stays 0). Full mppt-sim scenario
suite, old against new default on pgx93 (220 scenarios; network timeouts rerun): one verdict changed,
wx-sweep-learn-off (return-pass probe order `ppLs` -> `pLps`; with sweep_verify=0 it learns before the second probe,
expectation updated). Harvest changes over the 42 scenarios with an energy line: wx-cloud-cv-ripple +2.2,
wx-calfail +1.6 pp; wx-dawn -2.9, wx-sweep-learn(-off) -1.1 pp, the rest within -0.3..+0.35.

The low-light losses were checked with replayed noise (fry, fry-wander, flat; 4 seeds each, notch against both):

| scenario | both - notch, pp, mean: flat / fry / fry-wander | worst run |
|---|---|---|
| wx-sweep-learn | -0.37 / -1.04 / -0.70 | -2.25 |
| wx-sweep-learn-off | -0.38 / +0.06 / -0.15 | -1.26 |
| wx-dawn | -0.76 / -0.09 / -0.29 | -3.13 |
| wx-low | +0.32 / -0.08 / +0.38 | -1.42 |

Mechanism (wx-sweep-learn-off, clean): at 4 % light the boot sweep lands on the lower of two peaks 5 % apart
(75 V, 19.2 W against 56.9 V, 20.3 W) and stays there through the light rise until the 60 s sweep; at dawn one more
sweep-no-mpp backoff (off 928 s against 628 s). A small, systematic low-light cost, against the CV and off-tune gains.

## Raw Iout peaks in the inverter captures (2026-12-11)

Open item of the default change: do real single Iout samples reach 1.5x their mean at high current? Raw scope
samples of each capture's Iout channel, as a ratio to the capture mean (adcscope data, read-only):

| capture | converter Iout | max / mean | p99.9 | samples > 1.25x | > 1.5x |
|---|---|---|---|---|---|
| fry-inv2500 (own 2.5 kW inverter) | 22.1 A (telemetry) | 1.097 | 1.069 | 0 | 0 |
| flat-inv2500 (same time) | 25.7 A (telemetry) | 1.038 | 1.036 | 0 | 0 |
| fry-inv (2026-06-06, 2 kW) | low, min 0 | 2.12 | 2.09 | 39.7 % | 23.7 % |
| pv8a-inv | 4.4 A (Iref) | 1.96 | 1.81 | 23.4 % | 7.0 % |
| china-inv | 4-5 A | 1.51 | 1.49 | 11.8 % | 0.05 % |
| var-inv / heater-inv | low, min 0 | 3.0 / 3.3 | 2.99 / 3.31 | 19 / 27 % | 15 / 26 % |

- At 22-26 A the own inverter's ripple peaks at +2.1 A (fry) and +1.0 A (flat) above the mean: far from the
  +50 % of the raw Iout-OC term, also at a 35 A limit.
- The large ratios come from captures at a few amperes: the shunt ripple does not grow in proportion to the
  converter's current. exp 1 assumes it does and multiplies pv8a-inv's spikes about 8x at 35 A; exp 0 (fixed
  amplitude) is the closer model at high current. The pv8a-inv overload trips are therefore not expected on an
  installation like the own one; an inverter with much larger absolute shunt ripple stays untested.

## Low-light sweep cost: mechanism, no fix landed (2026-12-11)

Debug run of wx-sweep-learn-off (clean, both): the boot sweep records 21.1 W at 73.7 V, where the plant gives about
19.2 W (true MPP 20.3 W at 58.6 V). On the capacitor-dominated stretch near the upper peak the cap-discharge rule
of `sweepPaceUpdate()` (`src/control/mppt.h`) slows the ramp to pace 0.03; at that speed the discharge term looks
small, so the next pace window jumps straight to 4.0. `_paceCap` is refreshed once per window, so for a window the
fast ramp's discharge reads as power: a phantom maximum. The comb's extra delay makes the slow/fast swing larger.

Two fixes, each against the current main on pgx93 (220-scenario suite; 6 low-light scenarios x fry, fry-wander,
flat x 4 seeds x notch/both with replayed noise):

| fix | suite verdicts | clean wx-sweep-learn(-off) | noisy, both: dawn / sweep-learn / learn-off / low | dawn no-MPP backoffs (12 runs, both) |
|---|---|---|---|---|
| pace may at most double per window | unchanged | +1.1 / +1.1 pp | -0.54 / +0.08 / +0.08 / -0.08 pp | 58 -> 60 |
| scale `_paceCap` by the pace jump | unchanged | 0 / 0 | 0.00 / -0.30 / +0.07 / +0.02 pp | 58 -> 58 |

The first removes the phantom but slows sweeps, which costs more at dawn than it saves; the second over-corrects
for one window and the phantom appears in the next (power reading still lagging the Vin-based estimate). Neither
is a net gain for the default, so neither landed; the low-light cost stays a documented trade-off of `both`.


## CV-hold entry under spiky bus ripple: mechanism, no fix landed (2026-12-13)

The fry+bus-* cv-hold runs fail the entry-peak check with every filter config (3.519-3.525 V, above). The cause is
in the charger, not the filter. cv-hold-pair, fry noise, 512 Hz, bus 0.26 V / 100 Hz / shape 2, main 4a5ce59c:

| | no bus | bus |
|---|---|---|
| approach cut | 78 s, 3.486 V @ 37.3 A | 78 s, 3.483 V @ 38.9 A |
| pack current 140-160 s | 17.5 -> 15.3 A | 19.3 -> 20.9 A |
| hold entry | 210 s, 3.501 V @ 11.7 A | 162 s, 3.507 V @ 18.3 A |
| entry peak | 3.506 V | 3.524 V (52 s over cv_eoc + 15 mV) |

- After the approach cut, `_cvHoldStep()` aims AHEAD_S (36 s) ahead once the cell rises faster than RISE_VS
  (0.25 mV/s) on two frame pairs, and takes the lower of the two rates.
- Without bus ripple the rate reads 0.50-0.71 mV/s on every pair, so the target drops below ibat from 126 s on and
  the current tapers.
- With bus ripple the cell and ibat frames jitter by several mV and about 2 A. The pair rates alternate (0.55 /
  1.13 / 0.24 / 1.36 mV/s), the lower one sits under RISE_VS at 138 s, the look-ahead stays off and the target
  rises with ibat until the cell is past cv_eoc.
- The sim BMS takes both values from one 2 ms tick, so the frames carry aliased 100 Hz ripple current. How much a
  real BMS averages is not measured; the field cell-frame jitter under inverter load would settle whether this
  failure is a sim artefact.

Two candidates (`cv_rise_span.patch` is B), 33 charger scenarios without bus (all pass for both, peaks equal or
lower, pair-phase0 3.514 -> 3.506 V) and 7 with bus:

| bus scenario | main | A: mean of both pairs | B: A before the hold, lower pair in it |
|---|---|---|---|
| cv-hold-pair | FAIL 3.524 V | PASS 3.514 V | FAIL 3.516 V |
| cv-hold-load | FAIL 3.524 V | PASS 3.514 V | FAIL 3.516 V |
| cv-hold-ripple | FAIL 3.519 V | FAIL: 583 s below cv_eoc - 5 mV in the hold | FAIL: 42 s below |
| cv-hold-pair-lag | FAIL 3.521 V, 18 s | FAIL 3.521 V, 37 s | FAIL 3.521 V, 37 s |
| cv-hold-recloud | FAIL ceiling | FAIL ceiling | FAIL ceiling |
| cv-hold-day | PASS | PASS | PASS |

Neither lands: each moves single-seed peaks by a few mV around the 15 mV limit, and A's mean also fires on noise
inside the hold.

### Field frame jitter

batmon (`bat_caravan`, 8 cells), 168 ten-minute windows from 2026-11-23 to 12-11 with the highest cell above
3.44 V and a mean current above 3 A. A window counts as loaded when the current dips below -2 A (inverter load).
The metric is the second difference of the highest cell on a 12 s frame grid, the ibat frame the latest current
before it, as the charger pairs them; the pair-rate noise is this divided by 12 s.

| | windows | raw (std) | less 1.5 mOhm x ibat | sim |
|---|---|---|---|---|
| quiet | 106 | 2.0 mV | 1.4 mV (p90 2.8) | 1.2 mV, no bus |
| loaded | 62 | 8.3 mV | 2.9 mV (p90 7.2) | 4.1 mV, spiky bus |

- 1.5 mOhm (R_OHM) removes the most jitter of 1.5/3/5 mOhm, so the charger's ohmic term matches the pack.
- What is left under load is about twice the quiet level and close to the sim's spiky-bus case. The sim's frame
  noise is not an artefact of its tick sampling.
- Field entries do not show the failure. Days with a loaded window in the approach band (3.465-3.500 V) since
  the ibat-step cap (12-01): 12-05, 12-07 and 12-08, peaks 3.507, 3.508 and 3.510 V (10-minute maxima). 11-25,
  before it, peaked at 3.521 V.
- The field load is intermittent (loaded windows between quiet ones); the sim's ripple runs through the whole
  approach. The sim case is a worst case, not one the fleet has met.

No charger change for now. If a field entry above cv_eoc + 15 mV shows up with load in the approach, B is the
starting point; any change waits for the restored-latch field test (~12-17) and needs a review and a field check.
