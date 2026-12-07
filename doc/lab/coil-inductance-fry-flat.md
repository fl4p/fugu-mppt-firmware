*this document is an LLM generated placeholder*

# Coil inductance: fry vs flat

Internal lab notes, not published. Extracted verbatim from the pre-scrub `doc/Coil Inductance Measurement.md` lines 268–362 (commit 695feee), except that the "Open questions" heading is demoted one level; the generic part is `website/docs/lab/coil-inductance.md`.

## 7. Case study: `fry` vs `flat` (two different coils)

The two field boards do **not** share a coil — assuming they did is what made the 1.57× gap look
like a sensor fault. Their hand-wound inductors:

| board  | core                  | turns | `Al`        | nominal `Al·N²`         | measured (median) |
|--------|-----------------------|-------|-------------|-------------------------|-------------------|
| `flat` | 2× stacked KS130-060A-E14 (33.83×19.30×15.0 mm) | 18 (inferred) | 160 nH/N²   | 51.8 µH (18 t)          | **50.9 µH** (backflow switch open; 49.5 µH closed, 2026-11-25) |
| `fry`  | 2× KDM KS184-125A     | 12 (inferred; 10 in `fisi.py`) | 562 nH/N²   | 80.9 µH (12 t)      | **79.8 µH** (backflow switch open; 76.5 µH closed, 2026-11-25) |

`flat`'s 50.9 µH lands squarely inside its own computed nominal — which *validates* its sensor and
the DCM method. `fry`'s `~56 µH` was only an unverified documentation figure (the turns/`Al` look
off — 80 µH needs ~12 turns at that `Al`); its measured ~80 µH is the better estimate, and an
independent battery-shunt cross-check finds `fry`'s current gain ≈ 1.0, so its sensor is fine too.
So the 1.57× is simply two different inductors, not a measurement error on either board.

2026-12-02: `flat`'s cores are the 80 nH/N² (15.0 mm) variant, so the "20–21 t, 48.8–53.8 µH" nominal
below assumed the wrong part and does not validate the sensor; see Open questions.

A full step-1 duty sweep on each (`measure_coil.py --steps 600 --i-max 6`, ~550 DCM points apiece,
telnet) gives the real `L` vs `H` (PWM count) below — dashed line is each board's median, points
near the CCM boundary excluded.

```
 FRY  L/µH   (547 DCM pts, median 79.8, IQR 16%; CCM rolloff below 68 clipped)
  98.2 |      o
  96.2 |     ooo
  94.2 |    oooo
  92.2 |   ooo o            ooo
  90.2 |   oo  o            o o             ooo
  88.2 |   o   oo          o   o            o oo             oo             ooo
  86.2 |  oo    o         oo   o           o   o           oo oo           oo o
  84.2 | oo     o         o    o          oo    o         oo   o          oo  o
  82.2 | oo     o       oo     o        oo      o        oo    o         oo   o
  80.2 |-o------o-------o------o-------ooo------o-------oo-----o-------ooo-----o   median 79.8
  78.2 |oo      o      oo       o      o        o      oo       o     oo
  76.2 |o             oo        o    oo         o    oo         o    oo        o
  74.2 |         o   oo         o   oo          o   oo          o  ooo
  72.2 |         o  ooo         ooooo            oooo           oooo           o
  70.2 |         oooo             o               o                            o
  68.2 |          oo
       +------------------------------------------------------------------------
        206                                                                  736   H (PWM ct)
```

```
 FLAT L/µH   (573 DCM pts, median 50.9, IQR 11%)
  60.2 |                                                                      +
  59.0 |
  57.9 |                                             +           ++           +
  56.7 |                                +           +++         + ++          +
  55.5 |                    ++         +++++       +  ++        +  ++        ++
  54.3 |         +++        + +        +   +       +   ++      ++  +++       + +
  53.2 |         +++       ++ ++      ++   +      ++   +++     +    ++       +
  52.0 |        +   +      +   ++     +    ++     +      +     +     +++    ++
  50.8 |--------+---+-----++----+----++-----+----++-------+---+-------++----+---   median 50.9
  49.6 |++     +    +     +      +   +      +++ ++        ++ ++        +  ++
  48.5 |++     +     +   ++      ++ ++       ++++          +++         ++++
  47.3 | +    ++     ++ ++        +++
  46.1 |++   ++      ++++
  44.9 | +  ++
  43.8 |  +++
  42.6 |  ++
       +------------------------------------------------------------------------
        219                                                                  799   H (PWM ct)
```

Findings:

- **The 1.57× gap is two different coils, not a sensor error.** `flat` (KS130, ~20 t) measures
  50.9 µH — inside its own computed `Al·N²` of 48.8–53.8 µH — so its sensor *and* the DCM method are
  validated against a known nameplate, if the cores are the standard KS130-060A (see Open questions). `fry` (KS184, documented 10 t) measures ~80 µH; its documented
  56 µH was wrong: `Al` and the measured L give 12 turns (see Open questions). An independent battery-shunt
  cross-check puts `fry`'s current gain at ≈ 1.0, so its sensor is fine too. **The earlier "fake
  INA226 reading ~1.5× low" story is withdrawn.**
- **Each board's measured value is its true inductance, to a few %.** Take `flat ≈ 51 µH`,
  `fry ≈ 80 µH`. The shunt cross-check hints `flat` under-reports current ~6–7 %, which would inflate
  its `L` by the same factor and put the true value nearer the `N = 20` end (~48 µH) — a small
  correction, not a 1.5× one.
- **Both means are flat across the whole current range** (≈0.3–3 A): no downward trend, so this is
  *not* core saturation. The ±10–16 % point-to-point wiggle is the duty-pinned SR-timing
  reverse-current notch of §6, not noise in `L`.
- **Boundary breakdown (the §5 limit, observed).** Pushing `fry` and `flat` toward `H ≈ M·pwmMax`
  makes the DCM estimate diverge — `fry` rolls *down* (to ~37 µH), `flat` *up* (past ~100 µH) — as
  the waveform enters CCM and `Iout` stops obeying the DCM transfer relation. Both are artifacts of
  measuring outside DCM, not changes in the coil; the median over the clean DCM band is the result.

Practical consequence: set each board's `coil.conf::L0` to its own measured value — `flat ≈ 51e-6`
(its current `56e-6` is ~10 % high, the riskier direction per §4), `fry ≈ 80e-6` (its current
`40e-6` is very conservative, costing body-diode loss near the boundary). No sensor recalibration is
indicated for either.

## Open questions

- Confirm `fry`'s ~77 µH with an LCR meter or scoped CCM-ripple measurement (§2). Turns: 12, from the
  vendor `Al` 281 nH/N² per core (semic.info `ljf-t184-s-125a-bk`) and the measured L (11.7 t;
  owner: "10 or 12", 2026-11-29).
- `flat`'s turn count: the owner counted 18-20 (2026-12-02). Core: 2× sendust 33.83×19.30×15.0 mm, `Al` 80 nH/N²
  each → 160 nH/N². Against 49.5 µH: 18 t is 51.8 µH nominal (`Al` −4.4 %), 19 t 57.8 µH (−14 %), 20 t 64 µH (−23 %),
  so 18 t unless the cores sit far outside a ±8 % `Al` tolerance. 19-20 t would need `Iout` to read 16-30 % high,
  the opposite of the shunt hint below; with 18 t that hint (`Iout` 6-7 % low, true L ~46.3 µH) needs `Al` −11 %,
  so the turn count does not support it.
- `fry` buck–boost gap (boost 74.2–74.6, buck 76.2–78.0 µH; battery-side V vs BMS within 0.1 V):
  meter the panel terminals against `Ui`.
- The shunt cross-check hints `flat` under-reports current ~6–7 % (see
  `charger-current-calibration-analysis`); if real, trim its `Iout` calibration and its `L0` follows.

## On-device runs 2026-11-26 to 11-28

Data, plot script and plots: `doc/research/coil-dcbias/` (`mc-log-2026-11-24-28.txt`,
`buck_vs_boost.py`, `fry-flat-buck-vs-boost-2026-11-28.png`).

| date (UTC) | board | mode | f | uncorrected L | on-time offset | `apply` |
|---|---|---|---|---|---|---|
| 11-26 22:19 | fry | boost | 39 / 21.5 kHz | 74.59 / 74.15 µH | −201 / −305 ns FAIL | — |
| 11-26 22:37 | flat | boost | 39 / 21.5 / 20 kHz | 48.89 / 48.65 / 48.40 µH | −329 / −353 / −340 ns FAIL | — |
| 11-26 23:18 | flat | boost | 39 kHz | 49.01 µH | −261 ns FAIL | — |
| 11-27 10:07 | fry | buck | 39 / 21.5 kHz | 77.13 / 77.98 µH | +67 / −30 ns | — (pre-guard) |
| 11-27 10:10 | flat | buck | 39 / 21.5 kHz | 49.95 / 48.34 µH | +19 / +203 ns | — (pre-guard) |
| 11-28 09:39 | fry | buck default | 39 kHz | 76.85 µH | +102 ns | refused (2σ shift) |
| 11-28 09:40 | fry | buck sync | 39 / 21.5 kHz | 76.17 / 76.95 µH | +114 / −5 ns | refused / passes |
| 11-28 09:43 | flat | buck default | 39 kHz | 50.06 µH | +13 ns | passes |
| 11-28 09:44 | flat | buck sync | 39 / 21.5 kHz | 48.85 / 47.99 µH | +178 / +176 ns | refused (2σ shift) |
| 11-30 18:08 | fry | boost (1322, `psu 28` precharge) | 39 / 21.5 kHz | 74.69 / 73.90 µH | −204 / −310 ns FAIL | refused (2σ shift / on-time FAIL) |
| 11-30 18:19 | flat | boost (1329, firmware precharge) | 39 / 21.5 kHz | 48.75 / 48.55 µH | −336 / −334 ns FAIL | refused (on-time FAIL) |
| 12-02 18:24 | fry | boost (1385, `coil_night.py --boost`, `psu 28`) | 39 / 21.5 kHz | 74.55 / 74.02 µH | −202 / −343 ns FAIL | refused (on-time FAIL) |
| 12-02 18:28 | flat | boost (1385, `coil_night.py --boost`, firmware precharge) | 39 / 21.5 kHz | 48.70 / 48.54 µH | −338 / −349 ns FAIL | refused (on-time FAIL) |
| 12-02 20:19 | fry | boost (1408, firmware step precharge) | 39 kHz | 74.68 µH | −194 ns | refused (2σ shift) |
| 12-02 20:22 | flat | boost (1408, firmware step precharge) | 39 kHz | 48.79 µH | −343 ns FAIL | refused (on-time FAIL) |
| 12-04 09:41 | fry | buck (1473, `hv_v_gain` 0.9914) | 39 / 21.5 kHz | 78.88 / 76.51 µH | +178 / +15 ns | refused (2σ shift) / passes |
| 12-04 09:43 | flat | buck (1473, `hv_v_gain` 0.9960) | 39 / 21.5 kHz | 50.09 / 50.98 µH | +24 / +202 ns | refused (zero moved) / refused (2σ shift) |

`flat`'s sync runs are distorted (slope +1 to +2.3 %/A); the 11-27 default run at 21.5 kHz shows the
same pattern (+203 ns, +1.16 %/A), so it is not specific to sync. Its `Vout` reads 0.3–0.9 V low while
converting, outside the 1 % turn-off margin, but a late turn-off alone would make `L` read high, so
the cause is open. Use `fry`'s sync runs and `flat`'s default runs.

### 11-30 boost run on fry (1322)

Procedure as on 11-26: `dc 0`, `set-config converter.conf topo boost`, `set-config tracker.conf target_duty_cycle 0`,
`restart`; afterwards `topo buck`, `del-config tracker.conf target_duty_cycle`, `restart`. A havan deadman
(`doc/research/coil-dcbias/mc_deadman.py`) held the restore sequence for 30 min.

- The firmware precharge ramp (7f427acb) failed twice: `Vout 7.27 did not follow Vin 26.55 with the backflow switch on,
  3 s ramping to duty 738 (738 reached)`. The 11-26 fixed-duty precharge (320) failed the same way.
- `psu 28` in boost conducted at once (`Current above threshold 0.05 (pwm=604)`, then sync rect on), one Vout-OV
  fast retry, panel side held at ~28 V. So duty is not what the measure-coil precharge lacks; the PSU path differs
  (sync rect / BF timing). Cause open.
- L(Ipk) bins, 21.5 kHz: 75.09 / 74.32 / 73.90 / 73.39 / 72.97 µH over 3.5–8.2 A, slope −0.68 ±0.12 %/A.
  39 kHz: 75.67 / 74.61 / 73.80 µH over 2.2–5.5 A, slope −1.07 ±0.32 %/A. Both reproduce 11-26 within 0.3 %.

### 12-02 unattended boost run (havan `coil_night.py --boost`)

The first fully unattended boost run: `etc/havan/coil_night.py --boost 'fry=psu 28' --boost flat`, four steps,
18:24-18:31 UTC, `run ok`, both devices read back `topo buck` with no `target_duty_cycle` and tracked again.
A first attempt at 18:22 sent `psu 28` 0.3 s after `setup() done`, before the sensor calibration, and got
`psu: RT transition timed out`; the run reverted fry and stopped (fixed in 99a8a79e: wait for a valid status line,
retry the precharge). All four results repeat 11-26 and 11-30 within 0.2 %:

- fry 21.5 kHz L(Ipk): 75.35 / 74.51 / 74.03 / 73.46 / 72.99 µH over 3.5-8.3 A, slope −0.75 ±0.12 %/A.
- flat 21.5 kHz L(Ipk): 49.11 / 48.80 / 48.53 / 48.34 / 47.93 µH over 6.0-12.9 A, slope −0.45 ±0.13 %/A.
- flat's firmware precharge closed its switch in 590 ms at duty 196; fry needed `psu 28` again.

### 12-02 20:18 step precharge (1408)

After the precharge rework (e8c5f763 + 33c99e0e: steps to `pwmCtrlMax/8`, RT stop at `Vout > Vin - 3`), fry and
flat on 1408, `coil_night.py --boost fry --boost flat`, one 39 kHz `l0` each, no `psu 28`: `run ok`.

- fry: `precharged to Vout 24.64 in 691 ms, 1 steps to duty 461`, the first firmware precharge that closed fry's
  switch. 74.68 µH, L(Ipk) 75.61 / 74.63 / 73.82 µH over 2.2-5.5 A.
- flat: `precharged to Vout 27.94 in 200 ms, 1 steps to duty 461`. 48.79 µH, L(Ipk) 49.87 / 49.04 / 48.18 / 48.20 µH
  over 3.6-7.9 A.
- No trip, shutdown or Vout-OV line; both read back `topo buck` and tracked again.

### 12-03 joint fit: boost on-time FAIL and fry's buck-boost gap

`doc/research/coil-dcbias/joint_fit.py` fits the L(Ipk) bins of all runs above (fry: 5 buck, 5 boost; flat: 2 buck
default, 5 boost) with the firmware's on-time model, `L_app = g L0 (1 + s (I - 5)) / (1 + 2 dl Von / (I L0))`, one coil
slope `s` for both topologies, `dl` and the gain `g` per topology (`Von`: Vin - Vout in buck, Vbat in boost).

| fit | fry chi2/dof | fry result | flat chi2/dof | flat result |
|-----|--------------|------------|---------------|-------------|
| all free | 60/31 | s −0.68 ±0.24 %/A, dl buck +130 ±43, boost +16 ±96 ns, g 0.931 | 20/23 | s +0.04, dl boost −180 ±83 ns, g 0.94 |
| g = 1 (offsets only) | 172/32 | dl boost +592 ns, poor | 30/24 | dl both ~0 |
| dl = 0 (gain + slope) | 111/33 | g 0.962, s −0.45 %/A | 26/25 | g 0.981, s −0.29 %/A |

- The boost "on-time FAIL" is the slope-0 assumption: with a shared slope, fry's boost runs need no on-time offset.
  The bound is marginal too (−200 ns + 2 × ~100 ns), so identical fry runs read "not applied" or FAIL. Firmware
  message changed (no longer "the DCM model does not fit").
- On-time offsets do not explain fry's gap; a boost/buck factor of 0.93-0.96 is needed. A current gain cannot make
  it: both topologies read the coil current on the same physical sensor (`lv_i`, the INA226; fry's `hv_i` is
  virtual at a fixed 97 %, so its telemetry efficiency says nothing about sensor gains). A panel-side (HV) voltage
  gain error fits: buck L moves +2.5 % per 1 % of Vin (Vin (Vin - Vout) / Vout), boost L −0.5 to −2 % per 1 %, so Ui
  reading 0.7-1.3 % high gives 2.5-4 %.
- Meter check 12-03 (fry at `dc 0`, panel at open circuit): meter 76.0 V vs `Ui` 76.66 V at 11:30:09 UTC, so `Ui`
  read +0.87 % high (an earlier pair, 76.25 V vs 76.79-77.29 V while drifting, gives +0.7 to +1.4 %). One meter of
  unstated accuracy. Set `sensor.conf hv_v_gain 0.9914` on fry at 11:32 (offset 0: one point fixes only the gain);
  `hv_max` 85 V now trips at a real 85 V instead of ~84.3 V. Corrected, buck L drops ~2.2 % (~76.5 -> ~74.8 µH) and
  boost L rises 0.4-1.7 %, closing the gap to within ~1 %. Battery side matches: meter 26.94 V at fry's battery
  terminals vs `Uo` 26.94-26.96 V (11:47 UTC, 0 A after charge termination), within 0.07 %.
- flat, same meter, 11:48 UTC, idle at 0 A: panel 67.6 V vs `Ui` 67.87 V (+0.40 %), battery 26.9 V vs `Uo` 26.87 V
  (within the meter's 0.1 V digit). +0.40 % x ~4 (buck +2.5, boost ~-1.5 per %) ~ 1.6 %, against the fit's 1.9 % gap.
  Set `hv_v_gain 0.9960` at 11:48; after the restart `Ui` read 67.6 V.

### 12-03 vincal on fry: panel-side reading from a forced-CCM boost sweep (1473)

`etc/havan/coil_night.py --boost 'fry=psu 28' --step fry:vincal`, 20:10 UTC, fry dark (panel 7.5 V), `hv_v_gain`
0.9914 from the meter check above. Forced CCM at ~0 load: Vpanel_true = Vbat / (1 - D - c). Four earlier attempts the
same evening refused before or at the first step, each restored to buck/`mppt`:

- 18:45: the round-2 rule "any fault line since the precharge" counted the precharge's own trips. Every `psu 28` on
  fry shows the PSU overshoot retry (`Vout-OV`, 11-30, 12-02, 12-03); tonight also the boost input-open guard
  (`Boost D=75% but Vout 7.5 < Vin 26.5 ... input open, shutdown`, first firing on HW of 8a09b78c) on all four
  precharges: the backflow switch reports enabled but the panel side stays at 7.5 V for ~1.4 s while PSU ramps the
  duty; the retry 10 s later charges normally (cf. the 11-30 ramp failures below). Fixed in 353a1ffb (converter trips
  during the precharge accepted, sensor/system faults still refuse).
- 19:10: `dt` refuses on MCPWM with the dead-time module bypassed; period from `pwm-freq` (`period_ticks` 4103), bd5aa911.
- 19:30: `dc 0` opens the backflow switch and the dark string drains the panel side (27.7 -> 25.8 V in ~1 s); the
  pre-check wanted battery + 1 V. Now at most 2 V below the battery (inrush ~dV sqrt(C/L)), 150c306c.
- 19:50: plain `sync forced` stayed armed: the diode-emulating boost pumped the open panel side in DCM from 25 to
  **59 V in 1.3 s** at D = 0.10 (2.9 W into the dark string's forward knee), engage threshold 0.54, held ~17 s under
  `ovset 60` until vincal stopped. Now `sync forced!` (engaged from the first count), one check per step, 66470773.

20:10 run (all steps engaged, 4103 ct period, Ibat 15-90 mA, no fault):

| D | 0.0999 | 0.1499 | 0.2001 | 0.2501 | 0.3000 | 0.3500 | 0.4000 | 0.4499 | 0.5001 |
|---|---|---|---|---|---|---|---|---|---|
| Vbat | 26.466 | 26.481 | 26.468 | 26.467 | 26.477 | 26.470 | 26.481 | 26.452 | 26.467 |
| Vpanel read | 28.818 | 30.569 | 32.595 | 34.805 | 37.430 | 40.396 | 43.931 | 48.008 | 52.937 |

| model (Vread = k Vbat / (1 - D - c) + b) | k | c | b | rms |
|---|---|---|---|---|
| k, c (as built, `vincal:` line) | 0.9546 ±0.002 (lstsq on ratios) / 0.958 | +0.022 (~550 ns) | 0 | 56 mV, curved residuals |
| k, c, b | 1.024 ±0.015 | +0.001 ±0.005 | −1.34 ±0.31 V | 29 mV |
| k, b (c = 0) | 1.0266 ±0.0012 | 0 | −1.39 ±0.05 V | 27 mV |

- The runner's `k=0.95461 ... hv_v_gain x 1.04755` is not a gain error of 4.5 %: a duty offset c and a panel ADC
  offset b are nearly degenerate over 29-53 V, and forcing b = 0 puts the offset into k. Do not apply it.
- With c = 0 (dead-time module bypassed) the panel reading is `1.027 V - 1.39 V`: correct near 51 V, 0.6 V low at 29 V,
  and extrapolated 76.6 V at a true 76.0 V, 0.8 % off the meter point. Either c is ~+0.005 (k, b move toward the meter
  point within the 3-parameter errors) or the ESP32 ADC is non-linear between 53 and 76 V. A second meter point is
  needed to tell: the panel terminals during a manual forced-CCM hold at ~40 V (night), or a daytime Vin near 50 V.
- The method holds mechanically (9 engaged steps, panel side tracking 1/(1 - D) to within 30 mV), but as a gain-only
  calibration it needs either a known c or a known b. `fit_vincal` should report the c = 0 gain-plus-offset fit and
  flag the confound.

### 12-04 buck runs after the panel-gain corrections

`coil_night.py` day run, 09:40 UTC, `l0` at 39 and 21.5 kHz on each, `run ok`, both tracking again afterwards (rows
above). The prediction from the 12-03 meter check was fry buck ~76.5 -> ~74.8 µH, closing the gap to boost to ~1 %.

- fry: the one clean run (21.5 kHz, on-time offset +15 ns) gives 76.51 µH, against 76.95 µH on 11-28 (−0.6 %, inside
  the run-to-run scatter). The 39 kHz run is 78.88 µH (uncorrected 75.51) and refused. Boost stays at 74.0-74.7 µH,
  so the gap is still 2.5-3 %.
- flat: 50.1 / 51.0 µH, both refused; boost 48.5-48.8 µH, gap ~3 % as before.
- So the panel-side gain error measured on 12-03 (0.86 % on fry, 0.40 % on flat) is real but does not explain the
  buck-boost gap. At ~51 V, where the fry run sat, the vincal c = 0 fit says the corrected panel reading is already
  right, so a remaining HV gain or offset error cannot account for 2.5 % either. The gap stays open; `coil.conf` is
  unchanged.

### 12-04 why `psu 28` fails its first boost arm on fry (log analysis, no device access)

All `psu 28` boost arms on fry from the havan console log, panel side dark at 6.8 V, battery 26.5-26.6 V:

| date | build | arm | result |
|---|---|---|---|
| 11-30 18:08 / 18:11 / 18:42 | 1322 | first after restart / later | conducted at pwm 604 / 290 / 621 within 0.1-0.35 s |
| 12-02 18:24 | 1385 | first after restart | conducted at pwm 612 in 0.34 s |
| 12-02 18:26 | 1385 | second | conducted after 1.6 s, at pwm 137 after a backflow off/on |
| 12-03 18:46, 19:10, 19:31, 19:50, 20:10 | 1473 | first after restart | never conducted: duty ramped to 75 % (2773/3692) in ~1.4 s at 0.00 A, Vout 7.5 V, input-open guard shut it down |
| 12-03 same five, retry 10 s later | 1473 | second | conducted at pwm ~608 in ~0.3 s |

- Not firmware: nothing on the PSU arm, boost or backflow path changed between 1385 and 1473 (only scan, sweep,
  mode-time, charger, BLE and measure-coil commits), and the input-open guard (8a09b78c) was already in 1385, where
  the first arm passed. Duty ramp rates are the same (~2000 counts/s) in the failing first and passing second arms.
- Not the pre-arm state: Vin, Vout and the boot current-offset calibrations (iin 0.558-0.562) match on 12-02 and 12-03.
  The 12-02 18:24 pass came after a restart with no boost switching before it, so a drained C10 is not needed either.
- Hardware: BflowG is charged only from the HS driver output HO through D8 and R21 200k (Q4 + R22 47k pull it to
  ground when off, R24 1M to BflowS, DZ2 13 V clamp). In boost with `reverse_current_paranoia` the HS gets no pulses
  (`pwmRectMin = 0`, sync rect off until current flows), so HO only follows the switch node, about Vout (6.8 V) plus
  the LS turn-off overshoot. That leaves BflowG - BflowS near the FETs' threshold: the switch closes or not depending
  on margins (overshoot, temperature: 21 C on 12-02, 18 C on 12-03). Same mechanism as the 11-30 ramp failures and the
  12-02 slow-step failures that led to the measure-coil kick (e8c5f763).
- Why the retry passes: unknown. Candidates are a charge left on BflowS/C10 or the gate network after 1.4 s at 75 %
  (the 47k pull-down should empty BflowG within ms), or the panel side sitting slightly higher (7.5 vs 6.8 V).
- The 12-03 note "does not conduct for ~1.4 s" above is wrong: on the first arm it never conducted; 1.4 s is the guard.

Fix options: (a) a short HS pulse in boost while the backflow switch is on and the output is below the input, which
pumps BflowG to SW + 12 V (deterministic, but changes the boost rectifier and needs a HW test); (b) the measure-coil
kick for the PSU boost cold arm (empirical, worked 1/1 from cold on 12-02 20:18); (c) leave it: the guard plus the
10 s retry recovers every time, and boost PSU is only used by lab night runs.

### 12-07 option (a) on fry: `bf_pump` (1532-g98162ae7)

Fix (a) landed as `board.conf::bf_pump` (1b65dbe9, review fixes 98162ae7, default 0.2). fry OTA'd 19:07 CET,
`topo boost` + `target_duty_cycle 0` + `restart`, panel side dark at 6.8 V, battery 26.5 V, 20 C. Two cold arms,
each first `psu 28` after a restart:

| arm | BF pump on -> current above threshold | pwm | then |
|---|---|---|---|
| 1 (18:14:46 UTC) | 71 ms | 113 | sync rect on, pump off; the usual PSU `Vout-OV` fast retry (29.0 V), then held 27.8-28.1 V |
| 2 (18:17:33 UTC) | 68 ms | 114 | sync rect on, pump off; current dipped below threshold once (pump on again 12.5 ms), held 28.1-28.3 V, no retry |

- Against 0 of 5 first arms on 12-03, where the duty ran to 2773 at 0 A until the input-open guard. Two runs, one evening.
- No fault lines besides the retry. `lag` ~2.97 ms in PSU mode, as in every 12-03 PSU run (pre-existing).
- Restored: `topo buck`, `target_duty_cycle` removed, `restart`; fry back in `START` (dark).

### 11-30 precharge follow-up

- flat (1329): the firmware ramp closed its backflow switch at once; 48.75 / 48.55 µH reproduce 11-26 (48.89 / 48.65).
- fry on 1336 (00341e3a, hold up to 12 s): the ramp failed three more times (uptime 20, 103 and 331 s), each the full
  12 s at duty 738 with Vout sagging 6.83 -> 6.22 V. `psu 28` right after closed the switch in 0.35 s at pwm 621
  (third time today, always first arm after ramp failures). So neither hold time, duty, nor uptime explains it;
  the PSU arm path (RT `psuArm()`, active-mode `update()`) differs from the manual-mode ramp in a way not yet found.
- Backflow-drop hypothesis for fry's boost-below-buck gap: rejected (12-01). The battery-side voltage is sensed at
  `BT+` (INA226 Vbus divider R28), before fuse F1 and Q5-Q7; the coil sits at `BflowS`. An unsensed drop there makes
  the coil see less than the sense, which biases boost L high, not low: sim `mc-boost-dark` with `SIM_MC_VINOFS`
  (sensed = true - a - b*Iin) gives -0.3,0: +1.2 %; 0,-0.05: +0.44 %; 0,-0.1: +1.37 %; +0.3,0: -2.2 %. A drop does not
  change the L(Ipk) slope either. The -3 % of `mc-boost-slowpump` comes from the sim's Vin sense reporting the source
  while the gate is below it, not from a drop. Low boost L needs a sense reading below the coil-side voltage
  (~1.3 % gain error), the earlier candidate.
