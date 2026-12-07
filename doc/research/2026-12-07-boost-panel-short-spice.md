*this document is an LLM generated placeholder*

# Panel-side short while boosting from the battery: SPICE study of the Fugu2 power stage (2026-12-07)

Decks and scripts: `/Users/fab/dev/pv/ee/dcdc-tools/examples/fugu2-hs-short/` (`q10_boost_short.py`,
`q10_extra.py`; the deck generator `fugu2.py` from the 2026-11-20 study, extended). CSVs and plots are written to its
`out/` and `plots/` (not tracked). Nothing was measured on hardware.

## Question

The night lab runs (`coil_night.py --boost`: measure-coil in boost, vincal) run fry backwards: the battery drives the
coil through the backflow (BF) switch, the dark panel string is the load. What happens if the panel terminals short:

1. **while it is switching**, with the BF gate charged, and the firmware stopping after a delay;
2. **at start**, into an existing short, with the BF gate discharged.

Both for fry/flat as built and the current schematic, with and without HS gate drive.

## Circuit facts the result depends on

- The BF gate (BflowG) is pumped through D8 and R21 200 kΩ, bled by R24 1 MΩ to BflowS, clamped by DZ2 13 V, and
  pulled to ground through R22 47 kΩ by Q4 when the firmware commands the switch off. C20 10 nF sits G-S.
- **D8's anode differs between revisions.** fry and flat (tag `12vPSUoff-ina226-to220`, `boards/fry.netlist.md`,
  `boards/flat.netlist.md`): D8 (1N4148W) on HO, the UCC21330 OUTB output. HO sits at SW while the HS is off and at
  SW + VDDB while on. Current schematic (`~/dev/ee/hw/Fugu2/netlist.md`): D8 (SS310) on VDDB, the bootstrap supply,
  always about SW + 9.3 V. The 2026-11-20 deck modelled only the VDDB variant; `bf_pump='ho'` adds the as-built one.
- With BF on and a short on the panel side, the battery has a path that no PWM state interrupts: Bat+ → F1 → BF →
  BflowS → coil → SW → HS (channel or body diode) → Solar+ → short → BuckGND. Stopping PWM does not end it; only the
  BF turning off or F1 melting does. The same path exists in buck whenever the BF is on.
- fry/flat have no fuse on the panel side. The current schematic adds F3 (25 A, 58 V mini blade) between the panel
  connector J10 and Solar+, which sits in this path for a short at or beyond the connector. It is not modelled here.

## Model

| item | value |
|---|---|
| board | as-built fry (`configs.BOARDS["fry"]`): 2p ZLH 470 µF in, C10 470 µF, coil 2x KS184-125A (L0 80 µH, sendust saturation law), LS IPP022N12NM6 vendor channel |
| HS | 2x IPA050N10NM5S, generic Level 1 (KP 400, VTO 3, Rd 3.6 mΩ); no vendor model, so the HS energy is indicative |
| BF | 3x TPH1R306PL, square law ID = 155.3 (VGS - 2.613)² per die (hand trace of Fig. 8.3), BV about 61 V. The fry/flat schematic tag names NTMFS5C612NL for Q5-Q7; TPH1R306PL is the assumed fitted part (`boards/fry.yaml`) |
| battery | 26.5 V, 25 mΩ (sensitivity 10 mΩ), 1 µH, F1 as 1.5 mΩ; melt I²t 3300 A²s (40 A ATOF 0287040, 2026-11-21 study); clearing not modelled |
| operating point | HS duty 0.62, panel side about 42 V, dark string (G = 1e-4), BF gate settled 12 ms before the short |
| short | panel terminals (cable end) to BuckGND, 10 mΩ + 100 nH, closing in 50 ns |
| firmware stop | PWM off and Q4 on at t_det after the short: 0.1, 0.5, 2, 5 ms, or never |
| HS drive | `sync`: HS switched complementary (sync rect, `sync forced!`); `diode`: HS gate held off (diode emulation with `reverse_current_paranoia`, no HS pulses) |

At the 12 ms pre-roll the BF gate had reached 12.85 V (HO pump, sync), 11.6 V (HO, diode) and 8.8 V (VDDB pump,
still rising). All are far above the BF threshold, so the runs below do not depend on it.

## Short while switching

Battery 25 mΩ. "Never" rows end at 25 ms; F1 would melt before that (next table).

| pump | HS drive | t_det | Ibat peak | coil peak | time to 100 A | BF Vgs at the short / min | BF energy | BF peak power | BF Vds max | F1 I²t (melt fraction) |
|---|---|---|---|---|---|---|---|---|---|---|
| HO (fry/flat) | sync | 0.1 ms | 529 A | 529 A | 153 µs | 12.85 / -0.35 V | 1.90 J | 4.4 kW | 28.7 V | 160 A²s (0.05) |
| HO | sync | 0.5 ms | 631 A | 680 A | 151 µs | 12.85 / -0.35 V | 1.94 J | 4.4 kW | 28.7 V | 314 A²s (0.10) |
| HO | sync | 2 ms | 631 A | 681 A | 151 µs | 12.85 / -0.35 V | 2.11 J | 4.4 kW | 28.7 V | 898 A²s (0.27) |
| HO | sync | 5 ms | 631 A | 681 A | 151 µs | 12.85 / -0.35 V | 2.47 J | 4.4 kW | 28.7 V | 2065 A²s (0.63) |
| HO | sync | never | 631 A | 681 A | 151 µs | 12.85 / 8.16 V | 3.35 J | 150 W | 0.24 V | 9761 A²s (2.96) |
| HO | diode | 2 ms | 619 A | 671 A | 153 µs | 11.64 / -0.35 V | 2.11 J | 4.4 kW | 28.7 V | 850 A²s (0.26) |
| HO | diode | never | 619 A | 671 A | 153 µs | 11.64 / 4.92 V | 4.09 J | 256 W | 0.42 V | 9344 A²s (2.83) |
| VDDB (schematic) | sync | 2 ms | 630 A | 679 A | 151 µs | 8.84 / 2.02 V | 2.70 J | 4.3 kW | 27.3 V | 834 A²s (0.25) |
| VDDB | sync | never | 630 A | 679 A | 151 µs | 8.84 / 5.31 V | 4.95 J | 235 W | 0.38 V | 9684 A²s (2.94) |
| VDDB | diode | never | 618 A | 670 A | 153 µs | 8.79 / 5.37 V | 4.72 J | 223 W | 0.36 V | 9313 A²s (2.82) |

The full table (also 0.1/0.5/5 ms for every variant) is `out/q10_run.csv`.

- **The gate-drive quirk does not limit a short while switching.** At the short the gate holds its charge (D8 blocks
  the discharge, R24 bleeds it with a time constant of about 29 ms: C20 10 nF + 3x Ciss 6.25 nF), so the BF stays
  fully on in every variant. The battery current passes 100 A after about 150 µs and settles at 620-630 A within
  about 0.4-0.75 ms, set by the battery resistance (the pack sags to about 10 V at its terminals) and the saturated coil.
- **Turning the BF off is the damaging step.** Q4 discharges about 29 nF through 47 kΩ (nominal RC 1.35 ms, longer
  through the Miller plateau), so the BF goes through its linear region for 1.8 ms (25 mΩ battery; 1.7 ms at 10 mΩ)
  while the current falls from about 530 A. The peak is 4.4 kW at 14.3 V and 306 A in the three dies, about 100 A
  and 1.5 kW per die with equal sharing; 1.9 J in total (2.4 J at 10 mΩ). The SOA hand reading of the 2026-11-20 study
  (Fig. 8.16: about 5 A for 100 µs at 30-40 V, roughly 175 W) does not cover 14 V; at equal power the per-die load is
  about 9x that figure, for a pulse more than ten times longer. Expect the BF to fail, most likely short. The exact
  margin needs a proper SOA digitization at 10-20 V.
- **Without a stop, F1 melts after 8.6-8.9 ms** (3.7-3.9 ms at 10 mΩ, peak 960-980 A). Until then the BF only
  conducts (about 1 J, Vds below 0.5 V). The HS takes 4.8 J (sync: channel and body diode) or 7.5 J (diode: body
  diode only) at its terminals, in two TO-220 FullPAKs (10 mΩ: 4.7 / 6.4 J). Their thermal limits were not checked.
- Stopping PWM alone would not change anything; the current needs no switching (see the path above). In the runs
  the PWM stop drops the current only from 630 to about 530 A, because the LS stops adding its pulses.

### Faster BF turn-off (hypothetical R22 = 1 kΩ)

| t_det | Ibat peak | BF off in | BF energy, whole event | BF energy after the off command | BF Vds max | BF current while Vds > 60 V |
|---|---|---|---|---|---|---|
| 0.1 ms | 236 A | 12 µs | 0.62 J | 0.62 J | 42.2 V | - |
| 2 ms | 631 A | 32 µs | 1.27 J | 1.06 J | 61.4 V (breakdown) | up to 391 A |

A faster pull-down shortens the linear phase but does not make the interruption safe. At 630 A the coil drives the
BF to its breakdown voltage (61.4 V on a 60 V part) with up to 391 A in the bank while above 60 V: about 130 A per
die with equal sharing, 2.6x the 50 A IAS rating. The energy taken above 60 V is small (0.11 J total, about 37 mJ
per die, well below EAS 455 mJ); most of the 1.06 J after the off command (about 355 mJ per die) is linear-region
dissipation during the 32 µs turn-off. So the 1 kΩ case exceeds the avalanche current rating, not the energy rating,
and sharing between unmatched dies in avalanche is not modelled. Even at 236 A the BF absorbs 0.6 J. A safe
interruption needs detection while the current is still low, roughly within the first 100 µs (below about 100 A).

## Start into a short

Panel side shorted from t = 0, BF commanded on with its gate at 0 V, C10 at 0.7 V, PWM at duty 0.62 from t = 0; 20 ms.

| pump | HS drive | Ibat peak | BF Vgs / Vds (median) | BF peak power (Vds, bank current, time) | BF energy to F1 melt | of it at Vds > 5 V | F1 melts after |
|---|---|---|---|---|---|---|---|
| HO (fry/flat) | diode (today's firmware) | 1.9 A | 0.88 / 26.4 V (blocking) | - | 0 J | - | no |
| HO | sync (HS switched at 62 %) | 629 A | 4.04 / 0.69 V | 4.1 kW (13.0 V, 317 A, 5.6 ms) | 13.8 J | 10.9 J | 14.7 ms |
| VDDB (schematic) | diode | 614 A | 4.27 / 0.57 V | 3.9 kW (12.7 V, 310 A, 3.7 ms) | 11.9 J | 8.4 J | 13.3 ms |
| VDDB | sync | 626 A | 4.21 / 0.60 V | 4.1 kW (12.9 V, 317 A, 3.7 ms) | 14.2 J (to 20 ms) | 8.9 J | 12.9 ms |

Medians are time-weighted from 1 ms to the F1 melt. The first ms holds the start ringing of the deck (Bat+ rings to
54 V at 0.17 µs under `uic`, in every case, also the one that never conducts); the energy columns exclude it too.
10 mΩ battery: 940-976 A, BF 21-23 J before F1 melts at 8.9-10.1 ms; the HO + diode case still draws 1.9 A.

- **fry/flat as built, without HS pulses (today's boost firmware with `reverse_current_paranoia`), cannot start into
  a short.** The HO pump reaches only SW + 0.6 V, and SW cannot rise with the output shorted, so the gate stays below
  1 V. The firmware's input-open guard (output below input - 2 V for 1 s at duty above 25 %) then stops it.
- **Everything that pumps the gate from a source that does not collapse with the output starts into the short.**
  That is the current schematic (D8 on VDDB) even without HS pulses, and fry/flat with the HS switched continuously
  (sync rect at 62 %). The BF turns on slowly while the battery current rises: for a few ms it is in the linear
  region with 10-13 V across it and about 300 A through the bank (peak 3.9-4.1 kW), and 8.4-10.9 J of its 12-14 J
  (about 4-5 J per die) arrive at Vds above 5 V. After that it conducts at Vgs 4.0-4.3 V and 0.6-0.7 V median,
  about 210 A per die, until F1 melts at 13-15 ms (21-23 J at 10 mΩ). That turn-on transition is a high-Vds linear
  mode of the same kind as the 47 kΩ turn-off; whether the dies survive it was not determined (no BF thermal model,
  no SOA reading at 13 V). The HS takes 4.8 J (sync) or 7.8 J (diode) at its terminals in the same time.
- Only the continuous HS drive was modelled. The HS-refresh pulse proposed on 2026-12-05 for the boost cold start
  is sparse; whether its pulses pump the gate far enough to start into a short depends on their width and rate, which
  were not simulated. Gating them on the output being near or above the input avoids the question.
- "Cannot start" holds for a discharged BF gate and C10 near 0 V. A restart while the gate still holds charge (R24
  bleeds it with a time constant of about 29 ms) behaves like the running case.

## Implications

- The night boost runs carry this risk only if the panel side shorts during a run; the same battery path exists in
  buck whenever the BF is on (a shorted input capacitor, cable or connector on the panel side), so it is a property of
  the topology, not of the boost mode. In a solar-boost configuration (panel on the LV side) the source behind the BF
  is the panel, current-limited to its Isc, so this case does not arise there.
- The firmware response "PWM off, BF off" cannot protect the board against a battery-fed short at this level: by
  the time a sample sees it, the current is in the hundreds of amps, and the BF turn-off then exceeds its SOA (47 kΩ)
  or its avalanche current rating (1 kΩ). This holds for detection after about 0.1 ms; the firmware's real detection
  time was not determined (see below). Leaving the BF on until F1 melts puts 4.8-7.5 J into the HS. Whether the HS
  survives that was not checked, so which part fails first is not resolved by this model.
- For the HS-refresh-pulse proposal: gate the pulses on the panel side being above about input - 2 V, or bound their
  duration, so that a start into a short stays blocked.
- The current schematic's VDDB pump removes the boost start-up problem but also removes the accidental protection
  against starting into a panel-side short; a short-start check (output voltage plausible before enabling the BF,
  or a current limit at start) would be needed there. Its F3 (25 A) would likely clear a short beyond the panel
  connector before F1, which this model does not include; the VDDB rows are a pump substitution on the fry model,
  not a simulation of the current schematic.

## Limitations and open items

- Not measured. Model inputs are datasheet and hand-traced: BF square law, HS generic Level 1 (no vendor model, HS
  energy indicative only), battery as linear R + L (25 and 10 mΩ are sensitivity points; the real pack and wiring
  were not measured), F1 as a resistor with a melt I²t, no clearing arc.
- No thermal model for the BF or the HS; energies are compared to the SOA and EAS figures only. BF per-die figures
  assume equal sharing between the three dies.
- HS energies are integrated at the HS terminals (2026-12-07 review: an earlier version included the bulk capacitor
  ESR/ESL and reported 13-16 J).
- The short is ideal and fast (50 ns, 10 mΩ, 100 nH); a cable short has more R and L and gives lower peaks.
- The firmware's actual detection time in boost (INA226 sample age plus the `Iin > 1.3 Iin_max` check, or the
  output-short check on filtered values) was not determined; the runs sweep 0.1-5 ms.
- Where the coil's energy goes after a fast BF turn-off (C10, BflowS swinging negative, HS diode into the short) was
  not broken down.
- The 2026-11-20 study modelled the BF gate pump from VDDB for every board, including its as-built fry/flat rows.
  On fry/flat the pump runs from HO, so its static BF bias with the LS held on (Vgs 1.63 V through R21/R22 from VDDB)
  and the BF turn-on during the Cin dump may differ there; those rows were not re-run with `bf_pump='ho'`.
