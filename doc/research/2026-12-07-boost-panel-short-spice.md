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

## Model

| item | value |
|---|---|
| board | as-built fry (`configs.BOARDS["fry"]`): 2p ZLH 470 µF in, C10 470 µF, coil 2x KS184-125A (L0 80 µH, sendust saturation law), LS IPP022N12NM6 vendor channel |
| HS | 2x IPA050N10NM5S, generic Level 1 (KP 400, VTO 3, Rd 3.6 mΩ); no vendor model, so the HS energy is indicative |
| BF | 3x TPH1R306PL, square law ID = 155.3 (VGS - 2.613)² per die (hand trace of Fig. 8.3), BV about 61 V |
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
- **Turning the BF off is the damaging step.** Q4 discharges about 29 nF through 47 kΩ (1.35 ms, longer through the Miller plateau), so the BF goes through its
  linear region for 1.8 ms (25 mΩ battery; 1.7 ms at 10 mΩ) while the current falls from about 530 A: 4.4 kW peak,
  1.9 J (2.4 J at 10 mΩ). The TPH1R306PL SOA (Fig. 8.16, hand reading in the 2026-11-20 study) allows about 5 A for
  100 µs at 30-40 V. This is two orders of magnitude outside it; expect the BF to fail, most likely short.
- **Without a stop, F1 melts after 8.6-8.9 ms** (3.7-3.9 ms at 10 mΩ, peak 960-980 A). Until then the BF only
  conducts (about 1 J, Vds below 0.5 V), but the HS takes 13-16 J (sync: channel and body diode; diode: body diode
  only) in two TO-220 FullPAKs. Their thermal rating was not checked; the energy is large for 9 ms.
- Stopping PWM alone would not change anything; the current needs no switching (see the path above). In the runs
  the PWM stop drops the current only from 630 to about 530 A, because the LS stops adding its pulses.

### Faster BF turn-off (hypothetical R22 = 1 kΩ)

| t_det | Ibat peak | BF off in | BF energy | BF Vds max |
|---|---|---|---|---|
| 0.1 ms | 236 A | 12 µs | 0.62 J | 42.2 V |
| 2 ms | 631 A | 32 µs | 1.06 J | 61.4 V (avalanche) |

A faster pull-down shortens the linear phase but does not make the interruption safe: at 630 A the coil drives the
BF into avalanche (61.4 V on a 60 V part, at about 12x its 50 A IAS rating, 1.06 J over three dies against EAS
455 mJ at 50 A), and even at 236 A it absorbs 0.6 J. Interrupting the battery current safely needs detection while it
is still low, roughly within the first 100 µs (below about 100 A), which the firmware's per-sample checks cannot do.

## Start into a short

Panel side shorted from t = 0, BF commanded on with its gate at 0 V, C10 at 0.7 V, PWM at duty 0.62 from t = 0; 20 ms.

| pump | HS drive | Ibat peak | BF Vgs (median) | BF Vds (median) | BF energy to F1 melt | F1 melts after |
|---|---|---|---|---|---|---|
| HO (fry/flat) | diode (today's firmware) | 1.9 A | 0.90 V | 26.4 V (blocking) | 0 J | no |
| HO | sync (HS pulsed) | 629 A | 3.6 V | 0.95 V | 13.7 J | 14.7 ms |
| VDDB (schematic) | diode | 614 A | 4.1 V | 0.57 V | 11.9 J | 13.3 ms |
| VDDB | sync | 626 A | not extracted | 0.62 V | 14.2 J (to 20 ms) | 12.9 ms |

Medians run from 1 ms to the F1 melt; the first ms holds the start transient of the deck (Bat+ rings to 54 V at
t = 0 under `uic`, in every case, also the one that never conducts). 10 mΩ battery: 940-976 A, BF 21-23 J before F1
melts at 8.9-10.1 ms; the HO + diode case still draws 1.9 A.

- **fry/flat as built, without HS pulses (today's boost firmware with `reverse_current_paranoia`), cannot start into
  a short.** The HO pump reaches only SW + 0.6 V, and SW cannot rise with the output shorted, so the gate stays below
  1 V. The firmware's input-open guard (output below input - 2 V for 1 s at duty above 25 %) then stops it.
- **Everything that pumps the gate from a source that does not collapse with the output starts into the short.**
  That is the current schematic (D8 on VDDB) even without HS pulses, and fry/flat with HS pulses. The BF then runs
  partly enhanced (Vgs 3.6-4.1 V, about 200 A per die on the square law) with a median 0.6-1.0 V across it: about
  1 kW in the three dies, 12-15 J (about 4-5 J per die) before F1 melts at 13-15 ms (21-23 J at 10 mΩ). That is a
  heavily loaded switch rather than a high-Vds linear mode; whether the dies survive it was not determined (no BF
  thermal model). The HS takes 13-16 J in the same time, as in the run case.
- The HS-refresh-pulse fix proposed on 2026-12-05 for the boost cold start would bring this case to fry/flat unless
  its pulses are gated on the output being near or above the input.

## Implications

- The night boost runs carry this risk only if the panel side shorts during a run; the same battery path exists in
  buck whenever the BF is on (a shorted input capacitor, cable or connector on the panel side), so it is a property of
  the topology, not of the boost mode. In a solar-boost configuration (panel on the LV side) the source behind the BF
  is the panel, current-limited to its Isc, so this case does not arise there.
- The firmware response "PWM off, BF off" cannot protect the board against a battery-fed short at this level: by
  the time a sample sees it, the current is in the hundreds of amps, and the BF turn-off then exceeds its SOA (47 kΩ)
  or its avalanche rating (1 kΩ). Leaving the BF on until F1 melts puts 13-16 J into the HS. The interruption is
  clearly outside the BF ratings; whether the HS survives 13-16 J was not checked, so which part fails first is not
  resolved by this model.
- For the HS-refresh-pulse proposal: gate the pulses on the panel side being above about input - 2 V, or bound their
  duration, so that a start into a short stays blocked.
- The current schematic's VDDB pump removes the boost start-up problem but also removes the accidental protection
  against starting into a panel-side short; a short-start check (output voltage plausible before enabling the BF,
  or a current limit at start) would be needed there.

## Limitations and open items

- Not measured. Model inputs are datasheet and hand-traced: BF square law, HS generic Level 1 (no vendor model, HS
  energy indicative only), battery as linear R + L (25 and 10 mΩ bracket the real pack and wiring, which were not
  measured), F1 as a resistor with a melt I²t, no clearing arc.
- No thermal model for the BF or the HS; energies are compared to the SOA and EAS figures only.
- The short is ideal and fast (50 ns, 10 mΩ, 100 nH); a cable short has more R and L and gives lower peaks.
- The firmware's actual detection time in boost (INA226 sample age plus the `Iin > 1.3 Iin_max` check, or the
  output-short check on filtered values) was not determined; the runs sweep 0.1-5 ms.
- Where the coil's energy goes after a fast BF turn-off (C10, BflowS swinging negative, HS diode into the short) was
  not broken down.
- The 2026-11-20 study modelled the BF gate pump from VDDB for every board, including its as-built fry/flat rows.
  On fry/flat the pump runs from HO, so its static BF bias with the LS held on (Vgs 1.63 V through R21/R22 from VDDB)
  and the BF turn-on during the Cin dump may differ there; those rows were not re-run with `bf_pump='ho'`.
