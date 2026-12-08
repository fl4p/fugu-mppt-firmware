*this document is an LLM generated placeholder*

# Battery-fed panel-side short: hardware options (SPICE, 2026-12-08)

Follow-up to [2026-12-07-boost-panel-short-spice.md](2026-12-07-boost-panel-short-spice.md) (Q10). Decks and scripts:
`~/dev/pv/ee/dcdc-tools/examples/fugu2-hs-short/` at 63d8ab38: `q12_hw_options.py`, `q12b_followup.py`,
`q12c_f1_open.py`, and at 9da068bc `q13_isafe.py` (results in its untracked `out/q12*.csv`, `out/q13_isafe.csv`). Same model as Q10: as-built fry (HO-pumped BF gate,
3x TPH1R306PL assumed), battery 26.5 V at 25 mΩ (10 mΩ as sensitivity), boost at HS duty 0.62, panel terminals
shorted (10 mΩ, 100 nH) 12 ms into the run. Nothing was measured on hardware.

## Question

Q10 found that once the battery feeds a panel-side short through the closed backflow (BF) switch, the current is
in the hundreds of amps within about 0.15-0.5 ms, and the firmware's response (PWM off, BF off through Q4/R22 47 kΩ)
drives the BF through its linear region at kW level. Which hardware measures make this survivable:

1. **Fuse:** leave the BF on and let a fuse clear (F1 on the battery side, or a fuse in the panel path)?
2. **Fast trip:** turn the BF off in hardware while the current is still low?

## Fuses and their data

| Fuse | Rating | I²t | Source |
|---|---|---|---|
| F1, Littelfuse ATOF 0287040 (40 A) | 32 V DC, 1000 A interrupt | 3300 A²s melting | 2026-11-21 study |
| Littelfuse 997 MINI 58 V, 25 A (`0997025`) | 58 V DC, 1000 A at 58 V | 625 A²s typ. melting; cold R 2.36 mΩ | datasheet rev 11/18/2025, sha256 `437b1fd2c8cb3ef1…` |
| Littelfuse SPF gPV 10x38, 10/15/20/25 A | 1000 V DC, 20 kA (50 kA at 25-30 A) | 401 / 505 / 1313 / 2141 A²s **clearing** | datasheet rev 05/29/2025, sha256 `4586921fbb43aa83…` |

The current schematic's F3 is listed only as "25A 58V" mini blade; the 997 row stands in for it. The SPF values are
clearing I²t, so their melt times below are upper bounds. Both PDFs were fetched from `littelfuse.com/assetdocs`
with a full Chrome header set (UA-only curl got Akamai 403); they are kept in the study's untracked `sources/`.

## Fuse with the BF left on

The BF stays on; the runs report when each I²t is reached in the panel path (the F3 position, between the panel
connector and Solar+) and in F1. Two PWM policies after the short: stopped 1 ms later with the BF left on (`stop1ms`,
the response this record examines) and never stopped (`pwm_on`, for reference).

| Panel fuse I²t (A²s) | Reached after, 25 / 10 mΩ | HS energy to then | BF energy to then |
|---|---|---|---|
| 401 (SPF 10 A) | 1.77-1.80 / 1.06 ms | 1.2-1.5 J | 0.16-0.28 J |
| 505 (SPF 15 A) | 2.14-2.17 / 1.22-1.23 ms | 1.5-1.9 J | 0.19-0.32 J |
| 625 (MINI 58 V 25 A) | 2.56-2.60 / 1.43 ms | 1.9-2.4 J | 0.23-0.36 J |
| 1313 (SPF 20 A) | 5.01-5.05 / 2.59-2.60 ms | 4.1-5.0 J | 0.44-0.63 J |
| 2141 (SPF 25 A) | 7.96-8.01 / 3.98-4.00 ms | 6.8-8.1 J | 0.71-0.96 J |
| F1 3300 | 11.6-11.7 / 5.32-5.37 ms | 9.4-12.1 J | 1.0-1.5 J |

`stop1ms` policy; ranges span the HS with sync drive, body diode only, and the current-schematic pump (VDDB). With
PWM stopped the battery current falls from about 630 to 530 A (25 mΩ; 980 to 770 A at 10 mΩ), so F1 is reached later
than with PWM running (`pwm_on`: 8.6-8.9 / 3.7-3.9 ms, where 2141 A²s comes after F1 at 11.9-12.4 / 5.1-5.3 ms).
The BF's Vds stays below 0.4 V throughout. The input bank's dump into the short adds 36-50 A²s to the panel fuse
within 50 µs. Full table: `out/q12_fuse.csv`.

- **With the BF left on, the BF only conducts** up to the first I²t threshold: 0.16-1.5 J at Vds below 0.4 V. The
  damaging step in Q10 was turning it off, not carrying the current. Energy after that instant depends on the real
  clearing, which is not modelled.
- **The HS takes 1.2 J to 12 J**, rising with the I²t that has to be reached. Whether the two TO-220 FullPAKs
  survive that was not checked (no thermal model).
- **Which fuse clears first is a comparison inside this model, not coordination.** The SPF values are clearing I²t
  from 20 kA tests, applied here to faults of 530-980 A; the 997 value is a typical melting I²t from breaking tests.
  Neither is the fuses' behaviour at this current and waveform. In the model the 15 A fuse has the widest margin
  over F1 of the gPV sizes (4-5x in time); establishing real selectivity needs the fuses' time-current data at 0.5-1 kA and
  their tolerances.

### Commutation when a fuse opens

A fuse is modelled as an ideal switch opening at its melt instant (taken from the `stop1ms` runs), with back-to-back
clamps holding 40-100 V across it. This is a prescribed-voltage commutation experiment: it shows where the coil
current goes, not whether or how a real fuse arc extinguishes. The voltage across the fuse in these runs is the
clamp level by construction. (Without the clamp, the ideal opening gives kV spikes from the loop inductances.)

- **Panel fuse (625 A²s, opening at 530 / 770 A):** the coil current moves into the input bank, which rises to
  42-49 V (HS Vds at most 42 V, LS at most 49 V); it is gone after 0.23-0.31 ms, and the BF stays on at Vds below
  0.3 V. These figures do not change between a 60 V and a 100 V clamp. The voltage left across the opened fuse is
  the input bank's 42-49 V.
- **F1 (battery side, opening at 530 / 770 A):** the board side of F1 (Bat+, and BflowS through the still-on BF)
  swings to −17 V (40 V clamp) or −24 V (80 V clamp) for about 0.2 ms, which reverse-biases C10 (electrolytic, on
  BflowS).
- **A Schottky from ground to BflowS** (the deck's `schottky_bfs`, ST15100S model) holds BflowS at −3.0 to −3.4 V
  in the same event; the rest of the coil current goes into C10 and the decay takes about 1.65 ms. The diode carries
  171-196 A peak, 3.5-4.1 A²s, 75-85 mJ. These are the demands on the part, not a validation of the ST15100S or any
  other part.

## Fast hardware trip

A comparator stops PWM and turns the BF off 2 µs after the battery current crosses 25, 50 or 100 A (reached
83-151 µs after the short). The crossing times come from the untripped runs, which follow the same trajectory up to
the trip; the currents at the off command (26, 52, 106 A) confirm the timing. Gate-drive ramps and logic thresholds of
a real comparator add to the 2 µs.

### Gate pulled to ground (Q4 with R22 = 1 kΩ or 100 Ω)

The BF turns off within 2-16 µs, but then turns itself back on. C10 keeps driving the coil into the short, BflowS
swings negative (to −3.5 to −8.4 V), and because Q4 holds the gate at ground, not at BflowS, the BF sees Vgs ≈ +3 V and
conducts linearly: about 90 A at 21-29 V (25 A trip, 1 kΩ), **0.6-0.8 J at every threshold**. With 100 Ω the first
turn-off is fast enough to avalanche (61 V, 17-99 A in the bank). This is the same mechanism Q10 listed as open
("BflowS swinging negative").

### Gate pulled to BflowS (100 Ω), with and without the Schottky

| Trip at | BF energy after the trip | BF Vds max (no Schottky / Schottky) | BF current above 60 V | BflowS min (no Schottky / Schottky) | Schottky peak |
|---|---|---|---|---|---|
| 25 A | 0.5 mJ | 45 / 31 V | none | −19 / −2.0 V | 99 A |
| 50 A | 1.9 mJ | 46 / 45-46 V | none | −20 / −2.2 V | 113 A |
| 100 A | 9 mJ | 61 / 61 V | 39-42 A (bank) | −21 / −2.5 V | 135 A |

Both battery resistances give the same figures within 1 %. Battery current peaks 29 / 58 / 120 A.

- **A source-referenced turn-off is the fix that matters**: energy drops from 0.6 J to 0.5-9 mJ, and the BF stays off.
- **Up to 50 A the BF stays below 60 V**; at 100 A up to about 40 A flows in the bank while Vds is above 60 V (a
  proxy for avalanche; about 14 A per die with equal sharing, against IAS 50 A per die at Tj 25 C). The 9 mJ is the
  BF's total energy after the trip, not an isolated avalanche energy (EAS 455 mJ). A trip threshold of 50 A or less
  keeps it below 60 V.
- The Schottky adds little to the trip itself; its role is the F1-opening case above.

## Firmware BF turn-off current (Q13)

Is there a battery current below which the firmware may still open the BF as built (Q4 pulls the gate to ground
through R22 47 kΩ)? `q13_isafe.py` stops PWM and turns Q4 on at the instant the battery current crosses I_off =
10-300 A after the short (crossing times from an untripped run of the same case), for HO pump at 25 and 10 mΩ and the
VDDB pump at 25 mΩ.

| case | BF energy after off | per die (/3) | vs EAS 455 mJ | peak power | at Vds, I_BF | span above 10 % of peak power |
|---|---|---|---|---|---|---|
| HO, 25 mΩ | 1.89-1.91 J | 0.63-0.64 J | 1.38-1.40x | 4.38 kW | 14.3 V, 305 A | 0.89 ms |
| HO, 10 mΩ | 2.38-2.41 J | 0.79-0.80 J | 1.74-1.77x | 7.39 kW | 14.9 V, 496 A | 0.72 ms |
| VDDB, 25 mΩ | 2.44-2.47 J | 0.82 J | 1.79-1.81x | 4.26 kW | 14.0 V, 305 A | 1.30 ms |

The BF energy barely depends on I_off; from 10 A to 300 A it rises by 1.3 % or less. Vds stays below 29 V (no
avalanche); the energy is linear-mode dissipation.

- **The turn-off is slower than the fault.** R22 47 kΩ discharges C20 and the three gates (about 29 nF; R22 x C
  about 1.4 ms, not a simple exponential with the source moving). In the HO, 25 mΩ case: Vgs falls from 12.8 V to
  10.2 V in 100 µs and to 5.7 V in 400 µs (I_off = 10 A run). Stopping PWM does not stop the current: the battery
  keeps feeding the short through BF, coil and the HS body diode. The current passes 440-500 A 100-200 µs after the
  off command, and the BF enters its linear region about 600 µs after it at about 450-530 A, whatever I_off was. At 10 mΩ the current
  peaks earlier (762 A at 400 µs) and is down to 289 A at 600 µs.
- After that the gate settles near 2.8-3 V in the HO runs (Q4 at ground, BflowS swinging to -2.3 V, the Q12 re-enable mechanism)
  and the current tails off over about 1 ms.
- **No tested threshold reduces the stress, and no safe firmware threshold was found** (nine thresholds, one
  operating point, no thermal failure criterion). An I_safe current would need the BF to finish turning off before
  the short current rises, which takes a much faster gate path than R22 (the Q12 trip with 1 kΩ: 0.60 J at
  25 A; with BflowS-referenced 100 Ω: 0.5-9 mJ). The firmware also sees the current only at its sample rate, so in
  this fault it would read a stale low value.
- Leaving the BF on keeps it fully enhanced at low Vds: Q10's never-stopped run peaks at 150 W (0.24 V), and the
  Q12 stop1ms runs put 0.16-1.5 J into it up to the first fuse I²t, spread over milliseconds.
- In boost with the HV side below the battery and the BF conducting, the battery feeds it through the HS body diode,
  and PWM off does not stop that. HV below the battery is necessary for this, not sufficient: the firmware also sees
  it with an open input path (`boost-no-input`) and while `bf_pump` arms the BF from cold. In a normal trip
  with the HV side above the battery, the coil current commutates into the HV side and decays; that case was not
  simulated here.
- The EAS comparison is a proxy: avalanche heat at Tch 25 C initial versus linear-mode heat over 0.7-1.3 ms, with
  equal sharing assumed. Linear mode can concentrate current in a hot spot, so the proxy is not guaranteed conservative, and
  without the Zth curve (datasheet Fig. 8.13, not digitized) there is no Tj figure.

## Implications

**Firmware (fry/flat today).** `shutdownDcdc()` (`src/control/mppt.cpp`) and the reverse-current response open the BF
on every trip. In this fault that costs the BF 1.9-2.5 J at any trip current (Q13), against 0.16-1.5 J at low Vds when
it is left on until a fuse reaches its I²t. No tested trip current makes the firmware turn-off safer, so a current threshold is not a fix. A firmware rule could
only keep an already-enhanced BF on during an established battery-fed short (BF conducting, HV side collapsed below
the battery while boosting, high battery-loop current), stop PWM and leave the clearing to a fuse; HV below the
battery alone also occurs at an open input and during `bf_pump` arming, and those must keep opening the BF. Keeping
it on is temporary: converter disable stops the gate pump, so the gate holds its charge only for the R24 time
constant (about 29 ms), and the fault has to clear within that. Whether this beats opening depends on the HS (1.2-12 J
at its terminals from the short to the first fuse I²t, Q12) and on what clears the fault, so it is a decision for the
fuse and PCB options below, not a standalone fix.

**fry/flat (no PCB change).** A gPV fuse (1000 V DC, 10x38) in the panel lead at the converter:

- reaches its I²t before F1 in the model at every gPV size up to 25 A with PWM stopped after 1 ms (the 15 A size
  with the widest margin); as above, that is not proven selectivity;
- must still carry the string. US practice (NEC 690.8 and 690.9) sizes PV overcurrent protection at 1.25 x 1.25 =
  1.56 x Isc, below the module's maximum series fuse rating; other codes differ. The strings' Isc is not in this
  record; it decides the size. If F1 opens first after all, C10 sees the reverse bias above, which only a board
  change (the Schottky) removes.
- A 58 V MINI is not an option there: the fry string reached 76 V open circuit on the 12-03 meter check.

**Current schematic (PCB change).**

1. Comparator on the battery-loop shunt R26 (low side, BuckGND to GND, so ground-referenced; 0.5 mΩ in the current
   schematic: 50 A = 25 mV; a board with flat's effective 1 mΩ would see 50 mV),
   trip at 50 A or less, about 2 µs to action, latched, readable and clearable by the MCU. It disables the gate
   driver and turns the BF off.
2. BF turn-off referenced to BflowS (about 100 Ω gate to source), in place of or in addition to Q4/R22 to ground.
3. Schottky from ground to BflowS. Simulated demand: 99-135 A pulses at a trip, 171-196 A peak and 3.5-4.1 A²s
   (75-85 mJ) over about 1.65 ms when F1 opens. The part has to be qualified against that (surge rating, transient
   thermal impedance, starting Tj); the ST15100S here is only a SPICE model.
4. F3 at 625 A²s (25 A MINI 58 V) reaches its I²t before F1 in this model; it is only usable where the panel side
   stays below 58 V open circuit.

## Limitations

- Not measured. Model as in Q10: BF square-law fit, HS generic Level 1 (energies indicative), battery as R + L,
  ideal fast short.
- Fuse data: SPF clearing I²t from 20 kA tests and the 997's typical melting I²t from breaking tests, both applied as
  melting thresholds at 530-980 A; no tolerances. The melt instants are model comparisons, not clearing times.
- Fuse opening is an ideal switch plus a voltage clamp: a commutation experiment. Arc voltage, extinction and
  recovery are not modelled, so nothing here shows that F1 or a panel fuse interrupts at these voltages; F1's DC
  rating is 32 V.
- No thermal model: HS and BF energies are compared to datasheet ratings only. Per-die figures assume equal sharing.
- The comparator is ideal (threshold, 2 µs delay); noise immunity against the normal switching current (fry's
  battery current reaches tens of amps in normal operation) was not studied and sets the lowest usable threshold.
- Only the boost-at-night operating point (HS duty 0.62, panel side about 42 V) was run. The same battery path
  exists in buck whenever the BF is on; buck operating points were not re-run.
