*this document is an LLM generated placeholder*

# Battery-fed panel-side short: hardware options (SPICE, 2026-12-08)

Follow-up to [2026-12-07-boost-panel-short-spice.md](2026-12-07-boost-panel-short-spice.md) (Q10). Decks and scripts:
`~/dev/pv/ee/dcdc-tools/examples/fugu2-hs-short/` at 63d8ab38: `q12_hw_options.py`, `q12b_followup.py`,
`q12c_f1_open.py` (results in its untracked `out/q12*.csv`). Same model as Q10: as-built fry (HO-pumped BF gate,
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

The BF stays on (no firmware stop); the run reports when each I²t is reached in the panel path (the F3 position,
between the panel connector and Solar+) and in F1.

| Panel fuse I²t | Melts after (25 / 10 mΩ) | F1 melts after (25 / 10 mΩ) | First | HS energy to then | BF energy, Vds max |
|---|---|---|---|---|---|
| 401 (SPF 10 A) | 2.2 / 1.1 ms | 8.6 / 3.7 ms | panel | 1.2-1.8 J | 0.24-0.30 J, Vds 0.19-0.36 V |
| 505 (SPF 15 A) | 2.8 / 1.3 ms | | panel | 1.5-2.3 J | 0.30-0.39 J |
| 625 (MINI 58 V 25 A) | 3.5 / 1.6 ms | | panel | 1.9-2.9 J | 0.38-0.49 J |
| 1313 (SPF 20 A) | 7.3 / 3.2 ms | | panel | 4.0-6.4 J | 0.83-1.15 J |
| 2141 (SPF 25 A) | 11.9 / 5.1 ms | | **F1** | 4.7-7.5 J | 0.98-1.38 J |

Ranges span the HS with sync drive (lower) and body diode only (higher); the current-schematic pump (VDDB) gives the
same times. The input bank's dump into the short adds 36-50 A²s to the panel fuse within 50 µs, 6-12 % of the
smallest rating.

- **With the BF left on, the BF only conducts**: 0.2-1.4 J at Vds below 0.5 V until a fuse clears. The damaging step
  in Q10 was turning it off, not carrying the current.
- **The HS takes 1.2 J to 7.5 J**, in proportion to the fuse's I²t. Whether the two TO-220 FullPAKs survive that was
  not checked (no thermal model); a smaller fuse is the only lever on it.

### Clearing

A fuse is modelled as an ideal switch opening at its melt instant, its arc held as a clamp at 40-100 V. (An ideal
opening without the clamp gives kV spikes from the loop inductances, which no real fuse produces.)

- **Panel fuse (625 A²s, 530-770 A at opening):** the coil current moves into the input bank, which rises to 42-49 V
  (HS Vds at most 42 V, LS at most 49 V); the current is gone after 0.23-0.31 ms; the BF stays on at Vds below 0.3 V.
  Independent of the arc voltage. The fuse then holds about 49 V, inside the MINI's 58 V and 1000 A rating.
- **F1 (battery side):** the board side of F1 (Bat+, BflowS through the still-on BF) swings to −17 V (40 V arc) or
  −24 V (80 V arc) for about 0.2 ms. That reverse-biases C10 (electrolytic, on BflowS) and needs F1 to hold
  Vbat + 17-24 V = 43-50 V while clearing, above its 32 V DC rating.
- **A Schottky from ground to BflowS** (the deck's `schottky_bfs`, ST15100S model) clamps BflowS at −3.0 to −3.4 V;
  the coil current freewheels through it for about 1.65 ms. F1 then only needs to commutate against about
  Vbat + 3 V. The fuse voltage in these runs is the clamp level by construction, so the model does not show the arc
  itself.

## Fast hardware trip

A comparator stops PWM and turns the BF off 2 µs after the battery current crosses 25, 50 or 100 A (reached
83-151 µs after the short).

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
- **Up to 50 A the BF stays below breakdown**; at 100 A the bank takes about 40 A in avalanche (about 14 A per die
  with equal sharing, below the 50 A IAS) for 9 mJ. A trip threshold of 50 A or less keeps it out of avalanche.
- The Schottky adds little to the trip itself but is the same part that protects C10 and F1 in the F1-clearing case.

## Implications

**Firmware (fry/flat today).** `shutdownDcdc()` (`src/control/mppt.cpp`) and the reverse-current response open the BF
on every trip. For a battery-fed short at hundreds of amps that is the damaging step (Q10); leaving the BF on and
letting a fuse clear costs the BF about 1 J. A rule "do not open the BF while the battery-loop current is above
I_safe" would follow, but I_safe for the as-built 47 kΩ ground-referenced turn-off was not determined (Q10 only ran
it at hundreds of amps, and the normal backflow trips at a few amps work daily). That sweep is needed before any
firmware change; this record does not propose a value.

**fry/flat (no PCB change).** A gPV fuse (1000 V DC, 10x38) in the panel lead at the converter:

- clears before F1 if its I²t is well below F1's: 15 A (505 A²s) at both battery resistances, 20 A (1313 A²s) only
  at 25 mΩ (7.3 vs 8.6 ms) and not reliably at 10 mΩ (3.2 vs 3.7 ms);
- must still carry the string: the usual sizing is 1.56 x Isc. The strings' Isc is not in this record; it decides
  whether 15 A is possible. If the string needs 25 A, F1 clears first and the F1-clearing case above applies
  (C10 reverse bias, F1 beyond its voltage rating) without the Schottky, which needs a board change.
- A 58 V MINI is not an option there: the fry string reaches about 76 V open circuit.

**Current schematic (PCB change).**

1. Comparator on the battery-loop shunt R26 (low side, BuckGND to GND, so ground-referenced; 0.5 mΩ: 50 A = 25 mV),
   trip at 50 A or less, about 2 µs to action, latched, readable and clearable by the MCU. It disables the gate
   driver and turns the BF off.
2. BF turn-off referenced to BflowS (about 100 Ω gate to source), in place of or in addition to Q4/R22 to ground.
3. Schottky from ground to BflowS, rated for 100-150 A pulses at trip and about 800 A for a millisecond-scale
   F1-clearing freewheel (10 mΩ battery case).
4. F3 at 625 A²s (25 A MINI 58 V) clears before F1 in this model; it is only usable where the panel side stays below
   58 V open circuit.

## Limitations

- Not measured. Model as in Q10: BF square-law fit, HS generic Level 1 (energies indicative), battery as R + L,
  ideal fast short. SPF figures are clearing I²t used as melting I²t (conservative for melt time).
- Fuse clearing is an ideal switch plus a voltage clamp; real arc voltage and clearing time are not modelled. F1's
  behaviour above its 32 V rating is not modelled at all.
- No thermal model: HS and BF energies are compared to datasheet ratings only. Per-die figures assume equal sharing.
- The comparator is ideal (threshold, 2 µs delay); noise immunity against the normal switching current (fry's
  battery current reaches tens of amps in normal operation) was not studied and sets the lowest usable threshold.
- Only the boost-at-night operating point (HS duty 0.62, panel side about 42 V) was run. The same battery path
  exists in buck whenever the BF is on; buck operating points were not re-run.
