---
title: "Rect-cal signal"
sidebar_position: 9.1
description: "Size of the current signal rect-cal measures, the voltage and sense-path checks that protect it, and how switch-node ringing shapes the late side."
---

# Rect-cal signal

*Configuration: [`coil.conf`](../reference/config/coil.md), [`vconv.conf`](../reference/config/vconv.md)*

These are the measurement effects behind the [rectifier timing calibration](rect-cal.md) run.

## Signal size

With the LS held `Δt` past the inductor zero crossing, reverse current builds to
`V_o·Δt/L` and returns through the HS body diode at the slope `(V_i − V_o)/L`. The output loses

$$
\Delta I_{out} \approx \frac{f_{sw}\, V_o\, V_i}{2 L\,(V_i - V_o)}\,\Delta t^2 .
$$

With the LS turned off `Δt` early, the body diode carries the rest of the fall at the slope
`(V_o + V_f)/L`, and the output loses only `ΔI_out ≈ f_sw·V_f·Δt²/(2L)`, 60–90× less at `V_f` = 0.7 V. Both
terms are independent of the operating current: the peak is located by the curvature of the late side,
which is set by `L`, `V_i` and `V_o`. With 6.25 ns counts and `V_o` = 26.5–27.8 V:

| `L` | `V_i` | `I_out` at the calibration point | 50 counts late | 100 counts late | 200 counts late | 1.4× ideal | early side, 0.5× ideal |
|---|---|---|---|---|---|---|---|
| 56 µH | 51–70 V | 0.9–1.2 A | 1.4–2.1 mA | 5.8–8.3 mA | 23–33 mA | 140–186 mA | 2.5–4.7 mA |
| 80 µH | 62–78 V | 0.7–0.9 A | 1.0–1.2 mA | 3.8–4.8 mA | 15–19 mA | 118–139 mA | 2.6–3.7 mA |

A higher operating current widens the swept range in counts (the ideal window scales with the
peak current) but does not steepen the curve, so the calibration point stays at `0.55·M`. A sweep
that has not yet passed the zero crossing shows only the early side, a few mA in total, which is
within the noise of a short run.

These are lossless estimates. Measured late sides can be much steeper, and the early side can fall
across the sweep instead of rising by a few mA. The run therefore assumes neither the size of the knee nor a flat early side (see
[locating the zero crossing](rect-cal.md#locating-the-zero-crossing)).

## Voltage changes

In DCM at fixed HS the output current is
`D²·V_i·(V_i − V_o)/(2·f_sw·L·V_o)`. 1% of `V_o` changes it by about 1.5–2.2% (13–19 mA at the
calibration point), more than the signal within 100 counts of the peak. A step of the battery
voltage during one measurement window would therefore read as a current peak. Two measures keep
voltage changes out of the result:

- Every window current is scaled to the voltages of the settling window with that model,
  `I·g(V_i0, V_o0)/g(V_i, V_o)` with `g = V_i·(V_i − V_o)/V_o`.
- The averaged `V_o` of each step must lie within 0.2% of the mean of its two references, and
  `V_i` within 0.3%. The windows are equally spaced, so a linear drift passes this check and a
  step does not. A step that fails is measured again, up to 6 times per run, so a single bus
  transient costs about one second; the seventh failure ends the run (`V step`).
- A `V_o` reading that is off by more than 0.2% on both tries at the same LS, in the same direction and within
  0.2% of each other, while `V_i` passes, follows the LS window rather than the bus and ends the
  run at once (`sense follows LS`, see [sense path](#sense-path)).

The knee itself moves `V_i`. Reverse current lowers the power drawn from the panel by the
fraction `ΔI/I` of the measured (unscaled) output current drop, and on the PV curve
`ΔV_i/V_i = S·ΔI/I` with `S = |dV/dI|·I/V`, the panel's slope relative to its static
resistance. `S` is 1 at the MPP and smaller on the voltage-source side where the run operates:
about 0.05–0.07 at an `I_sc` of 1.5–2 A with 0.6 A drawn near a 76 V `V_oc`. There, a 160 mA knee
lifts `V_i` by 0.4%, and the next step by about 1%, so a fixed 0.3% limit rejects exactly the
signal the run looks for.

A step's `V_i` may therefore exceed its references by 0.3% plus
`0.25·ΔI/I`, but only upward and only by what the step's own measured current drop explains. A
model error cannot create that allowance: if the plant current does not follow `V_i` at all, the
raw current shows no drop and the limit stays 0.3%. `V_o` gets no allowance: the knee moves it by
`R_bus·ΔI`, under 0.1% for a 0.4 A knee on a 40 mΩ bus.

`V_i` of the reference windows must stay within 2% of the settling value (`Vin shift`): a cloud
lowers `V_oc` by about 2% for a 30% drop in irradiance. `V_o` may drift by up to 5% (`Vout
shift`): on a battery bus shared with other chargers and loads, `V_o` moves with their current,
independent of the run. A window whose voltage scaling factor `g(V_i0, V_o0)/g(V_i, V_o)` lies
outside 0.8–1.25 fails the run (`V shift`): the voltages may move the modelled current by at most a
25 % rise or a 20 % drop against the settling window.

These checks reject `V_o` dips of 0.3 % and more during the steps past the crossing.

## Sense path

Before the zero crossing the LS window can only raise `I_out` by the body-diode
loss it recovers, a few mA (0.3% of the current or less between 0.5× and 1× ideal), and reverse
current only lowers it. A current reading that climbs with the LS window therefore comes from the
sense path: switching noise coupled into a current and voltage monitor that samples during the LS
on-time. Such a monitor usually disturbs its voltage channel as well, so a run that trusts neither
reading is refused rather than corrected.

Once both of two consecutive coarse points up to the
ideal window read more than `20 mA + 0.4%·I` (`I`: the settling current) above the higher of the
first two points, the run ends with `Iout follows LS`. The bound grows with the current because
the diode loss does; the switch-node ring adds 10–15 mA on an 80 µH board and noise does not
scale. `rect-cal status` prints the largest rise and its bound.

## Switch-node ringing

While both switches are off, the inductor rings with the switch-node
capacitance `C` (FET output capacitances, driver and layout) at `Z_0 = √(L/C)`; the mechanism and
the field fits of `C` and `Q` are in [Switch-node ringing in
DCM](../lab/coil-inductance.md#switch-node-ringing-in-dcm). In DCM this is the ring around `V_o`
that ripples `I_out` against the duty. [DCM coil ringing](dcm-ringing.mdx) covers the tank and the
node capacitance per board.

When the LS turns off with a reverse current `I_r`, the node
swings up from 0 V; it reaches `V_i`, where the HS body diode clamps it and the remaining current
returns to the input, only if `I_r·Z_0 ≥ √((V_i − V_o)² − V_o²)`. A smaller reverse current rings
back into the inductor instead and is not lost. The steep part of the late side therefore starts a
fixed reverse current after the zero crossing, about 0.35 A at `V_i` = 78 V, `V_o` = 26.5 V and
`Z_0` = 126 Ω (80 µH, 5 nF), which is 170 counts of 6.25 ns.

The coil current left over from the
ring when HS turns on shifts the next switching period. This tilts the early side by a few mA and,
past the bend, makes the curve non-monotonic: the loss reaches a minimum about 250 counts past the
crossing, recovers, and turns into a gain around 1.2× ideal. The converter model with this node is
described in [vconv.conf](../reference/config/vconv.md#switch-node-ring).

HS also turns on into the ring. The coil current it finds there, up to about `±V_o/Z_0` depending on
the ring phase, adds to the peak current and moves the zero crossing by that current times `L/V_o`,
up to `±√(LC)`. The window `(V_i/V_o − 1)·HS` does not contain it. The phase follows the off-time
after the crossing, `T − HS·V_i/V_o`, so the shift differs at every operating point and no constant
offset can follow it. At the run's calibration point the crossing lies up to about 0.4 µs before
and 0.75 µs after the ideal window.

Holding the LS past the crossing changes the ring
current HS turns on into: with a negative ring current the output current bends up at the crossing;
with a positive one it stays flat past the crossing and bends down only at the clamp onset.

Two consequences follow for the run:

- A downward bend fit alone finds the steep loss, between the zero crossing and the clamp onset,
  and misses an upward bend at the crossing (see [locating the zero crossing](rect-cal.md#locating-the-zero-crossing)). Points past the
  loss minimum pull the fit far early, which is why the sweep stops one step after the first clear
  drop and the fit ends at the floor of the first dip. After the margin, the applied offset lands
  before the crossing.
- An LS longer than the off-time `(1 − V_o/V_i)·T` leaves reverse current in the inductor when
  HS turns on. The converter then runs as a synchronous buck backward from the battery, and the
  reverse current grows by several amperes within a few periods until the reverse-current guard
  clamps the LS. Because the calibration HS is set from the voltages before the ramp, while `V_i`
  rises toward `V_oc` afterward, this limit can sit at only 1.3× the ideal window, inside a
  0.5–1.4× sweep. The 90% cap keeps the sweep below it.

With the cap and the stop rule, the LS ends at most 2.5 µs past the ideal window, so the peak
reverse current is bounded by `V_o·2.5 µs/L` plus the LS turn-off delay: about 1 A at 80 µH and
1.5 A at 51 µH with `V_o` = 26.5 V. A sweep that stops one coarse step past the first clear drop
reaches about half of that.

