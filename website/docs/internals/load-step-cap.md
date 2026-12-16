---
title: Load-step cap
sidebar_position: 5.515
description: "How the charger predicts the highest cell on each BMS current frame and cuts the output current when a load switches off near cv_eoc."
---

# Load-step cap

*Configuration: [`charger.conf`](../reference/config/charger.md), [`mqtt.conf`](../reference/config/mqtt.md)*

The load-step cap limits the cell's ohmic step near the top of charge, alongside the [CV hold](cv-hold.md) and its
[approach](cv-hold.md#approach).

When a load that the converters cover switches off, its current moves into
the pack at once, between two cell frames. With a 30 A load the cell's ohmic
step alone is 40–65 mV. The BMS current frames arrive every few seconds, more
often than the cell frames, so on each current frame the charger predicts the
highest cell from the last cell frame.

## Cell prediction

$$v_{pred} = vcell\_high + R \cdot (ibat - ibat_{cell})$$

- $R$ is 1.5 mΩ per cell: in field data the cell moved by 0.8–2.3 mΩ times
  a pack-current step of 10 A or more within 1–5 s (median 1.37 mΩ).
- $ibat_{cell}$ is the current frame just before the cell frame. The two
  topics arrive independently, so a step between that frame and the next one
  may already be in the cell value. If the next frame is higher and the cell's
  rise since the previous cell frame exceeds $R$ times the current change up
  to $ibat_{cell}$ by at least half of $R$ times that step, $ibat_{cell}$ is
  the frame after the cell frame instead. The step counts once.
- If $ibat_{cell}$ is 4 A or more above the current paired with the previous
  cell frame, the cell's rise per ampere between the two cell frames
  (limited to 1.5–4.5 mΩ) replaces $R$ in the prediction until the next cell
  frame.

## Current cap

- If $v_{pred}$ is above `cv_eoc` + 10 mV, the charger caps the output
  current at once: the output current (or a lower active limit) less this
  converter's share (its output current over the pack current, at most 1) of
  the current above that level (converted with the measured R), never below 0.25 A. The cut is at most the
  rise in pack current since the current paired with the previous cell frame:
  a cell that is high without a step is left to the hold and approach loops.
- The cap takes each excess once per cell frame. Later current frames
  before the next cell frame cut only by what the excess has grown since.
  Before the second cell frame after a start there is no earlier pairing
  to bound the cut, and the cap does not cut.

The cap is separate from the approach and hold limits: the output current is
the lowest of them, and the cap never arms, disarms or replaces the approach
cut. Each later cell frame raises the cap by its room below `cv_eoc` + 10 mV,
converted with 1.5 mΩ: a cell 10 mV below `cv_eoc` frees about 13 A per cell
frame. The cap ends once it is more than 2 A above the converter's output
current.

## Run conditions

The prediction runs while the hold runs, and in bulk whenever the approach
could start: [CV hold](../guide/charging/lfp-charging.md#cv-hold) enabled or a
[balance run](../guide/charging/lfp-charging.md#top-balancing) due, a known
battery capacity (`bat_c`, or from the BMS with `bat_c=auto`), fresh BMS cell and current data, not terminated, not in a partial or cold
hold, not discharging.
Outside these conditions, and in PSU mode, the cap ends.

It does not cut during an MPP sweep, but a sweep that pulls the output current more than 2 A below the cap
ends it. It does not cut while this converter's output
current is zero, negative or unknown. It uses no Vout reading.

## Known limits

The cap can hold the cell below `cv_eoc`. With a true cell resistance below
$R$, or when a step that is already in the cell value rose by less than half
of $R$ per ampere, the prediction overestimates the cell and the cap cuts
more than needed.

In bulk the cap keeps the current below what the approach would allow until
the cell frames have raised it. While the cap limits the output, the hold and
approach loops see a lower output current and their limit follows it down, so
after the cap ends the current comes back at their rate.

In simulation with a cell resistance of 0.8–1.2 mΩ, 8 of 32 load-off runs
spent up to about 2 minutes longer below `cv_eoc` − 5 mV than without the
prediction.

The share assumes the pack current is the converters' output. With a load
still on the bus the pack current is lower, so each converter's share is
overstated: two converters can together cut up to twice the excess.

The cap acts on the first current frame after a step, so the ohmic step
itself lasts until then; [Overshoot limits](cv-hold.md#overshoot-limits)
gives the simulated peaks.
