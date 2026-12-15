---
title: LS minimum pulse
sidebar_position: 8.1
description: "Why the low-side minimum pulse of a buck pumps current from the output into the input near a unity voltage ratio, and the start, Vin-floor and stop rules that keep the converter below that ratio."
---

# LS minimum pulse

*Configuration: [`board.conf`](../reference/config/board.md), [`limits.conf`](../reference/config/limits.md)*

In [diode emulation](diode-emulation.md) the LS of a buck still gets a minimum pulse every period. Near a unity
voltage ratio that pulse can make the converter pump current from the output into the input.

A buck issues at least `pwmRectMin` (the bootstrap refresh `boot_refresh_ns` plus the HS→LS
dead time, `t_min`) of LS on-time every period, also in DCM and with sync rect off. When the
ideal window is shorter, the pulse drives the coil current negative by `V_o·δ/L`, where `δ` is
the part of the pulse after the zero crossing. After the LS turns off, that current drains
through the HS body diode into the input at `(V_i − V_o)/L`, which takes `δ·M/(1 − M)`. The
drain fits into the period only while

$$
\frac{t_{min}}{1 - M} \le T \quad\Leftrightarrow\quad M \le M_c = 1 - \frac{t_{min}}{T},
$$

independent of the HS on-time. Above `M_c` the reverse current carries over into the next
period and grows by `V_i·T·(M − M_c)/L` per period: the converter runs as a boost from the
output into the input.

With a source that can sink current (a battery bus, a sinking supply)
the mean current settles only where the loop resistance limits it, `≈ −V_i·(M − M_c)/R`,
which is tens of amps a few percent above `M_c`. One percent above `M_c` the current
falls by about 4 A per millisecond (`V_i` 29 V, `L` 76 µH), so no sensor-based reaction can
follow the pump once it runs. A panel limits it by rising in voltage until `M` is back at `M_c`.
With the defaults (`boot_refresh_ns` 2 µs at 39 kHz) `t_min/T` is 7.8 to 8.6 % depending on
the dead time, so `M_c` ≈ 0.914–0.922.

Below `M_c` the pulse's reverse current drains within the period. The mean output current
is still negative when the pulse exceeds twice the ideal window, i.e. at
`t_HS < t_min·M/(2(1 − M))`; that current is bounded, about `V_o·t_min²/(2·L·T·(1 − M))`
and does not grow. Near `M` 0.89 this lossless upper bound is 0.24–0.29 A on an 80 µH coil and
0.37–0.45 A on 51 µH (`V_o` 27 V, 0 to 200 ns dead time); the board models, with losses, give 0.2–0.3 A.

The firmware keeps a buck in DCM (diode emulation, not forced PWM) below `M_c` from the
measured voltages:

| | ratio `V_out/V_in` (readings) | defaults, dead time 0 / 200 ns |
|---|---|---|
| stop | `M_stop = (1 − (t_min + T/32)/T) · 0.99/1.01` | 0.873 / 0.865 (`V_in` < 1.145 / 1.155 `V_out`) |
| start, `V_in` floor | `M_stop − 0.02` | 0.853 / 0.845 (`V_in` > 1.172 / 1.183 `V_out`) |

The factor `0.99/1.01` is the worst-case ratio error of two voltage readings with 1 % error
each (`V_out` read low, `V_in` read high). `T/32` (0.031 in `M`) is a further margin for
reading errors beyond that: an output voltage sensor can read 1.1–1.7 % low while the
converter switches. The ring current that a DCM period leaves in the coil at HS turn-on moves
the zero crossing by only about 0.002 in `M`. With both readings at their 1 % limit the
highest true ratio the stop admits is 0.891 with no dead time and 0.883 with 200 ns, 0.03 below
`M_c`.

- **Start:** a buck starts only below the start ratio, in addition to `V_in > V_out + 1 V`
  outside PSU and PV emulator mode (start-block reason `minpulse-M`). In PSU and PV emulator mode the larger of `V_out` and
  the setpoint counts, so a setpoint at or above `M_start·V_in` does not start. A manual duty
  (`dc`) start, including the restart after a backoff, follows the same rule.
- **`V_in` floor:** while the converter is in DCM, the input-voltage controller holds
  `V_in ≥ V_out / (M_stop − 0.02)` (in addition to `limits.conf::vin_min`). A sweep that
  reaches the floor ends there like at any other limit, and the tracker stays on the floor
  while the panel's MPP is below it. The floor appears as limiter index 0 (`Vin`). The
  input-voltage controller's derivative memory is reset when the floor comes or goes, so the
  setpoint step is not taken as a voltage change.
- **Stop:** the converter stops with a 5 s backoff (reason `minpulse-M`) when, in DCM,
  either the ratio reaches `M_stop`, or it is above the start ratio while the averaged output
  current of the physical current sensor (Iout, or Iin when Iout is virtual) is below −0.05 A (a source the
  floor cannot move). Both are evaluated on the
  averaged voltages and need 4 consecutive fresh `V_out` samples, except when the minimum
  pulse becomes exposed (DCM entered from CCM, or forced PWM disengaging) with the ratio already at `M_stop`:
  then the pump is already running and the stop is immediate. After the stop, the start ratio applies again.

In CCM the coil current covers the LS window and none of this applies; a converter in CCM
near unity ratio keeps running until the current drops into DCM, where it stops at once if
the ratio is at or above `M_stop`.

Limits of the protection: the margin between `M_stop` and `M_c` is about 1.6 V of `V_in` at a
27 V output, about 1 V with both readings at their 1 % error limit. A stiff source that steps across it faster than the averaged readings follow
(about `hv_v_filt_len` or `lv_v_filt_len` samples of the voltage filter, default 10, plus 4 samples) pumps until the stop, at the
resistive level above.

A converter that leaves CCM above `M_c` (a stiff input falling while the
HS runs at its maximum, which is about `1 − t_min/T`) pumps until the averaged current marks
DCM. The bounded negative current at short HS times below the start ratio
remains (a sweep starting from zero duty passes through it). A boost has no rect minimum
pulse (`pwmRectMin` is 0) and is not affected.
