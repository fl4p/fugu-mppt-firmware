---
title: Near-point probes
sidebar_position: 5.31
description: "How each partial peak scan probes Vin ± scan_near_v around the operating point, and when a near probe moves it."
---

# Near-point probes

*Configuration: [`tracker.conf`](../reference/config/tracker.md)*

The near-point probes are the first step of each [partial peak scan](peak-scan.md): they test whether the operating
point sits off its own local maximum.

With `scan_near_v` above 0 (default 2 V), each scan first measures the start point ($P_a$), then probes
$V_{in} \pm$ `scan_near_v` around it, each with the same settle and 100 ms average, before it measures $P_0$. A
side below the [scan floor](peak-scan.md#scan-sequence) or above $0.95\,V_{oc}$ is skipped; with both skipped, no near
probe runs. Each side is compared with the start power interpolated linearly between $P_a$ and $P_0$ in
measurement order, so a steady change of irradiance during the probes does not bias the ratio. The log line is

```
scan near: v0 <V> V, -<dV>V x<ratio>, +<dV>V x<ratio>, ref <Pa>-><P0> W[, drift][, near only][, moving -|+]
```

with `n/a` for a skipped side. `drift` marks a run whose $P_a$ and $P_0$ differ by more than 1 % of their mean;
its ratios are less certain. A ratio above 1 on one side means the operating point sits off the local maximum,
on the other side of it: `+<dV>V` above 1 means below $V_{mpp}$. At the maximum both ratios lie slightly below 1
(the curvature over the offset, about 1 % at 2 V on a 70 V string).

When a scan is due by its period (`scan_interval`) but no candidate is left (all below the scan floor, above $0.95\,V_{oc}$ or cut by the current bound of
[step 2](peak-scan.md#scan-sequence), as on an unshaded string in full sun), the near probes run alone, marked `near only`, and the tracker then continues at the start point, or at the
probe a [near move](#near-move) picks. A scan due by the trigger without candidates runs nothing, so near-only runs happen
at most once per period, or every 60 s while near moves walk the operating point. With candidates, the near probes
run in every scan.

The candidates take precedence: the probes take no part in the best probe, the 15 % light-change check or the
move to another maximum. They end at the start point if not done 30 s after the scan started; the scan's own
30 s timeout starts after them, so the rest of the scan runs as without them, about three probe times later.

## Near move

A near probe also moves the operating point when all of these hold:

* its power beats both start readings, $\max(P_a, P_0)$, by more than 0.5 %;
* the other side does not reach that start power;
* $P_a$ and $P_0$ agree (no `drift`);
* no candidate wins, and the light held over the candidates (the 15 % check).

The `scan near` line ends with `moving -` or `moving +` once the first three hold; it is logged before the candidates
are probed, so whether the point moves is settled by the scan's verdict. The scan then steers to that side, and P&O restarts there in fast
mode with a new MPP record, heading the same way (towards higher $V_{in}$ after `+`, lower after `-`). With
`scan_interval` above 60 the next scan is due 60 s later, so the operating point walks in `scan_near_v` steps for as long as the slope holds. After a scan
whose best candidate stayed more than 6 % below the start point, it is due after the full period instead, unless that
scan started off the reference (see [schedule and cost](peak-scan.md#schedule-and-cost)). At the maximum both ratios lie below 1
and nothing moves.

The near move is a backstop for P&O on a flat-topped curve. A slow-mode step moves $V_{in}$ by about 0.03 V per
decision and changes the power by a tenth of a watt or less, below the noise of a 500 ms average of about 0.4 W at
450 W. P&O still climbs there, because its reference power only moves when a change exceeds the threshold, so small
steps add up. A systematic reading error stops it, though. The near probes span twice `scan_near_v` and average each
point after settling, so they resolve a slope of a fraction of a percent per volt.

In the field, a converter with an unfiltered output voltage sense sat 2 to 8 V below its MPP for tens of minutes
at 300 to 580 W. Its `+2.0V` ratios read 1.01 to 1.04; those of a second converter on the same code stayed below 1.01.
The cause was the duty-dependent voltage reading described under [Power signal](perturb-observe.md#power-signal). In the simulator,
with P&O frozen 2.6 V below the MPP, one near move restores 99.9 % of the MPP power, against 99.1 % without it.
