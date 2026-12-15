---
title: Substring count
sidebar_position: 5.32
description: "How the tracker learns the number of bypass-diode substrings from global sweeps, and what the learned count means for the peak scan's probe grid."
---

# Substring count

*Configuration: [`tracker.conf`](../reference/config/tracker.md), [`limits.conf`](../reference/config/limits.md)*

The [partial peak scan](peak-scan.md) places its probes on a grid of $n$ substring shares; the tracker learns $n$
from the [global sweeps](global-sweep.md).

The sweep runs from $V_{oc}$ down to the battery and passes every maximum. It records the local maxima of the smoothed
power below $0.93\,V_{oc}$ that have a dip on both sides: a maximum ends when the power falls below 0.92 times its peak,
and the next one starts when the power rises above 1.08 times the low in between. It keeps up to 6; a sweep with more is
noise and does not count. Once the [sweep verdict](global-sweep.md#sweep-verdict) passes, or no verdict was possible (a limiter, a landing that
timed out, a full battery; with `sweep_verify=0`: right after the sweep), the low-frequency loop (core 0) evaluates them within 3 s:

* The sweep's MPP must be one of the recorded maxima, and at least 5 % of `limits.conf::p_max`.
* The first recorded maximum with at least 60 % of the MPP power is taken as the full-string maximum. Maxima above
  it are ignored; this is where the start transient of the converter near $V_{oc}$ shows up on some boards.
* The lower maxima are those below the full-string maximum with at least 30 % of the MPP power. Without one, the
  sweep teaches nothing.
* The count is the largest $n$ in 2..6 for which every lower maximum lies between $m - 0.25$ and $m + 0.5$ shares of
  $0.82\,V_{oc}/n$ for a whole $m < n$. The window is asymmetric because a shaded maximum sits above its $m$
  unshaded shares (see [Partial peak scan](peak-scan.md)). If no $n$ fits, the sweep teaches nothing.

One sweep is enough. The count only grows: a sweep that fits a smaller $n$ changes nothing. The log shows
`scan: <n> bypass-diode substrings learned from the sweep`. Until a count is learned the scan is off, so an
unshaded string never scans.

A string can also be learned as a single peak, $n = 1$: two verified sweeps in a row, each with exactly one recorded
maximum that is the MPP, while no count is known. A flagged sweep in between starts the run again. A sweep without a
verdict (see above, or `sweep_verify=0`) does not count; it breaks the run too unless it recorded exactly one maximum that is
the MPP. The log shows `scan: single peak learned from 2 verified sweeps`. With $n = 1$ the scan stays idle and a
flagged single-maximum sweep is not [re-swept](global-sweep.md#sweep-verdict). A later sweep that shows shading still teaches a count
of 2..6, which replaces it.

The count is kept in `tracker.conf::pv_substrings` (1 = single peak). It is written once when it grows, as soon as a
flash write is safe (flash auto-suspend active, converter off, or below 5 W), and before any software restart (console, OTA, watchdogs).

Setting it to 0 (`set-config`) makes the converter learn it again after the next restart; until then the running count stays in
use. If the file already held 0 at boot, a count learned since then and not yet saved is still written over it, so set it
while the converter is off and restart right after. It is not meant to be set by hand otherwise.

The evaluation works on a copy of the maxima. If a new sweep or a scan starts while it runs, the sweep is dropped.

The grid of 6 shares also holds every multiple of 1/3, and lies within half a share of every multiple of 1/4 and
1/5. The count therefore says which probe grid to use, not how many substrings there are:

| Substrings | Learned | Effect on the scan |
|---|---|---|
| 6 | 6 | Probes at every maximum |
| 2 or 3 | 6 | Extra probes at sixths that hold no maximum |
| 4 | 5 (one substring shaded) or 6 (two) | Probes up to half a share off some maxima (1/4 and 3/4 with 6, 2/4 with 5) |
| 5 | 6 (one substring shaded) or 5 (two) | With 6, probes up to 0.4 of a sixth off the maxima |
| More than 6 | At most 6 | Probes off the maxima |

A probe off a maximum measures less power than the maximum gives, so a better maximum can be missed; an extra
probe costs a few hundred milliseconds. Neither causes a wrong move: the scan moves only to a probe that measured
more power than the operating point, and P&O then climbs from there.

Two unshaded cases can fake a count, both on the grid of 6:

* A cloud edge during a sweep fakes a lower maximum on the grid.
* A start transient between $0.9$ and $0.93\,V_{oc}$ with at least 60 % of the MPP power, followed by a hot-module
  MPP at or below $0.75\,V_{oc}$, looks like a shaded full string over its MPP. The transient is near-constant
  power, so at higher light it stays below 60 % of the MPP; the case needs low light and hot modules together.

The scan then runs on an unshaded string, probes, and stays; on a string of 6 substrings the count is right anyway.
