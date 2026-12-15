---
title: Partial peak scan
sidebar_position: 5.3
---

# Partial peak scan

*Configuration: [`tracker.conf`](../reference/config/tracker.md), [`limits.conf`](../reference/config/limits.md), [`converter.conf`](../reference/config/converter.md)*

On a buck, once a global sweep has shown a partially shaded string, the partial peak scan checks the other local
maxima between [global sweeps](global-sweep.md) and moves to a better one. It is part of the [MPP tracker](mppt-tracker.md).

A string of modules with bypass diodes has one local power maximum per number of conducting substrings. When
the $m$ strongest of $n$ substrings conduct at their own MPP and the others are bypassed, the maximum sits near
$m$ unshaded substring MPP voltages, lower by the forward drops of the conducting bypass diodes. A maximum at
which weaker substrings also conduct sits higher: the stronger substrings carry the current of the weakest
one, above their own MPP voltage. Two 60-cell modules in series have $n = 6$. P&O climbs the maximum it starts
on and stays there until the next global sweep, even when another maximum is higher.

![P-V curves of an unshaded and a partially shaded string, with the recorded maxima, the share grid and the scan probes](img/mppt-tracker/pv-shaded.svg)

*Model: two 60-cell modules in series (6 substrings with bypass diodes), two substrings at 40 % irradiance.
(a) The sweep records the maxima below $0.93\,V_{oc}$; on the grid of $m \cdot 0.82\,V_{oc}/6$ they fit
$n = 6$. (b) A scan from the 65 V maximum probes $0.97\,m\,s$ for $m$ = 3 to 5, skips $m$ = 1 and 2 by the
current bound (step 2 below) and moves to $m = 4$.*

## Scan sequence

`PeakScan` (`src/control/peak_scan.h`) probes one voltage per candidate maximum. It needs a buck converter (no-op on
boost) and the number of substrings $n$, which it learns from the global sweeps ([substring count](#substring-count)).

It runs in tracking mode only: no limiter, sweep, fade or rect-cal run, no manual, PSU or PV emulator mode, the converter
on and not stale near full. During a charge hold it also runs once 60 s pass without a limit other than a touch (the
input limits the output). The power must be above 5 % of `limits.conf::p_max`, or above 1 % of it in
[rising light](#rising-light). A scan has these steps:

1. Candidates: the unshaded substring share is estimated as $s_0 = k\,V_{oc}/n$. $V_{oc}$ is the input voltage at the
   start of the last global sweep (converter off). $k = V_{mpp}/V_{oc}$ is taken from the sweep's maximum when it lies
   in 0.74..0.86 (an unshaded string); otherwise the last value is kept (0.84 at start). The operating point is assigned
   to the nearest multiple $m_0$ of $s_0$.

   $V_{in}/m_0$ overestimates the share when weaker substrings conduct at the operating point, and $s_0$ misses
   heating since the sweep and the spread of $V_{mpp}/V_{oc}$. The scan uses their mean $s = (V_{in}/m_0 + s_0)/2$.
   The higher candidates have an exception: if $k$ was taken from a sweep and $V_{in}/m_0$ is more than 4 % below
   $s_0$, the string has heated since that sweep, and they use $V_{in}/m_0$ alone.

   A lower candidate ($m < m_0$) is placed at $0.97\,m\,s$, on the flat low-voltage side of
   its maximum. A higher one ($m > m_0$) is placed at $1.015\,m\,s$: it includes substrings weaker than any at the
   operating point, which lifts it above $m$ shares, and below such a maximum the power falls about in proportion to the
   voltage (the weak substring limits the current).

   A candidate above $0.95\,V_{oc}$ is skipped. So is one below the scan floor, unless it qualifies for a probe
   at the floor (below). The scan floor is 1.05 times the input voltage floor: the input undervoltage limit, and on a
   buck the start ratio of the low-side minimum pulse, about $1.2\,V_{out}$. Where the last sweep ran lower, the
   floor drops to the Vin at the end of that sweep, scaled by the present $V_{out}$ over the one then, but never
   below the input voltage floor itself. This keeps a shaded peak that the sweep found just above the input voltage
   floor within the scan's reach.

   A lower candidate whose $0.97\,m\,s$ lies below the scan floor is probed at the floor when the floor is below
   $(m + 0.5)\,s$. A maximum of $m$ substrings can sit up to half a share above $m$ shares (the window the
   substring count is learned with), so part of it may still lie above the floor. At most one candidate
   qualifies: the next one up sits at $0.97\,(m+1)\,s$.

   The typical case is a morning on which a sweep in dim, even light ended at the input voltage floor. A candidate
   then lands a few tenths of a volt below the floor while its maximum lies 2 to 3 V above it and grows to several
   times the tracked power.
2. A lower candidate ($m < m_0$) delivers at most $m\,s$ (or its probe voltage, if higher: a probe at the floor)
   times the largest current seen since the last sweep
   (the sweep passes every maximum; the probes of later scans count too). If that is below the present power
   plus the margin, the candidate is skipped. On an unshaded string in steady full sun this skips every candidate, and
   no scan runs (only the [near-point probes](#near-point-probes), once per period). In
   [rising light](#rising-light) the bound is not applied.
3. The scan holds the operating point, waits for the power filter to settle (`powerSettleMs()`, at most 1 s),
   and averages the power for 100 ms ($P_0$). It then steers $V_{in}$ to each candidate in turn (duty
   $D\sqrt{V_{in}/V_c}$ each loop tick, at most the fade step), settles, and averages again. If $V_{in}$ reached
   the target within 1 % and then swings more than 2 % away again, the probe travels and settles again. Such an
   overshoot shows at low power, where $V_{in}$ follows the duty slowly. Each measurement also
   waits until the low side has faded back in (see [schedule and cost](#schedule-and-cost)). Finally it returns
   to the start point and measures $P_0'$. A scan that is not done after 30 s ends at the start point.
4. Each probe is compared with $\max(P_0, P_0')$, so a change of irradiance during the scan cannot make a probe
   look better. If $P_0'$ differs from $P_0$ by more than 15 %, the light changed too much and the scan keeps
   the start point. Otherwise the best probe wins if it beats the reference by 3 %; the converter moves there,
   and P&O restarts in fast mode towards higher $V_{in}$, with a new MPP record. If no probe wins, the tracker
   continues where it was, in the same mode.

## Scan log

Each scan starts with the line `scan: floor <V>V, share <s>V, m0 <m0>, m1.. <codes>`: the scan floor, the share
$s$, the operating point's $m_0$, and one character per candidate $m = 1..n$:

| Code | Candidate |
|------|-----------|
| `+`  | probed |
| `o`  | the operating point's own maximum ($m_0$) |
| `F`  | below the scan floor, probed at the floor |
| `f`  | below the scan floor, skipped |
| `v`  | above $0.95\,V_{oc}$, skipped |
| `i`  | skipped by the current bound (step 2) |

The log then shows each scan as `scan: P <P0>-><P0'> W at <V>V, <n> probes, best x<ratio> at <V>V[ (light changed)|, moving][, heat]`, followed by `scan: all <V>Vx<ratio>...` with every probe and its ratio to the reference. `heat` marks a scan whose higher candidates used the heating exception. The probe list is a line of its own so that the control loop only queues the values; the log formats them later on the other core.

A scan that ends before its verdict, or whose move to the winner (`go`) is cut short, logs `scan: aborted|reset|timed out|ended by sweep at <V>V in <phase>[ (return pass)]`. `<V>` is the scan's start Vin, or in a sweep's return pass the probe it was on. The reason is one of:

* aborted: a limiter ends it;
* reset: a mode change;
* timed out: after 30 s;
* ended by sweep: a global sweep starts.

## Rising light

The current bound of step 2 goes stale when the light rises on some substrings and not on others. A typical case
is morning shade on part of a string: the sweep runs in dim, even light, and the operating point sits on the
full-string maximum. As the sun comes up, the unshaded substrings brighten, but the shaded ones limit the current
at the operating point. The largest current seen stays near the shaded substrings' current, so a lower maximum
that already gives several times the power is skipped.

A scan therefore counts as being in rising light when the power is more than 15 % above a reference. After a
sweep the reference is its MPP, or the power 5 s into tracking if that is higher (light that rose during the
sweep). A scan that moves raises it to the power of the probe it moves to. A scan in rising light:

* skips the current bound of step 2 and probes every reachable lower candidate;
* runs down to 1 % of `limits.conf::p_max` instead of 5 %;
* raises the reference to its end power if it stays, the light held steady and no probe came within 6 % of the
  operating point, so the next scan in rising light needs another 15 % rise. A scan with no candidate (near-point
  probes only) raises it too.

A scan in rising light that the light change check rejected, or whose best probe came within 6 %, keeps the
reference. A re-scan 60 s later (a probe within 6 %, or a start off the reference; see
[schedule and cost](#schedule-and-cost)) then runs in rising light again, also below 5 % of `p_max`. That holds once per rise: if the re-scan also ends steady with a probe within 6 %, it raises
the reference. Outside rising light no scan runs below 5 %, so neither does that re-scan.

The probes of a scan in rising light count as currents seen in step 2. A lower maximum that a probe found about as
bright as the operating point, or brighter, therefore stays a candidate in the following scans once the light stops
rising.

In falling light (dusk, a cloud) the power stays below the reference, so the power threshold stays at 5 % and the bound
applies. On an unshaded string the rising-light scans find nothing and only cost their probes. Between two
sweeps, a rise from $P$ to $P'$ adds at most about $\log(P'/P)/\log 1.15$ of them, plus the re-scans.

The detector sees only the power at the operating point. That power is limited by the shaded substrings, so it
rises only if their light rises too, for example with diffuse light in the morning. If the shaded substrings stay
as dark as at the sweep while the others brighten, the power stays below the reference, no scan in rising light
runs, and the lower maximum is found only by the next global sweep.

## Near-point probes

With `scan_near_v` above 0 (default 2 V), each scan first measures the start point ($P_a$), then probes
$V_{in} \pm$ `scan_near_v` around it, each with the same settle and 100 ms average, before it measures $P_0$. A
side below the scan floor or above $0.95\,V_{oc}$ is skipped; with both skipped, no near
probe runs. Each side is compared with the start power interpolated linearly between $P_a$ and $P_0$ in
measurement order, so a steady change of irradiance during the probes does not bias the ratio. The log line is

```
scan near: v0 <V> V, -<dV>V x<ratio>, +<dV>V x<ratio>, ref <Pa>-><P0> W[, drift][, near only][, moving -|+]
```

with `n/a` for a skipped side. `drift` marks a run whose $P_a$ and $P_0$ differ by more than 1 % of their mean;
its ratios are less certain. A ratio above 1 on one side means the operating point sits off the local maximum,
on the other side of it: `+<dV>V` above 1 means below $V_{mpp}$. At the maximum both ratios lie slightly below 1
(the curvature over the offset, about 1 % at 2 V on a 70 V string).

When a scan is due by its period (`scan_interval`) but no candidate is left (step 2, an unshaded string in full
sun), the near probes run alone, marked `near only`, and the tracker then continues at the start point, or at the
probe a [near move](#near-move) picks. A scan due by the trigger without candidates runs nothing, so near probes run at
most once per period, or every 60 s while near moves walk the operating point.

The candidates take precedence: the probes take no part in the best probe, the 15 % light-change check or the
move to another maximum. They end at the start point if not done 30 s after the scan started; the scan's own
30 s timeout starts after them, so the rest of the scan runs as without them, about three probe times later.

### Near move

A near probe also moves the operating point when all of these hold:

* its power beats both start readings, $\max(P_a, P_0)$, by more than 0.5 %;
* the other side does not reach that start power;
* $P_a$ and $P_0$ agree (no `drift`);
* no candidate wins, and the light held over the candidates (the 15 % check).

The log line then ends with `moving -` or `moving +`. The scan steers to that side, and P&O restarts there in fast
mode with a new MPP record, heading the same way (towards higher $V_{in}$ after `+`, lower after `-`). With
`scan_interval` above 60 the next scan is due 60 s later, so the operating point walks in `scan_near_v` steps for as long as the slope holds. After a scan
whose best candidate stayed more than 6 % below the start point, it is due after the full period instead, unless that
scan started off the reference (see [schedule and cost](#schedule-and-cost)). At the maximum both ratios lie below 1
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

## Substring count

The sweep runs from $V_{oc}$ down to the battery and passes every maximum. It records the local maxima of the smoothed
power below $0.93\,V_{oc}$ that have a dip on both sides: a maximum ends when the power falls below 0.92 times its peak,
and the next one starts when the power rises above 1.08 times the low in between. It keeps up to 6; a sweep with more is
noise and does not count. Once the [sweep verdict](global-sweep.md#sweep-verdict) passes, or a limiter prevented the verdict (with
`sweep_verify=0`: right after the sweep), the low-frequency loop (core 0) evaluates them within 3 s:

* The sweep's MPP must be one of the recorded maxima, and at least 5 % of `limits.conf::p_max`.
* The first recorded maximum with at least 60 % of the MPP power is taken as the full-string maximum. Maxima above
  it are ignored; this is where the start transient of the converter near $V_{oc}$ shows up on some boards.
* The lower maxima are those below the full-string maximum with at least 30 % of the MPP power. Without one, the
  sweep teaches nothing.
* The count is the largest $n$ in 2..6 for which every lower maximum lies between $m - 0.25$ and $m + 0.5$ shares of
  $0.82\,V_{oc}/n$ for a whole $m < n$. The window is asymmetric because a shaded maximum sits above its $m$
  unshaded shares (see above). If no $n$ fits, the sweep teaches nothing.

One sweep is enough. The count only grows: a sweep that fits a smaller $n$ changes nothing. The log shows
`scan: <n> bypass-diode substrings learned from the sweep`. Until a count is learned the scan is off, so an
unshaded string never scans.

A string can also be learned as a single peak, $n = 1$: two verified sweeps in a row, each with exactly one recorded
maximum that is the MPP, while no count is known. A flagged sweep in between starts the run again. A sweep without a
verdict (limiter, `sweep_verify=0`) does not count; it breaks the run too unless it recorded exactly one maximum that is
the MPP. The log shows `scan: single peak learned from 2 verified sweeps`. With $n = 1$ the scan stays idle and a
flagged single-maximum sweep is not [re-swept](global-sweep.md#sweep-verdict). A later sweep that shows shading still teaches a count
of 2..6, which replaces it.

The count is kept in `tracker.conf::pv_substrings` (1 = single peak). It is written once when it grows, as soon as a
flash write is safe (flash auto-suspend active, converter off, or below 5 W), and before a console restart.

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

## Schedule and cost

A scan starts in these cases:

- every `scan_interval` seconds (default 300) after the last scan or sweep;
- with `scan_interval` above 60, also 60 s after a scan that stayed (also one rejected as "light changed") but whose
  best probe came within 6 % of the reference: under clouds the ratio between two maxima changes, and a probe taken in
  a cloud can miss a maximum that wins in the sun;
- with `scan_interval` above 60, also 60 s after a scan that stayed and started while the operating point was off the
  reference (the trigger condition below, whatever made the scan due): a shadow still spreading can leave a lower
  maximum half grown at the first scan. The re-scan starts at the new reference, so it repeats only while the point
  keeps moving off it (a near move counts as staying, a move to another maximum does not); at most one scan per minute, as the trigger below allows;
- with `scan_trigger=1`, also when for 15 s without interruption $V_{in}$ is more than half a substring share away
  from the voltage after the last scan, or the power is below 70 % or above 140 % of the power then. The power must
  also have stayed within ±10 % for the last 5 s, and the last scan must be at least 60 s ago.

A passing cloud changes the power by more than that every few seconds, so most cloud edges do not trigger a scan; a
shadow that moves across the string over minutes does.

A scan due during a flash operation starts once the operation has finished, because the scan start runs from flash.

A flagged sweep can start a scan as soon as the reference is taken, without a trigger (see
[Sweep verdict](global-sweep.md#sweep-verdict)).

A limiter that becomes active during a scan ends it, and the duty fades back to the start point; there P&O carries
on as after a completed scan (as after the 30 s timeout). A limiter that only touches the duty through its D term
(released within 250 ms, not past its limit) pauses the scan instead: the current probe travels and settles again. A change of
operating mode (manual, PSU, PV emulator, MPPT) drops a running scan and its reference; PSU and PV emulator mode keep
their own regulation.

Apart from the low-side hold described next, each probe takes about 2.6 s at most: up to 1.5 s to reach its voltage
(within 1 %), the power filter settle (at most 1 s) and 100 ms of averaging.

The travel to a probe above the operating point lowers the duty in steps that add up to a low-side drop to its minimum
pulse ([cumulative decrease](diode-emulation.md#cumulative-decrease)). Until the low side has faded back in, part of
the coil current freewheels through its body diode and the output power reads low (0.5 to 0.9 % in the simulator),
enough to miss a better maximum close to the 3 % margin. With sync rect on (not forced PWM), the settle time therefore
restarts while the low-side command is more than `pwmMax/64` below its limit; this adds the fade-in time to such a
probe.

A scan measures the reference, up to 5 candidates and the start point again, plus the two near-point probes. One that
is not done 30 s after the near-point probes ends at the start point. The cost is the power given up at the probes
plus the travel between them.

A lower probe aims at the flat low-voltage side of its maximum; from a maximum at which shaded substrings conduct it
can land a few percent above it and still reads within about 5 % of its power. A higher maximum sits above its $m$
shares, and below it the power falls about in proportion to the voltage, so its probe aims at $1.015\,m\,s$. A probe
still reads a few percent below its maximum, so with the 3 % margin a maximum less than about 5 % above the operating
point is often not taken.

Heating since the sweep lowers every maximum, while $s_0$ keeps the cold share. After a drop of about 10 % in
$V_{oc}$, the mean share would put a higher probe on the steep high-voltage side of its maximum, where it misses a
move. Hence the heating exception in [step 1](#scan-sequence). It needs a learned $k$: with the fallback, a share below $s_0$ is as likely
a string with a lower $V_{mpp}/V_{oc}$, whose higher maxima sit well above $m$ shares, and there the mean places the
probe better.
