---
title: Global sweep
sidebar_position: 5.1
---

# Global sweep

*Configuration: [`tracker.conf`](../reference/config/tracker.md), [`limits.conf`](../reference/config/limits.md), [`converter.conf`](../reference/config/converter.md)*

The global sweep ramps the duty from 0, records the maximum power point (MPP), then fades or returns to it and hands over to
[perturb & observe](perturb-observe.md). It is the first [phase](mppt-tracker.md#phases) of the [MPP tracker](mppt-tracker.md).

A sweep (`startSweep()` in `src/control/mppt.cpp`) runs these steps:

1. It disables the converter, clears the fade target, and resets the voltage and current PD controllers.
2. It starts a sensor calibration. The periodic re-sweep doubles as periodic calibration. After a failed
   calibration the next sweep skips it and runs on the old zero offsets, so a persistent failure does not block
   every start.

   The current zeros then hold until the next calibration. At night a sweep never starts, so the converter
   re-takes them on its own once it has been off for 10 min with Vin below Vout and the backflow switch open, and
   again every 3 h while that holds. A failed idle re-zero keeps the old zeros without a backoff, and the next
   sweep still calibrates.
3. Once calibration is done, it raises the duty each tick. `sweep_speed` caps the step, and the distance to the
   nearest limit scales it, so the ramp slows down when approaching a Vout, current or power limit. At the default
   `sweep_speed` 4 the plain ramp covers the whole duty range in 10 s. The Vin floor does not slow it: the sweep ends
   when Vin crosses the floor.

   The power limit's slow-down scales with $1 - P/P_{max}$, so at 70 % of `p_max` the ramp runs at 30 % speed. Past
   the MPP the power falls as the duty rises and cannot reach the limit. There the slow-down is off while the power is
   below 90 % of the captured MPP and that MPP is below 90 % of the power limit; the speed-up of step 4 still fades
   with the power. A second peak that climbs back towards the MPP turns the slow-down back on.
4. Over every 1/128 of the duty range, or each move of Vin by $V_{oc}/256$, the sweep measures how far Vin moved.
   Where Vin moved less than Voc over the whole duty range would, the step grows by up to `sweep_pace` (default 4,
   1 = off, at most 8), so the ramp runs at a more even pace in Vin: fast near Voc, where the converter barely draws
   current, and on the flat high-duty end towards the floor. The steep stretch past the MPP keeps the plain step. The
   speed-up fades out between no load and half the power limit, and a Vout that moves without a battery holding it
   (open output) turns it off.

   The sensor filters lag the ramp, so the speed-up is also bounded by their delay: the ramp may move at most 1/64 of
   the duty range per filter delay $\tau = (\text{span} + 1) / f_s$ of the slowest of Vin, the power current and the
   power voltage (median-of-5 plus a two-pass EWM; a [ripple comb](signal-filters.md#ripple-comb) adds half its
   window $L$ to the span). At the base step (`sweep_speed` 4, 10 % of the duty range per
   second) this allows a speed-up of $0.156 / \tau$ [s]: 3.8 at 512 sps and span 20, the full 4 at 1470 sps, 1.1 at
   450 sps and span 60, and none at 125 sps and span 60.
5. In dim light the input capacitance matters. While Vin falls, the input caps discharge into the converter, and the
   measured power is the string's plus $C_{in} V \, |dV/dt|$: 1 mF at 50 V and 40 V/s adds 2 W to a 4 W string. Over
   the same window the sweep keeps this term under 5 % of the measured power by slowing the ramp, down to 1/32 of the
   base step, once the power reaches `sweepMinPower()` (step 6). $C_{in}$ is `converter.conf::c_in` (default 1 mF).
   It should match the board's real input capacitance, that is, the input capacitors fitted, which differ between builds.
6. It records the sample with the highest power, less the discharge term, as the MPP, with the smoothed Vin (filtered
   like the power, so with equal filters the two refer to the same moment) and the local Vin slope per duty count. It ignores samples
   below 0.2 % of `limits.conf::p_max` (2 W at 1 kW, `sweepMinPower()`), so a sweep in marginal light cannot "peak"
   at a near-maximum-duty phantom point.

The sweep stops as soon as any limiter produces a control mode (CV, CC, or CP), including the bounce at the maximum
duty. The captured MPP duty becomes the target, and the loop fades to it with a bounded step before handing over to
P&O. A bright sweep on a buck that recorded two or more local maxima takes the [return pass](#return-pass) instead
of the fade.

At the end of a sweep, the firmware writes "MPP Scan done" to the LCD and logs
`Stop sweep <s>s mode=<mode> (lim=<i> tgt=<target> act=<actual>) PWM=<duty> MPP=(<W>,<duty>,<V>)`. `lim` is the
index of the limiter that was active when the sweep ended (the [`cv_lim_idx`](../reference/telemetry-fields.md#cv_lim_idx)
numbering) with its target and actual value. A sweep that ended at the duty bound with no limiter active logs
`lim=-1 tgt=nan act=nan`.

On a buck with the backflow switch open, a sweep that reaches the conversion-ratio limit (Vin near Vout) with less
than 0.05 A of current has no more power to find. It ends there like any other sweep, not as a fault.

## Return pass

The sweep records the local maxima of the power below $0.93\,V_{oc}$ that have a dip of about 8 % on both sides (see
[Substring count](peak-scan.md#substring-count)). When a bright sweep (MPP at least 5 % of `limits.conf::p_max`) on a buck has
recorded two or more of them, the captured MPP counted as one (a sweep with more than 6 is noise and fades), the way back up from the bottom of the sweep measures
them again, lowest Vin first (a boost has no return pass):

1. The loop steers Vin to the recorded Vin of the maximum, as the [partial peak scan](peak-scan.md) steers to
   a probe. The sweep has just run there, so unlike a scan probe it is not checked against the input voltage floor.
   That makes the point likely, not certain, to be reachable: Vout may have risen since.
2. Once Vin is within 1 % of it (or after 1.5 s), it waits for the power filter to settle (`powerSettleMs()`, at most
   1 s) and for the low side to fade back in (see [schedule and cost](peak-scan.md#schedule-and-cost)), and averages the power for 100 ms.
   Vin is then at rest if it reached the band, so the input caps neither discharge nor charge, and the
   probe compares directly with the down-pass value, from which the discharge term was removed.
3. After the last probe it steers to the best one and measures there again (the landing).

The pass never goes above the highest recorded maximum, so it does not return towards $V_{oc}$. A limiter that acts
during the pass ends it without a verdict, as it stops a fade; at the bottom of the sweep the loop may still lower the
duty while the limiter reports CV. A pass not done after 30 s ends with a fade to the captured duty. P&O then starts
afresh at the landing point.

The probes rank the maxima under the light of the moment, a few seconds after the sweep,
so a cloud edge during the sweep does not decide which maximum the converter settles on. The log shows each probe
and the landing:

```
sweep return: 56.6 V 327.4 W, down 327.3 W (+0 %)
sweep return: 74.7 V 302.5 W, down 440.5 W (-31 %)
sweep return: landed 56.6 V 327.8 W, best probe 327.4 W
```

## Landing trim

Vin lags the ramp. Near the MPP in discontinuous mode the converter loads the string like a resistor
$V_{mp}/I_{mp}$, in parallel with the string's own dynamic resistance, which equals the same value there. The input
capacitance therefore settles with $\tau = C_{in} V_{mp}^2 / (2 P_{mp})$, 0.31 s with 1 mF at 50 V and 4 W, so in
dim light the captured duty lies tens of counts past the MPP. The captured Vin does not: the string's power depends on
Vin alone, and the recorded power has the discharge term removed.

After the fade reaches the captured duty, the loop holds the duty until the power filter has settled and the low side
has faded back in (as for the verdict below). P&O is paused meanwhile; the limiters stay in charge, and one that acts ends the assessment
unverified. If the smoothed Vin then differs from the captured one by more than 3 % and the sweep measured Vin falling there, the loop moves the duty once by
half the difference over the captured Vin slope (at most 1/64 of the duty range), holds and settles again, and then
gives the verdict. The slope is taken while the caps lag, so the full step tends to overshoot. Afterwards P&O starts
afresh from the settled power, heading towards the captured Vin.

A sweep bright enough for a verdict has a short lag, so if its landing power already misses the MPP by more than
`sweep_verify`, the light changed and it gets the verdict without a trim. The log shows

```
sweep landed 49.1 V 5.3 W, MPP 55.1 V 6.4 W
sweep landing trim 341 -> 290
```

## No-MPP backoff

If the best captured power is below 0.2 % of `limits.conf::p_max` (`sweepMinPower()`, step 6
above), the sweep commits no target. The converter shuts down for 30 s and
resumes through the normal start path. The firmware logs this backoff at info level as
`backoff 30s [sweep-no-mpp]`, not as a fault. Each consecutive sweep without an MPP doubles the backoff (60, 120,
240 s) up to 300 s, so a dawn or a source that cannot deliver that power, such as a current-limited bench supply,
retries every 5 min. A sweep that finds an MPP resets the backoff to 30 s. A battery reconnected during the backoff
(see [Trip and backoff](protection.md#trip-and-backoff)) ends it at once and also resets it to 30 s.

## Vout cap re-sweep

The Vout cap can end a sweep before it captures any power, when the battery already sits above the cap. After a
reboot, for example, the cap holds `vout_max_fallback` − `vout_offset_max` until BMS cell data arrives. Such a no-MPP backoff ends as soon
as the cap rises 0.2 V above both the cap that ended the sweep and Vout (log
`Vout cap <V> V lifted to <V> V, no-MPP backoff cleared`), and a sweep starts right away. It skips the start-up wait
for the BMS termination decision, which takes several cell frames and would otherwise end only on its 12 s timeout.

A sweep that found an MPP but was cut by the Vout cap while BMS cell data was missing is swept again too. Once cell
data is valid, the termination decision is made and no charge hold is active, a cap more than 0.2 V above the one
that cut the sweep schedules a re-sweep 3 s later (log `sweep cap <V> V lifted to <V> V`). It counts against the
one re-sweep per 10 minutes of the [sweep verdict](#sweep-verdict).

## Sweep verdict

A sweep takes several seconds. If the irradiance changes meanwhile, the recorded curve mixes two sky states: its
maximum can be a cusp where the light changed, far above or below the real curve, and on a string with several
local maxima a distorted curve can rank the wrong one highest. P&O cannot cross the power valley to a higher
maximum.

The verdict compares what the sweep recorded with what the converter measures afterwards:

* After a [return pass](#return-pass): each probe with the down-pass power at that maximum, and the landing with the
  best probe and with the captured MPP power. A probe and a landing each a little short add up, so the last check
  bounds the total.
* After a fade: once the fade reaches the captured MPP duty (and the [landing trim](#landing-trim)), the loop waits
  for the power filter to settle (`powerSettleMs()`, 1.5 to 3 s) and for the low side to fade back in (at most 8 s in
  all), then compares the smoothed power with the captured MPP power. The fade back from the end of the sweep drops
  the low side to its minimum ([cumulative decrease](diode-emulation.md#cumulative-decrease)), and during the hold the
  fade-in runs to the limit. On a board without a filter on its voltage sense inputs the readings stayed about 1.3 V
  low while the fade-in stopped short of it, which read as a landing 3 to 8 % below the MPP.

  A limiter that only touches during this hold (its D term on a reading jump, released within 250 ms) restarts the
  settle time. A sustained or real limit ends the hold without a verdict, and so does a hold that has not settled
  after 10 s.

If any of these differs by more than `tracker.conf::sweep_verify` (default 0.10, 0 = off), the sweep is flagged. Both
passes and the landing agreeing make a clean sweep. The converter stays at the landing point and P&O carries on from
there. A flagged sweep:

* does not teach the [substring count](peak-scan.md#substring-count);
* starts a [partial peak scan](peak-scan.md) as soon as the scan has its reference, if a substring count is
  known and the light may have hidden a maximum: after a fade (a changing sky can flatten the dip between two maxima,
  so the sweep records only one), or when the landing after a return pass misses its own probe (the light changed
  during the pass too). After a return pass whose landing agrees, the probes have already ranked the maxima afresh.
* after a fade, is swept once more if it recorded at most one maximum and no substring count is known: the scan has nothing to
  probe, and the changing sky may have hidden a second maximum. The re-sweep follows 60 s later, or, when the landing
  was brighter than the MPP, 5 s after the input current stops rising (at most 60 s). At most one re-sweep runs
  per 10 minutes, so a gusty sky does not keep the converter sweeping. A re-sweep that another sweep pre-empts does
  not count.

In all other cases a flagged sweep runs only once. On a string with one maximum P&O finds the MPP from the landing point by
itself; on a string with several, a maximum that the sweep did not record is found by the scan, or by the next
periodic sweep. A string known to have a [single peak](peak-scan.md#substring-count) (`pv_substrings=1`) is never re-swept: the
landing check is its only verdict.

```mermaid
flowchart TD
    S["Sweep ends"] --> B{"MPP ≥ 5 %<br/>of p_max?"}
    B -- no --> DIM["No verdict, teaches nothing"]
    B -- yes --> Z{"sweep_verify = 0?"}
    Z -- yes --> NV["No verdict, not flagged,<br/>maxima teach"]
    Z -- no --> L{"Limiter in the<br/>landing?"}
    L -- yes --> NV
    L -- no --> D{"Within<br/>sweep_verify?"}
    D -- yes --> V["Verified: P&O from the landing,<br/>maxima teach the substring count"]
    D -- no --> F["Flagged: teaches nothing"]
    F --> N{"Substring count"}
    N -- "2..6" --> H{"Fade, or landing<br/>off its probe?"}
    H -- yes --> SC["Partial peak scan now"]
    H -- no --> P["Stay, P&O from the landing"]
    N -- "1 (single peak)" --> P
    N -- unknown --> M{"Fade, and ≤ 1<br/>maximum recorded?"}
    M -- yes --> RS["Re-sweep in 60 s (landed brighter:<br/>once the light holds),<br/>at most one per 10 min"]
    M -- no --> P
```

A sweep whose fade or return pass a limiter stops, or that lands in a limit, in a charge hold or with the converter
off, gets no verdict and is not flagged; its maxima still teach. So does every bright sweep with `sweep_verify=0`. A sweep whose MPP is below 5 % of
`limits.conf::p_max` gets no verdict either and teaches nothing: in low light the captured MPP is the largest of
noisy samples, biased high by tens of percent. The log shows one
line per decision:

```
sweep verified: landed 468 W, off by -0 %
sweep flagged: landed 328 W, off by -31 %
re-sweep in 60 s
sweep flagged: landed 302 W, off by -36 %, scan now
sweep not verified (limiter)
```

The verdict and the landing power also appear in the `sweep-curve` header
([Console](../reference/console.md)).
