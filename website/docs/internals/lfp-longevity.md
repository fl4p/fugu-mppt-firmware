---
title: "LFP longevity"
sidebar_position: 12
toc_max_heading_level: 3
mdx:
  format: mdx
---

import useBrokenLinks from '@docusaurus/useBrokenLinks';

export const Ref = ({n}) => {
  useBrokenLinks().collectAnchor(`ref-${n}`);
  return <a id={`ref-${n}`} />;
};

# LFP longevity

*Configuration: [`charger.conf`](../reference/config/charger.md)*

:::tip[In short]

- **[Temperature](#6-temperature) first:** fully charged cells stored at 45–50 °C lost more than twice the capacity of cells stored at 25–30 °C [[1](#ref-1), [6](#ref-6)].
- **Avoid sitting near full:** aging rises with [average SoC](lfp-cycle-aging.md#average-soc), with a [step](lfp-calendar-aging.md#soc-steps) above ~70 % in one LFP cell; the step's position varies between cell designs. Keep the pack mostly below that and charge to full only occasionally [[1](#ref-1), [2](#ref-2)]; what counts is the [time at the top](lfp-charge-voltage.md#time-at-the-top). The charger does this with [`partial_charge`](#8-charger-settings).
- **[Charge and discharge rate](#7-charge-rate) mattered little** between 0.2 and 1 C in one tested cell at 40 °C [[4](#ref-4)]. **Never charge below 0 °C** ([lithium plating](lfp-temperature.md#cold-and-plating)) [[17](#ref-17)].
- **[Storage](lfp-calendar-aging.md#manufacturer-data):** 30–50 % SoC, 0–35 °C [[8](#ref-8)].

:::

## 1. Scope

A solar charger decides three things that affect how long a lithium iron phosphate (LFP) pack
lasts: how full it charges the pack, how long it keeps the pack there, and under which
temperature and current it charges. This page surveys the published aging evidence on those
questions for cells with a LiFePO4 cathode and a graphite anode, and maps it onto the settings
in [`charger.conf`](../reference/config/charger.md).

This page distinguishes two kinds of aging:

- **Calendar aging** is the capacity loss of a cell at rest. It depends on time, temperature and
  the state of charge (SoC) at which the cell is kept.
- **Cycle aging** is the additional loss caused by charging and discharging. It depends on charge
  throughput, depth of cycling, current and the SoC range cycled.

Lifetime models such as the one in [[4](#ref-4)] treat total loss as the sum of the two. A pack in
a solar installation spends most of its life at rest or cycling slowly, so calendar aging carries
a large share of its loss, as the [solar-rate results](lfp-cycle-aging.md#solar-rates) show.

The evidence of this survey comes from laboratory aging studies on single cells: 18650 and 26650
cylindrical cells, 240 mAh pouch cells and 100 Ah prismatic cells, one pack-level float test,
one cell datasheet, one review and one practitioner article. None of the studies tested the
large prismatic cells (around 280 Ah) commonly used in stationary packs. Transferring their
numbers to such a pack is an assumption, and the survey repeats it where it matters. [Limitations](#9-limitations)
lists the other limits of the evidence.

## 2. Aging mechanisms

In LFP/graphite cells, capacity is lost mainly through **loss of lithium inventory** to the solid
electrolyte interphase (SEI) that grows on the graphite anode. The lithium consumed there is no
longer available for cycling, and the two electrodes slip out of balance.

Keil et al. found this electrode-balance shift to be the main cause of calendar fade, with the
anode potential as its driver: the more lithiated the graphite, the lower its potential and the
faster the SEI grows [[1](#ref-1)]. Zsoldos et al. measured the parasitic heat flow of lithiated
graphite in electrolyte and found that its reactivity rises step by step with SoC, although the
graphite potential is nearly constant over much of that range [[2](#ref-2)].

A second mechanism specific to LFP is iron dissolution from the cathode and deposition on the
anode, which accelerates lithium loss. In [[2](#ref-2)] it occurred during cycling and was
stronger at high temperature and high SoC. Cells in a
[voltage hold](lfp-charge-voltage.md#float-and-cv-holds) showed no iron deposition above background.

Charging at low temperature, high current and high SoC can cause **lithium plating**: metallic
lithium deposits on the graphite instead of intercalating into it [[18](#ref-18), Introduction].
This also shows up as loss of lithium inventory, but it can be much faster. In cells cycled at
−18 °C it was the main cause of capacity loss; at 0 °C plating and SEI growth were both
significant [[17](#ref-17), Conclusions] (see [cold and plating](lfp-temperature.md#cold-and-plating)).

Because the LFP cathode is stable when fully delithiated, the high-voltage side reactions that
age nickel- and cobalt-based cells near 100 % SoC were not seen for LFP in [[1](#ref-1)]. In that
storage study, the aging of the LFP cells followed the graphite anode potential
[[1](#ref-1), Conclusions].

## 3. Calendar aging

[LFP calendar aging](lfp-calendar-aging.md) reviews the storage studies:

- [SoC steps](lfp-calendar-aging.md#soc-steps): in an LFP 18650 cell stored at 25–50 °C, calendar fade sat on plateaus
  and stepped up above about 70 % SoC; the step's position varies between cell designs [[1](#ref-1)]. In a 3 Ah 26650
  cell at 40 °C, storage fade hardly differed between 37.5 and 62.5 % SoC [[3](#ref-3)].
- [Storage temperature](lfp-calendar-aging.md#storage-temperature): in a 15 Ah cell stored at 30–60 °C, storage SoC was
  secondary to temperature, but its influence grew with temperature [[6](#ref-6)]. Two LFP types from one manufacturer
  had nearly identical temperature dependence at 50 % SoC but very different dependence at 100 % SoC [[7](#ref-7)].
- [Manufacturer data](lfp-calendar-aging.md#manufacturer-data): the specification of the EVE LF280K, a 280 Ah prismatic
  cell, gives 0–35 °C and 30–50 % SoC for long-term storage [[8](#ref-8)].

## 4. Cycling

[LFP cycle aging](lfp-cycle-aging.md) reviews the cycling studies:

- [Average SoC](lfp-cycle-aging.md#average-soc): in 240 mAh pouch cells cycled at C/3 and 40 or 55 °C for about 2500 h,
  capacity retention followed the average SoC of the window, not its depth; 0–25 % aged least and 75–100 % most
  [[2](#ref-2)].
- [Depth of cycle](lfp-cycle-aging.md#depth-of-cycle): in a 3 Ah 26650 cell cycled for 885 days, larger depths of cycle
  had lost more capacity by the end of the test [[4](#ref-4)]. A large part of the loss from continuous shallow cycling
  was recovered by holding the cells at 0 % or 100 % SoC [[19](#ref-19)]. In LFP cells cycled around a 50 % midpoint,
  Preger et al. found little effect of the SoC range on capacity at 200 equivalent full cycles [[9](#ref-9)].
- [High-rate results](lfp-cycle-aging.md#high-rate-results): at 4 C and 42.5 °C, low average SoC aged cells faster in
  one thesis [[10](#ref-10)]. A 4 C pulse study draws the same conclusion from impedance analysis, while its measured
  capacity loss rose with SoC [[11](#ref-11)]. Neither used the currents of solar charging.
- [Solar rates](lfp-cycle-aging.md#solar-rates): for a synthetic PV home-storage profile (SoC 5.4–80 %, average charge
  rate 0.243 C, 40 °C), a fitted model attributed 28 % of the estimated capacity loss to cycling and the rest to
  calendar aging [[4](#ref-4)].

## 5. Charge voltage and float

[LFP charge voltage and float](lfp-charge-voltage.md) reviews how full to charge and how long to hold there:

- [End-of-charge voltage](lfp-charge-voltage.md#end-of-charge-voltage): no reviewed source compares a lower
  end-of-charge voltage, such as 3.50 or 3.55 V, with 3.65 V on the same cells at the same depth of cycle. The
  manufacturer's cycle-life ratings assume its standard 0.5 C charge to 3.65 V [[8](#ref-8)].
- [Time at the top](lfp-charge-voltage.md#time-at-the-top): many hours on the high-SoC plateau shorten a pack's life,
  whichever voltage it was charged to.
- [Float and CV holds](lfp-charge-voltage.md#float-and-cv-holds): a hold at or near the end-of-charge voltage keeps the
  cell on the fastest-aging calendar plateau. The sources neither show that a low float (around 3.4 V) harms an LFP
  cell nor show that it helps.

## 6. Temperature

[LFP temperature](lfp-temperature.md) reviews the effects of heat and cold:

- [Heat](lfp-temperature.md#heat): fade rises with temperature, strongly at rest. For cycle tests of a 3 Ah cell at 25
  and 40 °C, the authors attribute most of the temperature effect to calendar aging [[4](#ref-4)].
- [Cold and plating](lfp-temperature.md#cold-and-plating): cells charged at 1 C with an electric-vehicle profile at
  −18 °C showed lithium plating and reached 80 % capacity after 185 equivalent cycles, against 2071 at room temperature
  [[17](#ref-17)]. The LF280K specification allows charging between 0 and 55 °C [[8](#ref-8)].

## 7. Charge rate

Naumann et al. compared rates of 0.2, 0.5 and 1 C at 80 % depth of cycle around 50 % SoC and
40 °C [[4](#ref-4), Table 3]. These test points changed the charge and discharge rate together.
Of the asymmetric points, two ran 1 C charge with 0.5 C discharge and the reverse. Fig. 3 plots
them, but the text does not discuss them. The model fits the rate factor only on equal charge and
discharge rates [[4](#ref-4), §2.5, Fig. 3 and §3.2.4]. Per day, higher currents
aged the cells faster, and after calendar aging was subtracted, higher C-rates also caused more
cycle aging. Overall, the authors report that "the C-rate showed only small influence" on
capacity loss. A cell with 2 C discharge changed its degradation rate after about 4000 FEC, which
the authors suggest may be lithium plating [[4](#ref-4), §3.1.2 and Conclusions].

Preger et al. varied only the discharge rate, with charging fixed at 0.5 C, and found little rate
dependence for LFP [[9](#ref-9), Discharge rate dependence].

Cao et al. changed the current between test stages on their prismatic cells (mostly at 23 °C) and
reported that "the effect of the charge and discharge current on the aging speed is less evident
from the testing results", but the stages changed other conditions as well
[[12](#ref-12), §2.1 and §3.1.1].

The LF280K standard charge current is 0.5 C and the maximum continuous current 1 C [[8](#ref-8), §3 rows
4 and 5]. Petzl et al. compared 1 C and C/2 charging at −22 °C [[18](#ref-18), §2.2]. There,
where [plating](lfp-temperature.md#cold-and-plating) drove the aging, higher charge current and higher SoC both
increased capacity fade [[18](#ref-18), Conclusions].
No reviewed study isolates the charge rate on large prismatic cells, so the results do not set a
general current limit for such a pack.

## 8. Charger settings

The charger charges at constant current up to the pack voltage limit, then holds the highest
cell at `cv_eoc` while the current tapers, and declares the pack full when the highest cell
crosses a termination line between `cv_float` at zero current and `cv_eoc` at
`tail_c_rate × bat_c`.

After termination it lowers its voltage target to `vout_max_fallback` (by default
`n_cells × cv_float`); while the highest cell is at or above `cv_float`, a cell-voltage feedback
loop can pull the target further down, by at most `vout_offset_max`. This regulates a voltage,
not the pack current. Charging is allowed again once the pack has discharged
`recharge_dod × bat_c` since the full point, or once its highest cell stays
`recharge_vfloor_band` below `cv_float`. [Recharge release](recharge-release.md)
describes the logic in detail.

A voltage target near the rest voltage of a full cell keeps the charge current small, so while
the solar array covers the load the pack tends to stay close to full and to discharge only when
the load exceeds the solar power. How much current actually flows depends on how the target
compares with the pack's rest voltage and on sensor offsets.

`recharge_dod` sets when charging is allowed again. It does not limit how far the pack
discharges. With the default of 0.2 and light loads, a pack that is recharged to full as soon as
it has lost 20 % spends much of its time in the top fifth of its range, a high-SoC regime like
the 75–100 % window that aged fastest in [[2](#ref-2)], and above the calendar-aging step of
[[1](#ref-1)]. A larger `recharge_dod`, deep discharges overnight or cloudy days lower the
average SoC. Stopping short of full lowers it on every cycle, which is what
[`partial_charge`](../guide/charging/lfp-charging.md#partial-charge-ceiling-partial_charge) does.

These mechanisms depend on data from the BMS. The termination line and the recharge release need
`bat_c` and the BMS cell-voltage and pack-current reports. `partial_charge` additionally needs:

- a full charge since boot (its Ah counter measures the deficit since the last full charge), or one kept across a software reset together with a live BMS remaining-charge report
- fresh cell-voltage and pack-current data (each expires after 180 s)
- `recharge_dod` above 0 and smaller than `partial_charge` (else setup fails)

After a power loss the deficit counter starts unknown and the charger charges to full first. While the data are
stale it drops the hold and falls back to its ordinary behaviour (for stale cell data, the
[stale-data limits](bms-feeds.md#stale-data-and-fallback)); it resumes the hold when the data return.

The temperature limits need a configured BMS temperature topic. Each sensor expires one hour
after its last report, and with no fresh sensor the temperature policy is off.

With `partial_charge` or `holiday_charge` set, `full_charge_interval` schedules a full charge.
Whether the BMS balances the cells during it depends on the BMS's own balancing conditions;
`balance_interval` schedules a longer hold at the top for an active balancer.

The figure places the SoC ranges from the evidence next to the ranges two charger settings
produce. The `partial_charge` and `holiday_charge` values are examples, since both are off by
default. Their bars mark where charging stops and resumes, not bounds on the SoC (`recharge_dod`
does not limit how far the pack discharges), and both modes run between the periodic full charges
of `full_charge_interval`. The position of the calendar step depends on the cell.

![A 0–100 % SoC axis with two groups of bars. Evidence: the manufacturer's recommended range 10–90 % [8] and the 37.5–62.5 % range in which storage fade hardly differed at 40 °C [3]. Charger settings, with example values: holiday_charge 0.6 and holiday_band 0.1 give a band of about 50–60 %; partial_charge 0.8 with recharge_dod 0.20 stops charging at 80 % and resumes at 60 %. A dashed line at about 70 % marks the calendar-aging step in the cell of [1]; its position depends on the cell.](img/lfp-longevity/soc-strip.svg)

The following table lists each setting with its default from
[`charger.conf`](../reference/config/charger.md), what the evidence says about it, and how strong
that evidence is.

| setting | default | what the evidence says | strength of evidence |
|---|---|---|---|
| `cv_eoc` | 3.5 V | Below the manufacturer's standard 3.65 V CV target [[8](#ref-8)]; matches the practitioner recommendation [[13](#ref-13)]. No reviewed study [compares end-of-charge voltages](lfp-charge-voltage.md#end-of-charge-voltage) on the same cells, so neither the benefit nor the capacity given up is quantified. | low |
| `cv_float` | 3.325 V | Zero-current end of the termination line; with the default `vout_max_fallback` also the per-cell voltage target after termination. Below the 3.37 V rest voltage of a full cell given in [[13](#ref-13)] and below the 3.38 V at which the modelled cathode-lithiation current starts to rise in [[14](#ref-14)]; but in [[14](#ref-14)] the 3.33 V cell lost measured capacity faster than the 3.38 V cell, a comparison the authors caution may be masked by cathode lithiation. The voltage target alone does not set the pack's SoC after termination. | low |
| `tail_c_rate` | 0.05 | The manufacturer's cutoff current, specified at 3.65 V [[8](#ref-8)]. At `cv_eoc` = 3.5 V, the interpolation in [[13](#ref-13)] for the pair 3.65 V at 0.05 C would terminate at about 0.023 C, so the default line terminates earlier. How much capacity that forgoes was not measured in any reviewed source. | medium for the value at 3.65 V; the rest is inference |
| `recharge_dod` | 0.20 | Allows charging again once the pack has discharged this fraction of `bat_c` since the last full charge; it does not bound how far the pack discharges. With light loads the pack spends much of its time in its top fifth, the high-SoC regime that aged fastest in [[2](#ref-2)] (tested there as 75–100 %). A larger value means fewer full charges and less time near 100 %. | medium |
| `partial_charge` | 0 (off) | The direction is well supported: lower average SoC ages LFP/graphite more slowly in calendar storage [[1](#ref-1), [3](#ref-3), [6](#ref-6)] and in low-rate cycling [[2](#ref-2)]. The best ceiling is cell-specific: the calendar step lay above about 70 % SoC in the LFP cell of [[1](#ref-1)] and depends on electrode balancing; it has not been measured for large prismatic cells. The manufacturer's recommended range is 10–90 % [[8](#ref-8)]. Charging stops at `partial_charge` and resumes once the pack has discharged `recharge_dod` below it; prerequisites above. | high for the direction, low for any particular number |
| `holiday_charge` | 0 (off) | Applies a ceiling automatically after `holiday_days` days in a row whose mean discharge current stays below `holiday_ibat` (a pack that barely cycles); the same calendar-aging evidence as for `partial_charge` applies. With `holiday_charge` = 0.6 and `holiday_band` = 0.1 the pack cycles at about 50–60 % SoC: in the tested Sony/Murata cell at 40 °C, storage fade hardly differed between 37.5 and 62.5 % SoC [[3](#ref-3), §3.1.1, Fig. 2c], and the band stays below the [step near 70 % SoC](lfp-calendar-aging.md#soc-steps) [[1](#ref-1)]. The reserve this leaves depends on usable capacity and load. The detection thresholds are engineering choices. | high for the direction, none for the thresholds |
| `full_charge_interval` | 7 d | Periodic full charges let the BMS balance when its own balancing conditions are met, and re-zero the Ah counter. No reviewed experimental study establishes a full-charge interval for a given pack and BMS. | none (engineering choice) |
| `balance_interval` | 0 (off) | Each run holds the highest cell near `cv_eoc` for `balance_hold_s` (default 2 h, summed over sessions, one session at most twice that), the [time at the top](lfp-charge-voltage.md#time-at-the-top) that drives aging (see also [float and CV holds](lfp-charge-voltage.md#float-and-cv-holds) and [top balancing](charger.md#top-balancing)), so runs are infrequent (about monthly) and bounded. Runs are deferred above 35 °C (hottest BMS sensor), the top of the manufacturer's storage range [[8](#ref-8)], because [heat](lfp-temperature.md#heat) multiplies the aging at high SoC. They also wait while a configured temperature feed is stale. No reviewed experimental study addresses how often or how long an active balancer needs the pack at the top. | none (engineering choice) |
| `iout_max` | 20 A | Between 0.2 and 1 C at 40 °C, the rate had only a small influence on capacity loss in the 3 Ah cells of [[4](#ref-4)], and at low rates calendar aging dominated [[5](#ref-5)]. Stay at or below the manufacturer's 0.5 C standard charge [[8](#ref-8)]. | medium; transfer to large prismatic cells assumed |
| `bat_temp_min` | 0 °C | The manufacturer's lower charge limit [[8](#ref-8)]; plating and a severe loss of cycle life at −18 °C [[17](#ref-17), Table 2] and −22 °C [[18](#ref-18), §3.1]. Acts only with fresh BMS temperature reports. | high |
| `bat_temp_derate` / `bat_temp_max` | 45 / 55 °C | 55 °C is the manufacturer's upper charge limit, and rated cycle life at 45 °C is less than half that at 25 °C [[8](#ref-8)]; calendar fade also rises steeply with temperature [[1](#ref-1), [6](#ref-6)]. Acts only with fresh BMS temperature reports. | medium |

For a pack that will not be used for weeks, the manufacturer's storage guidance applies: 30–50 %
SoC and 0–35 °C [[8](#ref-8)]. A cool resting pack ages much more slowly than a warm one [[3](#ref-3), [5](#ref-5), [6](#ref-6)].

The practitioner article [[13](#ref-13)] warns that a partial charge followed by a rest at the same point
"constitutes a memory writing cycle", that repeating it "gradually leads to near-complete loss of
usable capacity", and that a proper full charge from time to time erases it.

A different memory effect in LiFePO4 is established in the peer-reviewed literature: Sasaki et
al. found that it appears after a single cycle of partial charge and discharge, and that the
slight voltage change it causes can lead to substantial errors in estimating the SoC
[[20](#ref-20), Abstract]. The reported effect is a small change in the voltage curve. It does not
establish the near-complete loss of usable capacity that [[13](#ref-13)] asserts.

Whether the `partial_charge` hold has a capacity effect stays open: none of the aging
studies reviewed here tested repeated partial charging with a hold at a fixed SoC.

## 9. Limitations

**Cell formats and cell types.** The results come from 18650, 26650 and pouch cells of 0.24 to
15 Ah, a 100 Ah prismatic cell [[12](#ref-12)] and one pack of 180 Ah cells [[15](#ref-15)]. Most studies tested one or two
LFP cell types. The SoC at which calendar fade steps up depends on the electrode balance of the
design [[1](#ref-1)], and cells from the same manufacturer can differ strongly at 100 % SoC [[7](#ref-7)]. No
reviewed study tested a 280 Ah prismatic cell under controlled conditions.

**Temperature ranges.** The operating-window ranking of [[2](#ref-2)] was measured at 40 and 55 °C only.
The calendar plateaus of [[1](#ref-1)] were measured at 25–50 °C, and the cycle tests of [[4](#ref-4)] and the shallow-cycling tests of
[[19](#ref-19)] at 25 and 40 °C. That the window ranking also holds at room temperature is an extrapolation, supported by
the plateau structure that [[1](#ref-1)] found at 25 °C.

**Extrapolated lifetimes.** Several lifetime figures are extrapolations, not observations: the
LFP cycle lives of unfinished tests in [[9](#ref-9)], the end-of-life estimates of the high-rate tests in
[[10](#ref-10)] and the calendar lifetimes of [[6](#ref-6), Table 5]. The high-rate SoC ordering in
[[10](#ref-10)] was already present in the measured data [[10](#ref-10), §7.2.4, Fig. 7.6]. Lam et al. show that constant-activation-energy extrapolation can be substantially wrong
for calendar aging [[7](#ref-7)].

**Where the studies disagree.** Low average SoC was better at C/3 in [[2](#ref-2)] but
[worse at 4 C](lfp-cycle-aging.md#high-rate-results) in [[10](#ref-10)]. In [[11](#ref-11)] it was worse by the
diagnostic conclusion, though not by the measured capacities. Zsoldos et al. suggest that lithium plating at high current could explain the
difference [[2](#ref-2)]. That has not been tested.

Storage SoC mattered strongly in [[1](#ref-1)] but was "of secondary importance" to temperature in
[[6](#ref-6)]. With three storage SoCs, [[6](#ref-6)] cannot resolve the finer plateau structure of
[[1](#ref-1)]. Neither study establishes why their cells differ (see [storage temperature](lfp-calendar-aging.md#storage-temperature)).

Cycle fade rose with temperature between 15 and 35 °C in [[9](#ref-9)], but shallow cycling in
[[19](#ref-19)] lost slightly more at 25 °C than at 40 °C ([heat](lfp-temperature.md#heat)). The two used different
cells, and the [[19](#ref-19)] tests were shallow cycles.

For 20 % cycles, the window around 50 % SoC aged more than the windows around 25 % and 75 % in
[[4](#ref-4)]; that effect was largely recoverable [[19](#ref-19)] and did not appear in realistic
profiles, but it means that parking a cycling pack in the middle of its range is not
automatically the gentlest choice.

**Independence.** [[1](#ref-1)], [[3](#ref-3)], [[4](#ref-4)], [[5](#ref-5)] and [[19](#ref-19)] come from one research group, and [[3](#ref-3)], [[4](#ref-4)] and [[5](#ref-5)] share
one data set, so they count as one line of evidence for the calendar-SoC dependence. [[2](#ref-2)] and [[9](#ref-9)]
are independent of it, and Lam et al. report a separate long-term calendar-aging data set covering
eight cell types, two of them LFP [[7](#ref-7), Table 1]. The review [[16](#ref-16)] is not independent evidence for the studies it
relays, and the lifetime factor claimed in [[16](#ref-16)] is not supported by
[its own citations](lfp-charge-voltage.md#float-and-cv-holds).

**What the sources do not cover.**

- No reviewed study compares end-of-charge voltages such as 3.50 V and 3.65 V on the same cells
  at low current and room temperature. If the fade were equal, the voltage choice would matter
  little and only the SoC window would.
- No reviewed experimental study establishes how often an LFP pack needs a full charge for cell
  balancing. The
  cell-voltage spread of a pack against the time since its last full charge would answer that for
  a given pack.
- No reviewed study tests the combination this charger uses, a partial-charge ceiling held by
  load-following with a periodic full charge.
- Whether the high-SoC penalty of [[2](#ref-2)] persists beyond 2500 h at room temperature is
  open. Its authors report unpublished hints of recovery.


## References

1. <Ref n="1" />P. Keil, S. F. Schuster, J. Wilhelm, J. Travi, A. Hauser, R. C. Karl, A. Jossen, "Calendar
   aging of lithium-ion batteries. I. Impact of the graphite anode on capacity fade," *Journal of
   The Electrochemical Society* 163(9), A1872–A1880 (2016).
   [doi:10.1149/2.0411609jes](https://doi.org/10.1149/2.0411609jes). Cells: Table I; plateaus:
   Fig. 2 and 5 with text; LFP fade rates: Results, paragraph after Fig. 2; anode potential:
   Conclusions.
2. <Ref n="2" />E. S. Zsoldos, D. T. Thompson, W. Black, S. M. Azam, J. R. Dahn, "The operation window of
   lithium iron phosphate/graphite cells affects their lifetime," *Journal of The Electrochemical
   Society* 171(8), 080527 (2024).
   [doi:10.1149/1945-7111/ad6cbd](https://doi.org/10.1149/1945-7111/ad6cbd). Two-window comparison:
   Figs. 2–3; five-window ranking: Fig. 9 and Discussion; voltage hold: Methods "Voltage hold protocol" and Fig. 4b.
3. <Ref n="3" />M. Naumann, M. Schimpe, P. Keil, H. C. Hesse, A. Jossen, "Analysis and modeling of calendar
   aging of a commercial LiFePO4/graphite cell," *Journal of Energy Storage* 17, 153–169 (2018).
   [doi:10.1016/j.est.2018.01.019](https://doi.org/10.1016/j.est.2018.01.019). SoC dependence:
   §3.1.1, Fig. 2c; 4.7 % at 25 °C: §3.1.2.
4. <Ref n="4" />M. Naumann, F. B. Spingler, A. Jossen, "Analysis and modeling of cycle aging of a commercial
   LiFePO4/graphite cell," *Journal of Power Sources* 451, 227666 (2020).
   [doi:10.1016/j.jpowsour.2019.227666](https://doi.org/10.1016/j.jpowsour.2019.227666). C-rate:
   §2.5, §3.1.2, Table 3, Fig. 3, §3.2.4 and Conclusions; depth of cycle: §3.1.3; temperature: §3.1.4 and Conclusions;
   PV profile: Table 4 and §3.3.2.1.
5. <Ref n="5" />M. Naumann, *Techno-economic evaluation of stationary battery energy storage systems with
   special consideration of aging*, Dr.-Ing. dissertation, Technical University of Munich (2018).
   [mediaTUM 1434981](https://mediatum.ub.tum.de/doc/1434981/1434981.pdf). Storage at 0 and 10 °C:
   §4.4; 0.2 C cell: §4.6.2.2; summary: §7.1.
6. <Ref n="6" />S. Grolleau, A. Delaille, H. Gualous, P. Gyan, R. Revel, J. Bernard, E. Redondo-Iglesias,
   J. Peter, "Calendar aging of commercial graphite/LiFePO4 cell – Predicting capacity fade under
   time dependent storage conditions," *Journal of Power Sources* 255, 450–458 (2014).
   [doi:10.1016/j.jpowsour.2013.11.098](https://doi.org/10.1016/j.jpowsour.2013.11.098). Results:
   §3.1; model lifetimes: Table 5.
7. <Ref n="7" />V. N. Lam, X. Cui, F. Stroebl, M. Uppaluri, S. Onori, W. C. Chueh, "A decade of insights:
   Delving into calendar aging trends and implications," *Joule* 9(1), 101796 (2025).
   [doi:10.1016/j.joule.2024.11.013](https://doi.org/10.1016/j.joule.2024.11.013). Cell list:
   Table 1; activation energies: Fig. 4 and text.
8. <Ref n="8" />EVE Power Co., Ltd., *LF280K (3.2V 280Ah) Product Specification*, Version B, effective
   23 March 2021. Parameters: §3; standard charge: §4.2; cycle life: §5.1; storage: §7.
9. <Ref n="9" />Y. Preger, H. M. Barkholtz, A. Fresquez, D. L. Campbell, B. W. Juba, J. Romàn-Kustas,
   S. R. Ferreira, B. Chalamala, "Degradation of commercial lithium-ion cells as a function of
   chemistry and cycling conditions," *Journal of The Electrochemical Society* 167(12), 120532
   (2020). [doi:10.1149/1945-7111/abae37](https://doi.org/10.1149/1945-7111/abae37). Read in the
   accepted manuscript (Sandia report SAND2020-8433J); SoC range: Fig. 5f.
10. <Ref n="10" />D.-I. Stroe, *Lifetime Models for Lithium-ion Batteries used in Virtual Power Plant
    Applications*, PhD thesis, Department of Energy Technology, Aalborg University (2014).
    Test matrix: §5.3, Table 5.2; average-SoC dependence: §7.2.4, Eq. 7.6.
11. <Ref n="11" />J. Kang, G. Yang, Y. Wang, J. V. Wang, Q. Wang, G. Zhu, "Study of aging mechanisms in
    LiFePO4 batteries with various SOC levels using the zero-sum pulse method," *iScience*
    27(7), 110287 (2024).
    [doi:10.1016/j.isci.2024.110287](https://doi.org/10.1016/j.isci.2024.110287). Protocol:
    Table 2; lithium inventory: Analysis of the EIS; findings: Conclusion.
12. <Ref n="12" />Z. Cao, W. Gao, Y. Fu, C. Turchiano, N. Vosoughi Kurdkandi, J. Gu, C. Mi, "Second-life
    assessment of commercial LiFePO4 batteries retired from EVs," *Batteries* 10(9), 306 (2024).
    [doi:10.3390/batteries10090306](https://doi.org/10.3390/batteries10090306). Cell data:
    Table 1; aging results: §3.1.1 and Table 4; recommendation: Conclusions 1–4.
13. <Ref n="13" />E. Bretscher, "Charging marine lithium battery banks," Nordkyn Design, 21 February 2021,
    last updated 17 October 2026.
    [nordkyndesign.com](https://nordkyndesign.com/charging-marine-lithium-battery-banks/).
    Practitioner article without cited sources.
14. <Ref n="14" />M. Azzam, D. U. Sauer, C. Endisch, M. Lewerenz, "Comprehensive analysis of float current
    behavior and calendar aging mechanisms in lithium-ion batteries," *Batteries & Supercaps*
    9(1), e202500349 (2026; published online 2025).
    [doi:10.1002/batt.202500349](https://doi.org/10.1002/batt.202500349). Float voltages:
    Table 1; capacity-loss rates: §3.1; current decomposition: §3.3, Fig. 12a.
15. <Ref n="15" />Z. Wei, G. Zhong, W. Su, W. Wang, Y. Zhang, K. Liu, H. Liu, "Float-charging characteristics
    of lithium iron phosphate battery based on direct-current power supply system in
    substation," *Journal of Energy Engineering* 142(1), 04015016 (2016).
    [doi:10.1061/(ASCE)EY.1943-7897.0000273](https://doi.org/10.1061/%28ASCE%29EY.1943-7897.0000273).
    Abstract and Conclusion.
16. <Ref n="16" />M. S. Khan, S. Maddipatla, M. Pecht, "A review of float charging in lithium-ion batteries:
    Degradation mechanisms, influencing factors, and optimization strategies," *Journal of Power
    Sources* 674, 239788 (2026).
    [doi:10.1016/j.jpowsour.2026.239788](https://doi.org/10.1016/j.jpowsour.2026.239788).
    Float window and lifetime factor: §5.1.
17. <Ref n="17" />T. Rauhala, K. Jalkanen, T. Romann, E. Lust, N. Omar, T. Kallio, "Low-temperature aging
    mechanisms of commercial graphite/LiFePO4 cells cycled with a simulated electric vehicle load
    profile — A post-mortem study," *Journal of Energy Storage* 20, 344–356 (2018).
    [doi:10.1016/j.est.2018.10.007](https://doi.org/10.1016/j.est.2018.10.007). Read in the
    accepted manuscript; cycle life: Table 2 (data from N. Omar et al., *Applied Energy* 113,
    1575–1585 (2014), [doi:10.1016/j.apenergy.2013.09.003](https://doi.org/10.1016/j.apenergy.2013.09.003),
    not read for this survey); plating at sub-zero temperatures: Conclusions.
18. <Ref n="18" />M. Petzl, M. Kasper, M. A. Danzer, "Lithium plating in a commercial lithium-ion battery –
    A low-temperature aging study," *Journal of Power Sources* 275, 799–807 (2015).
    [doi:10.1016/j.jpowsour.2014.11.065](https://doi.org/10.1016/j.jpowsour.2014.11.065).
    Plating causes: Introduction; cell: §2.1; protocol: §2.2; findings: §3.1–3.4 and Conclusions.
19. <Ref n="19" />F. B. Spingler, M. Naumann, A. Jossen, "Capacity recovery effect in commercial LiFePO4 /
    graphite cells," *Journal of The Electrochemical Society* 167(4), 040526 (2020).
    [doi:10.1149/1945-7111/ab7900](https://doi.org/10.1149/1945-7111/ab7900). Abstract;
    cell models and shallow-cycle rate tests: Experimental; temperature and C-rate: Results, Fig. 3a.
20. <Ref n="20" />T. Sasaki, Y. Ukyo, P. Novák, "Memory effect in a lithium-ion battery," *Nature Materials*
    12(6), 569–575 (2013). [doi:10.1038/nmat3623](https://doi.org/10.1038/nmat3623). Abstract.
