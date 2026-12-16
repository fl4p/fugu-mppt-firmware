---
title: "LFP charge voltage and float"
sidebar_position: 12.3
mdx:
  format: mdx
---

import useBrokenLinks from '@docusaurus/useBrokenLinks';

export const Ref = ({n}) => {
  useBrokenLinks().collectAnchor(`ref-${n}`);
  return <a id={`ref-${n}`} />;
};

# LFP charge voltage and float

*Configuration: [`charger.conf`](../reference/config/charger.md)*

This page collects the evidence on end-of-charge voltage, time at the top and float holds of the [LFP longevity](lfp-longevity.md) survey, which sets out the scope and limits of the evidence and maps it onto the charger settings.

## End-of-charge voltage

The specification of the EVE LF280K, a 280 Ah prismatic cell, defines the standard charge as 0.5 C constant current to 3.65 V, then
constant voltage until the current falls to 0.05 C, at 25 °C [[2](#ref-2), §4.2]. Its cycle-life ratings
(at least 6000 cycles to 80 % at 25 °C, at least 2500 at 45 °C) are for that charge and a 0.5 C
discharge to 2.5 V, under a 300 kgf clamp [[2](#ref-2), §5.1 rows 4 and 5].

A same-cell comparison of a lower end-of-charge voltage, such as 3.50 or 3.55 V with tail-current
termination, against 3.65 V at the same depth of cycle is absent from the reviewed sources.

Cao et al. aged four prismatic LFP cells labelled 100 Ah, taking the 107 Ah measured on the new
cells as nominal capacity [[3](#ref-3), §2.1]. Cells 01 and 02 were new; cells 03 and 04 had been
retired from electric forklifts after four years. Cells 01, 02 and 04 stayed at 23 °C, and cell 03
was also run at 45–55 °C [[3](#ref-3), §3.1.1]. The voltage window and current changed between
stages [[3](#ref-3), §2.1 and §3.1.1]:

- all four cells started between 3.10 and 3.45 V (60 A charge, 95–100 A discharge)
- later stages used windows such as 2.80–3.45 V and 2.80–3.60 V
- cell 01 had discharge cutoffs of 2.6 V (cycles 5100–5700) and 2.5 V (cycles 8400–8760)

For the new cell 01 the paper's capacity figures do not fully agree
[[3](#ref-3), §3.1.1, Table 4 and Conclusions]:

- the results give 33.3 % loss after 10 390 cycles (about 8000 FEC) at 3.275 % per 1000 cycles
- the conclusions give 33.9 % after 10 000 cycles at 3.26 %
- the capacities in its Table 4 (107.1 Ah to 70.69 Ah) correspond to about 34 %, and to the stated
  3.275 % per 1000 cycles when the loss is taken against the 107 Ah nominal capacity

So the 33.3 % (66.7 % retained) is the figure that does not match the measured capacities.

The authors observed that raising the charge cutoff voltage within 3.60 V did not speed up aging,
but that was a change of conditions during the test, not a controlled comparison
[[3](#ref-3), §3.1.1]. Their second-life recommendation of 2.80–3.55 V (10–90 % SoC), 0.5 C
charge and no high temperature [[3](#ref-3), §3.3 and Conclusion 3] matches the manufacturer's recommended
SoC window for that cell [[3](#ref-3), Table 1].

A practitioner article, which is the origin of this firmware's termination line, interpolates the
manufacturer's termination pair (3.65 V at 0.033 C or 0.05 C) linearly down to about 3.37 V at
zero current, which it gives as the rest voltage of a full cell, and recommends 3.50 V per cell
as a conservative charging voltage [[4](#ref-4)]. It states that stopping short of 100 % costs
only "a tiny fraction of capacity"; that is an assertion, not a measurement.

## Time at the top

The time spent at high SoC drives both [calendar aging](lfp-calendar-aging.md) and
[cycle aging](lfp-cycle-aging.md). What shortens a pack's life is spending many hours on the high-SoC
plateau, whichever voltage it was charged to.

## Float and CV holds

In the pouch-cell study behind the [average-SoC ranking](lfp-cycle-aging.md#average-soc) [[1](#ref-1)], four LFP/AG1 cells with LiFSI electrolyte, held at 3.0 V (0 % SoC) or
3.65 V (100 % SoC) at 60 °C for 1000 h with one C/3 cycle every 100 h, showed no iron deposition
above background. The authors conclude that iron dissolution occurs primarily during cycling.
They interpret published storage tests at 60 °C as aging through lithium inventory
loss to SEI growth, not through iron dissolution [[1](#ref-1), Methods and Results, Fig. 4b].

Yi et al. built 18650-size LFP/graphite cells and compared float charging with continuous 1 C
cycling in a 2.2–3.65 V window at 25, 35, 45, 55 and 65 °C [[5](#ref-5)]. The float voltage is not
stated in the text. The results were:

- float at 25 and 35 °C: retention above 95 % after 200 days
- float at 65 °C: retention below 65 % within 100 days
- cycling at 25 and 35 °C: below 95 % within 100 days

The authors found float aging "relatively mild" below 45 °C, with loss of active lithium as the
main mechanism [[5](#ref-5), Results]. Under the tested conditions, these cells lost capacity
more slowly during float than during 1 C cycling [[5](#ref-5), Abstract]. Continuous 1 C
cycling is a much heavier duty than a solar pack sees, and the comparison does not establish that
float is harmless.

Azzam et al. floated A123 18650 LFP cells at voltages from 3.2 to 3.6 V (3.33, 3.34, 3.35, 3.36,
3.38, 3.4, 3.5 and 3.6 V among them) [[6](#ref-6), Table 1]. Their capacity data are limited to
30 °C; float currents were also measured from 5 to 50 °C [[6](#ref-6), Abstract].

With a model fitted to the 30 °C data they split the float current into
[[6](#ref-6), §3.3, Fig. 12a]:

- SEI growth, which rose over the whole voltage range
- cathode lithiation, which stayed near 1.2 µA below 3.38 V and rose from there to 5 µA

The measured capacity-loss rate was not monotonic in float voltage: the 3.38 V cell lost capacity
more slowly than the 3.33 and 3.34 V cells, and the 3.4 V cell faster than the 3.5 V cell
[[6](#ref-6), §3.1 and §3.3]. The authors caution that cathode lithiation can mask capacity
loss, so a lower measured fade rate does not by itself mean less degradation. The 3.38 V cell,
for instance, had one of the highest internal resistances [[6](#ref-6), §3.1].

Wei et al. floated a 32-cell pack of 180 Ah LFP cells in a substation DC supply at 115 V (about
3.59 V per cell) for one year, with the BMS discharging any cell that exceeded 3.65 V. The pack
kept 97 % of its initial capacity. Internal resistances did not change greatly, and 94 % of the
cell voltages stayed stable [[7](#ref-7)]. There was one float voltage and no control group.

Takahashi and Shodai floated prismatic cells with a manganese-substituted LFP cathode at 4.0 V:
more than 70 % capacity after 24 months at 25 °C, 60 % after one month at 55 °C, with manganese
deposited on the anode [[8](#ref-8)]. At 4.0 V and with a different cathode, the result does not transfer
to plain LFP charged to 3.65 V or less.

A recent review recommends an LFP float window of 3.35–3.45 V per cell, with about 3.4 V
"widely regarded as ideal", and states that lowering a float setpoint by 100–300 mV "has been
shown to extend cycle life by a factor of two to five", citing [[10](#ref-10)] and [[7](#ref-7)] [[9](#ref-9), §5.1]. Neither
cited work supports that figure: [[10](#ref-10)] is a charging-protocol study on LiCoO2 18650 cells charged
to 4.2 V, with no float or LFP content, and [[7](#ref-7)] reports a single float condition without a
voltage comparison. The factor is therefore not used here.

Taken together, the reviewed sources show that a hold at or near the end-of-charge voltage keeps
the cell on the fastest-aging calendar plateau. They neither show that a low float (around 3.4 V)
harms an LFP cell nor show that it helps.

## References

1. <Ref n="1" />E. S. Zsoldos, D. T. Thompson, W. Black, S. M. Azam, J. R. Dahn, "The operation window of
   lithium iron phosphate/graphite cells affects their lifetime," *Journal of The Electrochemical
   Society* 171(8), 080527 (2024).
   [doi:10.1149/1945-7111/ad6cbd](https://doi.org/10.1149/1945-7111/ad6cbd). Two-window comparison:
   Figs. 2–3; five-window ranking: Fig. 9 and Discussion; voltage hold: Methods "Voltage hold protocol" and Fig. 4b.
2. <Ref n="2" />EVE Power Co., Ltd., *LF280K (3.2V 280Ah) Product Specification*, Version B, effective
   23 March 2021. Parameters: §3; standard charge: §4.2; cycle life: §5.1; storage: §7.
3. <Ref n="3" />Z. Cao, W. Gao, Y. Fu, C. Turchiano, N. Vosoughi Kurdkandi, J. Gu, C. Mi, "Second-life
   assessment of commercial LiFePO4 batteries retired from EVs," *Batteries* 10(9), 306 (2024).
   [doi:10.3390/batteries10090306](https://doi.org/10.3390/batteries10090306). Cell data:
   Table 1; aging results: §3.1.1 and Table 4; recommendation: Conclusions 1–4.
4. <Ref n="4" />E. Bretscher, "Charging marine lithium battery banks," Nordkyn Design, 21 February 2021,
   last updated 17 October 2026.
   [nordkyndesign.com](https://nordkyndesign.com/charging-marine-lithium-battery-banks/).
   Practitioner article without cited sources.
5. <Ref n="5" />S. Yi, B. Wang, Z. Chen, R. Wang, D. Wang, "The difference in aging behaviors and mechanisms
   between floating charge and cycling of LiFePO4/graphite batteries," *Ionics* 25(5),
   2139–2145 (2019).
   [doi:10.1007/s11581-018-2607-2](https://doi.org/10.1007/s11581-018-2607-2). Float versus
   cycling: Abstract; Results paragraphs on Figs. 1–3.
6. <Ref n="6" />M. Azzam, D. U. Sauer, C. Endisch, M. Lewerenz, "Comprehensive analysis of float current
   behavior and calendar aging mechanisms in lithium-ion batteries," *Batteries & Supercaps*
   9(1), e202500349 (2026; published online 2025).
   [doi:10.1002/batt.202500349](https://doi.org/10.1002/batt.202500349). Float voltages:
   Table 1; capacity-loss rates: §3.1; current decomposition: §3.3, Fig. 12a.
7. <Ref n="7" />Z. Wei, G. Zhong, W. Su, W. Wang, Y. Zhang, K. Liu, H. Liu, "Float-charging characteristics
   of lithium iron phosphate battery based on direct-current power supply system in
   substation," *Journal of Energy Engineering* 142(1), 04015016 (2016).
   [doi:10.1061/(ASCE)EY.1943-7897.0000273](https://doi.org/10.1061/%28ASCE%29EY.1943-7897.0000273).
   Abstract and Conclusion.
8. <Ref n="8" />M. Takahashi, T. Shodai, "Float charging performance of lithium ion batteries with LiFePO4
   cathode," *Electrochemistry* 78(5), 342–344 (2010).
   [doi:10.5796/electrochemistry.78.342](https://doi.org/10.5796/electrochemistry.78.342).
9. <Ref n="9" />M. S. Khan, S. Maddipatla, M. Pecht, "A review of float charging in lithium-ion batteries:
   Degradation mechanisms, influencing factors, and optimization strategies," *Journal of Power
   Sources* 674, 239788 (2026).
   [doi:10.1016/j.jpowsour.2026.239788](https://doi.org/10.1016/j.jpowsour.2026.239788).
   Float window and lifetime factor: §5.1.
10. <Ref n="10" />S. S. Zhang, "The effect of the charging protocol on the cycle life of a Li-ion battery,"
    *Journal of Power Sources* 161(2), 1385–1391 (2006).
    [doi:10.1016/j.jpowsour.2006.06.040](https://doi.org/10.1016/j.jpowsour.2006.06.040).
