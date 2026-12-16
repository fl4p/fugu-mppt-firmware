---
title: "LFP temperature"
sidebar_position: 12.4
mdx:
  format: mdx
---

import useBrokenLinks from '@docusaurus/useBrokenLinks';

export const Ref = ({n}) => {
  useBrokenLinks().collectAnchor(`ref-${n}`);
  return <a id={`ref-${n}`} />;
};

# LFP temperature

*Configuration: [`charger.conf`](../reference/config/charger.md)*

This page collects the temperature evidence of the [LFP longevity](lfp-longevity.md) survey, which sets out the scope and limits of the evidence and maps it onto the charger settings.

## Heat

Fade rises with temperature, strongly at rest:

- calendar fade in [[1](#ref-1)] after nine months of storage: about 0.2 percentage points per month at 25 °C against 0.5 at 50 °C
- calendar fade of full cells in [[3](#ref-3)]: below 10 % in 450 days at 30 °C against 20 % at 45 °C
- cycling in [[5](#ref-5)]: the LFP fade rate increased with temperature between 15 and 35 °C
- the cycle-life rating of the EVE LF280K, a 280 Ah prismatic cell: at least 6000 cycles at 25 °C, at least 2500 at 45 °C [[4](#ref-4)]
- cycling in [[6](#ref-6)]: one cell whose test temperature was raised from 45 to 55 °C aged at about
  15.5 % per 1000 cycles during that period and then developed an aging knee

Naumann et al. subtracted modelled calendar aging from their cycle tests at 25 and 40 °C. The
remaining cycle aging at 80 % depth agreed between the two temperatures up to about 8000 FEC.
At 100 % depth the curves began to differ after 4000 FEC [[2](#ref-2), §3.1.4]. For these cells
and test conditions, the authors attribute most of the temperature effect between 25 and 40 °C to
calendar aging [[2](#ref-2), Conclusions]. That argues for keeping a *resting* pack cool as much
as a charging one.

Shallow cycling of the same cell type ran the other way: during 700 FEC at 1 C, cells at 25 °C
lost capacity slightly faster than cells at 40 °C, and the authors call the temperature effect
limited [[9](#ref-9), Experimental and Results, Fig. 3a]. Much of that shallow-cycling loss was
recoverable ([depth of cycle](lfp-cycle-aging.md#depth-of-cycle)).

## Cold and plating

The LF280K may be charged between 0 and 55 °C and discharged between −20 and 55 °C [[4](#ref-4), §3
rows 7 and 8].

Rauhala et al. performed post-mortem analysis on 2.3 Ah cylindrical graphite/LFP cells cycled
with an electric-vehicle profile (1 C charge to 3.6 V, then constant voltage) at room
temperature, 0 °C and −18 °C [[7](#ref-7)]. The cycle-life data, published earlier by Omar et al.
and reproduced in [[7](#ref-7), Table 2], are:

| temperature | equivalent cycles to 80 % capacity |
|---|---|
| room temperature | 2071 |
| 0 °C | 1850 |
| −18 °C | 185 |

The post-mortem found lithium plating and disordering of the graphite in the −18 °C cells, and
the authors conclude that charging at sub-zero temperatures "should be avoided in all
applications" [[7](#ref-7), §3.1 and Conclusions].

Petzl et al. cycled 2.5 Ah 26650 graphite/LFP cells at −22 °C with 1 C or C/2 charging to full
or 80 % SoC [[8](#ref-8), §2.1 and §2.2]. The cells reached 80 % capacity after about 90–140 cycles
[[8](#ref-8), §3.1]. Plating appeared as loss of cyclable lithium and limited itself because the lost
lithium shifted the electrode balance; the aging rate first rose to a maximum, then fell. Part of the
loss recovered during later cycling at 25 °C, and the ohmic resistance rose as electrolyte was
consumed on the plated lithium [[8](#ref-8), Abstract and §3.1–3.4].

Preger et al. relay earlier reports of a temperature at which LFP cycle aging is lowest, between
5 and 10 °C, with faster aging both above and below it [[5](#ref-5), Temperature dependence]. The work
they cite was not examined for this survey.

These studies refer to ambient or chamber temperature. A charging pack warms itself, so the
temperature that matters is that of the cells, as reported by the BMS.

## References

1. <Ref n="1" />P. Keil, S. F. Schuster, J. Wilhelm, J. Travi, A. Hauser, R. C. Karl, A. Jossen, "Calendar
   aging of lithium-ion batteries. I. Impact of the graphite anode on capacity fade," *Journal of
   The Electrochemical Society* 163(9), A1872–A1880 (2016).
   [doi:10.1149/2.0411609jes](https://doi.org/10.1149/2.0411609jes). Cells: Table I; plateaus:
   Fig. 2 and 5 with text; LFP fade rates: Results, paragraph after Fig. 2; anode potential:
   Conclusions.
2. <Ref n="2" />M. Naumann, F. B. Spingler, A. Jossen, "Analysis and modeling of cycle aging of a commercial
   LiFePO4/graphite cell," *Journal of Power Sources* 451, 227666 (2020).
   [doi:10.1016/j.jpowsour.2019.227666](https://doi.org/10.1016/j.jpowsour.2019.227666). C-rate:
   §2.5, §3.1.2, Table 3, Fig. 3, §3.2.4 and Conclusions; depth of cycle: §3.1.3; temperature: §3.1.4 and Conclusions;
   PV profile: Table 4 and §3.3.2.1.
3. <Ref n="3" />S. Grolleau, A. Delaille, H. Gualous, P. Gyan, R. Revel, J. Bernard, E. Redondo-Iglesias,
   J. Peter, "Calendar aging of commercial graphite/LiFePO4 cell – Predicting capacity fade under
   time dependent storage conditions," *Journal of Power Sources* 255, 450–458 (2014).
   [doi:10.1016/j.jpowsour.2013.11.098](https://doi.org/10.1016/j.jpowsour.2013.11.098). Results:
   §3.1; model lifetimes: Table 5.
4. <Ref n="4" />EVE Power Co., Ltd., *LF280K (3.2V 280Ah) Product Specification*, Version B, effective
   23 March 2021. Parameters: §3; standard charge: §4.2; cycle life: §5.1; storage: §7.
5. <Ref n="5" />Y. Preger, H. M. Barkholtz, A. Fresquez, D. L. Campbell, B. W. Juba, J. Romàn-Kustas,
   S. R. Ferreira, B. Chalamala, "Degradation of commercial lithium-ion cells as a function of
   chemistry and cycling conditions," *Journal of The Electrochemical Society* 167(12), 120532
   (2020). [doi:10.1149/1945-7111/abae37](https://doi.org/10.1149/1945-7111/abae37). Read in the
   accepted manuscript (Sandia report SAND2020-8433J); SoC range: Fig. 5f.
6. <Ref n="6" />Z. Cao, W. Gao, Y. Fu, C. Turchiano, N. Vosoughi Kurdkandi, J. Gu, C. Mi, "Second-life
   assessment of commercial LiFePO4 batteries retired from EVs," *Batteries* 10(9), 306 (2024).
   [doi:10.3390/batteries10090306](https://doi.org/10.3390/batteries10090306). Cell data:
   Table 1; aging results: §3.1.1 and Table 4; recommendation: Conclusions 1–4.
7. <Ref n="7" />T. Rauhala, K. Jalkanen, T. Romann, E. Lust, N. Omar, T. Kallio, "Low-temperature aging
   mechanisms of commercial graphite/LiFePO4 cells cycled with a simulated electric vehicle load
   profile — A post-mortem study," *Journal of Energy Storage* 20, 344–356 (2018).
   [doi:10.1016/j.est.2018.10.007](https://doi.org/10.1016/j.est.2018.10.007). Read in the
   accepted manuscript; cycle life: Table 2 (data from N. Omar et al., *Applied Energy* 113,
   1575–1585 (2014), [doi:10.1016/j.apenergy.2013.09.003](https://doi.org/10.1016/j.apenergy.2013.09.003),
   not read for this survey); plating at sub-zero temperatures: Conclusions.
8. <Ref n="8" />M. Petzl, M. Kasper, M. A. Danzer, "Lithium plating in a commercial lithium-ion battery –
   A low-temperature aging study," *Journal of Power Sources* 275, 799–807 (2015).
   [doi:10.1016/j.jpowsour.2014.11.065](https://doi.org/10.1016/j.jpowsour.2014.11.065).
   Plating causes: Introduction; cell: §2.1; protocol: §2.2; findings: §3.1–3.4 and Conclusions.
9. <Ref n="9" />F. B. Spingler, M. Naumann, A. Jossen, "Capacity recovery effect in commercial LiFePO4 /
   graphite cells," *Journal of The Electrochemical Society* 167(4), 040526 (2020).
   [doi:10.1149/1945-7111/ab7900](https://doi.org/10.1149/1945-7111/ab7900). Abstract;
   cell models and shallow-cycle rate tests: Experimental; temperature and C-rate: Results, Fig. 3a.
