---
title: "LFP cycle aging"
sidebar_position: 12.2
mdx:
  format: mdx
---

import useBrokenLinks from '@docusaurus/useBrokenLinks';

export const Ref = ({n}) => {
  useBrokenLinks().collectAnchor(`ref-${n}`);
  return <a id={`ref-${n}`} />;
};

# LFP cycle aging

*Configuration: [`charger.conf`](../reference/config/charger.md)*

This page collects the cycling evidence of the [LFP longevity](lfp-longevity.md) survey, which sets out the scope and limits of the evidence and maps it onto the charger settings.

## Average SoC

Zsoldos et al. cycled 240 mAh LFP/graphite pouch cells at C/3 for about 2500 h, at 40 and 55 °C,
with two electrolyte salts [[1](#ref-1)]. The first comparison, of a low and a high SoC window,
also used two graphites [[1](#ref-1), Figs. 2–3]. The five-window comparison used one graphite
(LFP/AG1 cells). For both salts and both temperatures, capacity retention ranked as follows
[[1](#ref-1), Discussion, Fig. 9]:

| rank | SoC window | depth | average SoC |
|---|---|---|---|
| 1 (best) | 0–25 % | 25 % | 12.5 % |
| 2 | 0–60 % | 60 % | 30 % |
| 3 | 0–80 % | 80 % | 40 % |
| 4 | 0–100 % | 100 % | 50 % |
| 5 (worst) | 75–100 % | 25 % | 87.5 % |

The partial windows are nominal: each cycled a fixed charge set on the initial 240 mAh capacity,
so as capacity fades it covers a wider part of the remaining capacity [[1](#ref-1), Results].

The ranking follows average SoC, not depth of discharge: the 75–100 % window cycles a quarter of
the capacity and still aged fastest. After 2500 h the best cells retained 97 % and the worst 76 %
of their capacity.

![The five SoC windows of the cycling test as horizontal bars on a 0–100 % SoC axis, ranked from best at the top to worst at the bottom: 0–25, 0–60, 0–80, 0–100 and 75–100 %, with a marker at each average SoC (12.5, 30, 40, 50 and 87.5 %). The average SoC rises with every rank. The best window, 0–25 %, and the worst, 75–100 %, are highlighted: both have a depth of 25 %.](img/lfp-longevity/soc-windows.svg)

The SoC window outweighed every other factor tested. In the fade-rate comparison, each factor
changed the fade rate by [[1](#ref-1), Fig. 2c–d]:

- SoC window: 250–400 %
- temperature: 15–50 %
- electrolyte salt: 5–30 %

The authors conclude that average SoC was the most critical factor "over the factors of
temperature, depth of discharge, electrolyte salt choice or graphite choice"
[[1](#ref-1), Conclusions].

Cycling low costs little voltage: the average discharge voltage was 3.3 V in the 75–100 % window
and 3.15 V in the 0–25 % window [[1](#ref-1), Discussion].

Limits of this study: the test was too short for lifetime extrapolation, and the authors mention
preliminary, unpublished results suggesting that cells cycled at high average SoC may recover in
later cycles [[1](#ref-1), Discussion]. Charge rate was not varied, and 25 °C was not tested.

## Depth of cycle

Naumann et al. cycled the 3 Ah 26650 cell of their calendar study [[2](#ref-2)], the Sony/Murata US26650FTC1, at 19 test points for 885 days,
up to about 10 600 full equivalent cycles (FEC) [[3](#ref-3)].

At the end of the test the total capacity loss was higher for larger depths of cycle. Cells with
shallow cycles (depth below 80 %) first lost capacity faster, with a partly reversible loss, and
then levelled off after about 1000 FEC [[3](#ref-3), §3.1.3 and Conclusions]. For 20 % cycles,
the window centred on 50 % SoC aged more than the windows centred on 25 % or 75 %
[[3](#ref-3), Conclusions]. The authors did not see the effect in two realistic load profiles
with moving SoC ranges and left its mechanism to a follow-up publication
[[3](#ref-3), Conclusions and Outlook].

A later paper by the same group, Spingler et al., reports a capacity recovery of more than 10 %
after continuous shallow cycling of commercial LFP/graphite cells. They studied shallow cycling
in three cell models (two 26650, one 18650); the main experiments used the Sony/Murata cell
also studied in [[2](#ref-2)] [[8](#ref-8), Abstract and Experimental]. A large part of the shallow-cycling
loss was recovered by holding the cells at 0 % or 100 % SoC, and differential voltage analysis
and post-mortem experiments point to strongly non-uniform lithium distributions in the
electrodes [[8](#ref-8), Abstract].

Naumann's dissertation reports that no clear relation between SoC range and degradation could be
stated for the first 5000 FEC [[4](#ref-4), §7.1].

Preger et al. cycled the A123 APR18650M1A over 0–100 %, 20–80 % and 40–60 % SoC, that is,
different depths around the same 50 % midpoint [[5](#ref-5)]. Fade increased with depth of
discharge for all three chemistries tested, but the SoC range had little effect on the capacity
of the LFP cells at 200 equivalent full cycles in their statistical analysis
[[5](#ref-5), Fig. 5f].

Most LFP cells were still above 80 % capacity when the study ended. Extrapolating those at their
final linear fade rate gives a cycle life to 80 % of 2500 to 9000 equivalent full cycles
[[5](#ref-5)].

## High-rate results

At 4 C the [average-SoC ranking](#average-soc) reverses in Stroe's thesis, where low average
SoC aged cells faster than high. The conclusion of a pulse study points the same way, although
its measured capacities do not.

In the thesis, 2.5 Ah LFP/graphite cells cycled at 4 C, 42.5 °C and 35 % depth of cycle around
average SoCs of 27.5, 50 and 72.5 % lost capacity faster the lower the average SoC
[[6](#ref-6), Table 5.2 and §7.2.4]. The cells had not reached end of life, the fits were
extrapolated, and the author notes that the result is opposite to his own calendar aging result,
where lower storage SoC aged less [[6](#ref-6), §7.2.4].

Kang et al. held commercial 18650 LFP cells at 30, 50, 70 and 90 % SoC and applied symmetric 4 C
charge and discharge pulses of 18 s (2 % of capacity), 500 per cycle [[7](#ref-7), Table 2].
Their measured capacity loss, on cells of about 1.88 Ah, rose with SoC
[[7](#ref-7), Table 3]:

| SoC | capacity loss |
|---|---|
| 30 % | 2.6–3.8 mAh |
| 50 % | 13.5–13.9 mAh |
| 70 % | 14.5–15.6 mAh |
| 90 % | 91–93 mAh |

From impedance analysis, however, the authors conclude that the loss of lithium inventory was
largest at 30 % SoC, and they advise avoiding low SoC [[7](#ref-7), Analysis of the EIS and
Conclusion].
The low-SoC penalty in [[7](#ref-7)] therefore rests on that diagnostic interpretation, not on
the measured capacities.

Both studies used 4 C, twelve times the rate of [[1](#ref-1)]. Zsoldos et al. note that the Stroe
result could be confounded by lithium plating at fast currents and that storage at high SoC aged
faster in the same works, and they suggest that the failure regime may depend on current
[[1](#ref-1), Results]. None of these high-rate results was obtained at the currents of solar
charging.

## Solar rates

Naumann et al. validated their combined model with a synthetic PV home-storage profile: SoC
between 5.4 % and 80 % (average 51.4 %), average charge rate 0.243 C, at 40 °C for 885 days
[[3](#ref-3), Table 4 and §3.3.2]. The model attributed 9.21 % capacity loss to calendar aging
and 3.64 % to cycling, so cycling was 28 % of the estimated total [[3](#ref-3), §3.3.2.1].

In the dissertation, a cell cycled at 0.2 C with an 80 % depth of cycle lost about 14.5 % in 885
days at 40 °C, and its aging was "dominated by calendar aging due to small additional cycle aging
with low C-rates" [[4](#ref-4), §4.6.2.2].

At solar charge rates, then, where the pack rests and how warm it is matter at least as much as
how it is cycled.

## References

1. <Ref n="1" />E. S. Zsoldos, D. T. Thompson, W. Black, S. M. Azam, J. R. Dahn, "The operation window of
   lithium iron phosphate/graphite cells affects their lifetime," *Journal of The Electrochemical
   Society* 171(8), 080527 (2024).
   [doi:10.1149/1945-7111/ad6cbd](https://doi.org/10.1149/1945-7111/ad6cbd). Two-window comparison:
   Figs. 2–3; five-window ranking: Fig. 9 and Discussion; voltage hold: Methods "Voltage hold protocol" and Fig. 4b.
2. <Ref n="2" />M. Naumann, M. Schimpe, P. Keil, H. C. Hesse, A. Jossen, "Analysis and modeling of calendar
   aging of a commercial LiFePO4/graphite cell," *Journal of Energy Storage* 17, 153–169 (2018).
   [doi:10.1016/j.est.2018.01.019](https://doi.org/10.1016/j.est.2018.01.019). SoC dependence:
   §3.1.1, Fig. 2c; 4.7 % at 25 °C: §3.1.2.
3. <Ref n="3" />M. Naumann, F. B. Spingler, A. Jossen, "Analysis and modeling of cycle aging of a commercial
   LiFePO4/graphite cell," *Journal of Power Sources* 451, 227666 (2020).
   [doi:10.1016/j.jpowsour.2019.227666](https://doi.org/10.1016/j.jpowsour.2019.227666). C-rate:
   §2.5, §3.1.2, Table 3, Fig. 3, §3.2.4 and Conclusions; depth of cycle: §3.1.3; temperature: §3.1.4 and Conclusions;
   PV profile: Table 4 and §3.3.2.1.
4. <Ref n="4" />M. Naumann, *Techno-economic evaluation of stationary battery energy storage systems with
   special consideration of aging*, Dr.-Ing. dissertation, Technical University of Munich (2018).
   [mediaTUM 1434981](https://mediatum.ub.tum.de/doc/1434981/1434981.pdf). Storage at 0 and 10 °C:
   §4.4; 0.2 C cell: §4.6.2.2; summary: §7.1.
5. <Ref n="5" />Y. Preger, H. M. Barkholtz, A. Fresquez, D. L. Campbell, B. W. Juba, J. Romàn-Kustas,
   S. R. Ferreira, B. Chalamala, "Degradation of commercial lithium-ion cells as a function of
   chemistry and cycling conditions," *Journal of The Electrochemical Society* 167(12), 120532
   (2020). [doi:10.1149/1945-7111/abae37](https://doi.org/10.1149/1945-7111/abae37). Read in the
   accepted manuscript (Sandia report SAND2020-8433J); SoC range: Fig. 5f.
6. <Ref n="6" />D.-I. Stroe, *Lifetime Models for Lithium-ion Batteries used in Virtual Power Plant
   Applications*, PhD thesis, Department of Energy Technology, Aalborg University (2014).
   Test matrix: §5.3, Table 5.2; average-SoC dependence: §7.2.4, Eq. 7.6.
7. <Ref n="7" />J. Kang, G. Yang, Y. Wang, J. V. Wang, Q. Wang, G. Zhu, "Study of aging mechanisms in
   LiFePO4 batteries with various SOC levels using the zero-sum pulse method," *iScience*
   27(7), 110287 (2024).
   [doi:10.1016/j.isci.2024.110287](https://doi.org/10.1016/j.isci.2024.110287). Protocol:
   Table 2; lithium inventory: Analysis of the EIS; findings: Conclusion.
8. <Ref n="8" />F. B. Spingler, M. Naumann, A. Jossen, "Capacity recovery effect in commercial LiFePO4 /
   graphite cells," *Journal of The Electrochemical Society* 167(4), 040526 (2020).
   [doi:10.1149/1945-7111/ab7900](https://doi.org/10.1149/1945-7111/ab7900). Abstract;
   cell models and shallow-cycle rate tests: Experimental; temperature and C-rate: Results, Fig. 3a.
