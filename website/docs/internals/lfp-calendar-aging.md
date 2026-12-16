---
title: "LFP calendar aging"
sidebar_position: 12.1
mdx:
  format: mdx
---

import useBrokenLinks from '@docusaurus/useBrokenLinks';

export const Ref = ({n}) => {
  useBrokenLinks().collectAnchor(`ref-${n}`);
  return <a id={`ref-${n}`} />;
};

# LFP calendar aging

*Configuration: [`charger.conf`](../reference/config/charger.md)*

This page collects the storage (calendar-aging) evidence of the [LFP longevity](lfp-longevity.md) survey, which sets out the scope and limits of the evidence and maps it onto the charger settings.

## SoC steps

Keil et al. stored three 18650 cell types, among them the A123 APR18650M1A (1.1 Ah LFP), at
16 SoCs from 0 to 100 % and at 25, 40 and 50 °C for 9 to 10 months [[1](#ref-1)].

Capacity fade did not rise steadily with SoC. It sat on plateaus covering 20–30 % of SoC or more,
with a marked step above about 70 % SoC for the LFP cells (about 60 % for the NCA and NMC cells)
[[1](#ref-1), Fig. 2a–c and text]. The step coincides with the central peak of the graphite in
differential voltage analysis, a graphite lithiation of about 50 %. That peak sat at about 70 % SoC in
the LFP cell and at 57 % in the NCA cell; the position depends on how the electrodes are balanced,
so it differs between cell designs [[1](#ref-1), Fig. 5d–f and text].

The figure shows the LFP cell of that study, the A123 APR18650M1A (1.1 Ah), after about 9 months
of storage at 25, 40 and 50 °C. The 50 °C series has no points at 0 and 45 % SoC. Data digitized
from [[1](#ref-1), Fig. 2c].

![Capacity fade after about 9 months against storage SoC from 0 to 100 % for the A123 APR18650M1A LFP cell, one line each for 25, 40 and 50 °C. Every line falls toward low SoC, is roughly flat between about 40 and 70 % SoC and steps up between 70 and 80 % SoC; at 25 °C the fade rises from about 3.5 % at 70 % SoC to about 5.9 % at 80 % and stays there up to 100 %. Higher temperature shifts the whole line up; at 100 % SoC the fade is about 5.8 % at 25 °C, 9.5 % at 40 °C and 14.8 % at 50 °C. A dashed line at about 70 % SoC marks the calendar-aging step.](img/lfp-longevity/keil-fade-vs-soc.svg)

Keil et al. report no additional fade toward 100 % SoC for the LFP cells, which they attribute to
the lower maximum voltage and the stable LFP lattice [[1](#ref-1), Results]. At 25 and 40 °C the
fade does not rise from 80 to 100 % SoC; at 50 °C it still rises by about 1.3 percentage points (13.5 to
14.8 %). The aging of the LFP cells "correlates entirely with the anode potential", and their
resistance increase was the lowest of the three types and largely independent of storage SoC
[[1](#ref-1), Results and Conclusions].

Fade slows with time, roughly with its square root, and is largest in the first weeks. At nine
months it was still growing by about 0.2 percentage points per month at 25 °C and about 0.5 at
50 °C [[1](#ref-1), Results]. The authors recommend keeping the graphite less than 50 % lithiated for
long-term storage [[1](#ref-1), Conclusions].

Naumann et al. stored the Sony/Murata US26650FTC1 (3 Ah LFP) at 17 combinations of temperature
(0–60 °C) and SoC for 885 days [[2](#ref-2)]. Capacity loss grew with storage SoC, but between
37.5 % and 62.5 % SoC there was almost no difference at 40 °C [[2](#ref-2), Fig. 2c]. A cell
stored at 50 % SoC and 25 °C lost about 4.7 % of its capacity in 885 days [[2](#ref-2), §3.1.2].

In the accompanying dissertation, cells stored at 0 °C and 10 °C showed almost no aging compared
with the higher temperatures, although their periodic check-ups ran at 25 °C [[3](#ref-3), §4.4].

## Storage temperature

In the study below, storage SoC was secondary to temperature. With only three storage SoCs,
[[4](#ref-4)] could not resolve plateaus 20–30 % wide such as the [SoC steps](#soc-steps) of
[[1](#ref-1)]; its cells stored at higher SoC still aged faster [[4](#ref-4), §3.1.1].

Grolleau et al. stored a commercial 15 Ah graphite/LFP cell at 30, 45 and 60 °C and at 30, 65
and 100 % SoC for at least 450 days [[4](#ref-4)]. The measured losses were [[4](#ref-4), §3.1]:

- fully charged, 450 days: less than 10 % at 30 °C and 20 % at 45 °C
- fully charged, 60 °C: 20 % in about 60 days, against about 100 days at 30 % SoC

The authors conclude that storage SoC "is of secondary importance compared to storage
temperature, but its influence increases with temperature", and that below 30 °C the SoC
influence predicted by their model is minor [[4](#ref-4), §3.2 and Conclusion].

Extrapolating their fitted model, the authors estimate an end of life at 100 % SoC of 20, 13.5
and 9 years at 20, 25 and 30 °C [[4](#ref-4), Table 5]. These figures are not observations.

Lam et al. analysed calendar aging of several commercial cell types over up to 13 years,
including two K2 Energy LFP 18650 types stored at 24, 45, 60 and 85 °C and 50 or 100 % SoC for
up to 7.8 years [[5](#ref-5), Table 1]. Across the data set the activation energy of capacity fade generally decreased with
increasing SoC, and fits with a single activation energy did not describe the temperature
dependence well.

The two LFP types from the same manufacturer had nearly identical temperature dependence at 50 %
SoC but very different dependence at 100 % SoC [[5](#ref-5)]. A temperature or SoC sensitivity
measured on one LFP cell is therefore not safely transferable to another.

## Manufacturer data

The specification of a widely used 280 Ah prismatic cell, the EVE LF280K, gives a long-term
storage temperature of 0–35 °C (within one year), a storage SoC of 30–50 %, a self-discharge of
at most 3 % per month at 25 °C and 30–50 % SoC, and a recommended operating SoC range of
10–90 % [[6](#ref-6), §3 rows 6, 9 and 11; §7]. The specification gives no self-discharge figure
for a full cell.

## References

1. <Ref n="1" />P. Keil, S. F. Schuster, J. Wilhelm, J. Travi, A. Hauser, R. C. Karl, A. Jossen, "Calendar
   aging of lithium-ion batteries. I. Impact of the graphite anode on capacity fade," *Journal of
   The Electrochemical Society* 163(9), A1872–A1880 (2016).
   [doi:10.1149/2.0411609jes](https://doi.org/10.1149/2.0411609jes). Cells: Table I; plateaus:
   Fig. 2 and 5 with text; LFP fade rates: Results, paragraph after Fig. 2; anode potential:
   Conclusions.
2. <Ref n="2" />M. Naumann, M. Schimpe, P. Keil, H. C. Hesse, A. Jossen, "Analysis and modeling of calendar
   aging of a commercial LiFePO4/graphite cell," *Journal of Energy Storage* 17, 153–169 (2018).
   [doi:10.1016/j.est.2018.01.019](https://doi.org/10.1016/j.est.2018.01.019). SoC dependence:
   §3.1.1, Fig. 2c; 4.7 % at 25 °C: §3.1.2.
3. <Ref n="3" />M. Naumann, *Techno-economic evaluation of stationary battery energy storage systems with
   special consideration of aging*, Dr.-Ing. dissertation, Technical University of Munich (2018).
   [mediaTUM 1434981](https://mediatum.ub.tum.de/doc/1434981/1434981.pdf). Storage at 0 and 10 °C:
   §4.4; 0.2 C cell: §4.6.2.2; summary: §7.1.
4. <Ref n="4" />S. Grolleau, A. Delaille, H. Gualous, P. Gyan, R. Revel, J. Bernard, E. Redondo-Iglesias,
   J. Peter, "Calendar aging of commercial graphite/LiFePO4 cell – Predicting capacity fade under
   time dependent storage conditions," *Journal of Power Sources* 255, 450–458 (2014).
   [doi:10.1016/j.jpowsour.2013.11.098](https://doi.org/10.1016/j.jpowsour.2013.11.098). Results:
   §3.1; model lifetimes: Table 5.
5. <Ref n="5" />V. N. Lam, X. Cui, F. Stroebl, M. Uppaluri, S. Onori, W. C. Chueh, "A decade of insights:
   Delving into calendar aging trends and implications," *Joule* 9(1), 101796 (2025).
   [doi:10.1016/j.joule.2024.11.013](https://doi.org/10.1016/j.joule.2024.11.013). Cell list:
   Table 1; activation energies: Fig. 4 and text.
6. <Ref n="6" />EVE Power Co., Ltd., *LF280K (3.2V 280Ah) Product Specification*, Version B, effective
   23 March 2021. Parameters: §3; standard charge: §4.2; cycle life: §5.1; storage: §7.
