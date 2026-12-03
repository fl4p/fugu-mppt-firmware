*this document is an LLM generated placeholder*

# PV array orientation from converter data (2026-12-02)

Question: can fry's and flat's array tilt and azimuth be estimated from sweep/telemetry data plus the
sun position? Tool: `etc/pv_orientation.py` (site from `etc/site.env`, gitignored). Plots and numbers:
`doc/research/pv-orientation/{fry,flat}.png`, `fit.json`.

## Method

- **sweep**: low-voltage end of each global sweep (`sweep` measurement, median of P/V over the lowest
  15 % of the V span, about 28–33 V against Vmpp 54–64 V) ≈ Isc, which is proportional to plane-of-array
  irradiance and nearly temperature-independent. Data only since 2026-11-26.
- **mpp**: median output power in 2-min bins of `mppt` where every sampled `mppt_state` is 4 (tracking,
  no CV/CC limit), since 2026-11-01. Power rather than P/Ui: on the flat top the tracker sits anywhere
  between about 51 and 55 V, which moves Impp by ~7 % while P stays within 1 %. Temperature
  (−0.35 %/K) is not modelled.
- Steady sky: the bin's |2nd difference| / value < 1.5 % (mpp); a sweep needs ≥ 3 steady bins within
  ±7 min.
- Model: I = k · E_poa(tilt, az), with pvlib solar position, Hay-Davies transposition, albedo 0.2,
  ASHRAE IAM (b0 0.05) on the beam. Beam and diffuse come from the Ineichen clear-sky shape scaled per
  hour to Open-Meteo's satellite archive (hourly GHI/DNI/DHI, site rounded to 0.1°, cached in
  `~/.cache/pv_orientation/`); only hours with satellite GHI ≥ 0.8 × clear sky are used. `--irr none`
  gives the pure clear-sky fit (Linke turbidity climatology) of the first pass.
- Sweeps that stop above 0.6 · Voc (charger limiting) have no Isc plateau and are dropped. Grid search, then
  residual clipping (10 → 6 → 4 %), then a soft-L1 least-squares fit. Sun elevation must be > 8°.
- Shading: a sweep whose I at 0.75·Voc falls below 0.82·I_low (a bypass-diode step) and recurs on
  another day within ±3° sun azimuth bounds the usable sun-azimuth window.

## Shading found

| Array | Shaded when sun azimuth | Evidence |
|-------|-------------------------|----------|
| fry   | < ~136° (morning, sun ≲ 18°) and > ~211° (from ~14:35 UTC) | two power peaks, Vmpp 63 → 53 → 42 → 31 V as the afternoon goes on, every clear day |
| flat  | > ~234° (sun ≲ 9°) | steps only in the last ~30 min before sunset |

Unshaded, fry and flat fit within 1.5–1.8 % RMS. Before the shading cut, fry's power fit gave
azimuth 167° (pulled east by the afternoon shade) against 179° from its sweeps.

## Results (fit 2026-11-01 … 2026-12-02)

### Pass 1: clear-sky model only

| Array | Source | Azimuth | Tilt (best) | Tilt, turbidity ×0.8 / ×1.25 | Per-day tilt spread |
|-------|--------|---------|-------------|------------------------------|---------------------|
| flat  | mpp (20 days) | 183.1° | 63° | 52° / 83° | 34–84° (8 days) |
| flat  | sweep (5 days, before shade cut) | 184.2° | 51° | 39° / 77° | — |
| fry   | mpp (12 days) | 181.6° | 90° (bound) | 90 / 90 | 48–85° (2 days) |
| fry   | sweep (6 days) | 180.5° | 80° | 69° / 90° | — |

Tilt trades off against turbidity: both widen or narrow the daily curve the same way.

### Pass 2: satellite irradiance

| Array | Source | Azimuth | Tilt: seamless / SARAH3 / LSA SAF | Turbidity ×0.8 / ×1.25 | Per-day tilt (seamless) |
|-------|--------|---------|-----------------------------------|------------------------|-------------------------|
| flat  | mpp (19 days) | 180.7° (179.9–183.2) | 79° / 72° / 56° | 85° / 78° | 71–90° (8 days) |
| fry   | sweep (5 days) | 179.3° (179.3–180.5) | 54° / 90° / 23° | 54° / 52° | — |
| fry   | mpp (13 days) | 179.2° (176.1–180.7) | 90° / 90° / 90° (bound) | 90° / 90° | 90° (2 days) |

The satellite data remove the turbidity sensitivity but replace it with a larger one: the products
disagree on the beam/diffuse split. In clear hours (11-22 noon) seamless gives DNI 786 W/m², the
EUMETSAT product 886 W/m², Ineichen 964 W/m²; satellite DHI is 80–130 W/m² against Ineichen's ~40.
GHI agrees within ~5 %. Hourly resolution also hides sub-hour variation.

### Conclusions

- **Azimuth is well determined**: both arrays face due south, flat 181–184°, fry 179–181°, across
  sources, irradiance products, turbidity and albedo.
- **Tilt is not determined** by this data. All fits put both arrays steep (≥ ~50°, facing the winter
  noon sun at ~30° elevation), but where in 50–90° depends on the assumed beam/diffuse split. For fry
  the unshaded window (~10:25–14:30 UTC) is also too narrow.

## What would pin the tilt

1. An inclinometer reading on the panel frame. Use the fit for azimuth only.
2. Array nameplate Wp (or Isc × strings): with GHI known to ~5 %, k becomes a check. flat's k is
   708 W per kW/m² at 79° tilt but 624 at 56°, a 12 % difference.
3. Spring and summer data: tilt changes the seasonal amplitude more than the beam/diffuse split does.
4. A local plane-of-array or GHI+DHI sensor.

## Caveats

- The steadiness filter keeps 30–50 % of the bins; partly cloudy days contribute only short spans.
- The mpp source ignores temperature: afternoon modules run warmer, which biases azimuth slightly east
  (flat: mpp 183.1° vs sweep 184.2°).
- The sweep source has only ~1 week of data and gets too few clear samples for flat once the residual
  clip reaches 4 %.
- Daytime afternoons with ~60–120 W on 11-29 and 12-01 were charger limiting (CV/float, battery full),
  not cloud: the satellite shows clear sky. Only bins where the tracker holds the MPP are used.

## Yield levers (2026-12-02)

Script: `doc/research/pv-orientation/yield_analysis.py`. Potential = fitted k × POA (seamless-satellite
fit, hourly satellite scaled to the clear-sky shape) per 5-min bin; the gap to the actual output is
booked by `mppt_state`: CV/CC limited → curtailed, tracking outside the unshaded sun-azimuth window →
shaded, converter off → off, rest → other (model error, clouds within the hour, temperature, tracking).
Tilt uncertainty makes the potential uncertain by roughly ±10 % on cloudy days.

### Loss breakdown, 2026-11-01 … 2026-12-02

| Array | Potential | Actual | Curtailed | Shaded | Off | Other |
|-------|-----------|--------|-----------|--------|-----|-------|
| flat  | 85.1 kWh | 64.0 kWh (75 %) | 13.1 (15 %) | 1.2 (1 %) | 2.7 (3 %) | 9.7 (11 %) |
| fry   | 72.0 kWh | 45.4 kWh (63 %) | 16.7 (23 %) | 7.2 (10 %) | 1.3 (2 %) | 4.3 (6 %) |

Curtailment concentrates on sunny days after the battery is full (11-25, 11-27, 11-29, 12-01: 1.5–2.2
kWh per array per day).

### Tilt vs yield (SARAH3 2025, south-facing POA)

| Tilt | Year | Nov–Jan mean | Mar | Jun |
|------|------|--------------|-----|-----|
| 30°  | 100 % | 87 % | 99 % | 91 % |
| 40°  | 99 % | 94 % | 100 % | 84 % |
| 50°  | 95 % | 98 % | 98 % | 75 % |
| 60°  | 89 % | 100 % | 93 % | 64 % |
| 70°  | 81 % | 99 % | 86 % | 52 % |
| 80°  | 71 % | 95 % | 77 % | 40 % |
| 90°  | 60 % | 88 % | 66 % | 28 % |

Each column relative to its best tilt. Year best at 25–35° (2055 kWh/m²), Nov–Jan best at 60°
(138 kWh/m² per month).

### Tracking under fry's partial shade

Median tracked power in the 2 min before a sweep, relative to the sweep's peak: 0.956 in fry's shaded
windows, 0.997 unshaded (n = 35 / 72, 2026-11-26 … 12-02). Some cases are large (11-30 14:44: 213 W
before, 384 W after), but clouds and charger limiting also enter this ratio. At most ~4 % of fry's
shaded-window energy.
