#!/usr/bin/env python3
"""Off-frequency spiky bus load (plan_offfreq.py): per profile, bus frequency and scenario, notch + despike 0 against
both + despike 0/8, paired by seed: cap-compliant harvest (cc_whole) gain, its worst seed, trips, Vout over cap and
Iout over limit from t = 0, OVL verdicts.

  analyze_offfreq.py OFFFREQ.jsonl[.gz]
"""
import gzip, json, sys
from collections import defaultdict

BASE = ('notch', 0)
CFGS = [('both', 0), ('both', 8)]
SCENS = ('wx-sun-fry', 'wx-sun-flat', 'wx-cloud', 'wx-cloud-cv', 'wx-ovl-sun')
mean = lambda x: sum(x) / len(x)


def main():
    p = sys.argv[1]
    rows = [json.loads(l) for l in (gzip.open(p, 'rt') if p.endswith('.gz') else open(p))]
    by = {}
    for r in rows:
        if 'parse_err' in r or 'cc_whole' not in r: raise ValueError(f"unparsed row {r['case']} {r['cfg']}")
        c = r['case']
        by[(c['noise'], c['bus_hz'], c['scen'], c['ofs'], (r['cfg']['mode'], r['cfg']['despike']))] = r
    conds = sorted({k[:3] for k in by}, key=lambda k: (k[0], k[1], SCENS.index(k[2])))
    seeds = sorted({k[3] for k in by})
    miss = [(cd, o, g) for cd in conds for o in seeds for g in [BASE] + CFGS if (*cd, o, g) not in by]
    for m in miss: print('MISSING', m, file=sys.stderr)
    print('| profile | bus Hz | scenario | notch+d0 cc % | both+d0 gain (worst seed) | both+d8 gain (worst seed) |'
          ' trips n/b0/b8 | Vout>cap s n/b8 (max mV) | Iout over As n/b8 | OVL pass n/b0/b8 |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    worst = defaultdict(lambda: (1e9, None))
    for cd in conds:
        g = lambda cfg: [by[(*cd, o, cfg)] for o in seeds if (*cd, o, cfg) in by]
        b = g(BASE)
        cell = []
        for cfg in CFGS:
            pr = [(by[(*cd, o, cfg)]['cc_whole'] - by[(*cd, o, BASE)]['cc_whole']) for o in seeds
                  if (*cd, o, cfg) in by and (*cd, o, BASE) in by]
            cell.append(f"{mean(pr):+.2f} ({min(pr):+.2f})" if pr else '-')
            if pr and mean(pr) < worst[cfg][0]: worst[cfg] = (mean(pr), cd)
        tr = '/'.join(f"{sum(r['trips0'] for r in g(c)):.0f}" for c in [BASE] + CFGS)
        vo = '/'.join(f"{mean([r['vo_t0'] for r in g(c)]):.1f}" for c in (BASE, CFGS[1]))
        vm = max(r['vo_max0'] for r in g(CFGS[1])) * 1e3 if g(CFGS[1]) else 0
        io = '/'.join(f"{mean([r['io_int0'] for r in g(c)]):.1f}" for c in (BASE, CFGS[1]))
        ov = '/'.join(str(sum(1 for r in g(c) if r.get('ovl_pass'))) for c in [BASE] + CFGS) \
            if cd[2] == 'wx-ovl-sun' else ''
        print(f"| {cd[0]} | {cd[1]} | {cd[2]} | {mean([r['cc_whole'] for r in b]):.2f} | {cell[0]} | {cell[1]} |"
              f" {tr} | {vo} ({vm:.0f}) | {io} | {ov} |")
    whys = defaultdict(lambda: defaultdict(int))
    for k, r in by.items():
        for w in filter(None, (r.get('trip_why') or '').split(', ')): whys[k[4]][w] += 1
    print('\nworst mean gain:', {f'{m}+d{d}': (round(v, 2), cd) for (m, d), (v, cd) in worst.items()})
    print('trip causes (runs):', {f'{m}+d{d}': dict(w) for (m, d), w in whys.items()})


if __name__ == '__main__':
    main()
