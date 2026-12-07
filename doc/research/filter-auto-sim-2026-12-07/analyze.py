#!/usr/bin/env python3
"""Gains of filter configs over the fleet config per case family (filter-grid.py table output).

  analyze.py OAT.jsonl [--dpn DPN.jsonl] [--md]
"""
import json, math, sys
from collections import defaultdict

ENERGY_SCEN = ('wx-sun-fry', 'wx-sun-flat', 'wx-cloud', 'wx-cloud-cv', 'wx-ovl-ctl', 'wx-ovl-sun')


def label(cfg):
    return ','.join(f'{k}={v}' for k, v in sorted(cfg.items())) or 'fleet'


def cond(c):
    return (c['fam'], c['scen'], c.get('p', ''))


def sd(x):
    if len(x) < 2: return 0.0
    m = sum(x) / len(x)
    return math.sqrt(sum((v - m) ** 2 for v in x) / (len(x) - 1))


def load(path):
    rows = [json.loads(l) for l in open(path)]
    by = {}
    for r in rows:
        if 'parse_err' in r: print('parse error', r['case'], r['parse_err'], file=sys.stderr); continue
        by[(cond(r['case']), r['case']['ofs'], label(r['cfg']))] = r
    return by


def regress(r, bs):
    """limiter / protection regressions of run r beyond the worst fleet-config seed of its condition (bs)"""
    w = []
    mx = lambda k: max(b.get(k, 0) for b in bs)
    if r.get('trips', 0) > mx('trips'): w.append(f"trips {mx('trips'):.0f}->{r['trips']:.0f}")
    if r.get('vo_int', 0) > 1.25 * mx('vo_int') + 0.05: w.append(f"Vout-over {mx('vo_int'):.3f}->{r['vo_int']:.3f} Vs")
    if r.get('io_int', 0) > 1.25 * mx('io_int') + 0.5: w.append(f"Iout-over {mx('io_int'):.2f}->{r['io_int']:.2f} As")
    if all(b.get('ovl_pass') for b in bs) and r.get('ovl_pass') is False: w.append('OVL FAIL')
    if all(b.get('cv_pass') for b in bs) and r.get('cv_pass') is False: w.append('CVHOLD FAIL')
    if r.get('c15_t', 0) > mx('c15_t') + 1: w.append(f"cell>eoc+15mV {mx('c15_t'):.0f}->{r['c15_t']:.0f} s")
    if r.get('c_peak', 0) > mx('c_peak') + 0.002: w.append(f"cell peak {mx('c_peak'):.4f}->{r['c_peak']:.4f}")
    return w


def settle_ok(r):
    return r.get('st_iout', 0) <= 250 and max(r.get(k, 0) for k in ('st_vin', 'st_vout', 'st_iout', 'st_iin')) <= 600


def gains(by):
    """per (cond, cfg): seed gains of hc_whole, base spread, regressions, settle flag"""
    out = {}
    keys = defaultdict(set)
    for (cd, ofs, lb) in by: keys[cd].add(ofs)
    labels = sorted({k[2] for k in by})
    for cd, seeds in keys.items():
        for lb in labels:
            g, bs, reg, st = [], [], [], True
            for o in sorted(seeds):
                r, b = by.get((cd, o, lb)), by.get((cd, o, 'fleet'))
                if not r or not b: continue
                st &= settle_ok(r)
                fl = [by[(cd, x, 'fleet')] for x in seeds if (cd, x, 'fleet') in by]
                reg += [f"ofs {o}: {w}" for w in regress(r, fl)] if lb != 'fleet' else []
                if cd[1] in ENERGY_SCEN and 'hc_whole' in r:
                    g.append(r['hc_whole'] - b['hc_whole']), bs.append(b['hc_whole'])
            out[(cd, lb)] = dict(g=g, mean=sum(g) / len(g) if g else float('nan'), sdg=sd(g), sdb=sd(bs),
                                 base=sum(bs) / len(bs) if bs else float('nan'), reg=reg, settle=st)
    return out


def main():
    a = sys.argv[1:]
    by = load(a[0])
    G = gains(by)
    fams = sorted({cd[0] for (cd, lb) in G})
    labels = sorted({lb for (cd, lb) in G}, key=lambda s: (s != 'fleet', s))
    print('## per family: mean whole-run harvest gain over the energy conditions [pp], (conditions passing the gate)')
    for f in fams:
        print(f'\n### {f}')
        for lb in labels:
            cs = [(cd, v) for (cd, l), v in G.items() if cd[0] == f and l == lb and v['g']]
            if not cs: continue
            m = sum(v['mean'] for cd, v in cs) / len(cs)
            gate = [cd for cd, v in cs if v['mean'] - 2 * max(v['sdg'], v['sdb']) >= 0.3]
            regs = sum(len(v['reg']) for (cd, l), v in G.items() if cd[0] == f and l == lb)
            st = all(v['settle'] for (cd, l), v in G.items() if cd[0] == f and l == lb)
            print(f"{lb:28} mean {m:+.3f}  settle {'ok' if st else 'OVER'}  regressions {regs}  gate-pass "
                  f"{','.join(f'{c[1]}{c[2]}' for c in gate) or '-'}")
    print('\n## per condition (fleet harvest, seed sd; gain mean / sd per config)')
    for f in fams:
        for cd in sorted({cd for (cd, l) in G if cd[0] == f}, key=str):
            b = G[(cd, 'fleet')]
            row = f"{f:16} {cd[1]:14} {str(cd[2]):>4} fleet {b['base']:7.3f} sd {b['sdb']:.3f} |"
            for lb in labels[1:]:
                v = G.get((cd, lb))
                if v and v['g']: row += f" {lb.split('=')[0][:5]}={lb.split('=')[1] if '=' in lb else ''}:{v['mean']:+.2f}/{v['sdg']:.2f}"
                if v and v['reg']: row += '!'
            print(row)
    print('\n## regressions')
    for (cd, lb), v in sorted(G.items(), key=lambda kv: str(kv[0])):
        if v['reg'] and lb != 'fleet': print(cd, lb, '; '.join(v['reg']))


if __name__ == '__main__':
    main()
