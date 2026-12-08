#!/usr/bin/env python3
"""Gains of filter configs over the fleet config per case family (filter-grid.py table output).

  analyze.py OAT.jsonl [--dpn DPN.jsonl] [--md]
"""
import gzip, json, math, sys
from collections import defaultdict

ENERGY_SCEN = ('wx-sun-fry', 'wx-sun-flat', 'wx-cloud', 'wx-cloud-cv', 'wx-ovl-ctl', 'wx-ovl-sun')


def label(cfg):
    return ','.join(f'{k}={v}' for k, v in sorted(cfg.items())) or 'fleet'


def cond(c):
    return (c['fam'], c['scen'], c.get('p', ''))


def sd(x):
    if len(x) < 2: return float('nan')  # one seed has no spread: the gate cannot pass on it
    m = sum(x) / len(x)
    return math.sqrt(sum((v - m) ** 2 for v in x) / (len(x) - 1))


def load(path):
    rows = [json.loads(l) for l in (gzip.open(path, 'rt') if path.endswith('.gz') else open(path))]
    by = {}
    for r in rows:
        if 'parse_err' in r: print('parse error', r['case'], r['parse_err'], file=sys.stderr); continue
        by[(cond(r['case']), r['case']['ofs'], label(r['cfg']))] = r
    return by


# metrics a run must carry per scenario kind; a missing one is a regression ("unevaluable"), never a pass
NEED_WX = ('trips', 'vo_int', 'io_int', 'hc_whole')
NEED_CV = ('trips', 'io_int', 'c15_t', 'c_peak', 'cv_pass')


def need(r):
    s = r['case']['scen']
    k = NEED_CV if s.startswith('cv-hold') else NEED_WX
    if s.startswith('wx-ovl'): k += ('ovl_pass',)
    return [x for x in k if x not in r]


def regress(r, bs):
    """limiter / protection regressions of run r beyond the worst fleet-config seed of its condition (bs)"""
    if not bs: raise ValueError(f"no baseline runs for {r['case']}")
    w = [f"unevaluable: {r['case']['scen']} lacks {','.join(m)}" for m in [need(r)] if m]
    w += [f"unevaluable: baseline lacks {','.join(m)}" for m in {tuple(need(b)) for b in bs} if m]
    if w: return w
    mx = lambda k: max(b[k] for b in bs)
    has = lambda k: k in r and all(k in b for b in bs)
    # sfx '0': the same stats from t = 0 (binaries from 188f4ef7), else from statsFrom
    for sfx in ('', '0'):
        if has('trips' + sfx) and r['trips' + sfx] > mx('trips' + sfx):
            w.append(f"trips{sfx} {mx('trips' + sfx):.0f}->{r['trips' + sfx]:.0f}")
        if has('vo_int' + sfx) and r['vo_int' + sfx] > 1.25 * mx('vo_int' + sfx) + 0.05:
            w.append(f"Vout-over{sfx} {mx('vo_int' + sfx):.3f}->{r['vo_int' + sfx]:.3f} Vs")
        if has('io_int' + sfx) and r['io_int' + sfx] > 1.25 * mx('io_int' + sfx) + 0.5:
            w.append(f"Iout-over{sfx} {mx('io_int' + sfx):.2f}->{r['io_int' + sfx]:.2f} As")
    if has('ovl_pass') and all(b['ovl_pass'] for b in bs) and not r['ovl_pass']: w.append('OVL FAIL')
    if has('cv_pass') and all(b['cv_pass'] for b in bs) and not r['cv_pass']: w.append('CVHOLD FAIL')
    if has('c15_t') and r['c15_t'] > mx('c15_t') + 1: w.append(f"cell>eoc+15mV {mx('c15_t'):.0f}->{r['c15_t']:.0f} s")
    if has('c_peak') and r['c_peak'] > mx('c_peak') + 0.002: w.append(f"cell peak {mx('c_peak'):.4f}->{r['c_peak']:.4f}")
    return w


def settle_ok(r):
    """EWM settling inside the plan's bounds; raises when the run has no '# filters' line"""
    return r['st_iout'] <= 250 and max(r[k] for k in ('st_vin', 'st_vout', 'st_iout', 'st_iin')) <= 600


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
