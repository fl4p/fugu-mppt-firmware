#!/usr/bin/env python3
"""Default head-to-head (plan_h2h.py): each config against the firmware default notch + despike 0, per family and
condition. Gain = whole-run harvest % of the cap-limited energy, paired by seed.

  analyze_h2h.py H2H.jsonl
"""
import json, math, sys
from collections import defaultdict
exec(open(__file__.replace('analyze_h2h.py', 'analyze.py')).read().split("if __name__")[0])

BASE = 'despike=0,mode=notch'
CMP = ('despike=8,mode=both', 'despike=0,mode=both', 'despike=8,mode=notch')


def main():
    by = {}
    for (cd, o, lb), r in load(sys.argv[1]).items():
        by[(cd, o, 'fleet' if lb == BASE else lb)] = r  # analyze.gains() pairs against 'fleet'
    G = gains(by)
    conds = sorted({cd for cd, _ in G}, key=str)
    fams = sorted({cd[0] for cd in conds})
    # unevaluable: a config with fewer seeds than the baseline in a condition
    for cd in conds:
        n0 = sum(1 for k in by if k[0] == cd and k[2] == 'fleet')
        for lb in CMP:
            n = sum(1 for k in by if k[0] == cd and k[2] == lb)
            if n != n0 or n < 3: print(f"UNEVALUABLE {cd} {lb}: {n} runs vs {n0} baseline", file=sys.stderr)
    print('## energy: mean paired gain over notch+d0 [pp], (worst-case margin mean - 2 max(sd paired, sd base))')
    print('| family | condition | notch+d0 % | both+d8 | both+d0 | notch+d8 |')
    print('|---|---|---|---|---|---|')
    fam_sum = defaultdict(list)
    for cd in conds:
        b = G.get((cd, 'fleet'))
        if not b or not b['g']: continue
        row = f"| {cd[0]} | {cd[1]} {cd[2]} | {b['base']:.2f} (sd {b['sdb']:.2f}) |"
        for lb in CMP:
            v = G.get((cd, lb))
            if not v or not v['g']: row += ' - |'; continue
            sdm = max(v['sdg'], v['sdb'])
            row += f" {v['mean']:+.2f} ({v['mean'] - 2 * sdm:+.2f}) |"
            fam_sum[(cd[0], lb)].append(v)
        print(row)
    print('\n## per family: mean over the energy conditions, conditions where the config wins / loses beyond 2 sd')
    print('| family | both+d8 mean pp | wins | losses | both+d0 mean | notch+d8 mean |')
    print('|---|---|---|---|---|---|')
    for f in fams:
        out = f"| {f} |"
        for i, lb in enumerate(CMP):
            vs = fam_sum.get((f, lb), [])
            if not vs: out += ' - |' + (' - | - |' if i == 0 else ''); continue
            m = sum(v['mean'] for v in vs) / len(vs)
            if i == 0:
                w = sum(v['mean'] - 2 * max(v['sdg'], v['sdb']) > 0 for v in vs)
                l = sum(v['mean'] + 2 * max(v['sdg'], v['sdb']) < 0 for v in vs)
                out += f" {m:+.2f} | {w}/{len(vs)} | {l}/{len(vs)} |"
            else: out += f" {m:+.2f} |"
        print(out)
    print('\n## regressions of both+d8 against the notch+d0 seeds (and the reverse)')
    for cd in conds:
        for lb, ref in (('despike=8,mode=both', 'fleet'), ('fleet', 'despike=8,mode=both')):
            bs = [by[k] for k in by if k[0] == cd and k[2] == ref]
            for k in sorted(k for k in by if k[0] == cd and k[2] == lb):
                w = regress(by[k], bs)
                if w: print(f"{'both+d8' if lb != 'fleet' else 'notch+d0'} vs {'notch+d0' if ref == 'fleet' else 'both+d8'}"
                            f" {cd} ofs {k[1]}: {'; '.join(w)}")
    print('\n## cv-hold per family: CVHOLD pass count, cell > cv_eoc + 15 mV [s], cell peak [V], trips (mean over seeds)')
    for f in fams:
        for sc in ('cv-hold-pair', 'cv-hold-ripple'):
            row = f"{f:18} {sc:15}"
            for lb in ('fleet',) + CMP:
                rs = [by[k] for k in by if k[0] == (f, sc, '') and k[2] == lb]
                if not rs: continue
                row += (f" | {'notch+d0' if lb == 'fleet' else lb.replace('despike=', 'd').replace(',mode=', '+')}:"
                        f" {sum(r['cv_pass'] for r in rs)}/{len(rs)} {sum(r['c15_t'] for r in rs) / len(rs):.0f}s"
                        f" {max(r['c_peak'] for r in rs):.4f} tr{sum(r['trips'] for r in rs) / len(rs):.1f}")
            print(row)


if __name__ == '__main__':
    main()
