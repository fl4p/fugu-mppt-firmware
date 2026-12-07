#!/usr/bin/env python3
"""Rank the full-grid configs per family against the fleet point of the same grid (same host).
  analyze_full.py FULL.jsonl [top]"""
import json, sys
exec(open(__file__.replace('analyze_full.py', 'analyze.py')).read().split("if __name__")[0])

FLEET_FULL = 'depth=-15,despike=8,mode=both,q=20,span_pw=1'


def main():
    ns = {}  # only the plan's configs: runs of the cut 108-config grid have one seed
    exec(open('doc/research/filter-auto-sim-2026-12-07/plan_full.py').read(), ns)
    keep = {label(c) for c in ns['CFGS']}
    by = {}
    for (cd, o, lb), r in load(sys.argv[1]).items():
        if lb in keep: by[(cd, o, 'fleet' if lb == FLEET_FULL else lb)] = r
    top = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    G = gains(by)
    for f in sorted({cd[0] for cd, _ in G}):
        rank = []
        for lb in {l for cd, l in G if cd[0] == f}:
            cs = [(cd, v) for (cd, l), v in G.items() if cd[0] == f and l == lb and v['g']]
            if not cs: continue
            m = sum(v['mean'] for _, v in cs) / len(cs)
            gate = [f"{cd[1]}{cd[2]}" for cd, v in cs if v['mean'] - 2 * max(v['sdg'], v['sdb']) >= 0.3]
            reg = [w for (cd, l), v in G.items() if cd[0] == f and l == lb for w in v['reg']]
            per = ' '.join(f"{cd[1][3:]}{cd[2]}:{v['mean']:+.2f}/{max(v['sdg'], v['sdb']):.2f}" for cd, v in sorted(cs, key=str))
            rank.append((m, lb, gate, reg, per))
        rank.sort(reverse=True)
        print(f"\n### {f} ({len(rank)} configs)")
        for m, lb, gate, reg, per in rank[:top] + [r for r in rank if r[1] == 'fleet']:
            print(f"{m:+.3f} {lb:48} gate {','.join(gate) or '-'} reg {len(reg)} | {per}")


if __name__ == '__main__':
    main()
