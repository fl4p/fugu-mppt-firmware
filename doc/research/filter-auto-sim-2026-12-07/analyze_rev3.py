#!/usr/bin/env python3
"""Review 3 (plan_rev3.py): per family and limiter scenario, each config against notch + despike 0, paired by seed:
the published gain (whole-run harvest % of cap-limited) next to the cap-compliant gain (cc_whole) and the limiter
envelope from t = 0 (mean over the 3 seeds: s above the deadband and integral, Vout over cap and Iout over limit);
cv-hold trips with their causes.

  analyze_rev3.py REV3.jsonl
"""
import json, math, sys
from collections import defaultdict
exec(open(__file__.replace('analyze_rev3.py', 'analyze.py')).read().split("if __name__")[0])

BASE = 'despike=0,mode=notch'
CFG = [('notch+d0', BASE), ('both+d8', 'despike=8,mode=both'), ('both+d0', 'despike=0,mode=both'),
       ('notch+d8', 'despike=8,mode=notch'), ('split', 'despike=8,mode=both,split=1')]
OFS = [0, 3.1, 6.7]
LIM = ('wx-cloud-cv', 'wx-ovl-ctl', 'wx-ovl-sun')
mean = lambda x: sum(x) / len(x)


def main():
    by = load(sys.argv[1])
    conds = sorted({cd for cd, o, lb in by if cd[1] in LIM}, key=lambda c: (c[0], c[1]))
    missing = [(cd, o, lb) for cd in conds for o in OFS for _, lb in CFG if (cd, o, lb) not in by]
    for m in missing: print('MISSING', m, file=sys.stderr)
    for (cd, o, lb), r in by.items():
        if cd[1] in LIM and 'cc_whole' not in r: raise ValueError(f'no cap-compliant figure: {cd} {o} {lb}')
    print('## gain over notch+d0, pp, mean over 3 seeds: published (hc_whole) / cap-compliant (cc_whole);'
          ' [2-sd margin of the cap-compliant gain]')
    print('| family | scenario | notch+d0 cc % | ' + ' | '.join(n for n, _ in CFG[1:]) + ' |')
    print('|---|---|---|' + '---|' * (len(CFG) - 1))
    surv = defaultdict(lambda: [0.0, 0.0])
    for cd in conds:
        b = [by[(cd, o, BASE)] for o in OFS if (cd, o, BASE) in by]
        row = f"| {cd[0]} | {cd[1]} | {mean([r['cc_whole'] for r in b]):.2f} (sd {sd([r['cc_whole'] for r in b]):.2f}) |"
        for n, lb in CFG[1:]:
            pr = [(by[(cd, o, lb)], by[(cd, o, BASE)]) for o in OFS if (cd, o, lb) in by and (cd, o, BASE) in by]
            if not pr: row += ' - |'; continue
            gh = [r['hc_whole'] - q['hc_whole'] for r, q in pr]
            gc = [r['cc_whole'] - q['cc_whole'] for r, q in pr]
            m = max(sd(gc), sd([q['cc_whole'] for _, q in pr]))
            row += f" {mean(gh):+.2f} / {mean(gc):+.2f} [{mean(gc) - 2 * m:+.2f}] |"
            surv[(n, cd[1])][0] += mean(gh)
            surv[(n, cd[1])][1] += mean(gc)
        print(row)
    print('\n## sum over families of the mean gains (published -> cap-compliant), per scenario')
    for (n, s), (h, c) in sorted(surv.items()):
        print(f"{n:9} {s:12} {h:+8.2f} -> {c:+8.2f} pp")
    print('\n## limiter envelope from t = 0, mean over 3 seeds: Vout > cap + 20 mV [s] / integral above cap [Vs];'
          ' Iout > limit + 0.1 A + 2 % [s] / integral above limit [As]; trips (mean) [causes over the seeds]')
    print('| family | scenario | ' + ' | '.join(n for n, _ in CFG) + ' |')
    print('|---|---|' + '---|' * len(CFG))
    for cd in conds:
        row = f"| {cd[0]} | {cd[1]} |"
        for n, lb in CFG:
            rs = [by[(cd, o, lb)] for o in OFS if (cd, o, lb) in by]
            if not rs: row += ' - |'; continue
            why = sorted({w for r in rs for w in r.get('trip_why', '').split(', ') if w})
            row += (f" V {mean([r['vo_t0'] for r in rs]):.2f}/{mean([r['vo_int0'] for r in rs]):.3f}"
                    f" I {mean([r['io_t0'] for r in rs]):.2f}/{mean([r['io_int0'] for r in rs]):.2f}"
                    f" tr {mean([r['trips0'] for r in rs]):.1f}{' [' + '; '.join(why) + ']' if why else ''} |")
        print(row)
    print('\n## OVL verdicts (pass count) and med3 peak / Iout_max (max over seeds)')
    for cd in conds:
        if not cd[1].startswith('wx-ovl'): continue
        row = f"{cd[0]:18} {cd[1]:11}"
        for n, lb in CFG:
            rs = [by[(cd, o, lb)] for o in OFS if (cd, o, lb) in by]
            if rs: row += f" | {n}: {sum(r['ovl_pass'] for r in rs)}/{len(rs)} {max(r['ovl_med'] for r in rs):.2f}"
        print(row)
    print('\n## cv-hold: CVHOLD pass, cell > eoc + 15 mV [s, mean], trips per seed [causes]')
    for cd in sorted({cd for cd, o, lb in by if cd[1].startswith('cv-hold')}):
        print(f"{cd[0]} {cd[1]}")
        for n, lb in CFG:
            rs = [(o, by[(cd, o, lb)]) for o in OFS if (cd, o, lb) in by]
            if not rs: continue
            print(f"  {n:9} pass {sum(r['cv_pass'] for _, r in rs)}/{len(rs)} c15 {mean([r['c15_t'] for _, r in rs]):.0f} s"
                  f" peak {max(r['c_peak'] for _, r in rs):.4f} | " +
                  '; '.join(f"ofs {o}: {r['trips']:.0f} [{r.get('trip_why', '?')}]" for o, r in rs))


if __name__ == '__main__':
    main()
