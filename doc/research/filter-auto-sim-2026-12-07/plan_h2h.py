# Default head-to-head: the firmware default (ripple notch, despike 0) against the fleet config (both, despike 8) and the
# two mixed points, depth -15 / Q 20 / filt_len 20 for all, every family (inverter profiles also with exp 0), every
# energy and limiter scenario, 3 seeds everywhere. fry+bus-lowc: fry+bus-steady with C_out 47 uF (a tenth of the plant's).
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
CFGS = [dict(mode=m, despike=d) for m in ('notch', 'both') for d in (0, 8)]
INV = ('fry-inv', 'var-inv', 'china-inv', 'pv8a-inv', 'heater-inv')
cs = cases(long_seeds=OFS)
cs = [c for c in cs if not c['scen'].startswith('cv-hold')]
for c in cases(fams=[f for f in {c['fam'] for c in cs}]):  # cv-hold at every seed (cases() gives seed 0 only)
    if c['scen'].startswith('cv-hold'): cs += [dict(c, ofs=o) for o in OFS]
cs += [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cs if c['fam'] in INV]
cs += [dict(c, cout=47e-6, fam='fry+bus-lowc') for c in cs if c['fam'] == 'fry+bus-steady']
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
