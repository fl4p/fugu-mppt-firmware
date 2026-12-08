# Review 3: the limiter scenarios (wx-cloud-cv, wx-ovl-ctl, wx-ovl-sun) of every head-to-head family, 3 seeds, the four
# head-to-head configs plus "split" (both + despike 8, limiters on a pre-comb tap, SIM_RIPPLE_SPLIT=1), for the
# cap-compliant harvest and the limiter envelope; cv-hold-pair/-ripple on the 2.5 kW profiles for the trip causes.
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
FRY_PROF.update({'fry-inv2500': 512})
FLAT_PROF.append('flat-inv2500')
CFGS = [dict(mode=m, despike=d) for m in ('notch', 'both') for d in (0, 8)] + [dict(mode='both', despike=8, split=1)]
INV = ('fry-inv', 'var-inv', 'china-inv', 'pv8a-inv', 'heater-inv', 'fry-inv2500', 'flat-inv2500')
LIM = ('wx-cloud-cv', 'wx-ovl-ctl', 'wx-ovl-sun')
cs = cases(long_seeds=OFS, scens=LIM)
cs += [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cs if c['fam'] in INV]
cs += [dict(c, cout=47e-6, fam='fry+bus-lowc') for c in cs if c['fam'] == 'fry+bus-steady']
cv = [dict(c, ofs=o) for c in cases(fams=['fry-inv2500', 'flat-inv2500'], scens=LONG[1:]) for o in OFS]
cs += cv + [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cv]
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
