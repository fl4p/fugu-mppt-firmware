# Default head-to-head (plan_h2h.py) on the own 2.5 kW inverter captures of 2026-12-04: fry-inv2500 at 512 sps on
# wx-sun-fry, flat-inv2500 at its capture rate on wx-sun-flat, all also with exp 0. fry-inv (June, 2 kW) reruns as the
# control on the same binary and host.
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
FRY_PROF.clear()
FRY_PROF.update({'fry-inv2500': 512, 'fry-inv': 512})
FLAT_PROF[:] = ['flat-inv2500']
CFGS = [dict(mode=m, despike=d) for m in ('notch', 'both') for d in (0, 8)]
FAMS = ['fry-inv2500', 'flat-inv2500', 'fry-inv']
cs = [c for c in cases(fams=FAMS, long_seeds=OFS) if not c['scen'].startswith('cv-hold')]
for c in cases(fams=FAMS):
    if c['scen'].startswith('cv-hold'): cs += [dict(c, ofs=o) for o in OFS]
cs += [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cs]
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
