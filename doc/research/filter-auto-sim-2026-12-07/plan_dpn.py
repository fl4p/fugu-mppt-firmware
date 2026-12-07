# Decision noise at a fixed duty (SIM_DPN) per family: board scenario at two powers, the OAT configs
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
exec(open('doc/research/filter-auto-sim-2026-12-07/plan_oat.py').read().split('JOBS')[0])
JOBS = []
for c in cases(scens=('wx-sun-fry', 'wx-sun-flat')):
    if c['p'] == 70: continue
    c = dict(c, dpn=150, T=600)
    JOBS += [{'case': c, 'cfg': g} for g in CFGS]
