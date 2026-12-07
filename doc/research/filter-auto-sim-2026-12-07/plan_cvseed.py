# cv-hold seed spread of the fleet config (the grid runs cv-hold at one seed): 4 more noise offsets per family
exec(open('doc/research/filter-auto-sim-2026-12-07/plan_oat2.py').read())
SEEDS = [1.3, 3.1, 6.7, 9.9]
fams = sorted({j['case']['fam'] for j in JOBS} | {j['case']['fam'] for j in JOBS if '@' not in j['case']['fam']})
base = {}
for j in JOBS:
    c = j['case']
    if c['scen'].startswith('cv-hold') and c['ofs'] == 0: base[(c['fam'], c['scen'])] = c
for c in cases():
    if c['scen'].startswith('cv-hold') and c['ofs'] == 0: base[(c['fam'], c['scen'])] = c
JOBS = [{'case': dict(c, ofs=o), 'cfg': {}} for c in base.values() for o in SEEDS]
