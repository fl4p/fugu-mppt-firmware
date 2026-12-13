# Review 3's bus-ripple rows (fry+bus-steady/drift/lowc, limiter scenarios) rerun with the chunk-mean Iout-over metric;
# the four head-to-head configs (the split experiment is not on main).
exec(open('doc/research/filter-auto-sim-2026-12-07/plan_rev3.py').read())
JOBS = [j for j in JOBS if j['case']['fam'].startswith('fry+bus-') and not j['cfg'].get('split')]
