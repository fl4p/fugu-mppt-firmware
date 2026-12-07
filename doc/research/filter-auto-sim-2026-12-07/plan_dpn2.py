# Decision noise (SIM_DPN), second pass: span 1.5x everywhere, inverter profiles with SIM_NOISE_EXP=0
exec(open('doc/research/filter-auto-sim-2026-12-07/plan_oat2.py').read())
JOBS = [dict(case=dict(j['case'], dpn=150, T=600), cfg=j['cfg']) for j in JOBS
        if j['case']['scen'] in ('wx-sun-fry', 'wx-sun-flat') and j['case']['p'] != 70]
