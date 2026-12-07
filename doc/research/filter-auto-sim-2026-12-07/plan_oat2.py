# OAT, second pass: span 1.5x (inside the 250 ms Iout bound at 451 and 512 sps) for every case, and the inverter
# profiles again with SIM_NOISE_EXP=0 (the bus ripple on the Iout shunt does not scale with the converter's current;
# with the default exp 1 heater-inv / var-inv trip Iout-OC at 250-500 W on noise alone), family "<name>@exp0"
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
exec(open('doc/research/filter-auto-sim-2026-12-07/plan_oat.py').read().split('JOBS')[0])
INV = ('fry-inv', 'var-inv', 'china-inv', 'pv8a-inv', 'heater-inv')
S15 = [{'span': 1.5}, {'span_pw': 1.5}]
JOBS = [{'case': c, 'cfg': g} for c in cases() for g in S15]
for c in cases(fams=INV):
    c = dict(c, exp=0, fam=c['fam'] + '@exp0')
    JOBS += [{'case': c, 'cfg': g} for g in CFGS + S15]
