# Focused full grid on the families the OAT showed sensitive (inverter profiles) and fry as the control:
# ripple both|comb (notch alone lost 1-8 pp on most families in the OAT) x depth x Q x despike x span of the power
# pair (Vout/Iout; 1.5x is the longest inside the 250 ms Iout bound at 451 and 512 sps), 2 seeds, energy scenarios.
# Own result dir: a family runs on one host, the OAT results of other hosts are not reused.
import itertools
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
FAMS = ('fry', 'fry-inv', 'china-inv')
FAMS0 = ('fry-inv', 'heater-inv')  # with SIM_NOISE_EXP=0
# cut from 108 to 29 configs after 730 of 4320 runs (3 h at the measured rate): despike 8 and ripple both (the OAT
# lost 1-2 pp on fry-inv with despike 0 or comb) for the depth x Q x span grid, comb / despike 0 only at span 1.5
CFGS = [dict(mode='both', depth=d, q=q, despike=8, span_pw=w) for d, q, w in
        itertools.product((-10, -15, -20), (10, 20, 30), (1, 1.25, 1.5))]
CFGS += [dict(mode='comb', depth=-15, q=20, despike=8, span_pw=1.5), dict(mode='both', depth=-15, q=20, despike=0, span_pw=1.5)]
SC = ('wx-sun-fry', 'wx-cloud', 'wx-cloud-cv')
cs = [c for c in cases(seeds=[0, 3.1], fams=FAMS, scens=SC) if c.get('p') != 70]
cs += [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cases(seeds=[0, 3.1], fams=FAMS0, scens=SC) if c.get('p') != 70]
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
