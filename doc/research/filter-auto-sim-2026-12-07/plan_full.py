# Focused full grid on the families the OAT showed sensitive (inverter profiles) and fry as the control:
# ripple both|comb (notch alone lost 1-8 pp on most families in the OAT) x depth x Q x despike x span of the power
# pair (Vout/Iout; 1.5x is the longest inside the 250 ms Iout bound at 451 and 512 sps), 2 seeds, energy scenarios.
# Own result dir: a family runs on one host, the OAT results of other hosts are not reused.
import itertools
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
FAMS = ('fry', 'fry-inv', 'china-inv')
FAMS0 = ('fry-inv', 'heater-inv')  # with SIM_NOISE_EXP=0
CFGS = [dict(mode=m, depth=d, q=q, despike=s, span_pw=w) for m, d, q, s, w in
        itertools.product(('both', 'comb'), (-10, -15, -20), (10, 20, 30), (0, 8), (1, 1.25, 1.5))]
SC = ('wx-sun-fry', 'wx-cloud', 'wx-cloud-cv')
cs = [c for c in cases(seeds=[0, 3.1], fams=FAMS, scens=SC) if c.get('p') != 70]
cs += [dict(c, exp=0, fam=c['fam'] + '@exp0') for c in cases(seeds=[0, 3.1], fams=FAMS0, scens=SC) if c.get('p') != 70]
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
