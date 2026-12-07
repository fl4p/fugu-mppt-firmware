# One-at-a-time around the fleet config (ripple both, depth -15 dB, Q 20, despike 8, filt_len 20)
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
CFGS = [{}, {'mode': 'notch'}, {'mode': 'comb'}, {'depth': -10}, {'depth': -20}, {'q': 10}, {'q': 30},
        {'despike': 0}, {'span': 2}, {'span': 4}, {'span_pw': 2}, {'span_pw': 4}]
JOBS = [{'case': c, 'cfg': g} for c in cases() for g in CFGS]
