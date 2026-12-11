# Off-frequency spiky bus load: 0.26 V spiky bus ripple (shape 2) at frequencies the 100 Hz notch/comb are not tuned to
# (37, 50, 150, 233 Hz; 100 Hz tuned, 120 Hz inside the adaptive notch band), on the fry (512 sps) and flat (1469 sps) profiles.
exec(open('doc/research/filter-auto-sim-2026-12-07/cases.py').read())
CFGS = [dict(mode='notch', despike=0), dict(mode='both', despike=0), dict(mode='both', despike=8)]
cs = []
for n, hz in (('fry', 512), ('flat', None)):
    sun = 'wx-sun-flat' if n == 'flat' else 'wx-sun-fry'
    for f in (37, 50, 100, 120, 150, 233):
        for o in OFS:
            for s in (sun, 'wx-cloud', 'wx-cloud-cv', 'wx-ovl-sun'):
                c = dict(scen=s, noise=n, ofs=o, bus='steady', bus_hz=f, fam=f'{n}+bus{f}')
                if s == sun: c['p'] = 300 if n == 'flat' else 250
                if hz: c['hz'] = hz
                cs.append(c)
JOBS = [{'case': c, 'cfg': g} for c in cs for g in CFGS]
