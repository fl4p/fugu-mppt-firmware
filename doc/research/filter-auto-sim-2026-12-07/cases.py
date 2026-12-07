# Case set shared by the grid plans: noise-profile families x scenarios x noise offsets (seeds).
# Profiles run at their capture's ADC rate (sample-for-sample replay); fry+bus-*: the fry profile plus 0.26 V spiky
# 100 Hz bus ripple on the plant, -drift swinging it +-3 Hz over 60 s (off-grid inverter).
FRY_PROF = {'fry': 512, 'fry-wander': 512, 'fry-inv': 512, 'var-inv': 451, 'china-inv': 451, 'pv8a-inv': 451,
            'heater-inv': 451}
FLAT_PROF = ['flat', 'flat-wander']  # wx-*-flat pins 1469 Hz (the capture's 1467)
OFS = [0, 3.1, 6.7]
LONG = ('wx-ovl-sun', 'cv-hold-pair', 'cv-hold-ripple')  # ovl-sun: 2 seeds, cv-hold: 1


def profiles():
    return [(n, hz, None) for n, hz in FRY_PROF.items()] + [('fry', 512, 'drift'), ('fry', 512, 'steady')] + \
        [(n, None, None) for n in FLAT_PROF]


def cases(seeds=OFS, long_seeds=OFS[:2], fams=None, scens=None):
    out = []
    for n, hz, bus in profiles():
        fam = n + ('+bus-' + bus if bus else '')
        if fams and fam not in fams: continue
        flat = n.startswith('flat')
        sun = 'wx-sun-flat' if flat else 'wx-sun-fry'
        for o in seeds:
            for p in ((70, 300, 600) if flat else (70, 250, 500)):
                c = dict(scen=sun, noise=n, ofs=o, p=p, fam=fam)
                if hz: c['hz'] = hz
                if bus: c['bus'] = bus
                out.append(c)
            for s in ('wx-cloud', 'wx-cloud-cv', 'wx-ovl-ctl') + (('wx-ovl-sun',) if o in long_seeds else ()) + \
                     (LONG[1:] if o == seeds[0] else ()):
                c = dict(scen=s, noise=n, ofs=o, fam=fam)
                if bus: c['bus'] = bus
                out.append(c)
    if scens: out = [c for c in out if c['scen'] in scens]
    return out
