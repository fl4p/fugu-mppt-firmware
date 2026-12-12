import re, sys, glob, os, collections
d = sys.argv[1]
rows = []
for f in sorted(glob.glob(d + '/*.log')):
    v, s, c = os.path.basename(f)[:-4].split('.', 2)
    t = open(f, errors='replace').read()
    m = re.search(r'PV energy ([\d.]+) Wh = ([\d.]+) % of the reachable GMPP \(([\d.]+) Wh\).*?wrong peak ([\d.]+) / tracking', t)
    sm = re.search(r'== SCAN \S+\s+(\d+) scans \((\d+) moved.*?lost while scanning ([\d.]+) Wh', t)
    sw = re.search(r'== CONTROLLER: (\d+) sweeps', t)
    if not m: rows.append((v, s, c, None)); continue
    e, h, g, wp = float(m[1]), float(m[2]), float(m[3]), float(m[4])
    fl = len(re.findall(r'scan begin .*m1\.\. \S*F', t))
    rows.append((v, s, c, dict(h=h, lost=g - e, wrong=wp * g / 100, scans=int(sm[1]), moved=int(sm[2]), scanWh=float(sm[3]), sweeps=int(sw[1]), floorP=fl, gmpp=g)))
by = collections.defaultdict(dict)
for v, s, c, r in rows: by[(s, c)][v] = r
vs = ['base', 'a', 'f1', 'af1']
print('scen case | ' + ' | '.join(f'{v}: harv% lostWh wrongWh scans/floorP scanWh' for v in vs))
agg = collections.defaultdict(lambda: collections.defaultdict(list))
for (s, c), dv in sorted(by.items()):
    cells = []
    for v in vs:
        r = dv.get(v)
        if not r: cells.append('n/a'); continue
        cells.append(f"{r['h']:.1f} {r['lost']:.2f} {r['wrong']:.2f} {r['scans']}/{r['floorP']} {r['scanWh']:.3f}")
        for k in ('h', 'lost', 'wrong', 'scans', 'scanWh', 'floorP', 'sweeps'): agg[(s, v)][k].append(r[k])
    print(f'{s} {c} | ' + ' | '.join(cells))
print('\nmeans per scenario/variant (n cases): harvest %, lost Wh, wrong-peak Wh, scans, scan loss Wh, floor-probe scans, sweeps; min harvest')
for (s, v), a in sorted(agg.items(), key=lambda x: (x[0][0], vs.index(x[0][1]))):
    n = len(a['h']); mean = lambda k: sum(a[k]) / n
    print(f"{s} {v:4s} n={n}: {mean('h'):.1f} % | {mean('lost'):.2f} Wh | {mean('wrong'):.2f} Wh | {mean('scans'):.1f} | {mean('scanWh'):.3f} Wh | {mean('floorP'):.1f} | {mean('sweeps'):.1f} | min {min(a['h']):.1f} %")
