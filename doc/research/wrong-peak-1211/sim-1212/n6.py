import re, sys, glob, os, collections
d = sys.argv[1]
r = collections.defaultdict(dict)
for f in glob.glob(d + '/*.log'):
    b, s = os.path.basename(f)[:-4].split('.', 1)
    t = open(f, errors='replace').read()
    e = re.search(r'whole \d+ s: harvest ([\d.]+) % of GMPP \(([\d.]+) of ([\d.]+) Wh\)', t)
    sc = re.search(r'== SCAN \S+\s+(\d+) scans \((\d+) moved.*?lost while scanning ([\d.]+) Wh', t)
    fl = len(re.findall(r'scan begin .*m1\.\. \S*F', t))
    r[s][b] = (float(e[1]), float(e[2]), int(sc[1]) if sc else 0, float(sc[3]) if sc else 0, fl) if e else None
print('scenario | main: harvest% PV Wh scans scanWh | a: ... floorP | af1: ...')
for s in sorted(r):
    c = []
    for b in ('main', 'a2', 'af1h'):
        x = r[s].get(b)
        c.append('n/a' if not x else f'{x[0]:.3f} {x[1]:.3f} {x[2]} {x[3]:.3f}' + (f' F{x[4]}' if b != 'main' else ''))
    print(s, '|', ' | '.join(c))
