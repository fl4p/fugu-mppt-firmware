import re, sys, os
d, A, B = sys.argv[1], sys.argv[2], sys.argv[3]
rc = {}
for l in open(d + '/rc.txt'):
    b, s, r = l.split()
    rc[(b, s)] = int(r)
scen = sorted({s for _, s in rc})


def info(b, s):
    p = f'{d}/{b}.{s}.log'
    if not os.path.exists(p): return None
    t = open(p, errors='replace').read()
    h = re.findall(r'== SUMMARY \S+\s+\S+ Hz \| harvest\s+([\d.]+) %', t)
    e = re.findall(r'harvest ([\d.]+) % of GMPP \([\d.]+ of', t)  # ENERGY whole, 3 decimals
    pf = re.findall(r'^(== [A-Z]+ [^\n]*?): (PASS|FAIL)\b', t, re.M)
    pf += re.findall(r'^(.*\b(PASS|FAIL)\b.*)$', t, re.M) if not pf else []
    vals = sorted(set(re.findall(r'\b(PASS|FAIL)\b', t)))
    return dict(rc=rc.get((b, s)), h=h[-1] if h else None, e=e[-1] if e else None, pf=vals,
                nfail=len(re.findall(r'\bFAIL\b', t)), npass=len(re.findall(r'\bPASS\b', t)))


ch, same, miss, ssh = [], 0, [], []
for s in scen:
    x, y = info(A, s), info(B, s)
    if not x or not y: miss.append(s); continue
    if 255 in (x['rc'], y['rc']): ssh.append(s); continue
    if x['rc'] != y['rc'] or x['h'] != y['h'] or x['e'] != y['e'] or (x['npass'], x['nfail']) != (y['npass'], y['nfail']):
        ch.append((s, x, y))
    else:
        same += 1
print(f'{A} vs {B}: {len(scen)} scenarios, {same} identical (exit, harvest, PASS/FAIL counts), {len(ch)} changed, '
      f'ssh failures {ssh}, missing {miss}')
for s, x, y in ch:
    print(f"  {s}: exit {x['rc']} -> {y['rc']}, harvest {x['h']} -> {y['h']} (whole {x['e']} -> {y['e']}), "
          f"PASS/FAIL {x['npass']}/{x['nfail']} -> {y['npass']}/{y['nfail']}")
