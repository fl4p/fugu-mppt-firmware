#!/usr/bin/env python3
"""Peak-scan and sweep-verdict field summary from the havan console log, per device and day (havan local time, the
log's timestamps).

usage: etc/scan-field-report.py [--days N] [--host havan-ts] [--log pv/fugu_console.log ...]
--log repeats; default is pv/fugu_console.log and every rotated pv/fugu_console.log.N last written on or after the first
requested day (havan rotates at 10 MB, sometimes more than once a day). Lines found in several files count once. A day
the log does not reach back to the start of is marked "(partial, log from HH:MM)".
Scans: a near miss is a scan whose best probe read x1.00..x1.03 (under the move margin) without moving; heat counts
scans whose upward probes used the heating rule (`, heat`, firmware from 2026-11-26).
Sweeps: the firmware's post-sweep verdicts (`sweep verified|flagged: landed W, off by %`, flagged beyond
tracker.conf::sweep_verify, default 10 %; low-power sweeps get none). off = landing vs the sweep's MPP: negative is a
loss, positive means the light rose during the sweep. Under passing clouds a large loss is
usually light, not a wrong peak: dV is the landing voltage vs the MPP voltage of the same sweep (`sweep landed` line;
return-pass sweeps have none), and `far` counts sweeps with |dV| > 10 %, which a wrong peak shows and light does not.
rescan = `, scan now`. Each flagged or far sweep gets a detail line.
"""
import argparse, collections, re, statistics, subprocess

ap = argparse.ArgumentParser()
ap.add_argument('--days', type=int, default=3)
ap.add_argument('--host', default='havan-ts')
ap.add_argument('--log', action='append')
a = ap.parse_args()
if a.log:
    sel = f'L=$(ls {" ".join(a.log)} 2>/dev/null)'
else:  # a rotated file covers up to its mtime, so any file written since the first day may hold its lines
    sel = (f"L=$(find pv -maxdepth 1 -type f -regex '.*/fugu_console\\.log\\(\\.[0-9]+\\)?' "
           f'-newermt "$S 00:00:00")')  # log timestamps and -newermt are both havan local time
out = subprocess.run(['ssh', a.host, f'S=$(date -d "-{a.days - 1} days" +%F); echo "start $S"; {sel}; [ -n "$L" ] || {{ echo "no log found" >&2; exit 2; }}; '
                      f'head -qn1 $L; grep -ahE "mppt: (scan: P|sweep (verified|flagged): |sweep landed )" $L'],
                     capture_output=True, text=True, timeout=180)
if out.returncode not in (0, 1):
    raise SystemExit(f'ssh/grep failed ({out.returncode}): {out.stderr.strip()}')
pat = re.compile(r'^(\d{4}-\d\d-\d\d) (\d\d:\d\d):\S+\s+(\w+): .*scan: P ([\d.]+)->([\d.]+) W at ([\d.]+)V, (\d+) probes, '
                 r'best x([\d.]+) at ([\d.]+)V(, moving)?(?: \(light changed\))?(, heat)?')
svp = re.compile(r'^(\d{4}-\d\d-\d\d) (\d\d:\d\d):\S+\s+(\w+): .*sweep (verified|flagged): landed (\d+) W, '
                 r'off by ([+-]\d+) %(, scan now)?')
lnd = re.compile(r'^\S+ \S+\s+(\w+): I \((\d+)\) mppt: (?:sweep landed ([\d.]+) V [\d.]+ W, MPP ([\d.]+) V|sweep (?:verified|flagged))')
dvs, land = {}, {}
days = collections.defaultdict(lambda: collections.defaultdict(lambda: ([], [])))
lines = sorted(set(out.stdout.splitlines()))
start = next((l[6:] for l in lines if l.startswith('start ')), '')
first = next((l for l in lines if re.match(r'\d{4}-\d\d-\d\d ', l)), None)
if first: print(f'log from {first[:16]}')
for line in lines:
    k = lnd.match(line)
    if k and k.group(3): land[k.group(1, 2)] = 100 * (float(k.group(3)) / float(k.group(4)) - 1)
    for i, p in enumerate((pat, svp)):
        m = p.match(line)
        if m:
            days[m.group(1)][m.group(3)][i].append(m)
            if i and k and k.group(1, 2) in land: dvs[m] = land[k.group(1, 2)]
for d in sorted(d for d in days if a.log or d >= start)[-a.days:]:
    for dev in sorted(days[d]):
        s, v = days[d][dev]
        mv = [m for m in s if m.group(10)]
        near = [m for m in s if not m.group(10) and 1.0 <= float(m.group(8)) < 1.03]
        heat = [m for m in s if m.group(11)]
        fl = [m for m in v if m.group(4) == 'flagged']
        off = [int(m.group(6)) for m in v]
        far = [m for m in v if abs(dvs.get(m, 0)) > 10]
        hdr = f'{d} {dev:5}'
        if s: hdr += f' scans {len(s):3}  moved {len(mv):2}  near-miss {len(near):2}  heat {len(heat):2}'
        if v: hdr += (f' {"  " if s else " " * 45}sweeps {len(v):3}  verified {len(v) - len(fl):2}  flagged {len(fl):2}'
                      f'  rescan {sum(1 for m in fl if m.group(7)):2}  off med {statistics.median(off):+.0f} %'
                      f'  worst loss {min(off) if min(off) < 0 else "-"} %  worst gain {f"+{max(off)}" if max(off) > 0 else "-"} %'
                      f'  far {len(far):2}/{sum(1 for m in v if m in dvs):2}')
        if first and first[:10] == d: hdr += f'  (partial, log from {first[11:16]})'
        print(hdr)
        for m in sorted(set(mv + near + heat) | set(fl + far), key=lambda m: m.group(2)):
            if m.re is svp:
                dv = f'{dvs[m]:+.0f} %' if m in dvs else '?'
                print(f'    {m.group(2)} {m.group(4)} landed {m.group(5)} W off {m.group(6)} %  dV {dv}'
                      f'  rescan {"yes" if m.group(7) else "no"}')
                continue
            tag = ('move' if m.group(10) else 'near' if m in near else 'scan') + (' heat' if m.group(11) else '')
            print(f'    {m.group(2)} {tag} {m.group(6)}V -> {m.group(9)}V x{m.group(8)} at {m.group(4)} W')
