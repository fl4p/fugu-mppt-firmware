#!/usr/bin/env python3
"""One day of MPPT sweep curves as a surface P(Vin, time): interactive plotly HTML, optional matplotlib PNG.

usage: etc/sweep_surface.py DEVICE [YYYY-MM-DD] [-o OUT.html] [--png] [--open]

Reads InfluxDB (v1, db ha_van): measurement `sweep` (full resolution, sweep collector) and `sweep_ascii` (log ASCII
charts, used where the collector has no sweep within +-1 min). Sweeps with a maximum <= 2 W or <= 5 points are left
out. The surface holds one row per sweep, interpolated on a common Vin grid and linear in time between sweeps; Vin
outside a sweep's range is empty. White lines are the measured sweeps, orange dots their MPP, the orange line the surface's maximum over Vin at
each time (the optimal MPP as far as the sweeps tell); hover shows the sweep's
UTC time. Also drawn: the operating point (measurement `mppt`, 10 s means above 2 W, red line), the peak-scan probes from the
`scan: P` lines of the console log on LOG_HOST (one marker per probe at P_ref x ratio; lines without an `all` list
give the best probe only; green = moved there, grey = stayed, yellow = light changed; a red x marks a scan that
ended early, `scan: aborted|reset|timed out|ended by sweep`, at its start Vin and the operating power within 30 s) and the near probes
(~/pv/near/DAY.jsonl on LOG_HOST, magenta, at v0 -+ scan_near_v). --no-log skips both. A strip beside the P colour
bar shows the operating mode (mppt_state, most frequent per 10 s; the surface is 85 % opaque so the operating point
stays visible below it). Day: UTC, default today. OUT default /tmp/sweep-DEVICE-DAY.html; --png writes OUT with .png beside it.
Credentials: $INFLUX_HA_VAN_USER / $INFLUX_HA_VAN_PASS, or --env-file (default: the main checkout's
.claude/memory/secrets.env). Needs numpy and plotly (matplotlib for --png).
"""
import argparse, base64, json, os, re, subprocess, urllib.parse, urllib.request
from datetime import date, datetime, timedelta, timezone

import numpy as np


def load_env(path):
    if os.path.exists(path):
        for line in open(path):
            m = re.match(r'\s*(?:export\s+)?([A-Z_][A-Z0-9_]*)=(.*)', line)
            if m and m.group(1) not in os.environ:
                os.environ[m.group(1)] = m.group(2).strip().strip('"\'')


def query(url, db, q):
    auth = base64.b64encode(f'{os.environ["INFLUX_HA_VAN_USER"]}:{os.environ["INFLUX_HA_VAN_PASS"]}'.encode()).decode()
    req = urllib.request.Request(f'{url}/query?' + urllib.parse.urlencode({'db': db, 'epoch': 'ms', 'q': q}),
                                 headers={'Authorization': 'Basic ' + auth})
    with urllib.request.urlopen(req, timeout=120) as r:
        res = json.load(r)['results'][0]
    if 'error' in res:
        raise SystemExit(f'influx: {res["error"]}')
    return res


def load(url, db, meas, dev, day):
    t0 = f'{day}T00:00:00Z'
    t1 = f'{day + timedelta(days=1)}T00:00:00Z'
    res = query(url, db, f"SELECT V, P, i, mpp_V, mpp_P FROM {meas} WHERE device='{dev}' "
                         f"AND time >= '{t0}' AND time < '{t1}'")
    s = (res.get('series') or [None])[0]
    if not s:
        return []
    sw = {}
    for v in s['values']:
        r = dict(zip(s['columns'], v))
        sw.setdefault(r['time'] - r['i'], []).append(r)  # point i is at sweep end + i ms
    out = []
    for t, rows in sorted(sw.items()):
        h = min(rows, key=lambda r: r['i'])
        V = np.array([r['V'] for r in rows], float)
        P = np.array([r['P'] for r in rows], float)
        o = np.argsort(V)
        dt = datetime.fromtimestamp(t / 1000, timezone.utc)
        out.append(dict(dt=dt, th=dt.hour + dt.minute / 60 + dt.second / 3600, V=V[o], P=P[o],
                        mpp=(h.get('mpp_V'), h.get('mpp_P'))))
    return out


def sweeps(url, db, dev, day):
    sw = {round(s['th'] * 60): s for s in load(url, db, 'sweep_ascii', dev, day)}
    for s in load(url, db, 'sweep', dev, day):
        k = round(s['th'] * 60)
        for d in (-1, 0, 1):
            sw.pop(k + d, None)
        sw[k] = s
    return [s for _, s in sorted(sw.items()) if s['P'].max() > 2 and len(s['V']) > 5]


def hours(dt):
    return dt.hour + dt.minute / 60 + dt.second / 3600


MODES = [('None', '#6b7280'), ('CV', '#2563eb'), ('CC', '#f59e0b'), ('CP', '#a855f7'), ('MPPT', '#22c55e'),
         ('Sweep', '#e11d48')]  # mppt_state = MpptControlMode


def ops(url, db, dev, day):
    """operating point [(h, V, P)] above 2 W and mode [(h, mppt_state)], 10 s bins"""
    res = query(url, db, f"SELECT mean(Ui), mean(P), mode(mppt_state) FROM mppt WHERE device='{dev}' AND time >= '{day}T00:00:00Z' "
                         f"AND time < '{day + timedelta(days=1)}T00:00:00Z' GROUP BY time(10s) fill(none)")
    s = (res.get('series') or [None])[0]
    rows = [(hours(datetime.fromtimestamp(t / 1000, timezone.utc)), v, p, m) for t, v, p, m in (s['values'] if s else [])]
    op = np.array([r[:3] for r in rows if r[1] is not None and r[2] is not None and r[2] > 2], float).reshape(-1, 3)
    md = np.array([(r[0], r[3]) for r in rows if r[3] is not None and 0 <= r[3] < len(MODES)], float).reshape(-1, 2)
    return op, md


SCAN = re.compile(r'^(\d{4}-\d\d-\d\d) (\d\d):(\d\d):(\d\d)\S*\s+(\S+): .*mppt: scan: P ([\d.]+)->([\d.]+) W at ([\d.]+)V, '
                  r'\d+ probes, best x([\d.]+) at ([\d.]+)V(, moving)?( \(light changed\))?(?:, heat)?(?:, all((?: [\d.]+Vx[\d.]+)+))?')


ALL = re.compile(r'^\S+ (\d\d):(\d\d):(\d\d)\S*\s+(\S+): .*mppt: scan: all((?: [\d.]+Vx[\d.]+)+)')  # the probe list after `scan: P`


QUIT = re.compile(r'^(\d{4}-\d\d-\d\d) (\d\d):(\d\d):(\d\d)\S*\s+(\S+): .*mppt: scan: (aborted|reset|timed out|ended by sweep) at '
                  r'([\d.]+)V in (\w+.*)$')


def probes(host, dev, day):
    """peak-scan probes [(h, V, P, kind, text)] (kind 'ended early': the scan's start, P NAN) and near probes [(h, V, P, text)] from LOG_HOST"""
    d = str(day)
    cmd = (f"cd pv; for f in fugu_console.log fugu_console.log.[0-9]*; do case $f in *.br) brotli -dc $f;; *) cat $f;; "
           f"esac 2>/dev/null | grep -aE '^{d} .*{dev}: .*mppt: scan: (P |all |aborted|reset|timed out|ended by sweep)'; done; cat near/{d}.jsonl 2>/dev/null; true")
    r = subprocess.run(['ssh', '-o', 'ConnectTimeout=10', host, cmd], capture_output=True, text=True, timeout=300)
    if r.returncode:
        raise SystemExit(f'ssh {host} failed ({r.returncode}): {r.stderr.strip()} (--no-log skips the probes)')
    scans, near, seen = [], [], set()
    last = None  # (index into scans, match) of the last `scan: P` without its probe list yet

    def add(m, at, lst):
        h = int(m.group(2)) + int(m.group(3)) / 60 + int(m.group(4)) / 3600
        ref, vb = max(float(m.group(6)), float(m.group(7))), float(m.group(10))
        for v, g in [(float(v), float(g)) for v, g in re.findall(r'([\d.]+)Vx([\d.]+)', lst or '')] or [(vb, float(m.group(9)))]:
            kind = 'light' if m.group(12) else 'moved' if m.group(11) and v == vb else 'stay'
            scans.insert(at, (h, v, ref * g, kind, f"scan {m.group(2)}:{m.group(3)}:{m.group(4)} from {m.group(8)} V: "
                                                   f"{v:.1f} V x{g:.3f}{' moved' if kind == 'moved' else ''}"))
            at += 1
    # rotated files come newest first: sort by the log time (JSON lines keep their order) so a list follows its scan
    for line in sorted(r.stdout.splitlines(), key=lambda s: '' if s.startswith('{') else s[:23]):
        if line.startswith('{'):
            j = json.loads(line)
            if j.get('device') != dev:
                continue
            t = datetime.strptime(j['recv_ts'], '%Y-%m-%dT%H:%M:%SZ')
            dv = float(m.group(1)) if (m := re.search(r'-([\d.]+)V x', j.get('raw', ''))) else 2.0
            # the firmware's reference: start power interpolated between before and after in measurement order
            pa, pb = j['ref_before'], j.get('ref_after', j['ref_before'])
            mm, jj = (j.get('minus') is not None) + (j.get('plus') is not None), 0
            for sgn, k in ((-1, 'minus'), (1, 'plus')):
                if j.get(k) is not None:
                    jj += 1
                    near.append((hours(t), j['v0'] + sgn * dv, (pa + (pb - pa) * jj / (mm + 1)) * j[k],
                                 f"near {t:%H:%M:%S} {j['v0'] + sgn * dv:.1f} V x{j[k]:.3f}"))
            continue
        q = QUIT.match(line)
        if q and q.group(5) == dev and line not in seen:
            seen.add(line)
            scans.append((int(q.group(2)) + int(q.group(3)) / 60 + int(q.group(4)) / 3600, float(q.group(7)), np.nan,
                          'ended early', f"scan {q.group(2)}:{q.group(3)}:{q.group(4)} {q.group(6)} at {q.group(7)} V in "
                                         f"{q.group(8)}"))
            continue
        a = ALL.match(line)
        if a:
            sec = lambda g: int(g(1)) * 3600 + int(g(2)) * 60 + int(g(3))
            # replaces the best-probe stand-in of the scan logged just before
            if a.group(4) == dev and last and 0 <= sec(a.group) - sec(lambda i: last[1].group(i + 1)) <= 2:
                del scans[last[0]]
                add(last[1], last[0], a.group(5))
            last = None if a.group(4) == dev else last
            continue
        m = SCAN.match(line)
        if not m or m.group(5) != dev or line in seen:
            last = None if m and m.group(5) == dev else last
            continue
        seen.add(line)
        last = None if m.group(13) else (len(scans), m)
        add(m, len(scans), m.group(13))
    return scans, near

def grid(sw):
    vg = np.linspace(min(s['V'].min() for s in sw), max(s['V'].max() for s in sw), 160)
    Z = np.full((len(sw), len(vg)), np.nan)
    for k, s in enumerate(sw):
        m = (vg >= s['V'].min()) & (vg <= s['V'].max())
        Z[k, m] = np.interp(vg[m], s['V'], s['P'])
    return vg, np.array([s['th'] for s in sw]), Z


def gmpp(vg, T, Z, n=1500):
    """maximum of the surface over Vin on a fine time grid: [(h, V, P)]"""
    out = []
    for t in np.linspace(T.min(), T.max(), n):
        k = min(int(np.searchsorted(T, t, 'right')) - 1, len(T) - 2)
        w = (t - T[k]) / (T[k + 1] - T[k]) if len(T) > 1 and T[k + 1] > T[k] else 0
        z = Z[k] if len(T) == 1 or w <= 0 else Z[k + 1] if w >= 1 else (1 - w) * Z[k] + w * Z[k + 1]
        if np.isfinite(z).any():
            j = int(np.nanargmax(z))
            out.append((t, vg[j], z[j]))
    return np.array(out, float).reshape(-1, 3)


PCOL = {'moved': '#16a34a', 'stay': '#9ca3af', 'light': '#eab308', 'ended early': '#dc2626'}


def html(sw, vg, T, Z, dev, day, out, op, scans, near, md):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    tl = [s['dt'].strftime('%H:%M:%S') for s in sw]
    f = make_subplots(rows=1, cols=2, column_widths=[0.96, 0.04], horizontal_spacing=0.06,
                      specs=[[{'type': 'scene'}, {'type': 'xy'}]])
    f.add_surface(x=vg, y=T, z=Z, colorscale='Viridis', cmin=0, cmax=float(np.nanmax(Z)), opacity=0.85,
                  colorbar=dict(title='P (W)', x=0.9), connectgaps=False,
                  customdata=[list(tl) for _ in vg],  # plotly.js indexes surface customdata [x][y]
                  hovertemplate='sweep %{customdata} UTC<br>Vin %{x:.1f} V<br>P %{z:.0f} W<extra></extra>')
    for s, t in zip(sw, tl):
        f.add_scatter3d(x=s['V'], y=np.full(len(s['V']), s['th']), z=s['P'] + 2, mode='lines',
                        line=dict(color='white', width=4), showlegend=False, customdata=s['P'],
                        hovertemplate=f'sweep {t} UTC<br>Vin %{{x:.1f}} V<br>P %{{customdata:.0f}} W<extra></extra>')
    mp = [(s['mpp'][0], s['th'], s['mpp'][1], t) for s, t in zip(sw, tl) if s['mpp'][0]]
    if mp:
        f.add_scatter3d(x=[m[0] for m in mp], y=[m[1] for m in mp], z=[m[2] + 4 for m in mp], mode='markers',
                        marker=dict(size=4, color='#c2410c'), name='sweep MPP', text=[m[3] for m in mp],
                        customdata=[m[2] for m in mp],
                        hovertemplate='MPP of sweep %{text} UTC<br>%{x:.1f} V<br>%{customdata:.0f} W<extra></extra>')
    g = gmpp(vg, T, Z)
    if len(g):
        f.add_scatter3d(x=g[:, 1], y=g[:, 0], z=g[:, 2] + 4, mode='lines', line=dict(color='#f97316', width=5),
                        name='optimal MPP (surface max)', customdata=g[:, 2],
                        hovertemplate='optimal %{y:.3f} h<br>%{x:.1f} V<br>%{customdata:.0f} W<extra></extra>')
    if len(op):
        f.add_scatter3d(x=op[:, 1], y=op[:, 0], z=op[:, 2] + 3, mode='lines', line=dict(color='#dc2626', width=3),
                        name='operating point (10 s)', customdata=op[:, 2],
                        hovertemplate='op %{y:.3f} h<br>%{x:.1f} V<br>%{customdata:.0f} W<extra></extra>')
    for kind in PCOL:
        q = [x for x in scans if x[3] == kind and np.isfinite(x[2])]
        if q:
            f.add_scatter3d(x=[x[1] for x in q], y=[x[0] for x in q], z=[x[2] + 5 for x in q], mode='markers',
                            marker=dict(size=3.5 if kind != 'ended early' else 5, color=PCOL[kind],
                                        symbol='diamond' if kind != 'ended early' else 'x', line=dict(color='#111', width=1)),
                            name=f'scan probe ({kind})' if kind != 'ended early' else 'scan ended early',
                            text=[x[4] for x in q], customdata=[x[2] for x in q],
                            hovertemplate='%{text}<br>%{customdata:.0f} W<extra></extra>')
    if near:
        f.add_scatter3d(x=[x[1] for x in near], y=[x[0] for x in near], z=[x[2] + 5 for x in near], mode='markers',
                        marker=dict(size=3, color='#ff1fd2', line=dict(color='#111', width=1)), name='near probe',
                        text=[x[3] for x in near], customdata=[x[2] for x in near],
                        hovertemplate='%{text}<br>%{customdata:.0f} W<extra></extra>')
    y0 = min([T.min()] + ([op[:, 0].min()] if len(op) else []))
    y1 = max([T.max()] + ([op[:, 0].max()] if len(op) else []))
    ticks = np.arange(np.floor(y0), np.ceil(y1) + 1)
    md = md[(md[:, 0] >= y0) & (md[:, 0] <= y1)]
    if len(md):
        n = len(MODES)
        cs = [x for i, (_, c) in enumerate(MODES) for x in ((i / n, c), ((i + 1) / n, c))]
        f.add_heatmap(x=[0], y=md[:, 0], z=(md[:, 1:] + 0.5), zmin=0, zmax=n, colorscale=cs, showscale=False,
                      text=[[MODES[int(m)][0]] for m in md[:, 1]], row=1, col=2,
                      hovertemplate='%{y:.3f} h<br>%{text}<extra></extra>')
        for name, c in MODES:
            if name in {MODES[int(m)][0] for m in md[:, 1]}:
                f.add_scatter(x=[None], y=[None], mode='markers', marker=dict(symbol='square', size=10, color=c),
                              name=f'mode {name}', row=1, col=2)
        f.update_xaxes(showticklabels=False, title='mode', row=1, col=2)
        f.update_yaxes(range=[y0, y1], tickvals=ticks, ticktext=['%02d:00' % t for t in ticks], side='right',
                       row=1, col=2)
    f.update_layout(title=f'{dev} {day}: sweep P(Vin), {len(sw)} sweeps (white = measured, surface linear between)',
                    scene=dict(xaxis_title='Vin (V)', yaxis_title='time (UTC)', zaxis_title='P (W)',
                               yaxis=dict(tickvals=ticks, ticktext=['%02d:00' % t for t in ticks]),
                               aspectmode='manual', aspectratio=dict(x=1, y=1.8, z=0.7)),
                    legend=dict(x=0, y=1), margin=dict(l=0, r=0, t=40, b=0))
    f.write_html(out, include_plotlyjs=True)


def png(sw, vg, T, Z, dev, day, out, op, scans, near, md):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter
    hhmm = FuncFormatter(lambda v, _: '%02d:%02d' % divmod(round(v * 60), 60))
    Zm = np.ma.masked_invalid(Z)
    fig = plt.figure(figsize=(18, 8.5), dpi=120)
    ax = fig.add_subplot(1, 2, 1, projection='3d')
    X, Y = np.meshgrid(vg, T)
    ax.plot_surface(X, Y, Zm, cmap='viridis', rstride=1, cstride=1, linewidth=0, vmin=0, vmax=np.nanmax(Z))
    ax.set_xlabel('Vin (V)'); ax.set_ylabel('time (UTC)'); ax.set_zlabel('P (W)')
    ax.yaxis.set_major_formatter(hhmm)
    ax.set_box_aspect((1, 1.8, 0.8)); ax.view_init(elev=30, azim=-125)
    ax2 = fig.add_subplot(1, 2, 2)
    im = ax2.pcolormesh(vg, T, Zm, cmap='viridis', shading='nearest', vmin=0, vmax=np.nanmax(Z))
    mp = np.array([(s['mpp'][0], s['th']) for s in sw if s['mpp'][0]], float)
    if len(mp):
        ax2.plot(mp[:, 0], mp[:, 1], 'o', color='#c2410c', ms=4, label='sweep MPP')
    g = gmpp(vg, T, Z)
    if len(g):
        ax2.plot(g[:, 1], g[:, 0], '-', color='#f97316', lw=1.6, label='optimal MPP (surface max)')
    if len(op):
        ax2.plot(op[:, 1], op[:, 0], '-', color='#dc2626', lw=0.8, label='operating point')
    for kind in PCOL:
        q = np.array([(x[1], x[0]) for x in scans if x[3] == kind]).reshape(-1, 2)
        if len(q):
            e = kind == 'ended early'
            ax2.plot(q[:, 0], q[:, 1], 'X' if e else 'D', color=PCOL[kind], ms=5 if e else 3.5, mec='#111', mew=0.5,
                     label='scan ended early' if e else f'scan probe ({kind})')
    if near:
        q = np.array([(x[1], x[0]) for x in near])
        ax2.plot(q[:, 0], q[:, 1], 'o', color='#ff1fd2', ms=2.5, mec='#111', mew=0.4, label='near probe')
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    from mpl_toolkits.axes_grid1 import make_axes_locatable
    dv = make_axes_locatable(ax2)
    axm = dv.append_axes('right', size='3%', pad=0.05, sharey=ax2)
    cax = dv.append_axes('right', size='3%', pad=0.6)
    h = []
    lo, hi = ax2.get_ylim()
    m = md[(md[:, 0] >= lo) & (md[:, 0] <= hi)] if len(md) else md
    if len(m):
        e = np.r_[m[:, 0], m[-1, 0] + 10 / 3600]
        axm.pcolormesh([0, 1], e, m[:, 1:], cmap=ListedColormap([c for _, c in MODES]), vmin=-0.5,
                       vmax=len(MODES) - 0.5, shading='flat')
        h = [Patch(color=c, label=f'mode {n}') for i, (n, c) in enumerate(MODES) if (m[:, 1] == i).any()]
    axm.set_xticks([]); axm.set_xlabel('mode'); axm.tick_params(labelleft=False)
    ax2.set_ylim(lo, hi)
    hs, ls = ax2.get_legend_handles_labels()
    ax2.legend(hs + h, ls + [x.get_label() for x in h], loc='lower left', fontsize=8)
    for t in T:
        ax2.axhline(t, color='w', lw=0.3, alpha=0.4)
    ax2.yaxis.set_major_formatter(hhmm)
    ax2.set_xlabel('Vin (V)'); ax2.set_ylabel('time (UTC), white lines = sweeps')
    fig.colorbar(im, cax=cax).set_label('P (W)')
    fig.suptitle(f'{dev} {day}: sweep P(Vin), {len(sw)} sweeps, linear between sweeps', fontsize=11)
    plt.tight_layout(); plt.savefig(out)


def main():
    common = subprocess.run(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], capture_output=True,
                            text=True, cwd=os.path.dirname(os.path.abspath(__file__))).stdout.strip()
    main_checkout = os.path.dirname(common) if common else '.'
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('device')
    ap.add_argument('day', nargs='?', type=date.fromisoformat, default=datetime.now(timezone.utc).date())
    ap.add_argument('-o', '--out')
    ap.add_argument('--png', action='store_true')
    ap.add_argument('--open', action='store_true', help='open the HTML in the browser')
    ap.add_argument('--url', default='http://tm.fabi.me:8086')
    ap.add_argument('--db', default='ha_van')
    ap.add_argument('--log-host', default='havan-ts', help='ssh host with pv/fugu_console.log and pv/near/')
    ap.add_argument('--no-log', action='store_true', help='no scan or near probes')
    ap.add_argument('--env-file', default=os.path.join(main_checkout, '.claude/memory/secrets.env'))
    a = ap.parse_args()
    load_env(a.env_file)
    if not os.environ.get('INFLUX_HA_VAN_USER') or not os.environ.get('INFLUX_HA_VAN_PASS'):
        raise SystemExit(f'no $INFLUX_HA_VAN_USER/_PASS (env or {a.env_file})')
    sw = sweeps(a.url, a.db, a.device, a.day)
    if not sw:
        raise SystemExit(f'no sweeps for {a.device} on {a.day}')
    print(f'{len(sw)} sweeps:', ' '.join(s['dt'].strftime('%H:%M') for s in sw))
    vg, T, Z = grid(sw)
    op, md = ops(a.url, a.db, a.device, a.day)
    scans, near = ([], []) if a.no_log else probes(a.log_host, a.device, a.day)
    def op_p(h):  # operating power within 30 s, else unknown (not drawn in 3D)
        i = int(np.argmin(np.abs(op[:, 0] - h))) if len(op) else -1
        return float(op[i, 2]) if i >= 0 and abs(op[i, 0] - h) * 3600 <= 30 else np.nan
    scans = [(h, v, op_p(h) if np.isnan(p) else p, k, t) for h, v, p, k, t in scans]
    ne = sum(x[3] == 'ended early' for x in scans)
    print(f'{len(op)} operating points, {len(scans) - ne} scan probes, {ne} scans ended early, {len(near)} near probes')
    out = a.out or f'/tmp/sweep-{a.device}-{a.day}.html'
    html(sw, vg, T, Z, a.device, a.day, out, op, scans, near, md)
    print(out)
    if a.png:
        png(sw, vg, T, Z, a.device, a.day, out.rsplit('.', 1)[0] + '.png', op, scans, near, md)
        print(out.rsplit('.', 1)[0] + '.png')
    if a.open:
        subprocess.run(['open', out])


if __name__ == '__main__':
    main()
