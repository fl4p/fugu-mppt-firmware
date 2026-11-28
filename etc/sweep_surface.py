#!/usr/bin/env python3
"""One day of MPPT sweep curves as a surface P(Vin, time): interactive plotly HTML, optional matplotlib PNG.

usage: etc/sweep_surface.py DEVICE [YYYY-MM-DD] [-o OUT.html] [--png] [--open]

Reads InfluxDB (v1, db ha_van): measurement `sweep` (full resolution, sweep collector) and `sweep_ascii` (log ASCII
charts, used where the collector has no sweep within +-1 min). Sweeps with a maximum <= 2 W or <= 5 points are left
out. The surface holds one row per sweep, interpolated on a common Vin grid and linear in time between sweeps; Vin
outside a sweep's range is empty. White lines are the measured sweeps, orange dots their MPP; hover shows the sweep's
UTC time. Day: UTC, default today. OUT default /tmp/sweep-DEVICE-DAY.html; --png writes OUT with .png beside it.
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


def grid(sw):
    vg = np.linspace(min(s['V'].min() for s in sw), max(s['V'].max() for s in sw), 160)
    Z = np.full((len(sw), len(vg)), np.nan)
    for k, s in enumerate(sw):
        m = (vg >= s['V'].min()) & (vg <= s['V'].max())
        Z[k, m] = np.interp(vg[m], s['V'], s['P'])
    return vg, np.array([s['th'] for s in sw]), Z


def html(sw, vg, T, Z, dev, day, out):
    import plotly.graph_objects as go
    tl = [s['dt'].strftime('%H:%M:%S') for s in sw]
    f = go.Figure()
    f.add_surface(x=vg, y=T, z=Z, colorscale='Viridis', cmin=0, cmax=float(np.nanmax(Z)),
                  colorbar=dict(title='P (W)'), connectgaps=False,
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
    ticks = np.arange(np.floor(T.min()), np.ceil(T.max()) + 1)
    f.update_layout(title=f'{dev} {day}: sweep P(Vin), {len(sw)} sweeps (white = measured, surface linear between)',
                    scene=dict(xaxis_title='Vin (V)', yaxis_title='time (UTC)', zaxis_title='P (W)',
                               yaxis=dict(tickvals=ticks, ticktext=['%02d:00' % t for t in ticks]),
                               aspectmode='manual', aspectratio=dict(x=1, y=1.8, z=0.7)),
                    legend=dict(x=0, y=1), margin=dict(l=0, r=0, t=40, b=0))
    f.write_html(out, include_plotlyjs=True)


def png(sw, vg, T, Z, dev, day, out):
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
        ax2.legend(loc='upper left', frameon=False, labelcolor='w')
    for t in T:
        ax2.axhline(t, color='w', lw=0.3, alpha=0.4)
    ax2.yaxis.set_major_formatter(hhmm)
    ax2.set_xlabel('Vin (V)'); ax2.set_ylabel('time (UTC), white lines = sweeps')
    fig.colorbar(im, ax=ax2, pad=0.02).set_label('P (W)')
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
    out = a.out or f'/tmp/sweep-{a.device}-{a.day}.html'
    html(sw, vg, T, Z, a.device, a.day, out)
    print(out)
    if a.png:
        png(sw, vg, T, Z, a.device, a.day, out.rsplit('.', 1)[0] + '.png')
        print(out.rsplit('.', 1)[0] + '.png')
    if a.open:
        subprocess.run(['open', out])


if __name__ == '__main__':
    main()
