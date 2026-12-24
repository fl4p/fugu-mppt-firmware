# split sweep-time noise into Uo vs I (48 Hz mppt data), and daily energy per device
import base64, os, sys, json, urllib.parse, urllib.request, numpy as np, pandas as pd
def q(s):
    p = urllib.parse.urlencode(dict(db='ha_van', q=s, epoch='ms'))
    auth = base64.b64encode(f"{os.environ['INFLUX_HA_VAN_USER']}:{os.environ['INFLUX_HA_VAN_PASS']}".encode()).decode()
    req = urllib.request.Request('http://tm.fabi.me:8086/query?' + p, headers={'Authorization': 'Basic ' + auth})
    r = json.load(urllib.request.urlopen(req, timeout=300))
    se = r['results'][0].get('series', [])
    return pd.DataFrame(se[0]['values'], columns=se[0]['columns']) if se else pd.DataFrame()
ps = pd.read_csv(sys.argv[1], parse_dates=['t'])
ps = ps[(ps.mppP >= 300) & (ps.flag.isna())]
out = []
for _, s in ps.groupby('dev').head(25).iterrows():
    t1 = s.t; t0 = t1 - pd.Timedelta(seconds=25)
    d = q(f"SELECT Uo,I,P FROM mppt WHERE device='{s.dev}' AND time >= '{t0.isoformat()}Z' AND time <= '{t1.isoformat()}Z'")
    if len(d) < 30: continue
    d = d.dropna(subset=['Uo', 'I'])
    hf = lambda x: np.median(np.abs(np.diff(x.to_numpy(float), 2))) / np.median(x)  # sample-to-sample 2nd diff, relative
    out.append(dict(dev=s.dev, n=len(d), Uo_hf=hf(d.Uo), I_hf=hf(d.I), Uo_pp=(d.Uo.quantile(.95) - d.Uo.quantile(.05))))
o = pd.DataFrame(out); print(o.groupby('dev').median(numeric_only=True).round(4).to_string())
for dev in ['fry', 'flat']:
    d = q(f"SELECT mean(P) FROM mppt WHERE device='{dev}' AND time >= '2026-12-04' AND time < '2026-12-20' GROUP BY time(1m) fill(none)")
    d['t'] = pd.to_datetime(d.time, unit='ms'); d['day'] = d.t.dt.date
    wh = d.groupby('day')['mean'].sum() / 60
    hi = d[d['mean'] >= 300].groupby('day')['mean'].sum() / 60
    print(dev, 'Wh/day median', round(wh.median()), 'mean', round(wh.mean()), '| >=300W Wh/day mean', round(hi.reindex(wh.index, fill_value=0).mean()))
