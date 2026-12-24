# fetch sweep curves (Influx ha_van/sweep) for fry+flat into sweeps.pkl
import base64, os, sys, json, urllib.parse, urllib.request, pandas as pd
T0, T1 = sys.argv[1], sys.argv[2]
out = sys.argv[3]
def q(s):
    p = urllib.parse.urlencode(dict(db='ha_van', q=s, epoch='ms'))
    auth = base64.b64encode(f"{os.environ['INFLUX_HA_VAN_USER']}:{os.environ['INFLUX_HA_VAN_PASS']}".encode()).decode()
    req = urllib.request.Request('http://tm.fabi.me:8086/query?' + p, headers={'Authorization': 'Basic ' + auth})
    r = json.load(urllib.request.urlopen(req, timeout=120))
    rows = []
    for st in r['results']:
        for se in st.get('series', []):
            df = pd.DataFrame(se['values'], columns=se['columns'])
            for k, v in (se.get('tags') or {}).items(): df[k] = v
            rows.append(df)
    return pd.concat(rows) if rows else pd.DataFrame()
frames = []
for d in pd.date_range(T0, T1, freq='D', inclusive='left'):
    e = d + pd.Timedelta(days=1)
    df = q(f"SELECT P,V,i,flag,land,mpp_P,mpp_V,n FROM sweep WHERE (device='fry' OR device='flat') AND time >= '{d.isoformat()}Z' AND time < '{e.isoformat()}Z' GROUP BY device")
    print(d.date(), len(df), file=sys.stderr); frames.append(df)
pd.concat(frames).to_pickle(out)
