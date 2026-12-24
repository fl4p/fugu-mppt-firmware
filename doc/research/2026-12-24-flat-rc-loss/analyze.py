# per-sweep roughness, smoothed-vs-raw MPP error, landing ratio; fry vs flat
import sys, numpy as np, pandas as pd
df = pd.read_pickle(sys.argv[1]).sort_values(['device', 'time'])
df['sid'] = (df['i'] == 0).groupby(df['device']).cumsum()
def sg5(p):  # Savitzky-Golay, window 5, order 2
    k = np.array([-3, 12, 17, 12, -3]) / 35.
    q = np.convolve(np.pad(p, 2, mode='edge'), k, mode='valid')
    return q
rows = []
for (dev, sid), g in df.groupby(['device', 'sid']):
    g = g.sort_values('i'); h = g.iloc[0]
    if h['i'] != 0 or len(g) < 15 or not (h['mpp_P'] >= 50) or h['flag'] != '': continue  # '' = verified clean
    P, V = g['P'].to_numpy(float), g['V'].to_numpy(float)
    m = P >= 0.2 * P.max()  # skip the near-zero tail
    d2 = np.abs(P[:-2] - 2 * P[1:-1] + P[2:])
    rough = np.median(d2[m[1:-1]]) / P.max()
    S = sg5(P); ir, is_ = int(np.argmax(P)), int(np.argmax(S))
    # loss of operating at the raw-argmax voltage on the smoothed curve
    loss = 1 - S[ir] / S[is_]
    j = int(np.argmin(np.abs(V - h['mpp_V'])))  # plot is decimated: the firmware pick is mpp_V
    lfw = 1 - S[j] / S[is_]
    rows.append(dict(dev=dev, t=pd.to_datetime(h['time'], unit='ms'), mppP=h['mpp_P'], mppV=h['mpp_V'], land=h['land'], flag=h['flag'],
                     n=len(g), dV=V[ir] - V[is_], loss=loss, lfw=lfw, rough=rough, res=np.std(P[m] - S[m]) / P.max(), hour=pd.to_datetime(h['time'], unit='ms').hour))
r = pd.DataFrame(rows); r.to_csv(sys.argv[2], index=False)
r['landr'] = r['land'] / r['mppP']
clean = r
for band, s in [('all', clean), ('>=300W', clean[clean.mppP >= 300]), ('<300W', clean[clean.mppP < 300])]:
    print(f'--- {band}')
    print(s.groupby('dev').agg(n=('rough', 'size'), rough_med=('rough', 'median'), res_med=('res', 'median'),
                               dV_abs_med=('dV', lambda x: x.abs().median()), dV_p90=('dV', lambda x: x.abs().quantile(.9)),
                               loss_mean=('loss', 'mean'), lfw_mean=('lfw', 'mean'), loss_p90=('loss', lambda x: x.quantile(.9)),
                               land_med=('landr', 'median'), land_p10=('landr', lambda x: x.quantile(.1))).round(4).to_string())
