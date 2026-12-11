#!/usr/bin/env python3
"""Sensor-filter knob grid on mppt-sim through offload (plans/filter-auto-mode.md step 2).

  filter-grid.py run   PLAN BIN RESDIR [--host pgx93] [--tag T] [-j 18]
  filter-grid.py table RESDIR OUT.jsonl

PLAN is a Python file defining JOBS (FA_FAMS=a,b keeps the jobs of those case families): a list of dicts {case: {...}, cfg: {...}} (see make_env). Each job's output
(the parsed == lines) goes to RESDIR/<sha1 of the env + scenario + BIN's sha256>.txt; existing files are skipped, so a
run of the same binary resumes and a rebuilt binary reruns.
BIN must have been built with `offload build-sim TREE BIN`. Every job of one RESDIR runs on one host.
"""
import concurrent.futures as cf, hashlib, json, os, re, subprocess, sys

FLEET = dict(mode='both', depth=-15, q=20, despike=8, span=1, span_pw=1)
BASE_SPAN = 20  # filt_len the sim sets with SIM_NOISE (the boards' value)
BUS = 'vconv.conf:vbat_ac_amp=0.26,vconv.conf:vbat_ac_freq=100,vconv.conf:vbat_ac_shape=2'


def make_env(case, cfg):
    """case: scen, noise, ofs, [p], [hz], [bus 'drift'|'steady'], [bus_hz], [exp], [cout F]; cfg: FLEET keys."""
    c = dict(FLEET, **cfg)
    span = int(round(BASE_SPAN * c['span']))
    pw = int(round(span * c['span_pw']))
    conf = [f"sensor.conf:ripple_filter={c['mode']}", f"sensor.conf:notch_depth={c['depth']}",
            f"sensor.conf:notch_q={c['q']}", f"sensor.conf:despike={c['despike']}",
            f"sensor.conf:hv_v_filt_len={span}", f"sensor.conf:hv_i_filt_len={span}",
            f"sensor.conf:lv_v_filt_len={pw}", f"sensor.conf:lv_i_filt_len={pw}"]
    env = {'SIM_NOISE': case['noise'], 'SIM_NOISE_OFS': str(case.get('ofs', 0))}
    if case.get('bus'):
        conf.append(BUS.replace('vbat_ac_freq=100', f"vbat_ac_freq={case.get('bus_hz', 100)}"))
        if case['bus'] == 'drift': env['SIM_RIPPLE_DRIFT'] = '3,60'
    if case.get('cout'): conf.append(f"vconv.conf:plant_c_out={case['cout']}")
    env['SIM_CONF'] = ','.join(conf)
    if 'p' in case: env['SIM_P'] = str(case['p'])
    if 'hz' in case: env['SIM_ADC_HZ'] = str(case['hz'])
    if 'exp' in case: env['SIM_NOISE_EXP'] = str(case['exp'])
    if 'dpn' in case: env['SIM_DPN'] = str(case['dpn'])
    if 'T' in case: env['SIM_T'] = str(case['T'])
    if c.get('split'): env['SIM_RIPPLE_SPLIT'] = '1'
    return env


def key(scen, env, bsha):
    return hashlib.sha1(json.dumps([scen, sorted(env.items()), bsha]).encode()).hexdigest()[:16]


def sha256(path):
    with open(path, 'rb') as f: return hashlib.sha256(f.read()).hexdigest()


def run(plan, binary, resdir, host, tag, j):
    ns = {}
    exec(open(plan).read(), ns)
    jobs = ns['JOBS']
    if os.environ.get('FA_FAMS'):  # comma-separated families: a host per family set
        fams = os.environ['FA_FAMS'].split(',')
        jobs = [jb for jb in jobs if jb['case'].get('fam') in fams]
    os.makedirs(resdir, exist_ok=True)
    bsha = sha256(binary)
    todo = []
    for jb in jobs:
        env = make_env(jb['case'], jb['cfg'])
        f = os.path.join(resdir, key(jb['case']['scen'], env, bsha) + '.txt')
        if not os.path.exists(f): todo.append((jb, env, f))
    print(f"{len(jobs)} jobs, {len(todo)} to run on {host}", flush=True)

    def one(t):
        jb, env, f = t
        e = dict(os.environ, **env)
        p = subprocess.run(['offload', 'run', '--host', host, '--tag', tag, '--', binary, jb['case']['scen']], env=e,
                           capture_output=True, text=True)
        keep = [l for l in p.stdout.splitlines() if l.startswith('== ') or l.startswith('# filters')]
        if p.returncode not in (0, 1) or not keep:  # no file: the next run retries it
            print(f"rc {p.returncode} {jb['case']} {jb['cfg']}: {(p.stderr or p.stdout)[-200:]!r}", flush=True)
            return p.returncode or 99
        with open(f + '.tmp', 'w') as o:
            o.write(json.dumps({'case': jb['case'], 'cfg': jb['cfg'], 'rc': p.returncode, 'host': host, 'bin': bsha[:12]}) + '\n')
            o.write('\n'.join(keep) + '\n')
        os.replace(f + '.tmp', f)
        return p.returncode

    n = bad = 0
    with cf.ThreadPoolExecutor(j) as ex:
        for rc in ex.map(one, todo):
            n += 1
            bad += rc not in (0, 1)
            if n % 50 == 0: print(f"{n}/{len(todo)} done, {bad} crashed", flush=True)
    print(f"done {n}, {bad} crashed")


NUM = r'(-?[\d.]+)'


def parse(lines):
    r = {}
    for l in lines:
        if l.startswith('== ENERGY'):
            m = re.search(r'whole (\d+) s: harvest ' + NUM + r' % of GMPP \(' + NUM + ' of ' + NUM + r' Wh\), ' + NUM +
                          r' % of cap-limited \| from \d+ s: harvest ' + NUM + r' % of GMPP, ' + NUM +
                          r' % of cap-limited, out ' + NUM, l)
            r.update(dict(zip(('T', 'h_whole', 'wh_pv', 'wh_g', 'hc_whole', 'h_stat', 'hc_stat', 'wh_out'),
                              map(float, m.groups()))))
            m = re.search(r'mode s: off ' + NUM + ' sweep ' + NUM + ' scan ' + NUM + ' limit ' + NUM + ' wrong ' + NUM +
                          ' track ' + NUM + ' slow ' + NUM + r' \| trips (\d+)', l)
            r.update(dict(zip(('t_off', 't_sweep', 't_scan', 't_limit', 't_wrong', 't_track', 't_slow', 'trips'),
                              map(float, m.groups()))))
            m = re.search(r'Vout over cap \(> 20 mV\) ' + NUM + ' s max ' + NUM + ' V ' + NUM + r' Vs \| Iout over limit'
                          r' \(> 0.1 A \+ 2 %\) ' + NUM + ' s max ' + NUM + ' A ' + NUM, l)
            r.update(dict(zip(('vo_t', 'vo_max', 'vo_int', 'io_t', 'io_max', 'io_int'), map(float, m.groups()))))
            m = re.search(r'from 0: trips (\d+) \| Vout over cap ' + NUM + ' s max ' + NUM + ' V ' + NUM +
                          r' Vs \| Iout over limit ' + NUM + ' s max ' + NUM + ' A ' + NUM, l)
            if m:  # binaries from 188f4ef7 on
                r.update(dict(zip(('trips0', 'vo_t0', 'vo_max0', 'vo_int0', 'io_t0', 'io_max0', 'io_int0'),
                                  map(float, m.groups()))))
            m = re.search(r'cap-compliant ' + NUM + r' % of cap-limited, from \d+ s ' + NUM + r' % \| trip causes \[(.*)\]', l)
            if m: r['cc_whole'], r['cc_stat'], r['trip_why'] = float(m.group(1)), float(m.group(2)), m.group(3)
        elif l.startswith('== CVFILT'):
            m = re.search(r'unit 1 out ' + NUM + ' Wh ' + NUM + ' Ah, pack ' + NUM + r' Ah \| cell over cv_eoc ' + NUM +
                          r' s, over cv_eoc \+ 15 mV ' + NUM + ' s, peak ' + NUM + r' \| unit 1 Iout over its limit'
                          r' \(> 0.1 A \+ 2 %\) ' + NUM + ' s max ' + NUM + ' A ' + NUM + r' As \| trips (\d+)', l)
            r.update(dict(zip(('wh_out', 'ah1', 'ah_pack', 'c_t', 'c15_t', 'c_peak', 'io_t', 'io_max', 'io_int',
                               'trips'), map(float, m.groups()))))
            m = re.search(r'\| trips \d+ \[(.*)\]', l)
            if m: r['trip_why'] = m.group(1)
        elif l.startswith('== TRACKER'):
            m = re.search(NUM + r' reversals/min', l)
            r['rev'] = float(m.group(1))
            m = re.search(r'tracking loss ' + NUM + ' %', l)
            r['trk_loss'] = float(m.group(1))
        elif l.startswith('== DPNOISE'):
            m = re.search(r'fast n ' + NUM + ' sigma_dP0 ' + NUM + ' W cross ' + NUM + r' % \| slow n ' + NUM +
                          ' sigma_dP0 ' + NUM + ' W cross ' + NUM + r' % \| P ' + NUM + r' W \| ripple snr mean ' + NUM +
                          ', >= 15 ' + NUM + r' % of the time, notch ' + NUM, l)
            r.update(dict(zip(('nf', 'sf', 'xf', 'ns', 'ss', 'xs', 'P', 'snr', 'snr_hi', 'notch_hz'),
                              map(float, m.groups()))))
        elif l.startswith('== OVL'):
            r['ovl_pass'] = l.rstrip().endswith('PASS')
            m = re.search(r'max Iout/Iout_max ' + NUM + r' \(ewm, med3 ' + NUM, l)
            r['ovl_ewm'], r['ovl_med'] = float(m.group(1)), float(m.group(2))
        elif re.match(r'== CVHOLD \S+: (PASS|FAIL)', l):
            r['cv_pass'] = ' PASS' in l
        elif l.startswith('# filters'):
            m = re.search(r'settle99 vin ' + NUM + ' vout ' + NUM + ' iout ' + NUM + ' iin ' + NUM + r' ms at (\d+) Hz', l)
            r.update(dict(zip(('st_vin', 'st_vout', 'st_iout', 'st_iin', 'hz'), map(float, m.groups()))))
            m = re.search(r'\| split (\d+)', l)
            if m: r['split'] = int(m.group(1))
    return r


def table(resdir, out):
    n = 0
    with open(out, 'w') as o:
        for f in sorted(os.listdir(resdir)):
            if not f.endswith('.txt'): continue
            lines = open(os.path.join(resdir, f)).read().splitlines()
            h = json.loads(lines[0])
            try:
                h.update(parse(lines[1:]))
            except AttributeError as e:
                h['parse_err'] = str(e)
            o.write(json.dumps(h) + '\n')
            n += 1
    print(f"{n} rows -> {out}")


if __name__ == '__main__':
    a = sys.argv[1:]
    if a[0] == 'run':
        opt = dict(host='pgx93', tag='fugu-filterauto-sim', j='18')
        pos = []
        i = 1
        while i < len(a):
            if a[i].startswith('-'): opt[a[i].lstrip('-')] = a[i + 1]; i += 2
            else: pos.append(a[i]); i += 1
        run(*pos, opt['host'], opt['tag'], int(opt['j']))
    else:
        table(a[1], a[2])
