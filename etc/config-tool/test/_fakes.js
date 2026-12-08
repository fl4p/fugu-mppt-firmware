// Fake devices for the editor's jsdom tests: a firmware that answers hostname / get-config with the
// interim status line every command prints, an MQTT hook that answers pv/log/<host>/cmd, and a
// granted Web Bluetooth NUS device.
const STATUS = 'V=38.2/27.10 I=3.10/4.20A 118.4W 31℃40℃ 99sps  0㎅/s CCM(H|L|Lm)=1200|1100|1100 st=↑MPPT,1 lag=120㎲ N=1000 rssi=-60';
const CONF = { 'charger.conf': { vout_max: '28.8' }, 'mqtt.conf': { broker_uri: 'mqtt://broker' } };

// Fake firmware: hostname and get-config, then the interim status line every command prints.
function firmware(host, conf = CONF) {
  const sent = [];
  const handler = (cmd, say) => {
    sent.push(cmd);
    let g;
    if (cmd === 'hostname') say('Hostname: ' + host);
    else if ((g = cmd.match(/^get-config (\S+)$/))) {
      for (const [k, v] of Object.entries(conf[g[1]] || {})) say(`I (100) main: Conf '/littlefs/conf/${g[1]}:${k}' = '${v}'`);
      say('OK: get-config ' + g[1]);
      return;
    } else { say('ERR: ' + cmd); return; }
    say(STATUS);
    say('OK: ' + cmd);
  };
  return { handler, sent };
}

// MQTT: answer publishes on pv/log/<host>/cmd for every client, including those made during load.
function mqttHook(window, devs) {
  window._mqttHook = (c) => {
    const pub = c.publish.bind(c);
    c.publish = (topic, msg, po, cb) => {
      pub(topic, msg, po, cb);
      const m = topic.match(/^pv\/log\/([^/]+)\/cmd$/), d = m && devs[m[1]];
      if (d) setTimeout(() => d.handler(String(msg),
        s => c.emit('message', 'pv/log/' + m[1], new TextEncoder().encode(s + '\n'))), 1);
      return c;
    };
  };
}

// BLE: a granted NUS device. busy: gatt.connect always fails; advert: whether watchAdvertisements fires;
// pair: {ms, fail} holds the first write ms (a pairing prompt), then acknowledges or fails it.
function bleDevice(window, { id = 'id-1', name = 'fugu-devB', fw, busy = false, advert, pair } = {}) {
  const ls = [], advLs = [];
  const enc = new TextEncoder();
  const tx = {
    async startNotifications() {}, async stopNotifications() {},
    addEventListener(t, fn) { ls.push(fn); }, removeEventListener(t, fn) { const i = ls.indexOf(fn); if (i >= 0) ls.splice(i, 1); },
  };
  let buf = '';
  const rx = {
    async writeValueWithResponse(d) {
      if (pair) {
        const p = pair; pair = null;
        await new Promise(r => setTimeout(r, p.ms));
        if (p.fail) throw new Error('GATT operation failed for unknown reason.');
      }
      buf += new TextDecoder().decode(d);
      let i;
      while ((i = buf.indexOf('\n')) >= 0) {
        const cmd = buf.slice(0, i).replace(/\r$/, ''); buf = buf.slice(i + 1);
        setTimeout(() => fw.handler(cmd, s => ls.slice().forEach(fn => fn({ target: { value: enc.encode(s + '\n') } }))), 1);
      }
    },
  };
  const dev = {
    id, name, connects: 0, disconnects: 0,
    addEventListener(t, fn) { if (t === 'advertisementreceived') advLs.push(fn); },
    removeEventListener(t, fn) { const i = advLs.indexOf(fn); if (i >= 0) advLs.splice(i, 1); },
    gatt: {
      connected: false,
      disconnect() { dev.disconnects++; dev.gatt.connected = false; },
      async connect() {
        dev.connects++;
        if (busy) throw new Error('Connection attempt failed.');
        dev.gatt.connected = true;
        return { get connected() { return dev.gatt.connected; }, disconnect() { dev.gatt.disconnect(); },
          async getPrimaryService() { return { async getCharacteristic(u) { return /0002-/.test(u) ? rx : tx; } }; } };
      },
    },
  };
  if (advert !== undefined) dev.watchAdvertisements = async () => { if (advert) setTimeout(() => advLs.slice().forEach(fn => fn({ device: dev })), 5); };
  return dev;
}
// The setup portal's routes (src/net/http_conf.h HttpPortal) as window.fetch: POST /cmd runs fw.handler, GET /log
// streams the log from ?from= (one reader; a new one ends the others). A restart drops every stream, refuses
// requests for downMs and starts a new log at offset 0. dev.drop() ends the open streams (a Wi-Fi hiccup).
function httpDevice(window, { fw, downMs = 30 } = {}) {
  const enc = new TextEncoder();
  let log = new Uint8Array(0), readers = new Set(), downUntil = 0;
  const dev = { cmds: 0, logs: [], drop() { for (const c of readers) try { c.close(); } catch (_) {} readers.clear(); } };
  const add = b => {
    const n = new Uint8Array(log.length + b.length); n.set(log); n.set(b, log.length); log = n;
    for (const c of readers) try { c.enqueue(b); } catch (_) {}
  };
  const say = s => {
    add(enc.encode(s + '\n'));
    if (s === 'Rebooting...') setTimeout(() => { dev.drop(); log = new Uint8Array(0); downUntil = Date.now() + downMs; }, 1);
  };
  window.fetch = async (url, init = {}) => {
    if (Date.now() < downUntil) throw new TypeError('Failed to fetch');
    const u = new URL(url, 'http://192.168.4.1/');
    if (u.pathname === '/cmd' && init.method === 'POST') {
      if (!(init.headers && init.headers['X-Fugu'])) return new Response(null, { status: 403 });
      dev.cmds++;
      const cmd = String(init.body);
      setTimeout(() => fw.handler(cmd, say), 1);
      return new Response(null, { status: 204 });
    }
    if (u.pathname === '/log') {
      dev.drop();
      const f = u.searchParams.get('from');
      let off = f === null ? log.length : +f;
      if (off > log.length) off = log.length;
      dev.logs.push(f === null ? null : +f);
      let ctl;
      const body = new ReadableStream({ start(c) { ctl = c; if (off < log.length) c.enqueue(log.slice(off)); readers.add(c); } });
      if (init.signal) init.signal.addEventListener('abort', () => { readers.delete(ctl); try { ctl.close(); } catch (_) {} });
      return new Response(body, { headers: { 'X-Log-Offset': String(off) } });
    }
    return new Response('', { status: 302, headers: { Location: 'http://192.168.4.1/' } });
  };
  return dev;
}
function fakeBluetooth(devices, { getDevices = true } = {}) {
  const bt = { requests: 0, async requestDevice() { bt.requests++; throw new Error('NotFoundError: User cancelled'); } };
  if (getDevices) bt.getDevices = async () => devices.slice();
  return bt;
}

// Fake firmware for setup.html: get-config, uptime, status (n_cells and Vbat_max from charger.conf as the firmware
// computes them in float32), the staged conf transaction (conf-stage / conf-stage-del / conf-commit / conf-abort),
// wifi scan, wifi add / wifi-add, ip, set-config, svc rs|on|list mqtt, mqtt scan and restart. opts: errOn (RegExp: conf-stage commands
// answered ERR), commitErr (reason), cellAge (seconds or 'never', with cell_voltages_max_topic set), ibat ('ok',
// 'warmup 3/8', …), vout, setupFailed, old (fw: 'old'), fw (firmware generation, default 'now': 'old' before bat_c=auto,
// 'cbat' bat_c=auto, 'iout' iout_max read and printed as Iout_lim, 'pack' ibat_pack_max (status line only when set),
// 'scan' mqtt scan and wifi scan, 'now' Ibat_pack_max=off when unset), feat (overrides: {cbat, iout, pack, packOff, scan}),
// mq (MQTT connected at start), brokerOk (RegExp: broker_uri
// values that connect after `svc rs mqtt`, default /broker/), topics ({topic: payload}, default SCAN), wifi (online),
// ssid (the network it is connected to with wifi, default van), stored (a network it keeps trying, without wifi), cbat (the status Cbat= text), nets ([[rssi, auth, ssid]], default NETS), wscan ('unknown': no `wifi` command,
// 'old': `wifi` without scan, 'fail': the scan fails, 'slow': answers after 300 ms).
const SCAN = {
  'bat_caravan/cell_voltages/max': '3.312', 'bat_caravan/cell_voltages/min': '3.298', 'bat_caravan/cell_voltages/delta': '0.014',
  'bat_caravan/soc/current': '12.4', 'bat_caravan/soc/total_voltage': '26.45', 'bat_caravan/soc/soc_percent': '71',
  'bat_caravan/soc/capacity': '280', 'bat_caravan/soc/aged_capacity': '271.4', 'bat_caravan/mosfet_status/capacity_ah': '192.7',
  'bat_caravan/temperatures/1': '18.5', 'bat_caravan/temperatures/2': '19.1',
  'bat_house/cell_voltages/max': '3.340', 'bat_house/soc/current': '-3.1', 'bat_house/soc/capacity': '100',
  'bat_house/temperatures/1': '21.0', 'homeassistant/status': 'online',
};
// Home Assistant sensors as `ha scan` lists them: batmon-ha (MQTT discovery), BMS_BLE-HA (mV cell), other devices
const HA_ENTS = {
  'sensor.ev_plug_voltage': '220.6 V', 'sensor.ev_plug_current': '10.14 A', 'sensor.room_temperature': '24.7 °C',
  'sensor.bat_caravan_voltage': '26.45 V', 'sensor.bat_caravan_current': '12.4 A', 'sensor.bat_caravan_capacity': '280.0 Ah',
  'sensor.bat_caravan_cycle_capacity': '27081 Ah', 'sensor.bat_caravan_charge': '192.7 Ah', 'sensor.bat_caravan_cell_voltages_min': '3.298 V',
  'sensor.bat_caravan_cell_voltages_max': '3.312 V', 'sensor.bat_caravan_cell_voltages_delta': '0.014 V',
  'sensor.bat_caravan_mos_temperature': '41.0 °C', 'sensor.bat_caravan_aged_capacity': '271.4 Ah',
  'sensor.bat_caravan_temperatures_1': '18.5 °C', 'sensor.bat_caravan_temperatures_2': '19.1 °C',
  'sensor.ble_bms_highest_cell_voltage': '3340 mV', 'sensor.ble_bms_voltage': '26.7 V', 'sensor.ble_bms_current': '-3.1 A',
  'sensor.ble_bms_design_capacity': '100 Ah', 'sensor.ble_bms_sensor_1_cell_temperature': '21.0 °C',
};
const NETS = [[-48, 'WPA2', 'van'], [-63, 'WPA2/WPA3', 'Camping Platz 3'], [-71, 'NO', 'Free WiFi'],
  [-84, 'WPA2', 'a-network-name-of-32-characters!']];
const GENS = ['old', 'cbat', 'iout', 'pack', 'scan', 'now'];
// MQTT topic filter match, '$' topics only by a filter starting with '$'
function topicMatch(f, t) {
  if (t[0] === '$' && (f[0] === '#' || f[0] === '+')) return false;
  const fs = f.split('/'), ts = t.split('/');
  for (let i = 0; i < fs.length; i++) {
    if (fs[i] === '#') return true;
    if (i >= ts.length || (fs[i] !== '+' && fs[i] !== ts[i])) return false;
  }
  return fs.length === ts.length;
}
const fwNum = v => v.length < 32 && /^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?\s*$/.test(v);
function setupFirmware(host, conf, opts = {}) {
  const live = JSON.parse(JSON.stringify(conf)), sent = [], scans = [], f = Math.fround;
  const g = GENS.indexOf(opts.old ? 'old' : opts.fw || 'now');
  const ft = Object.assign({ cbat: g >= 1, iout: g >= 2, pack: g >= 3, scan: g >= 4, packOff: g >= 5, scan2: g >= 5, ha: !!opts.ha }, opts.feat);
  let mq = !!opts.mq, wifi = !!opts.wifi, ssid = opts.ssid || 'van';
  let bootAt = Date.now() - 12000;
  const copy = o => JSON.parse(JSON.stringify(o || {}));
  let stage = {};
  const ok = (say, cmd) => say('OK: ' + cmd.replace(/^(wifi(?:-| +)add [^:]*:).*/, '$1***').replace(/( password ).*/, '$1***'));
  const handler = (cmd, say) => {
    sent.push(cmd);
    let m;
    if (cmd === 'hostname') { say('Hostname: ' + host); return ok(say, cmd); }
    if (cmd === 'uptime') { say(`Uptime: ${Math.floor((Date.now() - bootAt) / 1000)} s`); say('App: 1.2.3-test'); return ok(say, cmd); }
    if ((m = cmd.match(/^get-config (\S+)$/))) {
      for (const [k, v] of Object.entries(live[m[1]] || {}))
        say(`I (100) main: Conf '/littlefs/conf/${m[1]}:${k}' = '${/pass|psk|key|secret|token|cred/i.test(k) || /:\/\/\S*@/.test(v) ? '***' : v}'`);
      return ok(say, cmd);
    }
    if (cmd === 'status') {
      const c = live['charger.conf'] || {}, q = live['mqtt.conf'] || {};
      if (opts.setupFailed) say('setup: FAILED: ' + opts.setupFailed);
      const vmax = f(+c.vout_max), n = Math.floor(f(vmax / f(+(c.cv_eoc || 3.5))));
      say('Charger: charging');
      const il = +((ft.iout ? c.iout_max ?? c.ibat_max : c.ibat_max) ?? 20);
      say(`  Vbat_max=${vmax.toFixed(2)}V Vout_max=${vmax.toFixed(2)}V  ${ft.iout ? 'Iout' : 'Ibat'}_lim=${il.toFixed(1)}A Iout_max=${il.toFixed(1)}A  n_cells=${n}`);
      if (ft.pack && +c.ibat_pack_max > 0) say(`  Ibat_pack_max=${(+c.ibat_pack_max).toFixed(1)}A (not limiting)`);
      else if (ft.packOff) say('  Ibat_pack_max=off');
      const ha = c.bms_source === 'ha', hq = live['ha.conf'] || {};
      const cellSrc = ha ? hq.enabled === '1' && hq.cell_voltages_max_entity && opts.haState !== 'auth refused' : q.cell_voltages_max_topic;
      const ibSrc = ha ? hq.enabled === '1' && hq.ibat_entity : q.ibat_topic;
      const age = cellSrc ? (opts.cellAge ?? 3) : 'never', nv = age === 'never';
      const ib = ibSrc ? (opts.ibat || 'ok') : 'stale/na';
      say(`  BMS vcell_high=${nv ? '0.000' : '3.300'}V (${nv ? 'stale/na' : 'ok'}, ${nv ? 'never' : age + 's ago'})  ` +
        `ibat=1.00A (${ib}, ${ibSrc ? '2s ago' : 'never'})  ahSinceFull=0.00Ah (ibat)  vout_avg=${(opts.vout ?? 26.4).toFixed(2)}V`);
      if (ft.cbat) say(`  v_term=3.400V cv_float=3.370 cv_eoc=3.570  Cbat=${opts.cbat || (c.bat_c === 'auto' ? '271.4Ah (bms)' : (+(c.bat_c || 0)).toFixed(1) + 'Ah (conf)')} recharge_dod=0.20`);
      else say(`  v_term=3.400V cv_float=3.370 cv_eoc=3.570  Cbat=${(+(c.bat_c || 0)).toFixed(1)}Ah recharge_dod=0.20`);
      return ok(say, cmd);
    }
    if ((m = cmd.match(/^conf-stage (\S+) (\S+) (.*)$/))) {
      if (opts.errOn && opts.errOn.test(cmd)) {
        say(`W (5) main: conf-stage: cannot write /littlefs/conf/${m[1]}.stage, '${m[2]}' unchanged`);
        say('ERR: ' + cmd);
        return;
      }
      (stage[m[1]] ||= copy(live[m[1]]))[m[2]] = m[3];
      say(`I (5) main: Staged '${m[1]}:${m[2]}'`);
      return ok(say, cmd);
    }
    if ((m = cmd.match(/^conf-stage-del (\S+) (\S+)$/))) {
      delete (stage[m[1]] ||= copy(live[m[1]]))[m[2]];
      return ok(say, cmd);
    }
    if (cmd === 'conf-commit') {
      if (opts.commitErr) {
        say('E (6) main: ' + opts.commitErr);
        say('W (6) main: conf-commit: rejected, staged files kept');
        say('ERR: conf-commit');
        return;
      }
      const sc = stage['charger.conf'] || live['charger.conf'] || {};
      if (sc.bat_c === 'auto' && !ft.cbat) {
        say("E (6) main: charger.conf: bat_c: not a number 'auto'");
        say('ERR: conf-commit');
        return;
      }
      Object.assign(live, stage); stage = {};
      return ok(say, cmd);
    }
    if (cmd === 'conf-abort') { stage = {}; return ok(say, cmd); }
    const oldWifi = !ft.scan || opts.wscan === 'old' || opts.wscan === 'unknown';
    if ((m = cmd.match(/^wifi(-| )add ([^:]+):/)) && (m[1] === '-' || !oldWifi)) { wifi = true; ssid = m[2]; return ok(say, cmd); }
    if (cmd === 'wifi' && opts.wscan !== 'unknown') {
      if (oldWifi) { say('W (7) main: wifi: expected on|off [minutes]'); say('ERR: ' + cmd); return; }
      say(wifi ? `wifi: connected rssi=-61 ip=192.168.1.50 ssid=${ssid}` : opts.stored ? `wifi: not connected, trying ssid=${opts.stored}` : 'wifi: not connected, no network stored');
      return ok(say, cmd);
    }
    if (cmd === 'wifi scan' && opts.wscan !== 'unknown') {
      const ws = opts.wscan || (!ft.scan && 'old');
      if (ws === 'old') { say('W (7) main: wifi: expected on|off [minutes]'); say('ERR: ' + cmd); return; }
      if (ws === 'fail') { say('wifi scan: scan failed'); say('ERR: ' + cmd); return; }
      const reply = () => {
        const n = opts.nets || NETS;
        for (const [r, a, s] of n) say(`wifi scan: ${r} ${a} ${s}`);
        say(`wifi scan: ${n.length} networks`);
        ok(say, cmd);
      };
      if (ws === 'slow') { setTimeout(reply, 300); return; }
      return reply();
    }
    if (cmd === 'ip') { say(`Local IP Address: ${wifi ? '192.168.1.50' : '0.0.0.0'}`); return ok(say, cmd); }
    if ((m = cmd.match(/^set-config (\S+) (\S+) (.*)$/))) { (live[m[1]] ||= {})[m[2]] = m[3]; return ok(say, cmd); }
    if (cmd === 'svc rs mqtt' || cmd === 'svc on mqtt') { mq = (opts.brokerOk || /broker/).test((live['mqtt.conf'] || {}).broker_uri || ''); return ok(say, cmd); }
    if (cmd === 'svc list') { say('NAME       STATE    LOG    ENABLED  DETAIL'); say(`mqtt       ${mq ? 'Running' : 'Failed '}  warn   yes`); return ok(say, cmd); }
    if (ft.scan && (m = cmd.match(/^mqtt scan(?: (\d+))?((?: \S+)*)$/))) {
      const fl = m[2] ? m[2].trim().split(' ') : ['#'];
      if (fl.length > (ft.scan2 ? 4 : 1)) { say('W (7) main: mqtt: expected scan [seconds 1..15] [filter]'); say('ERR: ' + cmd); return; }
      if (!mq) { say('W (7) main: mqtt scan: mqtt not connected'); say('ERR: ' + cmd); return; }
      (scans.push(cmd));
      // in arrival order; scan2 firmware keeps numeric value topics only, none under homeassistant/ or $SYS/
      let t = Object.entries(opts.topics || SCAN).filter(([k, v]) => fl.some(f => topicMatch(f, k)) &&
        (!ft.scan2 || (fwNum(v) && !/^(homeassistant|\$SYS)\//.test(k))));
      const full = t.length > 48;
      t = t.slice(0, 48);
      for (const [k, v] of t) say(`mqtt scan: ${k} = ${v.slice(0, 24)}`);
      say(`mqtt scan: ${t.length} topics`);
      if (full) say('mqtt scan: truncated at 48');
      return ok(say, cmd);
    }
    if (cmd === 'ha') {
      if (!ft.ha) { say('W (7) main: ha: expected find [ms]'); say('ERR: ' + cmd); return; }
      const h = live['ha.conf'] || {}, src = (live['charger.conf'] || {}).bms_source === 'ha';
      say(`ha: ${h.enabled === '1' ? opts.haState || 'live' : 'idle'}, ${h.url || '?'}, HA 2026.11.3, sessions 1, renders 5, last render 1 s ago, stack free 2548 B`);
      say(`charger bms_source=${src ? 'ha' : 'mqtt (values not used)'}`);
      return ok(say, cmd);
    }
    if ((m = cmd.match(/^ha find(?: \d+)?$/))) {
      for (const [n, u] of opts.haFind || [['caravan', 'http://192.168.1.200']]) say(`ha find: ${n} url=${u} version=2026.11.3 host=homeassistant.local port=80`);
      say(`ha find: ${(opts.haFind || [1]).length} found`);
      return ok(say, cmd);
    }
    if (ft.ha && (m = cmd.match(/^ha scan((?: \S+)*)$/))) {
      const h = live['ha.conf'] || {}, fl = m[1].trim() ? m[1].trim().split(' ') : [];
      scans.push(cmd);
      const fail = w => { say('ha scan: ' + w); say('ERR: ' + cmd); };
      if (!wifi) return fail('wifi not connected');
      if (!h.url) return fail('ha.conf no url');
      if (!h.token) return fail('ha.conf token missing or bad');
      if (opts.haToken && h.token !== opts.haToken) return fail('auth refused');
      let t = Object.entries(opts.haEnts || HA_ENTS).filter(([k]) => !fl.length || fl.some(f => k.includes(f)));
      const max = opts.haMax || 200, full = t.length > max;
      t = t.slice(0, max);
      for (const [k, v] of t) say(`ha scan: ${k} = ${v}`);
      say(`ha scan: ${t.length} entities`);
      if (full) say(`ha scan: truncated at ${t.length}`);
      return ok(say, cmd);
    }
    if (cmd === 'restart') { if (opts.noRestart) { say('ERR: restart'); return; } stage = {}; bootAt = Date.now(); say('Rebooting...'); return; }
    say(`E (7) main: Unknown command [${cmd}]`); say('ERR: ' + cmd);
  };
  return { handler, sent, scans, live, get stage() { return stage; } };
}

module.exports = { STATUS, CONF, SCAN, HA_ENTS, NETS, firmware, mqttHook, bleDevice, httpDevice, fakeBluetooth, setupFirmware };
