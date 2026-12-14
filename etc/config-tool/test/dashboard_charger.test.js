// dashboard.html: charger state from the `status` reply (parser, triggers, card line, snapshot).
const test = require('node:test');
const assert = require('node:assert/strict');
const { loadDash, closeAll, settle, until, makeFakeBleDevice, makeFakeBluetooth, mqttMsg } = require('./_setup_dash');

test.after(closeAll);

const URL = 'ws://broker.test:1885';
const card = (window, host) => window.document.querySelector(`.card[data-host="${host}"]`);
const plain = (x) => JSON.parse(JSON.stringify(x));
// [label, value] of each row of a Battery tab list
const rows = (e) => [...e.children].map(r => [r.firstChild.textContent, r.lastChild.textContent]);
const TERM_ROWS = [['Output cap', '26.80 V'], ['Vbat_max', '29.00 V'], ['Iout_lim', '39.0 A'], ['Highest cell', '3.341 V'],
  ['Battery current', '1.48 A'], ['DoD / recharge at', '0 % / 15 %'], ['Charge ceiling', '80 %'], ['Last full', '3.2 h ago, every 7.0 d'],
  ['Pack temperature', '12..14 °C']];
const cmds = (client, host) => client._publishes.filter(p => p.topic === `pv/log/${host}/cmd`).map(p => p.msg);
const nStatus = (client, host) => cmds(client, host).filter(m => m === 'status').length;
const log = (client, host, lines) => client.emit('message', `pv/log/${host}`, Buffer.from(lines.map(l => l + '\n').join('')));

const TERMINATED = [
  'Charger: TERMINATED (float)',
  '  Vbat_max=29.00V Vout_max=26.80V  Ibat_lim=39.0A Iout_max=39.0A',
  '  OV limit=derived from Vbat_max',
  '  v_term=3.366V cv_min=3.350 cv_eoc=3.500  Cbat=280.0Ah recharge_dod=0.15',
  '  BMS vcell_high=3.341V (ok, 1s ago)  ibat=1.48A (ok, 0s ago)  ahSinceFull=0.49Ah (bms)  vout_avg=26.78V',
  '  DoD since full: 0% / 15% to recharge',
  '  ceiling=80%  last full 3.2h ago (full charge every 7.0 d)',
  '  holiday off (auto)  quiet days 0/3 (gaps 0)  today: discharging 0.5h, mean 1.76/2.30A',
  '  pack temp 12.0..13.5°C (5s ago)  charge min 0 derate 5 max 45°C',
  'OK: status',
];
const CHARGING = [
  'Charger: charging',
  '  Vbat_max=29.00V Vout_max=28.40V  Iout_lim=39.0A Iout_max=20.0A',
  'I (123) mppt: unrelated log line',
  '  OV limit=2.90V (explicit ovset)',
  '  BMS vcell_high=3.402V (stale/na, 300s ago)  ibat=0.00A (stale/na, 400s ago)  ahSinceFull=0.00Ah (ibat)  vout_avg=27.10V',
  'V=40.1/27.1 I=3.0/4.4A 120W st=MPPT,1',
  'OK: status',
];

async function withBroker(extra = {}) {
  const env = await loadDash({ storage: { 'mqtt-url': URL, ...extra } });
  return { ...env, client: env.window._mqttClients[0] };
}

test('parser: terminated sample with every optional line', async () => {
  const { Dash } = await loadDash({ mqtt: false });
  const c = plain(Dash.parseChargerStatus(TERMINATED));
  assert.ok(Number.isFinite(c.at));
  delete c.at;
  assert.deepEqual(c, {
    state: 'terminated', detail: 'float', vbatMax: 29, voutMax: 26.8, ioutLim: 39, ioutMax: 39,
    vcell: 3.341, vcellOk: true, vcellAgeS: 1, ibat: 1.48, ibatOk: true, ibatAgeS: 0,
    dod: 0, dodRecharge: 15, ceiling: 80, lastFullH: 3.2, fullEveryD: 7,
    holiday: 'off', holidayMode: 'auto', quietDays: 0, quietNeed: 3, packTempMin: 12, packTempMax: 13.5,
  });
});

test('parser: charging without DoD/ceiling/holiday/temp, stale BMS, interleaved lines; odd input does not throw', async () => {
  const { Dash } = await loadDash({ mqtt: false });
  const c = Dash.parseChargerStatus(CHARGING);
  assert.equal(c.state, 'charging');
  assert.equal(c.detail, undefined);
  assert.equal(c.voutMax, 28.4);
  assert.equal(c.ioutLim, 39); // new firmware: Iout_lim=, old: Ibat_lim=
  assert.equal(c.vcell, 3.402);
  assert.equal(c.vcellOk, false);
  assert.equal(c.ibatOk, false);
  for (const k of ['dod', 'dodRecharge', 'ceiling', 'holiday', 'holidayMode', 'packTempMin', 'packTempMax'])
    assert.equal(c[k], undefined, k);
  assert.equal(Dash.parseChargerStatus(['\x1b[0;33mCharger: PARTIAL HOLD (load-following)\x1b[0m']).state, 'hold');
  assert.equal(Dash.parseChargerStatus(['Charger: BLOCKED (pack cold)']).detail, 'pack cold');
  assert.equal(Dash.parseChargerStatus(['  Vbat_max=nanV Vout_max=26.80V  Ibat_lim=infA Iout_max=1.0A']).vbatMax, undefined);
  const never = Dash.parseChargerStatus(['Charger: charging',
    '  Vbat_max=29.00V Vout_max=28.40V  Ibat_lim=39.0A Iout_max=20.0A  n_cells=8',
    '  BMS vcell_high=0.000V (stale/na, never)  ibat=nanA (warmup 3/8, 12s ago)  ahSinceFull=0.00Ah (ibat)  vout_avg=27.10V']);
  assert.equal(never.vcellAgeS, undefined);
  assert.equal(never.ibatOk, false);
  assert.equal(never.ibatAgeS, 12);
  assert.equal(never.ioutMax, 20);
  for (const odd of [[], [''], [null], [undefined, 42], ['Charger: weird'], ['BMS vcell_high=']])
    assert.equal(Dash.parseChargerStatus(odd).state, undefined);
});

test('status after the first lease and after a broker reconnect; reply renders the .chg line', async () => {
  const { window, Dash, client } = await withBroker();
  let t = 1_763_400_000_000;
  window.Date.now = () => t;
  client.emit('message', 'pv/tele/fry', mqttMsg([{ fields: { P: 1 }, ts: t }]));
  Dash.flush();
  assert.equal(card(window, 'fry').querySelector('.chg').hidden, true, 'hidden until the first reply');
  t += 5000; Dash.tick();
  assert.equal(nStatus(client, 'fry'), 1);
  t += 1000; Dash.tick();
  assert.equal(nStatus(client, 'fry'), 1);
  log(client, 'fry', TERMINATED);
  await settle();
  Dash.flush();
  const e = card(window, 'fry').querySelector('.chg'), h = card(window, 'fry').querySelector('.tile .cstate');
  assert.equal(e.hidden, false);
  assert.deepEqual(plain(rows(e)), TERM_ROWS);
  assert.equal(h.textContent, 'terminated (float)');
  assert.equal(h.className, 'cstate s-terminated');
  assert.equal(h.nextElementSibling.className, 'mode', 'state sits next to the mode in the tile');
  assert.equal(e.closest('.view').dataset.view, 'battery', 'charger rows sit in the Battery tab');
  assert.equal(card(window, 'fry').querySelector('.bstate').textContent, 'terminated (float)');
  assert.equal(card(window, 'fry').querySelector('.nochg').hidden, true);
  assert.equal(e.classList.contains('stale'), false);
  // reconnect re-requests
  client.emit('connect');
  assert.equal(nStatus(client, 'fry'), 2);
  log(client, 'fry', ['Charger: PARTIAL HOLD (load-following)', CHARGING[4],
    '  holiday ON (on)  quiet days 3/3 (gaps 0)  today: discharging 0.0h, mean 0.10/2.30A', 'OK: status']);
  await settle();
  Dash.flush();
  assert.deepEqual(plain(rows(e)), [['Highest cell', '3.402 V stale'], ['Battery current', '0.00 A stale']]);
  assert.equal(card(window, 'fry').querySelector('.battery .holiday .hstate').textContent, 'on');
  assert.equal(h.textContent, 'hold (load-following)');
  assert.equal(h.className, 'cstate s-hold');
  assert.deepEqual([...e.querySelectorAll('.dim dd')].map(d => d.textContent), ['3.402 V stale', '0.00 A stale']);
});

test('status: every CFG.chargerMs from the tick, single in flight, one retry on a timeout, none without a link', async () => {
  const { window, Dash, client } = await withBroker();
  assert.equal(Dash.CFG.chargerMs, 300000);
  let t = 1_763_400_000_000;
  window.Date.now = () => t;
  Dash.CFG.chargerTimeoutMs = 5;
  log(client, 'fry', ['x']);
  const dev = Dash.devices.get('fry');
  assert.equal(nStatus(client, 'fry'), 0, 'not before the lease');
  t += 5000; Dash.tick();
  assert.equal(nStatus(client, 'fry'), 1);
  assert.equal(await Dash.requestChargerStatus(dev), false, 'single in flight');
  await until(() => !dev.chgReq, 3000, 'the request and its retry to time out');
  assert.equal(nStatus(client, 'fry'), 2, 'one retry');
  assert.equal(dev.chgReq, false);
  t += 100000; Dash.tick(); await settle(40);
  assert.equal(nStatus(client, 'fry'), 2);
  t += 200000; Dash.tick(); await until(() => !dev.chgReq, 3000, 'the request and its retry to time out');
  assert.equal(nStatus(client, 'fry'), 4, 'periodic request + its retry');
  // ERR is not retried
  Dash.CFG.chargerTimeoutMs = 1000;
  t += 300000; Dash.tick();
  log(client, 'fry', ['ERR: status']);
  await settle(5);
  assert.equal(nStatus(client, 'fry'), 5);
  assert.equal(dev.chg, null);
  // broker down: canSend false, nothing published
  client.emit('close');
  t += 300000; Dash.tick(); await settle(5);
  assert.equal(nStatus(client, 'fry'), 5);
});

test('BLE enable sequence asks for status; charging colour class; more info carries the rest', async () => {
  const dev = makeFakeBleDevice({ hostname: 'fbuck', name: 'fugu-fbuck',
    reply: (cmd) => cmd === 'status' ? TERMINATED.slice(0, -1).concat('OK: status') : null });
  const { window, Dash } = await loadDash({ bluetooth: makeFakeBluetooth([dev]), mqtt: false });
  await Dash.addBle();
  await until(() => Dash.devices.get('fbuck') && Dash.devices.get('fbuck').chg, 3000, 'status reply');
  assert.ok(dev.writes.includes('status'));
  Dash.flush();
  const bat = card(window, 'fbuck').querySelector('.view.battery');
  const r = Object.fromEntries(rows(bat.querySelector('.chg')));
  assert.equal(r.Vbat_max, '29.00 V');
  assert.equal(r.Iout_lim, '39.0 A');
  assert.equal(r['Battery current'], '1.48 A');
  assert.equal(r['Charge ceiling'], '80 %');
  assert.equal(r['Last full'], '3.2 h ago, every 7.0 d');
  assert.ok(!Object.keys(r).some(k => /holiday/i.test(k)), 'holiday state sits in its own panel');
  assert.deepEqual(plain(rows(bat.querySelector('.holiday .rows'))), [['State', 'off'], ['Quiet days', '0 / 3']]);
  assert.deepEqual([...bat.querySelectorAll('.holiday button')].map(b => b.textContent), ['auto', 'on', 'off']);
  assert.equal(r['Pack temperature'], '12..14 °C');
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(CHARGING);
  Dash.flush(); Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 1 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-charging');
  // "charging" without input power reads idle
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 0.2 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'idle');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-idle');
  assert.match(card(window, 'fbuck').querySelector('.cstate').title, /no input power/);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 3 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'charging');
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(['Charger: BLOCKED (pack cold)']);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 2 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.chg').hidden, true, 'no extra fields: line hidden');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'blocked (pack cold)');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-blocked');
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(['Charger: CV HOLD (312s, ilim 12.5A)']);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 400 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'cv hold (312s, ilim 12.5A)');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-cvhold');
  // the qualifier between the state and its parenthesis is kept; a stale pause is flagged
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(['Charger: CV HOLD paused, BMS stale (95s, ilim 40.0A)']);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 0 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'cv hold paused, BMS stale (95s, ilim 40.0A)');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-cvhold paused');
  // a log line glued after the parenthesis (interleaved MQTT log chunks) keeps the parse
  const g = Dash.parseChargerStatus(['Charger: CV HOLD paused, BMS stale (95s, ilim 40.0A)I (5) wifi: x']);
  assert.equal(g.state, 'cvhold'); assert.equal(g.sub, 'paused, BMS stale'); assert.equal(g.detail, '95s, ilim 40.0A');
  assert.equal(Dash.parseChargerStatus(['Charger: charging']).sub, undefined);
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(['Charger: CV HOLD balance (120/1800s, ilim 9.0A)']);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 300 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'cv hold balance (120/1800s, ilim 9.0A)');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-cvhold');
  // converter off while the BMS is stale near full: named, in the warning colour
  Dash.devices.get('fbuck').chg = Dash.parseChargerStatus(['Charger: TERMINATED (float), OFF (BMS stale near full)']);
  Dash.ingest(Dash.devices.get('fbuck'), { fields: { P: 0 }, ts: 0 }, 'test'); Dash.flush();
  assert.equal(card(window, 'fbuck').querySelector('.cstate').textContent, 'terminated (float), off (BMS stale near full)');
  assert.equal(card(window, 'fbuck').querySelector('.cstate').className, 'cstate s-terminated paused');
});

test('snapshot: dev.chg round trip, restored as stale until a fresh reply', async () => {
  const a = await withBroker();
  a.Dash.CFG.snapMs = 0;
  log(a.client, 'fry', ['x']);
  const dev = a.Dash.devices.get('fry');
  const p = a.Dash.requestChargerStatus(dev);
  log(a.client, 'fry', TERMINATED);
  assert.equal(await p, true);
  a.Dash.saveSnaps();
  const json = a.window.localStorage.getItem('dash-devices');
  assert.equal(JSON.parse(json).fry.chg.state, 'terminated');
  // a bogus stored state is dropped
  const bad = JSON.parse(json); bad.bad = { host: 'bad', seen: 1, chg: { state: '<b>x' } };
  const b = await loadDash({ storage: { 'dash-devices': JSON.stringify(bad) }, url: 'http://localhost/?b' });
  b.Dash.flush();
  const e = card(b.window, 'fry').querySelector('.chg');
  assert.equal(e.hidden, false);
  assert.deepEqual(plain(rows(e)), TERM_ROWS);
  assert.equal(e.classList.contains('stale'), true);
  assert.equal(card(b.window, 'fry').querySelector('.cstate').className, 'cstate s-terminated stale');
  assert.equal(b.Dash.devices.get('bad').chg, null);
  assert.equal(card(b.window, 'bad').querySelector('.chg').hidden, true);
  // fresh reply over a new broker connection clears the stale mark
  b.Dash.mqttConnect(URL);
  await settle();
  const c2 = b.window._mqttClients[0];
  const fry = b.Dash.devices.get('fry');
  const q2 = b.Dash.requestChargerStatus(fry);
  log(c2, 'fry', CHARGING);
  assert.equal(await q2, true);
  b.Dash.flush();
  assert.equal(e.classList.contains('stale'), false);
  assert.deepEqual(plain(rows(e)[0]), ['Output cap', '28.40 V']);
});

test('mode time: parsed from the status reply', async () => {
  const { Dash } = await loadDash({ mqtt: false });
  const line = 'Mode time: off=3600 sweep=36 mppt=18000 low=0 ilim=0 derate=0 cv=3600 float=10764 s';
  assert.deepEqual(plain(Dash.parseChargerStatus(['Charger: charging', line]).modes),
    { off: 3600, sweep: 36, mppt: 18000, low: 0, ilim: 0, derate: 0, cv: 3600, float: 10764 });
  assert.equal(Dash.parseChargerStatus(['Charger: charging']).modes, undefined);
});

test('mode time: drawn as a stacked bar under the charger line', async () => {
  const line = 'Mode time: off=3600 sweep=36 mppt=18000 low=0 ilim=0 derate=0 cv=3600 float=10764 s';
  const env = await withBroker();
  let t = 1_763_400_000_000;
  env.window.Date.now = () => t;
  env.client.emit('message', 'pv/tele/fry', mqttMsg([{ fields: { P: 1 }, ts: t }]));
  env.Dash.flush();
  const m = card(env.window, 'fry').querySelector('.modes');
  assert.equal(m.hidden, true, 'hidden until a reply with mode time');
  t += 5000; env.Dash.tick();
  log(env.client, 'fry', ['Charger: charging', line, 'OK: status']);
  await settle();
  env.Dash.flush();
  assert.equal(m.hidden, false);
  assert.equal(m.querySelectorAll('.bar span').length, 5, 'zero buckets get no segment');
  assert.equal(m.querySelector('.leg').textContent, 'MPPT 50 %CV 10 %float 30 %off 10 %', 'sweep < 0.5 % has no legend');
  assert.match(m.firstChild.textContent, /^today 10\.0 h$/);
});

test('status: the stale-near-full OFF qualifier and an auto Vbat_max parse (cli.cpp cmdStatus)', async () => {
  const { window } = await loadDash();
  const Dash = window.Dash;
  const off = Dash.parseChargerStatus(['Charger: charging, OFF (BMS stale near full)',
    '  Vbat_max=28.80V (auto) Vout_max=28.40V  Iout_lim=39.0A Iout_max=20.0A  n_cells=8']);
  assert.equal(off.state, 'charging'); assert.equal(off.off, 'BMS stale near full');
  assert.equal(off.vbatMax, 28.8); assert.equal(off.voutMax, 28.4); assert.equal(off.ioutLim, 39); assert.equal(off.ioutMax, 20);
  const t = Dash.parseChargerStatus(['Charger: TERMINATED (float), OFF (BMS stale near full)']);
  assert.equal(t.state, 'terminated'); assert.equal(t.detail, 'float'); assert.equal(t.off, 'BMS stale near full');
  const h = Dash.parseChargerStatus(['Charger: CV HOLD paused, BMS stale (120s, ilim 3.0A)']);
  assert.equal(h.state, 'cvhold'); assert.equal(h.sub, 'paused, BMS stale'); assert.equal(h.detail, '120s, ilim 3.0A'); assert.equal(h.off, undefined);
  assert.equal(Dash.parseChargerStatus(['  Vbat_max=29.20V (auto, no pack yet) Vout_max=29.20V  Iout_lim=10.0A Iout_max=10.0A  n_cells=8']).voutMax, 29.2);
});

test('holiday switch: hidden without holiday mode, sends the mode, applies the reply, ERR logged, refetches status', async () => {
  const { window, Dash, client } = await withBroker();
  log(client, 'fry', ['x']);
  const dev = Dash.devices.get('fry');
  Dash.flush();
  const hol = card(window, 'fry').querySelector('.battery .holiday');
  assert.equal(hol.hidden, true, 'no status yet');
  const show = (lines) => { dev.chg = Dash.parseChargerStatus(lines); log(client, 'fry', ['y']); Dash.flush(); };
  show(CHARGING);
  assert.equal(hol.hidden, true, 'holiday_charge = 0: no holiday line');
  show(TERMINATED);
  assert.equal(hol.hidden, false);
  const btn = (m) => hol.querySelector(`button[data-mode="${m}"]`);
  assert.deepEqual([...hol.querySelectorAll('button')].map(b => b.getAttribute('aria-pressed')), ['true', 'false', 'false']);
  btn('on').click();
  await settle(); Dash.flush();
  assert.equal(cmds(client, 'fry').at(-1), 'holiday on');
  assert.equal(btn('auto').disabled, true, 'disabled while in flight');
  assert.equal(await Dash.setHoliday(dev, 'off'), false, 'single in flight');
  const before = nStatus(client, 'fry');
  log(client, 'fry', ['I (5) main: holiday ON (on), ceiling 60%', 'OK: holiday on']);
  await settle(); Dash.flush();
  assert.equal(dev.chg.holiday, 'ON');
  assert.equal(dev.chg.holidayMode, 'on');
  assert.equal(btn('on').getAttribute('aria-pressed'), 'true');
  assert.equal(btn('auto').disabled, false);
  assert.equal(nStatus(client, 'fry'), before + 1, 'status refetched');
  log(client, 'fry', ['OK: status']);
  await settle();
  const p = Dash.setHoliday(dev, 'auto');
  log(client, 'fry', ['W (9) main: holiday: set charger.conf holiday_charge first', 'ERR: holiday auto']);
  assert.equal(await p, false);
  assert.equal(dev.chg.holidayMode, 'on', 'ERR leaves the mode');
  assert.ok(dev.logNew.some(e => e.cls === 'err' && /holiday_charge first/.test(e.text)));
  assert.equal(await Dash.setHoliday(dev, 'bogus'), false);
  assert.equal(cmds(client, 'fry').filter(m => m.startsWith('holiday')).length, 2);
});

test('fleet summary: solar sums live converters, battery = live Vout x freshest BMS current, age and stale marks', async () => {
  const { window, Dash } = await loadDash({ mqtt: false });
  let t = 1_763_400_000_000;
  window.Date.now = () => t;
  const f = window.document.getElementById('fleet'), sol = f.querySelector('.solar'), bat = f.querySelector('.bat');
  Dash.flush();
  assert.equal(sol.hidden, true); assert.equal(bat.hidden, true);
  const a = Dash.getDevice('a'), b = Dash.getDevice('b');
  Dash.ingest(a, { fields: { P: 412, Uo: 27.1, E_today: 3400 }, ts: t }, 'test');
  Dash.ingest(b, { fields: { P: 0.4, Uo: 26.8, E_today: 2100 }, ts: t }, 'test');
  Dash.flush();
  assert.equal(sol.textContent, '412Wsolar · 5.50 kWh today');
  assert.equal(bat.hidden, true, 'no BMS current yet');
  a.chg = Dash.parseChargerStatus(['Charger: charging',
    '  BMS vcell_high=3.380V (ok, 1s ago)  ibat=14.80A (ok, 0s ago)  ahSinceFull=0.49Ah (bms)  vout_avg=27.10V']);
  Dash.flush();
  assert.equal(bat.hidden, false);
  assert.equal(bat.textContent, '+401Wbattery · 27.1 V · +14.8 A');
  assert.equal(bat.classList.contains('stale'), false);
  t += 120000; Dash.tick();
  assert.match(bat.textContent, / · 2 min ago$/);
  b.chg = Dash.parseChargerStatus(['Charger: PARTIAL HOLD',
    '  BMS vcell_high=3.340V (stale/na, 0s ago)  ibat=-3.70A (stale/na, 0s ago)  ahSinceFull=0.49Ah (bms)  vout_avg=26.80V']);
  Dash.flush();
  assert.match(bat.textContent, /^-99\.2Wbattery · 26\.8 V · -3\.7 A stale$/, 'the newest measurement wins');
  assert.equal(bat.classList.contains('stale'), true);
});

test('fleet battery: telemetry ibat wins over an older status reply and expires; status takes over again', async () => {
  const { window, Dash } = await loadDash({ mqtt: false });
  let t = 1_763_400_000_000;
  window.Date.now = () => t;
  const bat = window.document.getElementById('fleet').querySelector('.bat');
  const a = Dash.getDevice('a');
  a.chg = Dash.parseChargerStatus(['Charger: charging',
    '  BMS vcell_high=3.380V (ok, 1s ago)  ibat=14.80A (ok, 0s ago)  ahSinceFull=0.49Ah (bms)  vout_avg=27.10V']);
  t += 200000;
  Dash.ingest(a, { fields: { P: 300, Uo: 27, ibat: -3.5 }, ts: t }, 'test');
  Dash.flush();
  assert.equal(bat.textContent, '-94.5Wbattery · 27.0 V · -3.5 A', 'fresh telemetry, no age shown');
  assert.equal(bat.classList.contains('stale'), false);
  t += 1000;
  Dash.ingest(a, { fields: { P: 300, Uo: 27 }, ts: t }, 'test');   // points without ibat keep the last value
  Dash.flush();
  assert.match(bat.textContent, /^-94\.5W/);
  t += 200000; Dash.tick();
  assert.match(bat.textContent, /^\+400Wbattery · 27\.0 V · \+14\.8 A · 7 min ago$/, 'expired: the status reply again');
});
