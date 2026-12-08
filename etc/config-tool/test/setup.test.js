// setup.html wizard against the fake firmware (_fakes.js setupFirmware) over a fake BLE NUS link.
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { loadSetup } = require('./_setup');
const { bleDevice, httpDevice, setupFirmware } = require('./_fakes');

const CONF = {
  'converter.conf': { topo: 'buck' },
  'limits.conf': { lv_max: '60', lv_i_max: '32', hv_max: '85' },
  'charger.conf': { vout_max: '29', cv_eoc: '3.57', cv_ceiling: '3.6', bat_c: '280', partial_charge: '0.8' },
  'mqtt.conf': { broker_uri: 'mqtt://old:1883', password: 'x', ibat_lim_topic: 'bms/lim', cell_voltages_max_topic: 'old/cell', enabled: '1' },
};
// a fresh install: no BMS topics, so a new broker is written at once and scanned
const FRESH = { ...CONF, 'mqtt.conf': { broker_uri: 'mqtt://old:1883', password: 'x', enabled: '1' } };
const FAST = { cmd: 300, cfg: 300, settle: 5, restart: 20, reconnect: 1000, verify: 150, poll: 20, mq: 100 };
const ANS = { n: 8, cap: 280, ibat: 30, temp: 'mqtt', tempTopic: 'bms/t1,bms/t2', bms: 'mqtt', cell: 'bms/cell_max', ibatTopic: 'bms/current', uri: 'mqtt://broker:1883' };

async function start(fwOpts = {}, conf = CONF, portal = false) {
  const fw = setupFirmware('fugu-bench', conf, { wifi: true, ...fwOpts });
  const dom = await loadSetup({ portal, beforeParse: w => { w.WIZ_T = FAST; w.WIZ_NOAUTO = 1; } });
  const w = dom.window, dev = bleDevice(w, { fw });
  await w.wizConnect('ble', { device: dev });
  return { w, fw, dev, $: id => w.document.getElementById(id) };
}
const set = (w, id, v) => { w.document.getElementById(id).value = String(v); };
const check = (w, sel) => { const e = w.document.querySelector(sel); e.checked = true; e.dispatchEvent(new w.Event('change')); };
const step = w => w.wizState.step;

const idle = async w => { while (w.wizState.busy) await new Promise(r => setTimeout(r, 5)); };

// device → battery → Wi-Fi → BMS (broker written, topics scanned) → temp → review; stops at the first refused step.
// a.cell / a.ibatTopic: typed over the picker's choice; a.auto: capacity from the BMS.
async function fill({ w }, a = ANS) {
  await w.wizNext();
  set(w, 'b-n', a.n);
  if (a.auto) check(w, '#b-ca'); else set(w, 'b-c', a.cap);
  set(w, 'b-i', a.ibat);
  await w.wizNext(); if (step(w) !== 3) return;
  await idle(w); // the network scan
  set(w, 'n-ssid', a.ssid || '');
  await w.wizNext(); if (step(w) !== 4) return;
  check(w, `input[name=bms][value=${a.bms}]`);
  await idle(w);
  if (a.uri !== undefined) set(w, 'm-uri', a.uri);
  if (a.bms === 'mqtt') await w.mqttGo();
  if (a.cell !== undefined) set(w, 'm-cell', a.cell);
  if (a.ibatTopic !== undefined) set(w, 'm-ibat', a.ibatTopic);
  if (a.packMax !== undefined) set(w, 'm-pm', a.packMax);
  await w.wizNext(); if (step(w) !== 5) return;
  if (a.temp) check(w, `input[name=temp][value=${a.temp}]`);
  if (a.temp === 'mqtt' && a.tempTopic) set(w, 't-topic', a.tempTopic);
  await w.wizNext();
}

test('the device step shows a progress spinner until the controller is read', async () => {
  const fw = setupFirmware('fugu-bench', CONF, {});
  const dom = await loadSetup({ beforeParse: w => { w.WIZ_T = FAST; } });
  const w = dom.window, b = w.document.getElementById('d-busy');
  const p = w.wizConnect('ble', { device: bleDevice(w, { fw }) });
  let seen = false;
  while (w.wizState.busy && !seen) { seen = w.wizState.step === 1 && !b.hidden && b.textContent.length > 0; await new Promise(r => setTimeout(r, 1)); }
  await p;
  assert.ok(seen, 'spinner shown while reading');
  assert.ok(b.hidden, 'spinner hidden once read');
  assert.match(w.document.getElementById('dev-info').textContent, /fugu-bench/);
});

test('finished steps in the step bar go back to their panel, later ones do not', async () => {
  const t = await start();
  await t.w.wizNext();
  set(t.w, 'b-n', 8); set(t.w, 'b-c', 280); set(t.w, 'b-i', 30);
  await t.w.wizNext(); await idle(t.w); await t.w.wizNext();
  assert.equal(step(t.w), 4);
  const li = i => t.w.document.querySelectorAll('#steps li')[i];
  assert.equal(li(5).dataset.i, undefined);
  li(5).click(); assert.equal(step(t.w), 4);
  li(2).querySelector('.t').click();
  assert.equal(step(t.w), 2);
  assert.equal(t.$('b-c').value, '280');
  assert.equal(t.w.document.querySelector('section[data-step=battery]').hidden, false);
});

test('chemistry drop-down offers LFP only and drives the preset', async () => {
  const t = await start();
  const opts = [...t.$('b-chem').options].map(o => o.value);
  assert.deepEqual(opts, ['lfp']);
  assert.match(t.$('b-preset').textContent, /cv_eoc=3\.57/);
  assert.equal(t.w.document.querySelector('.chem').textContent, 'LFP');
});

test('cell count is pre-filled from the pack voltage', async () => {
  const t = await start();
  await t.w.wizNext();
  assert.equal(t.$('b-n').value, '8');
  assert.equal(t.$('b-v').textContent, '26.40 V measured, estimated 8 cells.');
  const c = t.w.eval('CHEMS.lfp'), est = v => JSON.parse(JSON.stringify(t.w.eval('estCells')(v, c)));
  assert.deepEqual(est(13.3), {n:4, alt:[]});
  assert.deepEqual(est(26.4), {n:8, alt:[]});
  assert.deepEqual(est(53.55), {n:16, alt:[15, 17]});
  assert.equal(est(40).n, 12);
  assert.equal(est(1), null);
  set(t.w, 'b-c', 40); t.w.eval('bHints()');
  assert.equal(t.$('b-i').value, '20', '0.5 C of 40 Ah');
  set(t.w, 'b-c', 280); t.w.eval('bHints()');
  assert.equal(t.$('b-i').value, '32', 'capped at lv_i_max');
  set(t.w, 'b-i', 25); set(t.w, 'b-c', 100); t.w.eval('bHints()');
  assert.equal(t.$('b-i').value, '25', 'a typed current is kept');
  set(t.w, 'b-n', 9); t.w.eval('prefillCells()');
  assert.equal(t.$('b-n').value, '9', 'a typed value is kept');
});

test('happy path: stages every key, commits, restarts, reconnects and verifies', async () => {
  const t = await start();
  assert.equal(t.$('next').disabled, false);
  await fill(t);
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const rows = t.$('r-tab').textContent;
  assert.match(rows, /vout_max/); assert.match(rows, /reset to default/); assert.match(rows, /partial_charge.*keep/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const s = t.fw.sent, commit = s.indexOf('conf-commit');
  assert.ok(commit > 0);
  assert.ok(s.slice(0, commit).filter(c => /^conf-stage/.test(c)).length >= 10);
  assert.ok(!s.slice(commit).some(c => /^conf-stage/.test(c)));
  assert.ok(s.indexOf('restart') > commit);
  assert.equal(s[s.length - 1], 'status');
  assert.ok(t.dev.connects >= 2, 'reconnected after the restart');
  const c = t.fw.live['charger.conf'], m = t.fw.live['mqtt.conf'];
  assert.equal(c.vout_max, '28.56'); assert.equal(c.cv_eoc, '3.57'); assert.equal(c.cv_float, '3.37');
  assert.equal(c.tail_c_rate, '0.05'); assert.equal(c.recharge_dod, '0.2'); assert.equal(c.iout_max, '30'); assert.equal(c.ibat_max, undefined);
  assert.equal(c.bat_temp_min, '0'); assert.equal(c.bat_temp_max, '55');
  assert.equal(c.cv_ceiling, undefined); assert.equal(c.partial_charge, '0.8');
  assert.equal(m.ibat_lim_topic, undefined); assert.equal(m.password, 'x');
  assert.equal(m.cell_voltages_max_topic, 'bms/cell_max'); assert.equal(m.bat_temp_topic, 'bms/t1,bms/t2');
  assert.equal(m.broker_uri, 'mqtt://broker:1883');
});

test('an ERR mid-stage sends conf-abort, never conf-commit, and names the key', async () => {
  const t = await start({ errOn: /charger\.conf bat_c / });
  await fill(t); await t.w.wizNext();
  const bad = t.fw.sent.findIndex(c => /^conf-stage charger\.conf bat_c /.test(c));
  assert.ok(bad > 0);
  assert.equal(t.fw.sent[bad + 1], 'conf-abort');
  assert.ok(!t.fw.sent.slice(bad + 1).some(c => /^conf-stage/.test(c)), 'nothing staged after the ERR');
  assert.ok(!t.fw.sent.includes('conf-commit'));
  assert.ok(!t.fw.sent.includes('restart'));
  assert.equal(t.fw.live['charger.conf'].vout_max, '29');
  assert.match(t.$('msg').textContent, /charger\.conf bat_c.*Nothing was applied/s);
  assert.deepEqual(t.fw.stage, {});
});

test('a rejected conf-commit shows the reason, aborts and does not restart', async () => {
  const t = await start({ commitErr: 'charger.conf: cv_float must be <= cv_eoc' });
  await fill(t); await t.w.wizNext();
  assert.ok(t.fw.sent.includes('conf-commit'));
  assert.ok(t.fw.sent.lastIndexOf('conf-abort') > t.fw.sent.indexOf('conf-commit'));
  assert.ok(!t.fw.sent.includes('restart'));
  assert.match(t.$('msg').textContent, /cv_float must be <= cv_eoc.*Nothing was applied/s);
  assert.equal(t.fw.live['charger.conf'].vout_max, '29');
});

test('N × cv_eoc above lv_max is refused at the battery step', async () => {
  const conf = { ...CONF, 'limits.conf': { lv_max: '24', lv_i_max: '32' } };
  const t = await start({}, conf);
  await fill(t);
  assert.equal(step(t.w), 2);
  assert.match(t.$('msg').textContent, /28\.56 V, above .*lv_max = 24 V/);
  assert.ok(!t.fw.sent.some(c => /^conf-/.test(c)));
});

test('a measured voltage that does not fit N cells is refused', async () => {
  const t = await start();
  await fill(t, { ...ANS, n: 16 });
  assert.equal(step(t.w), 2);
  assert.match(t.$('msg').textContent, /26\.40 V does not fit 16 LFP cells/);
});

test('charge current above lv_i_max is refused', async () => {
  const t = await start();
  await fill(t, { ...ANS, ibat: 33 });
  assert.equal(step(t.w), 2);
  assert.match(t.$('msg').textContent, /at most 32 A/);
});

test('a boost converter is refused at the device step', async () => {
  const t = await start({}, { ...CONF, 'converter.conf': { topo: 'boost' } });
  assert.equal(step(t.w), 1);
  assert.equal(t.$('next').disabled, true);
  assert.match(t.$('msg').textContent, /boost.*buck converter only/);
});

test('with a BMS, a cell age of "never" after the restart fails the check', async () => {
  const t = await start({ cellAge: 'never' });
  await fill(t); await t.w.wizNext();
  assert.ok(t.fw.sent.includes('restart'));
  assert.match(t.w.wizState.result, /no cell voltage from the BMS/);
  assert.match(t.$('msg').textContent, /check failed/);
});

test('without a BMS the BMS topics are removed and cell age is not required', async () => {
  const t = await start({ cellAge: 'never' });
  await fill(t, { ...ANS, temp: 'bms', bms: 'none', uri: '' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const m = t.fw.live['mqtt.conf'];
  assert.equal(m.cell_voltages_max_topic, undefined); assert.equal(m.ibat_lim_topic, undefined);
  assert.equal(m.broker_uri, 'mqtt://old:1883');
  assert.equal(t.fw.live['charger.conf'].bat_temp_min, undefined);
});

test('setup FAILED in status after the restart fails the check', async () => {
  const t = await start({ setupFailed: 'charger.conf: bad' });
  await fill(t); await t.w.wizNext();
  assert.match(t.w.wizState.result, /setup FAILED: charger\.conf: bad/);
});

test('stage files left by an earlier run are dropped before staging', async () => {
  const t = await start();
  t.fw.handler('conf-stage limits.conf lv_max 99', () => {});
  await fill(t); await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['limits.conf'].lv_max, '60');
});

test('a broker URI with credentials reads back masked and still passes', async () => {
  const t = await start();
  await fill(t, { ...ANS, uri: 'mqtt://u:p@broker:1883' });
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['mqtt.conf'].broker_uri, 'mqtt://u:p@broker:1883');
});

test('a refused restart is reported, not verified against the old boot', async () => {
  const t = await start({ noRestart: true });
  await fill(t); await t.w.wizNext();
  assert.match(t.w.wizState.result, /did not restart/);
});

test('a topic with "#" or double spaces is refused before anything is sent', async () => {
  const t = await start();
  await fill(t, { ...ANS, cell: 'bms/#' });
  assert.equal(step(t.w), 4);
  assert.match(t.$('msg').textContent, /cannot be set here/);
  assert.ok(!t.fw.sent.some(c => /^conf-/.test(c)));
});

test('parseStatus reads the firmware status lines', async () => {
  const { w } = await start();
  const s = w.parseStatus([
    'Charger: charging',
    '  Vbat_max=28.56V Vout_max=28.56V  Ibat_lim=30.0A Iout_max=30.0A  n_cells=8',
    '  BMS vcell_high=3.312V (ok, 12s ago)  ibat=1.23A (warmup 3/8, 2s ago)  ahSinceFull=0.00Ah (ibat)  vout_avg=26.71V',
  ]);
  assert.equal(s.nCells, 8); assert.equal(s.vbatMax, 28.56); assert.equal(s.cellAge, 12);
  assert.equal(s.ibat, 'warmup 3/8'); assert.equal(s.vout, 26.71); assert.equal(s.setupFailed, null);
  assert.equal(w.parseStatus(['  BMS vcell_high=0.000V (stale/na, never)  ibat=0.00A (stale/na, never)']).cellAge, 'never');
});

test('vout_max floors to N in float32 for N = 1..24 and cv_eoc 3.57, 3.65, 3.5, 3.6', async () => {
  const { w } = await start();
  const f = Math.fround;
  for (const eoc of [3.57, 3.65, 3.5, 3.6]) for (let n = 1; n <= 24; n++) {
    const s = w.voutMaxFor(n, eoc), v = +s;
    assert.ok(s, `${n}×${eoc}`);
    assert.equal(Math.floor(f(f(v) / f(eoc))), n, `${n}×${eoc} = ${s}`);
    assert.ok(v >= n * eoc - 1e-9 && v <= n * eoc + 0.005 + 1e-9, `${n}×${eoc} = ${s}`);
    assert.ok(/^\d+(\.\d{1,3})?$/.test(s), s);
  }
  assert.equal(w.voutMaxFor(3, 3.65), '10.951');   // 10.95 floors to 2 in float32
});

test('gen_presets skips wifi.conf and mqtt.conf', async () => {
  const fs = require('node:fs'), os = require('node:os'), path = require('node:path'), { pathToFileURL } = require('node:url');
  const { findPresets } = await import(pathToFileURL(path.resolve(__dirname, '..', 'gen_presets.mjs')).href);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'presets-'));
  try {
    fs.mkdirSync(path.join(dir, 'board', 'conf'), { recursive: true });
    for (const f of ['charger.conf', 'wifi.conf', 'mqtt.conf']) fs.writeFileSync(path.join(dir, 'board', 'conf', f), 'k=v\n');
    assert.deepEqual(findPresets(dir).map(p => p.files), [['charger.conf']]);
  } finally { fs.rmSync(dir, { recursive: true, force: true }); }
});

test('step order: Wi-Fi and BMS come before the temperature step', async () => {
  const t = await start();
  assert.deepEqual([...t.w.eval('STEPS')], ['connect', 'device', 'battery', 'net', 'bms', 'temp', 'review', 'apply']);
  assert.deepEqual([...t.$('steps').querySelectorAll('.t')].map(e => e.textContent), ['Connect', 'Device', 'Battery', 'Wi-Fi', 'BMS', 'Temp.', 'Review', 'Apply']);
  await fill(t, { ...ANS, temp: '' });
  assert.equal(step(t.w), 5);
  assert.ok(!t.$('h-temp').closest('section').hidden);
});

test('Wi-Fi is added at the Wi-Fi step, before anything is staged', async () => {
  const t = await start({ wifi: false, mq: true });
  await fill(t, { ...ANS, ssid: 'van' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const s = t.fw.sent, wa = s.findIndex(c => /^wifi add van:/.test(c));
  assert.ok(wa > 0 && !s.slice(0, wa).some(c => /^conf-/.test(c)));
  assert.match(t.$('n-st').textContent, /Connected, IP 192\.168\.1\.50/);
  assert.match(t.$('r-tab').textContent, /Already written.*Wi-Fi network van/s);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.sent.filter(c => /^wifi(-| )add/.test(c)).length, 1, 'not added again at apply');
});

test('the broker is written before the scan and not staged again', async () => {
  const t = await start({}, FRESH);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const s = t.fw.sent, i = c => s.indexOf(c);
  assert.ok(i('set-config mqtt.conf broker_uri mqtt://broker:1883') > 0);
  assert.ok(i('set-config mqtt.conf broker_uri mqtt://broker:1883') < i('svc rs mqtt'));
  assert.ok(i('svc rs mqtt') < i('mqtt scan 12'));
  assert.ok(!s.some(c => /^set-config mqtt\.conf password/.test(c)), 'an empty password keeps the stored one');
  assert.ok(!t.w.wizState.plan.ops.some(o => /^(broker_uri|username|password)$/.test(o.key)));
  assert.match(t.$('r-tab').textContent, /MQTT broker mqtt:\/\/broker:1883/);
  assert.match(t.$('r-tab').textContent, /broker_uri.*already written/s);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['mqtt.conf'].broker_uri, 'mqtt://broker:1883');
  assert.equal(t.fw.live['mqtt.conf'].cell_voltages_max_topic, 'bat_caravan/cell_voltages/max');
  assert.equal(t.fw.live['mqtt.conf'].ibat_topic, 'bat_caravan/soc/current');
  assert.ok(!t.fw.sent.some(c => /^conf-stage mqtt\.conf (broker_uri|password)/.test(c)));
});

test('a broker that is already connected is scanned without writing it again', async () => {
  const conf = { ...CONF, 'mqtt.conf': { ...CONF['mqtt.conf'], broker_uri: 'mqtt://broker:1883' } };
  const t = await start({ mq: true }, conf);
  assert.equal(t.$('m-uri').value, 'mqtt://broker:1883', 'pre-filled from mqtt.conf');
  await fill(t, { ...ANS, uri: undefined, cell: undefined, ibatTopic: undefined });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.ok(!t.fw.sent.some(c => /^(set-config|svc )/.test(c)));
  assert.ok(t.fw.sent.includes('mqtt scan 12'));
});

test('the picker pre-selects the best topic per role and shows its value', async () => {
  const t = await start({}, FRESH);
  await fill(t, { ...ANS, bms: 'mqtt', cell: undefined, ibatTopic: undefined, temp: '' });
  const sel = r => t.$(`m-${r}-s`);
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  t.$('back').click();
  assert.equal(step(t.w), 4);
  assert.equal(sel('cell').hidden, false);
  assert.equal(sel('cell').value, 'bat_caravan/cell_voltages/max');
  assert.equal(sel('cell').selectedOptions[0].textContent, 'cell_voltages/max = 3.312', 'device prefix shown once, in the device list');
  assert.equal(t.$('m-cell').hidden, true);
  assert.equal(sel('ibat').value, 'bat_caravan/soc/current');
  assert.equal(sel('chg').value, 'bat_caravan/mosfet_status/capacity_ah');
  assert.equal(sel('vbat').value, 'bat_caravan/soc/total_voltage');
  assert.equal(t.$('m-cap-w').hidden, true, 'capacity topic only without an Ah value');
  const cells = [...sel('cell').options].map(o => o.value);
  assert.ok(!cells.includes('bat_caravan/cell_voltages/min') && !cells.includes('bat_caravan/cell_voltages/delta'));
  sel('cell').value = '*'; sel('cell').dispatchEvent(new t.w.Event('change', { bubbles: true }));
  assert.equal(t.$('m-cell').hidden, false, 'manual entry');
  set(t.w, 'm-cell', 'x/cell');
  await t.w.wizNext();
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  assert.equal(t.w.wizState.a.tp.cell, 'x/cell');
  assert.equal(t.w.wizState.a.tp.vbat, 'bat_caravan/soc/total_voltage');
});

test('several BMS devices: the user picks the device first', async () => {
  const t = await start({}, FRESH);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(t.$('m-devw').hidden, false);
  assert.deepEqual([...t.$('m-dev').options].map(o => o.value), ['bat_caravan', 'bat_house']);
  t.$('m-dev').value = 'bat_house'; t.$('m-dev').dispatchEvent(new t.w.Event('change'));
  assert.equal(t.$('m-cell-s').value, 'bat_house/cell_voltages/max');
  assert.equal(t.$('m-ibat-s').value, 'bat_house/soc/current');
  assert.ok(![...t.$('m-cell-s').options].some(o => /bat_caravan/.test(o.value)));
  assert.equal(t.$('m-vbat-w').hidden, true, 'no pack voltage topic on this device');
  const one = await start({ topics: { 'b/cell_voltages/max': '3.3', 'b/soc/current': '1' } }, FRESH);
  await fill(one, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(one.$('m-devw').hidden, true);
  assert.equal(one.$('m-cell-s').value, 'b/cell_voltages/max');
});

test('the temperature step offers the scanned temperature topics of the chosen device', async () => {
  const t = await start({}, FRESH);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  check(t.w, 'input[name=temp][value=mqtt]');
  const boxes = [...t.$('t-pick').querySelectorAll('input')];
  assert.deepEqual(boxes.map(b => b.value), ['bat_caravan/temperatures/1', 'bat_caravan/temperatures/2']);
  assert.ok(boxes.every(b => b.checked));
  assert.match(t.$('t-pick').textContent, /18\.5 °C now/);
  assert.equal(t.$('t-topic').value, 'bat_caravan/temperatures/1,bat_caravan/temperatures/2');
  boxes[1].checked = false; boxes[1].dispatchEvent(new t.w.Event('change', { bubbles: true }));
  assert.equal(t.$('t-topic').value, 'bat_caravan/temperatures/1');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['mqtt.conf'].bat_temp_topic, 'bat_caravan/temperatures/1');
});

test('capacity "I don\'t know": bat_c=auto and the capacity topic are staged', async () => {
  const t = await start({}, FRESH);
  await t.w.wizNext();
  assert.equal(t.$('b-ca-w').hidden, false);
  check(t.w, '#b-ca'); t.w.eval('bHints()');
  assert.equal(t.$('b-c').disabled, true);
  assert.equal(t.$('b-i').value, '', 'no capacity known yet: no 0.5 C default');
  assert.match(t.$('b-plate').textContent, /Capacity from BMS/);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(t.$('m-cap-w').hidden, false);
  assert.equal(t.$('m-cap-s').value, 'bat_caravan/soc/aged_capacity');
  assert.equal(t.$('m-cap-s').options[1].value, 'bat_caravan/soc/capacity');
  check(t.w, 'input[name=temp][value=bms]');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.match(t.$('r-plate').textContent, /Capacity from BMS271\.4Ah/);
  assert.match(t.$('r-tab').textContent, /bat_c.*auto.*from BMS, 271\.4 Ah now/s);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('conf-stage charger.conf bat_c auto'));
  assert.ok(t.fw.sent.includes('conf-stage mqtt.conf bat_capacity_topic bat_caravan/soc/aged_capacity'));
  assert.equal(t.fw.live['charger.conf'].bat_c, 'auto');
  assert.match(t.$('log').textContent, /battery capacity 271\.4Ah \(bms\)/);
});

test('no pack temperature topic on the broker: the temperature step says so, a MOSFET temperature is not offered', async () => {
  const t = await start({ topics: { 'b/cell_voltages/max': '3.3', 'b/soc/current': '1', 'b/mosfet_status/temperature': '22' } }, FRESH);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-pick').querySelectorAll('input').length, 0);
  assert.match(t.$('t-pick').textContent, /No pack temperature topic found.*MOSFET temperature is not the pack temperature/);
  assert.equal(t.$('t-topic').value, '');
});

test('capacity "I don\'t know" needs a capacity topic; a scanned capacity gives the 0.5 C default', async () => {
  const t = await start({ topics: { 'b/cell_voltages/max': '3.3' } }, FRESH);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(step(t.w), 4);
  assert.equal(t.$('m-cap-s').value, '', 'Choose a topic');
  assert.match(t.$('msg').textContent, /cannot end by tail current.*capacity topic/);
  const t2 = await start({ cellAge: 3 });
  await fill(t2, { ...ANS, auto: true, bms: 'none', temp: '' });
  assert.equal(step(t2.w), 4);
  assert.match(t2.$('msg').textContent, /enter the capacity in Ah/);
  const conf = { ...CONF, 'mqtt.conf': { broker_uri: 'mqtt://broker:1883' }, 'limits.conf': { lv_max: '60', lv_i_max: '200' } };
  const t3 = await start({ mq: true }, conf);
  await t3.w.wizNext(); check(t3.w, '#b-ca'); t3.w.eval('bHints()');
  assert.equal(t3.$('b-i').value, '135', '0.5 C of the scanned 271.4 Ah');
});

test('a rejected bat_c=auto names the capacity in the commit failure', async () => {
  const t = await start({ commitErr: "charger.conf: bat_c: not a number 'auto'" }, FRESH);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: 'bms' });
  await t.w.wizNext();
  assert.match(t.$('msg').textContent, /not a number 'auto'.*enter it in Ah.*Nothing was applied/s);
  assert.ok(!t.fw.sent.includes('restart'));
});

test('portal bundle: minified, older-firmware paths dropped, the happy path still completes', async () => {
  const { bundlePortal } = await import('../bundle-portal.mjs');
  const html = await bundlePortal();
  assert.doesNotMatch(html, /cannot list the broker's topics|may not take the capacity|"wifi-add"|__WIZ_VERSION__/);
  const t = await start({}, CONF, ['mqttGo']);
  assert.equal(t.w.wizState.dev.iout, true);
  await fill(t);
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const c = t.fw.live['charger.conf'];
  assert.equal(c.vout_max, '28.56'); assert.equal(c.iout_max, '30'); assert.equal(c.ibat_max, undefined);
  assert.equal(t.fw.live['mqtt.conf'].cell_voltages_max_topic, 'bms/cell_max');
});

test('portal over HTTP: connects on load, survives a dropped log stream, reconnects after the restart', async () => {
  const fw = setupFirmware('fugu-bench', CONF, { wifi: true });
  let dev;
  const dom = await loadSetup({ portal: ['mqttGo'], beforeParse: w => { w.WIZ_T = { ...FAST, retry: 10 }; dev = httpDevice(w, { fw }); } });
  const w = dom.window;
  for (let i = 0; i < 400 && !w.wizState.dev; i++) await new Promise(r => setTimeout(r, 5));
  assert.ok(w.wizState.dev, w.document.getElementById('msg').textContent);
  assert.equal(w.wizState.conn.kind, 'http');
  assert.match(w.document.getElementById('chip').textContent, /Wi-Fi/);
  assert.equal(w.document.getElementById('c-usb'), null);
  const t = { w, fw, $: id => w.document.getElementById(id) };
  dev.drop(); // the stream reopens at its offset: no reply is lost
  await fill(t);
  assert.equal(step(w), 6, t.$('msg').textContent);
  await w.wizNext();
  assert.equal(w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(fw.live['charger.conf'].vout_max, '28.56');
  assert.ok(dev.logs.some(o => o > 0), 'a stream resumed at an offset: ' + dev.logs);
  assert.ok(dev.logs.filter(o => o === null).length >= 2, 'a new stream after the restart');
});

test('old firmware without mqtt scan: manual topics, broker staged, no capacity from the BMS', async () => {
  const t = await start({ old: true });
  assert.equal(t.w.wizState.dev.scan, false);
  await t.w.wizNext();
  assert.equal(t.$('b-ca-w').hidden, true);
  await fill(t, { ...ANS, temp: '' });
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  assert.equal(t.$('m-go').hidden, true);
  assert.match(t.$('m-st').textContent, /cannot list the broker's topics/);
  assert.equal(t.$('m-cell-s').hidden, true);
  assert.equal(t.$('m-cell').hidden, false);
  assert.ok(!t.fw.sent.some(c => /^(set-config|svc )/.test(c)));
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-pick').children.length, 0);
  set(t.w, 't-topic', 'bms/t1');
  await t.w.wizNext(); await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('conf-stage mqtt.conf broker_uri mqtt://broker:1883'));
  assert.equal(t.fw.live['mqtt.conf'].cell_voltages_max_topic, 'bms/cell_max');
  assert.equal(t.fw.live['charger.conf'].ibat_max, '30', 'old firmware reads ibat_max only');
  assert.equal(t.fw.live['charger.conf'].iout_max, undefined);
});

test('new firmware: iout_max replaces an existing ibat_max (both set fails setup), iout_lim_topic is retired', async () => {
  const conf = { ...CONF, 'charger.conf': { ...CONF['charger.conf'], ibat_max: '40' },
    'mqtt.conf': { ...CONF['mqtt.conf'], iout_lim_topic: 'bms/lim2' } };
  const t = await start({}, conf);
  await fill(t);
  assert.match(t.$('r-tab').textContent, /ibat_max.*reset to default/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const c = t.fw.live['charger.conf'], m = t.fw.live['mqtt.conf'];
  assert.equal(c.iout_max, '30'); assert.equal(c.ibat_max, undefined);
  assert.equal(m.iout_lim_topic, undefined); assert.equal(m.ibat_lim_topic, undefined);
});

test('old firmware: a broker URI with credentials is staged, reads back masked and still passes', async () => {
  const t = await start({ old: true });
  await fill(t, { ...ANS, uri: 'mqtt://u:p@broker:1883' });
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['mqtt.conf'].broker_uri, 'mqtt://u:p@broker:1883');
});

test('an unreachable broker stops at the BMS step', async () => {
  const t = await start({ brokerOk: /nothing/ }, FRESH);
  await fill(t, ANS);
  assert.equal(step(t.w), 4);
  assert.match(t.$('msg').textContent, /No connection to the MQTT broker/);
  assert.ok(!t.fw.sent.some(c => /^conf-/.test(c)));
});

test('max battery charge current of all chargers: staged as ibat_pack_max, shown in the review', async () => {
  const t = await start();
  await fill(t, { ...ANS, packMax: 60 });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.equal(t.$('m-pm-w').hidden, false);
  assert.match(t.$('r-plate').textContent, /Max battery charge current, all chargers\s*60 A/);
  assert.match(t.$('r-tab').textContent, /ibat_pack_max.*set.*60/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['charger.conf'].ibat_pack_max, '60');
});

test('max battery charge current: pre-filled, emptied deletes the key; needs the current topic; > 0', async () => {
  const conf = { ...CONF, 'charger.conf': { ...CONF['charger.conf'], ibat_pack_max: '50' } };
  const t = await start({}, conf);
  assert.equal(t.$('m-pm').value, '50');
  await fill(t, { ...ANS, packMax: '' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.doesNotMatch(t.$('r-plate').textContent, /all chargers/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['charger.conf'].ibat_pack_max, undefined);

  const u = await start();
  await fill(u, { ...ANS, packMax: 40, ibatTopic: '' });
  assert.equal(step(u.w), 4);
  assert.match(u.$('msg').textContent, /needs the battery current topic/);
  set(u.w, 'm-pm', '0.5');
  set(u.w, 'm-ibat', 'bms/current');
  await u.w.wizNext();
  assert.equal(step(u.w), 4);
  assert.match(u.$('msg').textContent, /at least 1 A/);
});

test('old firmware: no total charge current field, ibat_pack_max left alone', async () => {
  const t = await start({ old: true });
  await fill(t, { ...ANS, temp: 'bms' });
  assert.equal(t.$('m-pm-w').hidden, true);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.ok(!t.fw.sent.some(c => /ibat_pack_max/.test(c)));
});

// ---------- Wi-Fi step: network list ----------
async function toWifi(fwOpts = {}) {
  const t = await start({ wifi: false, ...fwOpts });
  await t.w.wizNext();
  set(t.w, 'b-n', 8); set(t.w, 'b-c', 280); set(t.w, 'b-i', 30);
  await t.w.wizNext();
  assert.equal(step(t.w), 3, t.$('msg').textContent);
  return t;
}
const rows = t => [...t.w.document.querySelectorAll('#n-nets .net')];
const pickNet = (t, ssid) => {
  const r = rows(t).find(e => e.querySelector('.s').textContent === ssid).querySelector('input');
  r.checked = true; r.dispatchEvent(new t.w.Event('change', { bubbles: true }));
};

test('Wi-Fi step: a spinner while scanning, then the networks strongest first with lock and signal', async () => {
  const t = await toWifi({ wscan: 'slow' });
  assert.ok(t.w.wizState.busy && !t.$('n-busy').hidden, 'spinner while the scan runs');
  assert.match(t.$('n-busy').textContent, /Looking for networks/);
  assert.ok(t.$('next').disabled);
  await idle(t.w);
  assert.ok(t.$('n-busy').hidden);
  assert.ok(t.fw.sent.includes('wifi scan'));
  assert.deepEqual(rows(t).map(e => e.querySelector('.s').textContent), ['van', 'Camping Platz 3', 'Free WiFi', 'a-network-name-of-32-characters!']);
  assert.deepEqual(rows(t).map(e => !!e.querySelector('.lock')), [true, true, false, true], 'lock on secured networks only');
  assert.deepEqual(rows(t).map(e => e.querySelector('.bars').dataset.n), ['4', '3', '2', '1']);
  assert.match(rows(t)[2].textContent, /open, signal fair/);
  assert.ok(!t.$('n-scan').hidden && t.$('n-sst').hidden && t.$('n-cur').hidden);
  assert.ok(!t.$('n-ssid').hidden, 'the name field stays for hidden networks');
});

test('Wi-Fi step: picking a network fills the name and focuses the password; Next adds it with wifi add', async () => {
  const t = await toWifi();
  await idle(t.w);
  pickNet(t, 'Camping Platz 3');
  assert.equal(t.$('n-ssid').value, 'Camping Platz 3');
  assert.equal(t.w.document.activeElement.id, 'n-psk');
  assert.equal(t.$('n-psk').disabled, false);
  set(t.w, 'n-psk', 'pw 1');
  await t.w.wizNext();
  assert.equal(step(t.w), 4, t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('wifi add Camping Platz 3:pw 1'));
  assert.ok(!t.fw.sent.some(c => /^wifi-add/.test(c)));
});

test('Wi-Fi step: an open network needs no password', async () => {
  const t = await toWifi();
  await idle(t.w);
  set(t.w, 'n-psk', 'stale');
  pickNet(t, 'Free WiFi');
  assert.equal(t.$('n-psk').disabled, true);
  assert.equal(t.$('n-psk').value, '');
  assert.equal(t.w.document.activeElement.id, 'n-go');
  await t.w.wizNext();
  assert.equal(step(t.w), 4, t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('wifi add Free WiFi:'));
  t.$('back').click();
  set(t.w, 'n-ssid', 'van'); t.$('n-ssid').dispatchEvent(new t.w.Event('input'));
  assert.equal(t.$('n-psk').disabled, false, 'typing another name asks for its password again');
  assert.deepEqual(rows(t).map(e => e.querySelector('input').checked), [true, false, false, false]);
});

for (const ws of ['old', 'unknown'])
  test(`Wi-Fi step: firmware without wifi scan (${ws}) keeps the plain form and uses wifi-add`, async () => {
    const t = await toWifi({ wscan: ws });
    await idle(t.w);
    assert.ok(t.fw.sent.includes('wifi scan'));
    assert.ok(t.$('n-list').hidden && t.$('n-sst').hidden && t.$('n-scan').hidden && t.$('n-cur').hidden);
    assert.equal(t.$('msg').textContent, '');
    set(t.w, 'n-ssid', 'van'); set(t.w, 'n-psk', 'pw');
    await t.w.wizNext();
    assert.equal(step(t.w), 4, t.$('msg').textContent);
    assert.ok(t.fw.sent.includes('wifi-add van:pw'));
    t.$('back').click(); await idle(t.w);
    assert.equal(t.fw.sent.filter(c => c === 'wifi scan').length, 1, 'not asked again');
  });

test('Wi-Fi step: a failed scan shows a short hint and keeps the form usable', async () => {
  const t = await toWifi({ wscan: 'fail' });
  await idle(t.w);
  assert.ok(t.$('n-list').hidden);
  assert.ok(!t.$('n-sst').hidden);
  assert.equal(t.$('n-sst').textContent, 'No network list (scan failed). Type the name below.');
  assert.ok(!t.$('n-scan').hidden && !t.$('n-scan').disabled, 'Scan again offered');
  t.$('n-scan').click(); await idle(t.w);
  assert.equal(t.fw.sent.filter(c => c === 'wifi scan').length, 2);
  set(t.w, 'n-ssid', 'hidden-net'); set(t.w, 'n-psk', 'pw');
  await t.w.wizNext();
  assert.equal(step(t.w), 4, t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('wifi add hidden-net:pw'));
});

test('Wi-Fi step: a connected controller shows its network, and Next keeps it without wifi add', async () => {
  const t = await toWifi({ wifi: true });
  await idle(t.w);
  assert.ok(!t.$('n-cur').hidden);
  assert.equal(t.$('n-cur').textContent, 'Connected to van (signal good, 192.168.1.50).');
  assert.equal(t.$('n-ssid').value, 'van');
  assert.match(rows(t)[0].textContent, /Connected/);
  assert.ok(rows(t)[0].querySelector('input').checked);
  assert.equal(t.$('n-psk').disabled, true);
  await t.w.wizNext();
  assert.equal(step(t.w), 4, t.$('msg').textContent);
  assert.ok(!t.fw.sent.some(c => /^wifi(-| )add/.test(c)));
});

test('Wi-Fi step: older firmware that is connected shows its address from ip', async () => {
  const t = await toWifi({ wifi: true, wscan: 'old' });
  await idle(t.w);
  assert.equal(t.$('n-cur').textContent, 'Connected (192.168.1.50).');
  assert.equal(t.$('n-ssid').value, '');
  await t.w.wizNext();
  assert.equal(step(t.w), 4, t.$('msg').textContent);
  assert.ok(!t.fw.sent.some(c => /^wifi(-| )add/.test(c)));
});

// ---------- BMS topic roles, firmware features, broker, plan, verify ----------
const BAD = {
  'b/cell_voltages/max_index': '3', 'b/cell_voltages/min': '3.290', 'b/cell_voltages/delta': '0.010', 'b/cell_voltages/average': '3.300',
  'b/cell_voltages/1': '3.301', 'b/soc/cycle_capacity': '3500', 'b/energy/capacity': '3584', 'b/soc/capacity': '280Ah',
  'b/soc/balance_current': '0.1', 'b/mosfet_status/temperature': '31', 'b/temperatures/1': '18.5', 'b/max_cell_v': '3.31',
  'b/soc/total_charge_net': '900',
};
const opts = (t, r) => [...t.$(`m-${r}-s`).options].map(o => o.value);

test('the picker pre-selects only known batmon-ha topics, never index, statistics, throughput or energy', async () => {
  const t = await start({ topics: BAD }, FRESH);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(step(t.w), 4);
  for (const x of ['max_index', 'min', 'delta', 'average', '1']) assert.ok(!opts(t, 'cell').includes('b/cell_voltages/' + x), x);
  assert.equal(t.$('m-cell-s').value, '', 'nothing pre-selected without cell_voltages/max');
  assert.equal(t.$('m-cell-s').selectedOptions[0].textContent, 'Choose a topic …');
  assert.ok(opts(t, 'cell').includes('b/max_cell_v'), 'another name is listed');
  assert.equal(t.$('m-cell-s').querySelector('optgroup').label, 'Other topics');
  for (const x of ['b/soc/cycle_capacity', 'b/energy/capacity', 'b/soc/capacity', 'b/soc/total_charge_net']) assert.ok(!opts(t, 'cap').includes(x), x);
  assert.equal(t.$('m-cap-s').value, '');
  assert.ok(!opts(t, 'ibat').includes('b/soc/balance_current'));
  assert.equal(t.$('m-ibat-s').value, '');
  assert.ok(Number.isNaN(t.w.capNow()));
  set(t.w, 'm-cell', 'b/max_cell_v'); set(t.w, 'm-cap', 'b/cap');
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-topic').value, 'b/temperatures/1', 'the MOSFET temperature is not pre-checked');
  const w = t.w, n = v => w.eval('fwNum')(v);
  assert.ok(Number.isNaN(n('280Ah')) && Number.isNaN(n('')) && Number.isNaN(n('3.3 V')) && Number.isNaN(n('unavailable')));
  assert.equal(n(' 280 '), 280); assert.equal(n('1e2'), 100); assert.equal(n('-3.5'), -3.5);
});

test('capacity topics: soc/aged_capacity first, else soc/capacity', async () => {
  const t = await start({ topics: { 'b/cell_voltages/max': '3.3', 'b/soc/capacity': '280', 'b/soc/cycle_capacity': '3500' } }, FRESH);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(t.$('m-cap-s').value, 'b/soc/capacity');
  assert.deepEqual(opts(t, 'cap'), ['b/soc/capacity', '*']);
});

test('parseStatus reads the feature lines: Iout_lim, the Cbat source, Ibat_pack_max', async () => {
  const { w } = await start();
  const p = l => w.parseStatus(l);
  let s = p(['  Vbat_max=28.56V Vout_max=28.56V  Iout_lim=30.0A Iout_max=30.0A  n_cells=8', '  Ibat_pack_max=off',
    '  v_term=3.400V cv_float=3.370 cv_eoc=3.570  Cbat=nanAh (auto, none yet) recharge_dod=0.20']);
  assert.equal(s.ioutLim, 30); assert.equal(s.cbatAuto, true); assert.equal(s.packCap, true); assert.equal(s.cbat, 'nanAh (auto, none yet)');
  s = p(['  Vbat_max=28.56V Vout_max=28.56V  Ibat_lim=30.0A Iout_max=30.0A  n_cells=8', '  v_term=3.400V  Cbat=280.0Ah recharge_dod=0.20']);
  assert.ok(!('ioutLim' in s)); assert.equal(s.cbatAuto, false); assert.equal(s.packCap, false);
});

for (const [fw, feat, ex] of [
  ['old', undefined, { iout: false, auto: false, pack: false }],
  ['cbat', undefined, { iout: false, auto: true, pack: false }],
  ['iout', undefined, { iout: true, auto: true, pack: false }],
  ['pack', undefined, { iout: true, auto: true, pack: false }],
  ['scan', { iout: false }, { iout: false, auto: true, pack: false }],
  ['now', undefined, { iout: true, auto: true, pack: true }],
])
  test(`firmware ${fw}${feat ? ' ' + JSON.stringify(feat) : ''}: each feature is detected from status`, async () => {
    const conf = { ...FRESH, 'charger.conf': { ...CONF['charger.conf'], ibat_max: '40' } };
    const t = await start({ fw, feat }, conf);
    const d = t.w.wizState.dev;
    assert.deepEqual([d.iout, d.cbatAuto, d.packCap], [ex.iout, ex.auto, ex.pack]);
    await t.w.wizNext();
    assert.equal(t.$('b-ca-w').hidden, !ex.auto);
    await fill(t, { ...ANS, temp: 'bms' });
    assert.equal(step(t.w), 6, t.$('msg').textContent);
    assert.equal(t.$('m-pm-w').hidden, !ex.pack);
    await t.w.wizNext();
    assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
    const c = t.fw.live['charger.conf'];
    if (ex.iout) { assert.equal(c.iout_max, '30'); assert.equal(c.ibat_max, undefined); }
    else { assert.equal(c.ibat_max, '30'); assert.equal(c.iout_max, undefined); assert.ok(!t.fw.sent.includes('conf-stage-del charger.conf ibat_max')); }
    if (!ex.pack) assert.ok(!t.fw.sent.some(c => /ibat_pack_max/.test(c)));
  });

test('firmware with the pack cap set but no off line shows the field', async () => {
  const conf = { ...FRESH, 'charger.conf': { ...CONF['charger.conf'], ibat_pack_max: '50' } };
  const t = await start({ fw: 'scan' }, conf);
  assert.equal(t.w.wizState.dev.packCap, true);
  assert.equal(t.$('m-pm').value, '50');
});

test('a charge current the firmware did not take fails the check', async () => {
  const { w } = await start();
  const a = { n: 8, vmax: '28.56', ibat: 5, bms: 'none' }, s = { nCells: 8, vbatMax: 28.56, ioutLim: 20 };
  assert.match(w.statusProblem(s, a).why, /charge current reads 20 A, not 5 A/);
  assert.equal(w.statusProblem({ ...s, ioutLim: 5 }, a), null);
  assert.equal(w.statusProblem({ nCells: 8, vbatMax: 28.56 }, a), null, 'older firmware: Ibat_lim not checked');
  assert.equal(w.statusProblem(s, { ...a, ilimKept: true }), null, 'a kept limit topic may change it');
});

test('a running installation: a new broker is staged, the BMS link stays until the commit', async () => {
  const t = await start({ mq: true });
  await fill(t, { ...ANS, temp: 'bms' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.match(t.$('m-st').textContent, /written with the other settings/);
  assert.ok(!t.fw.sent.some(c => /^(set-config|svc )/.test(c)));
  assert.ok(t.$('m-cell-s').hidden && !t.$('m-cell').hidden);
  assert.doesNotMatch(t.$('r-tab').textContent, /Already written/);
  assert.equal(t.fw.live['mqtt.conf'].broker_uri, 'mqtt://old:1883', 'unchanged before the commit');
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.ok(t.fw.sent.includes('conf-stage mqtt.conf broker_uri mqtt://broker:1883'));
  assert.ok(!t.fw.sent.some(c => /^(set-config|svc )/.test(c)));
  const nx = await start({ mq: true });
  await fill(nx, { ...ANS, uri: undefined, cell: undefined, ibatTopic: undefined, temp: 'bms' });
  assert.equal(step(nx.w), 6, nx.$('msg').textContent);
  nx.w.go(4); set(nx.w, 'm-uri', 'mqtt://other:1883');
  await nx.w.wizNext();
  assert.equal(step(nx.w), 4, 'Next stays once to show the typed-topic fields');
  assert.match(nx.$('m-st').textContent, /written with the other settings/);
  const same = await start({ mq: true });
  await fill(same, { ...ANS, uri: 'mqtt://old:1883', cell: undefined, ibatTopic: undefined, temp: 'bms' });
  assert.equal(step(same.w), 6, same.$('msg').textContent);
  assert.ok(same.fw.sent.includes('mqtt scan 12'), 'an unchanged broker is scanned');
  assert.ok(!same.fw.sent.some(c => /^set-config/.test(c)));
});

test('BMS topics the user did not select are deleted, with the reason', async () => {
  const conf = { ...CONF, 'mqtt.conf': { broker_uri: 'mqtt://broker:1883', cell_voltages_max_topic: 'a/cell', bat_charge_topic: 'a/chg',
    bat_voltage_topic: 'a/v', bat_capacity_topic: 'a/cap', ibat_topic: 'a/i' } };
  const t = await start({ mq: true, topics: { 'b/cell_voltages/max': '3.3', 'b/soc/current': '2' } }, conf);
  await fill(t, { ...ANS, uri: undefined, cell: undefined, ibatTopic: '', temp: 'bms' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const ops = t.w.wizState.plan.ops.filter(o => o.file === 'mqtt.conf' && o.act === 'del').map(o => o.key + ':' + o.why);
  for (const k of ['bat_charge_topic:not selected', 'bat_voltage_topic:not selected', 'ibat_topic:not selected', 'bat_capacity_topic:capacity entered'])
    assert.ok(ops.includes(k), k);
  assert.match(t.$('r-tab').textContent, /bat_charge_topic.*reset to default.*not selected/s);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const m = t.fw.live['mqtt.conf'];
  assert.deepEqual([m.bat_charge_topic, m.bat_voltage_topic, m.ibat_topic, m.cell_voltages_max_topic], [undefined, undefined, undefined, 'b/cell_voltages/max']);
});

test('bat_c=auto without a capacity yet: pending, not ok and not failed', async () => {
  const t = await start({ cbat: 'nanAh (auto, none yet)' }, FRESH);
  await fill(t, { ...ANS, auto: true, cell: undefined, ibatTopic: undefined, temp: 'bms' });
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'pending');
  assert.match(t.$('msg').textContent, /capacity has not come from the BMS.*Cbat in status/);
  assert.equal(t.$('h-apply').textContent, 'Settings written, capacity pending');
  assert.match(t.$('log').textContent, /battery capacity pending/);
});

test('no BMS connection: the BMS temperature option is disabled and a prior choice cleared', async () => {
  const conf = { ...CONF, 'charger.conf': { ...CONF['charger.conf'], bat_temp_min: '2', bat_temp_derate: '40', bat_temp_max: '50' },
    'mqtt.conf': { broker_uri: 'mqtt://broker:1883', bat_temp_topic: 'x/t' } };
  const t = await start({ mq: true }, conf);
  await fill(t, { ...ANS, uri: undefined, cell: undefined, ibatTopic: undefined, temp: 'mqtt', tempTopic: 'bat_caravan/temperatures/1' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  t.w.go(4);
  check(t.w, 'input[name=bms][value=none]');
  const tm = t.w.document.querySelector('input[name=temp][value=mqtt]');
  assert.ok(tm.disabled && !tm.checked);
  assert.equal(t.$('t-mqtt-h').textContent, 'Needs a BMS connection');
  await t.w.wizNext();
  assert.equal(step(t.w), 5);
  await t.w.wizNext();
  assert.equal(step(t.w), 5, 'a choice is needed again');
  check(t.w, 'input[name=temp][value=bms]');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const del = t.w.wizState.plan.ops.filter(o => o.act === 'del').map(o => o.key);
  for (const k of ['bat_temp_topic', 'bat_temp_min', 'bat_temp_derate', 'bat_temp_max']) assert.ok(del.includes(k), k);
  assert.ok(!t.w.wizState.plan.ops.some(o => o.act === 'set' && /^bat_temp/.test(o.key)));
  t.w.go(4); check(t.w, 'input[name=bms][value=mqtt]');
  assert.ok(!tm.disabled);
  assert.match(t.$('t-mqtt-h').textContent, /publishes it over MQTT/);
});

// two packs on one broker: A (280 Ah, 20 °C) and B (20 Ah, -5 °C)
const TWO = { 'a/cell_voltages/max': '3.3', 'a/soc/current': '5', 'a/soc/aged_capacity': '280', 'a/temperatures/1': '20',
  'b/cell_voltages/max': '3.3', 'b/soc/current': '5', 'b/soc/aged_capacity': '20', 'b/temperatures/1': '-5' };
const TWO_CONF = { ...FRESH, 'limits.conf': { lv_max: '60', lv_i_max: '100' }, 'mqtt.conf': { broker_uri: 'mqtt://broker:1883', enabled: '1' } };
const pickDev = (w, p) => { const e = w.document.getElementById('m-dev'); e.value = p; e.dispatchEvent(new w.Event('change')); };

test('another BMS device after the temperature step: its temperature topic replaces the old pack\'s', async () => {
  const t = await start({ mq: true, topics: TWO }, TWO_CONF);
  await t.w.wizNext();
  set(t.w, 'b-n', 8); set(t.w, 'b-c', 20); set(t.w, 'b-i', 10);
  await t.w.wizNext(); await idle(t.w); await t.w.wizNext();
  check(t.w, 'input[name=bms][value=mqtt]'); await idle(t.w);
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-topic').value, 'a/temperatures/1');
  await t.w.wizNext();
  assert.equal(step(t.w), 6);
  t.w.document.querySelector('#steps li[data-i="4"] button').click();
  pickDev(t.w, 'b');
  await t.w.wizNext();
  assert.equal(t.$('t-topic').value, 'b/temperatures/1');
  await t.w.wizNext();
  assert.equal(t.w.wizState.a.tempTopic, 'b/temperatures/1');
  await t.w.wizNext();
  assert.equal(t.fw.live['mqtt.conf'].bat_temp_topic, 'b/temperatures/1');
  assert.equal(t.fw.live['mqtt.conf'].cell_voltages_max_topic, 'b/cell_voltages/max');
});

test('a typed temperature topic stays, one of another scanned device does not', async () => {
  const t = await start({ mq: true, topics: TWO }, TWO_CONF);
  await t.w.wizNext();
  set(t.w, 'b-n', 8); set(t.w, 'b-c', 20); set(t.w, 'b-i', 10);
  await t.w.wizNext(); await idle(t.w); await t.w.wizNext();
  check(t.w, 'input[name=bms][value=mqtt]'); await idle(t.w);
  pickDev(t.w, 'b');
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=mqtt]');
  set(t.w, 't-topic', 'b/temperatures/1,other/temp,a/temperatures/1');
  t.w.document.querySelector('#steps li[data-i="4"] button').click();
  await t.w.wizNext();
  assert.equal(t.$('t-topic').value, 'b/temperatures/1,other/temp');
});

test('0.5 C current follows a capacity picked later; a typed current is kept', async () => {
  for (const typed of [false, true]) {
    const t = await start({ mq: true, topics: TWO }, TWO_CONF);
    await t.w.wizNext();
    check(t.w, '#b-ca'); t.w.bHints();
    assert.equal(t.$('b-i').value, '100', 'pack A: 140 A capped at lv_i_max');
    if (typed) { t.$('b-i').value = '100'; t.$('b-i').dispatchEvent(new t.w.Event('input', { bubbles: true })); }
    await t.w.wizNext(); await idle(t.w); await t.w.wizNext();
    check(t.w, 'input[name=bms][value=mqtt]'); await idle(t.w);
    pickDev(t.w, 'b');
    assert.equal(t.$('b-i').value, typed ? '100' : '10');
    await t.w.wizNext();
    check(t.w, 'input[name=temp][value=bms]');
    await t.w.wizNext();
    assert.equal(step(t.w), 6, t.$('msg').textContent);
    assert.equal(t.w.wizState.a.ibat, typed ? 100 : 10);
    await t.w.wizNext();
    assert.equal(t.fw.live['charger.conf'].iout_max, typed ? '100' : '10');
    assert.equal(t.fw.live['mqtt.conf'].bat_capacity_topic, 'b/soc/aged_capacity');
  }
});

test('entering the review re-checks the earlier steps and stops at the first that fails', async () => {
  const t = await start();
  await fill(t, { ...ANS });
  assert.equal(step(t.w), 6);
  t.w.document.querySelector('#steps li[data-i="5"] button').click();
  set(t.w, 'b-i', 500); // a battery answer gone bad behind the user's back
  await t.w.wizNext();
  assert.equal(step(t.w), 2);
  assert.match(t.$('msg').textContent, /at most 32 A/);
});

// a busy broker (bench, 12-02): retained Home Assistant discovery first, then two batmon-ha packs, switches, sensors
const HA = {};
for (let i = 0; i < 52; i++) HA[`homeassistant/sensor/dev${i}/config`] = `{"name":"s${i}","stat_t":"x/${i}"}`;
const BUSY = { ...HA, 'lora/garden/state': 'ON', 'lora/garden/temp': '12.5', 'fugu/flat/P': '120',
  'bat_caravan/cell_voltages/max': '3.312', 'bat_caravan/cell_voltages/min': '3.298', 'bat_caravan/soc/current': '12.4',
  'bat_caravan/soc/aged_capacity': '271.4', 'bat_caravan/temperatures/1': '18.5', 'bat_caravan/switches/charge': 'ON',
  'daly_bms/cell_voltages/max': '3.330', 'daly_bms/soc/current': '-2.0', 'daly_bms/soc/capacity': '100' };
const BUSY_CONF = { ...FRESH, 'mqtt.conf': { broker_uri: 'mqtt://broker:1883', enabled: '1' } };

for (const fw of ['scan', 'now'])
  test(`a broker full of discovery topics: the BMS topics are found and pre-selected (${fw} firmware)`, async () => {
    const t = await start({ mq: true, topics: BUSY, fw }, BUSY_CONF);
    await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
    assert.equal(step(t.w), 5, t.$('msg').textContent);
    t.$('back').click();
    assert.equal(t.$('m-cell-s').hidden, false);
    assert.equal(t.$('m-cell-s').value, 'bat_caravan/cell_voltages/max');
    assert.equal(t.$('m-ibat-s').value, 'bat_caravan/soc/current');
    assert.deepEqual([...t.$('m-dev').options].map(o => o.value), ['bat_caravan', 'daly_bms']);
    const more = t.fw.scans.slice(t.fw.scans.lastIndexOf('mqtt scan 12') + 1);
    if (fw === 'scan') {
      assert.equal(more.length, 4, 'one filter per scan');
      assert.ok(more.every(c => +c.split(' ')[2] >= 12), more.join());
    } else assert.equal(more.length, 0, 'the firmware skips discovery topics');
  });

// the cell topic fits under the firmware's 48-topic cap, the pack voltage arrives after it
const FULL = { 'bat_caravan/cell_voltages/max': '3.312', 'bat_caravan/soc/current': '12.4',
  ...Object.fromEntries([...Array(50)].map((_, i) => [`node${i}/value`, String(i)])),
  'bat_caravan/soc/total_voltage': '26.5', 'bat_caravan/mosfet_status/capacity_ah': '201.0' };
for (const fw of ['scan', 'now'])
  test(`a truncated scan with the cell topic: the other role topics are still found (${fw} firmware)`, async () => {
    const t = await start({ mq: true, topics: FULL, fw }, BUSY_CONF);
    await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
    t.$('back').click();
    assert.equal(t.$('m-cell-s').value, 'bat_caravan/cell_voltages/max');
    assert.equal(t.$('m-vbat-s').value, 'bat_caravan/soc/total_voltage');
    assert.equal(t.$('m-chg-s').value, 'bat_caravan/mosfet_status/capacity_ah');
  });

test('scanned value topics: a list per role even without a batmon-ha match, never bare text fields', async () => {
  const t = await start({ mq: true, topics: { 'x/vmax': '3.3', 'x/amps': '5', 'x/state': 'ON' } }, BUSY_CONF);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(step(t.w), 4);
  assert.equal(t.$('m-cell-s').hidden, false);
  assert.equal(t.$('m-cell-s').selectedOptions[0].textContent, 'Choose a topic …');
  assert.deepEqual(opts(t, 'cell'), ['', 'x/vmax', 'x/amps', '*']);
  assert.equal(t.$('m-ibat-s').value, '');
  const u = await start({ mq: true, topics: { 'x/state': 'ON' } }, BUSY_CONF);
  await fill(u, { ...ANS, cell: undefined, ibatTopic: undefined, temp: '' });
  assert.equal(u.$('m-cell-s').hidden, true);
  assert.equal(u.$('m-st').textContent, 'Connected. No value topics found: type them.');
});

test('the BMS topics in mqtt.conf are pre-selected, one the scan did not see is listed as the current setting', async () => {
  const conf = { ...CONF, 'mqtt.conf': { broker_uri: 'mqtt://broker:1883', enabled: '1',
    cell_voltages_max_topic: 'bat_caravan/cell_voltages/max', ibat_topic: 'bat_caravan/amps' } };
  const t = await start({ mq: true, topics: BUSY }, conf);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: 'bms', uri: undefined });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.equal(t.w.wizState.a.tp.cell, 'bat_caravan/cell_voltages/max');
  assert.equal(t.w.wizState.a.tp.ibat, 'bat_caravan/amps');
  t.w.document.querySelector('#steps li[data-i="4"] button').click();
  assert.equal(t.$('m-ibat-s').selectedOptions[0].textContent, 'bat_caravan/amps (current setting)');
  // without a topic list the fields hold the current settings
  const u = await start({ fw: 'pack' }, conf);
  await fill(u, { ...ANS, cell: undefined, ibatTopic: undefined, temp: 'bms', uri: undefined });
  assert.equal(u.w.wizState.a.tp.cell, 'bat_caravan/cell_voltages/max');
  assert.equal(u.$('m-ibat').value, 'bat_caravan/amps');
});

test('no BMS: no Keep options for the BMS-only keys, they are deleted', async () => {
  const conf = { ...CONF, 'charger.conf': { ...CONF['charger.conf'], vout_max_fallback: '27' } };
  const t = await start({}, conf);
  await fill(t, { ...ANS, bms: 'none', temp: 'bms', uri: undefined });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.equal(t.$('r-keep').innerHTML, '');
  const del = t.w.wizState.plan.ops.filter(o => o.act === 'del' && o.why === 'no BMS').map(o => o.key);
  for (const k of ['cv_ceiling', 'ibat_lim_topic']) assert.ok(del.includes(k), k);
  const fb = t.w.wizState.plan.ops.find(o => o.key === 'vout_max_fallback');
  assert.equal(fb.act, 'set'); assert.equal(fb.value, '27', 'kept from the existing 27 V');
  const u = await start({}, conf);
  await fill(u, { ...ANS, temp: 'bms' });
  assert.equal(u.$('r-keep').querySelectorAll('input').length, 3);
});

test('no BMS: charge voltage per cell, 3.45 V default, range checked, written as vout_max_fallback', async () => {
  const t = await start();
  await fill(t, { ...ANS, bms: 'none', temp: 'bms', uri: undefined });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.equal(t.$('m-vc').value, '3.45');
  assert.match(t.$('m-vc-h').textContent, /^27\.60 V for 8 cells\.$/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['charger.conf'].vout_max_fallback, '27.6');
  const u = await start();
  await fill(u, { ...ANS, bms: 'none', temp: 'bms', uri: undefined });
  u.w.wizState.step = 4; u.w.eval('renderSteps()');
  set(u.w, 'm-vc', '3.6'); u.w.eval('syncFields()');
  await u.w.wizNext();
  assert.equal(step(u.w), 4);
  assert.match(u.$('msg').textContent, /between 3\.35 and 3\.50 V/);
});

test('BMS over MQTT needs Wi-Fi: off without a network, typed topics while not connected yet', async () => {
  const t = await start({ wifi: false }, FRESH);
  await fill(t, { ...ANS, temp: '' });
  assert.equal(step(t.w), 4);
  const mq = t.w.document.querySelector('input[name=bms][value=mqtt]');
  assert.equal(mq.disabled, true);
  assert.equal(mq.checked, false);
  assert.equal(t.$('m-net').hidden, false);
  assert.match(t.$('m-net').textContent, /Needs Wi-Fi/);
  check(t.w, 'input[name=bms][value=none]');
  await t.w.wizNext();
  assert.equal(t.w.document.querySelector('input[name=temp][value=mqtt]').disabled, true);
  t.w.document.querySelector('#steps li[data-i="4"] button').click();
  t.$('m-net-go').click();
  assert.equal(step(t.w), 3);

  const u = await start({ wifi: false, stored: 'van' }, FRESH);
  await fill(u, { ...ANS, temp: 'bms' });
  assert.equal(step(u.w), 6, u.$('msg').textContent);
  assert.ok(!u.fw.sent.some(c => /^mqtt scan \d+ |^mqtt scan 12$|^set-config mqtt/.test(c)), 'nothing listed or written early');
  assert.match(u.$('m-st').textContent, /not online yet/);
  assert.equal(u.w.wizState.a.tp.cell, 'bms/cell_max');
  const st = u.w.wizState.plan.ops.find(o => o.key === 'broker_uri');
  assert.equal(st && st.value, 'mqtt://broker:1883', 'the broker is written with the rest');
});

// ---------- BMS from Home Assistant ----------
const TOK = 'eyJhbGciOiJIUzI1NiJ9.abcdefghijklmnop.qrs';
const HA_CONF = { ...CONF, 'ha.conf': {} };
// to the BMS step with Home Assistant chosen (ha find runs), then address and token; Next writes them and scans
async function toHa(t, o = {}) {
  const { w } = t;
  await w.wizNext();
  set(w, 'b-n', 8); set(w, 'b-c', o.cap ?? 280); set(w, 'b-i', 30);
  await w.wizNext(); await idle(w);
  set(w, 'n-ssid', ''); await w.wizNext();
  assert.equal(step(w), 4, t.$('msg').textContent);
  check(w, 'input[name=bms][value=ha]');
  await idle(w);
  if (o.url !== undefined) set(w, 'h-url', o.url);
  if (o.token !== false) set(w, 'h-tok', o.token || TOK);
  await w.wizNext(); await idle(w);
}
const pick = (t, r, v) => { const s = t.$(`m-${r}-s`); s.value = v; s.dispatchEvent(new t.w.Event('change', { bubbles: true })); };

test('Home Assistant: offered only by firmware with the HA BMS source', async () => {
  const old = await start({}, HA_CONF);
  await fill(old, { ...ANS, temp: '' });
  assert.equal(old.$('bms-ha').hidden, true);
  assert.equal(old.w.document.querySelector('input[name=bms][value=ha]').disabled, true);
  const t = await start({ ha: true }, HA_CONF);
  await toHa(t);
  assert.equal(t.$('bms-ha').hidden, false);
  assert.equal(t.$('h-link').hidden, false);
  assert.equal(t.$('m-broker').hidden, true);
});

test('Home Assistant: ha find fills the address, address and token are written, the entities scanned and pre-selected', async () => {
  const t = await start({ ha: true }, HA_CONF);
  await toHa(t);
  const s = t.fw.sent;
  assert.ok(s.includes('ha find'));
  assert.equal(t.$('h-url').value, 'http://192.168.1.200');
  const scan = s.indexOf('ha scan');
  assert.ok(scan > s.indexOf('set-config ha.conf url http://192.168.1.200') && scan > s.indexOf('set-config ha.conf token ' + TOK));
  assert.equal(t.fw.live['ha.conf'].token, TOK);
  assert.equal(step(t.w), 4, 'Next scanned and stayed');
  assert.match(t.$('h-st').textContent, /Connected\. 20 entities found/);
  assert.equal(t.$('h-tok').value, '', 'token field emptied once stored');
  assert.deepEqual([...t.$('m-dev').options].map(o => o.value), ['sensor.bat_caravan', 'sensor.ble_bms']);
  assert.equal(t.$('m-cell-s').value, 'sensor.bat_caravan_cell_voltages_max');
  assert.equal(t.$('m-cell-s').selectedOptions[0].textContent, 'cell_voltages_max = 3.312 V');
  assert.match(t.$('m-cell-w').querySelector('label').textContent, /^Highest cell voltage entity/);
  assert.equal(t.$('m-ibat-s').value, 'sensor.bat_caravan_current');
  assert.equal(t.$('m-chg-s').value, 'sensor.bat_caravan_charge');
  assert.equal(t.$('m-vbat-s').value, 'sensor.bat_caravan_voltage');
  const all = r => [...t.$(`m-${r}-s`).options].map(o => o.value);
  assert.ok(!all('cell').some(v => /min|delta/.test(v)), 'statistics are not cell candidates');
  assert.ok(!all('ibat').some(v => /ev_plug/.test(v)), 'another device\'s current is not offered');
  assert.ok(!all('vbat').some(v => /_current$|_capacity$/.test(v)), 'only volt entities for a voltage');
});

test('Home Assistant: stages the entities, bms_source=ha and the service, removes the MQTT BMS topics and verifies', async () => {
  const t = await start({ ha: true }, HA_CONF);
  await toHa(t);
  await t.w.wizNext();
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-topic').value, 'sensor.bat_caravan_temperatures_1,sensor.bat_caravan_temperatures_2');
  assert.equal(t.$('t-topic-l').textContent, 'Temperature entities');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  assert.match(t.$('r-tab').textContent, /ha\.conf/);
  assert.match(t.$('r-plate').textContent, /Home Assistant, highest cell voltage/);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  const h = t.fw.live['ha.conf'], c = t.fw.live['charger.conf'], m = t.fw.live['mqtt.conf'];
  assert.equal(h.cell_voltages_max_entity, 'sensor.bat_caravan_cell_voltages_max');
  assert.equal(h.ibat_entity, 'sensor.bat_caravan_current');
  assert.equal(h.bat_charge_entity, 'sensor.bat_caravan_charge');
  assert.equal(h.bat_voltage_entity, 'sensor.bat_caravan_voltage');
  assert.equal(h.bat_capacity_entity, undefined, 'capacity entered');
  assert.equal(h.bat_temp_entity, 'sensor.bat_caravan_temperatures_1,sensor.bat_caravan_temperatures_2');
  assert.equal(h.enabled, '1'); assert.equal(h.token, TOK);
  assert.equal(c.bms_source, 'ha');
  assert.equal(m.cell_voltages_max_topic, undefined); assert.equal(m.bat_temp_topic, undefined);
  assert.ok(!t.fw.sent.some(x => /^conf-stage ha\.conf (url|token) /.test(x)), 'address and token already written');
});

test('Home Assistant: a second BMS (BMS_BLE-HA, cell in mV) is picked from the device list', async () => {
  const t = await start({ ha: true }, HA_CONF);
  await toHa(t);
  t.$('m-dev').value = 'sensor.ble_bms'; t.$('m-dev').dispatchEvent(new t.w.Event('change'));
  assert.equal(t.$('m-cell-s').value, 'sensor.ble_bms_highest_cell_voltage');
  assert.equal(t.$('m-ibat-s').value, 'sensor.ble_bms_current');
  assert.equal(t.$('m-vbat-s').value, 'sensor.ble_bms_voltage');
  assert.equal(t.$('m-chg-w').hidden, true, 'no remaining charge entity');
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-topic').value, 'sensor.ble_bms_sensor_1_cell_temperature');
});

test('Home Assistant: refuses an https address, a bad token and a missing current entity', async () => {
  const t = await start({ ha: true }, HA_CONF);
  await toHa(t, { url: 'https://ha.example' });
  assert.match(t.$('msg').textContent, /without TLS/);
  assert.ok(!t.fw.sent.some(x => /^set-config ha\.conf/.test(x)));
  set(t.w, 'h-url', 'http://ha.local:8123'); set(t.w, 'h-tok', 'short');
  await t.w.wizNext();
  assert.match(t.$('msg').textContent, /not a long-lived access token/);
  set(t.w, 'h-tok', TOK);
  await t.w.wizNext(); await idle(t.w);
  pick(t, 'ibat', '');
  await t.w.wizNext();
  assert.equal(step(t.w), 4);
  assert.match(t.$('msg').textContent, /battery current entity/);
});

test('Home Assistant: a refused token is reported at the BMS step', async () => {
  const t = await start({ ha: true, haToken: 'eyJhbGciOiJIUzI1NiJ9.another.token123' }, HA_CONF);
  await toHa(t);
  assert.equal(step(t.w), 4);
  assert.match(t.$('msg').textContent, /refused the access token/);
});

test('Home Assistant: a cut scan list is completed from the BMS devices\' cell entities', async () => {
  const filler = Object.fromEntries(Array.from({ length: 10 }, (_, i) => [`sensor.plug${i}_current`, '1.0 A']));
  const bms = { 'sensor.bat_caravan_cell_voltages_max': '3.312 V', 'sensor.bat_caravan_current': '12.4 A', 'sensor.bat_caravan_voltage': '26.45 V' };
  const t = await start({ ha: true, haEnts: { ...filler, ...bms }, haMax: 10 }, HA_CONF);
  await toHa(t);
  assert.deepEqual(t.fw.scans, ['ha scan', 'ha scan cell_voltages_max highest_cell_voltage max_cell_voltage', 'ha scan sensor.bat_caravan']);
  assert.equal(t.$('m-cell-s').value, 'sensor.bat_caravan_cell_voltages_max');
  assert.equal(t.$('m-ibat-s').value, 'sensor.bat_caravan_current');
});

test('the BMS source in use is pre-selected: MQTT topics, or Home Assistant with its entities', async () => {
  const at4 = async t => { await t.w.wizNext(); set(t.w, 'b-n', 8); set(t.w, 'b-c', 280); set(t.w, 'b-i', 30); await t.w.wizNext(); await idle(t.w); set(t.w, 'n-ssid', ''); await t.w.wizNext(); await idle(t.w); };
  const q = await start({}, CONF);
  await at4(q);
  assert.equal(q.w.document.querySelector('input[name=bms]:checked').value, 'mqtt');
  const none = await start({}, FRESH);
  await at4(none);
  assert.equal(none.w.document.querySelector('input[name=bms]:checked'), null, 'no BMS link set up: nothing chosen');
  const live = { ...HA_CONF, 'charger.conf': { ...CONF['charger.conf'], bms_source: 'ha' },
    'ha.conf': { url: 'http://192.168.1.200', token: TOK, enabled: '1', cell_voltages_max_entity: 'sensor.ble_bms_highest_cell_voltage', ibat_entity: 'sensor.ble_bms_current' } };
  const h = await start({ ha: true }, live);
  await at4(h);
  assert.equal(h.w.document.querySelector('input[name=bms]:checked').value, 'ha');
  assert.ok(h.fw.sent.includes('ha scan'), 'stored address and token: scanned at once');
  assert.ok(!h.fw.sent.includes('ha find'));
  assert.equal(h.$('m-dev').value, 'sensor.ble_bms', 'the device of the current setting');
  assert.equal(h.$('m-cell-s').value, 'sensor.ble_bms_highest_cell_voltage');
});

test('leaving Home Assistant for MQTT resets bms_source and switches the ha service off', async () => {
  const live = { ...FRESH, 'charger.conf': { ...CONF['charger.conf'], bms_source: 'ha' },
    'ha.conf': { url: 'http://192.168.1.200', token: TOK, enabled: '1', cell_voltages_max_entity: 'sensor.bat_caravan_cell_voltages_max' } };
  const t = await start({ ha: true }, live);
  await fill(t, { ...ANS, cell: undefined, ibatTopic: undefined, temp: 'bms' });
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  await t.w.wizNext();
  assert.equal(t.w.wizState.result, 'ok', t.$('msg').textContent);
  assert.equal(t.fw.live['charger.conf'].bms_source, undefined);
  assert.equal(t.fw.live['ha.conf'].enabled, undefined);
  assert.equal(t.fw.live['mqtt.conf'].cell_voltages_max_topic, 'bat_caravan/cell_voltages/max');
});

test('a remaining charge above the entered capacity warns and offers the BMS capacity', async () => {
  const t = await start({}, FRESH);
  await t.w.wizNext();
  set(t.w, 'b-n', 8); set(t.w, 'b-c', 150); set(t.w, 'b-i', 30);
  await t.w.wizNext(); await idle(t.w); set(t.w, 'n-ssid', ''); await t.w.wizNext();
  check(t.w, 'input[name=bms][value=mqtt]'); await idle(t.w);
  set(t.w, 'm-uri', 'mqtt://broker:1883'); await t.w.mqttGo();
  assert.equal(t.$('m-capw').hidden, false);
  assert.match(t.$('m-capw').textContent, /192\.7 Ah remaining, more than the 150 Ah capacity/);
  assert.equal(t.$('m-capu').textContent, 'Use 271.4 Ah from the BMS');
  t.$('m-capu').click();
  assert.equal(t.$('b-c').value, '271.4');
  assert.equal(t.$('m-capw').hidden, true);
  pick(t, 'chg', '');
  set(t.w, 'b-c', 150); t.w.capWarn();
  assert.equal(t.$('m-capw').hidden, true, 'no remaining charge chosen: no warning');
});

test('Home Assistant: no highest cell voltage entity: the hint says to enable it (BMS_BLE-HA)', async () => {
  const t = await start({ ha: true, haEnts: { 'sensor.ble_bms_current': '-1.2 A', 'sensor.ble_bms_voltage': '26.4 V', 'sensor.ble_bms_design_capacity': '280 Ah' } }, HA_CONF);
  await toHa(t);
  assert.match(t.$('h-st').textContent, /3 entities found\. None is a highest cell voltage\. BMS_BLE-HA creates that entity disabled/);
  assert.equal(t.$('h-st').className, 'hint');
});

test('Home Assistant: entities of a device whose name extends the chosen one (jk_bms_2) are not the chosen device\'s', async () => {
  const e = { 'sensor.jk_bms_max_cell_voltage': '3.31 V', 'sensor.jk_bms_current': '5 A', 'sensor.jk_bms_temperature_sensor_1': '18 °C', 'sensor.jk_bms_power': '-1 V',
    'sensor.jk_bms_2_max_cell_voltage': '3.30 V', 'sensor.jk_bms_2_current': '4 A', 'sensor.jk_bms_2_temperature_sensor_1': '19 °C', 'sensor.jk_bms_2_total_voltage': '26.4 V' };
  const t = await start({ ha: true, haEnts: e }, HA_CONF);
  await toHa(t);
  assert.equal(t.$('m-dev').value, 'sensor.jk_bms');
  assert.ok(![...t.$('m-vbat-s').options].some(o => /jk_bms_2/.test(o.value)), 'the other pack\'s voltage is not offered');
  assert.equal(t.$('m-ibat-s').value, 'sensor.jk_bms_current');
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=mqtt]');
  assert.equal(t.$('t-topic').value, 'sensor.jk_bms_temperature_sensor_1');
});

test('Home Assistant: a refused scan (non-admin token) lets the entities be typed', async () => {
  const t = await start({ ha: true, haToken: 'eyJhbGciOiJIUzI1NiJ9.another.token123' }, HA_CONF);
  await toHa(t);
  assert.match(t.$('msg').textContent, /needs the token of an administrator/);
  assert.equal(t.$('m-cell-s').hidden, true, 'text fields');
  set(t.w, 'm-cell', 'sensor.bat_caravan_cell_voltages_max'); set(t.w, 'm-ibat', 'sensor.bat_caravan_current');
  await t.w.wizNext();
  assert.equal(step(t.w), 5, t.$('msg').textContent);
  check(t.w, 'input[name=temp][value=bms]');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const rows = t.w.wizState.plan.rows['ha.conf'];
  assert.equal(rows.find(r => r.key === 'token').why, 'already written');
});

test('Home Assistant: labels name entities; an address and token stored before are not "already written"', async () => {
  const live = { ...HA_CONF, 'ha.conf': { url: 'http://192.168.1.200', token: TOK } };
  const t = await start({ ha: true }, live);
  await toHa(t, { token: false });
  assert.match(t.$('m-chg-w').querySelector('label').textContent, /^Remaining charge entity/);
  assert.match(t.$('m-cap-w').querySelector('label').textContent, /^Battery capacity entity/);
  await t.w.wizNext();
  check(t.w, 'input[name=temp][value=bms]');
  await t.w.wizNext();
  assert.equal(step(t.w), 6, t.$('msg').textContent);
  const rows = t.w.wizState.plan.rows['ha.conf'];
  assert.equal(rows.find(r => r.key === 'url').why, 'not changed by the wizard');
  assert.ok(!t.fw.sent.some(x => /^set-config ha\.conf/.test(x)));
});
