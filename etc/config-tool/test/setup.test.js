// setup.html wizard against the fake firmware (_fakes.js setupFirmware) over a fake BLE NUS link.
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { loadSetup } = require('./_setup');
const { bleDevice, setupFirmware } = require('./_fakes');

const CONF = {
  'converter.conf': { topo: 'buck' },
  'limits.conf': { lv_max: '60', lv_i_max: '32', hv_max: '85' },
  'charger.conf': { vout_max: '29', cv_eoc: '3.57', cv_ceiling: '3.6', bat_c: '280', partial_charge: '0.8' },
  'mqtt.conf': { broker_uri: 'mqtt://old:1883', password: 'x', ibat_lim_topic: 'bms/lim', cell_voltages_max_topic: 'old/cell', enabled: '1' },
};
const FAST = { cmd: 300, cfg: 300, settle: 5, restart: 20, reconnect: 1000, verify: 150, poll: 20 };
const ANS = { n: 8, cap: 280, ibat: 30, temp: 'mqtt', tempTopic: 'bms/t1,bms/t2', bms: 'mqtt', cell: 'bms/cell_max', ibatTopic: 'bms/current', uri: 'mqtt://broker:1883' };

async function start(fwOpts = {}, conf = CONF) {
  const fw = setupFirmware('fugu-bench', conf, fwOpts);
  const dom = await loadSetup({ beforeParse: w => { w.WIZ_T = FAST; } });
  const w = dom.window, dev = bleDevice(w, { fw });
  await w.wizConnect('ble', { device: dev });
  return { w, fw, dev, $: id => w.document.getElementById(id) };
}
const set = (w, id, v) => { w.document.getElementById(id).value = String(v); };
const check = (w, sel) => { const e = w.document.querySelector(sel); e.checked = true; e.dispatchEvent(new w.Event('change')); };
const step = w => w.wizState.step;

// device → battery → temp → bms → net → review; stops at the first refused step
async function fill({ w }, a = ANS) {
  await w.wizNext();
  set(w, 'b-n', a.n); check(w, '#b-n-ok');
  set(w, 'b-c', a.cap); set(w, 'b-i', a.ibat);
  await w.wizNext(); if (step(w) !== 3) return;
  check(w, `input[name=temp][value=${a.temp}]`);
  if (a.temp === 'mqtt') set(w, 't-topic', a.tempTopic);
  await w.wizNext(); if (step(w) !== 4) return;
  check(w, `input[name=bms][value=${a.bms}]`);
  set(w, 'm-cell', a.cell || ''); set(w, 'm-ibat', a.ibatTopic || ''); set(w, 'm-uri', a.uri || '');
  await w.wizNext(); if (step(w) !== 5) return;
  await w.wizNext();
}

test('chemistry drop-down offers LFP only and drives the preset', async () => {
  const t = await start();
  const opts = [...t.$('b-chem').options].map(o => o.value);
  assert.deepEqual(opts, ['lfp']);
  assert.match(t.$('b-preset').textContent, /cv_eoc=3\.57/);
  assert.equal(t.w.document.querySelector('.chem').textContent, 'LFP');
});

test('cell count is pre-filled from the pack voltage, never pre-confirmed', async () => {
  const t = await start();
  await t.w.wizNext();
  assert.equal(t.$('b-n').value, '8');
  assert.equal(t.$('b-n-ok').checked, false);
  assert.match(t.$('b-v').textContent, /8 is an estimate.*pack label/);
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
  assert.equal(c.tail_c_rate, '0.05'); assert.equal(c.recharge_dod, '0.2'); assert.equal(c.ibat_max, '30');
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
