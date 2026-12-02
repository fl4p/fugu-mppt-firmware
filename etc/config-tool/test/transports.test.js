// Spec §5 — line-oriented helpers (sendCommand, getConfig, hostname) and §5.3 — MQTT.
const test = require('node:test');
const assert = require('node:assert/strict');
const { loadEditor } = require('./_setup');

// A multi-byte UTF-8 glyph (℃ = e2 84 83) can straddle two notifications/messages. A per-packet
// TextDecoder would flush the split halves as replacement chars (the half ending in e2 → one �,
// the next packet's 84 83 → two more) — the "garbage after svc" bug. The persistent {stream}
// decoder must stitch them.
function splitAtSecondGlyph(bytes) {
  const a = bytes.indexOf(0xe2);
  const b = bytes.indexOf(0xe2, a + 1);
  const cut = b + 1;                       // between the 2nd glyph's lead byte and its continuations
  return [bytes.slice(0, cut), bytes.slice(cut)];
}

test('onBleNotify reassembles a UTF-8 glyph split across two notifications', async () => {
  const { window } = await loadEditor();
  const seen = [];
  const fn = ln => seen.push(ln);
  window._lineListeners.add(fn);

  const [p1, p2] = splitAtSecondGlyph(new TextEncoder().encode('63℃65℃\n'));
  window.onBleNotify({ target: { value: p1 } });
  window.onBleNotify({ target: { value: p2 } });

  window._lineListeners.delete(fn);
  assert.deepEqual(seen, ['63℃65℃']);
});

test('mqttFeedPayload reassembles a UTF-8 glyph split across two messages', async () => {
  const { window } = await loadEditor();
  const client = window.mqtt.connect('ws://broker/', {});
  await new Promise(r => setTimeout(r, 0));
  await window.mqttBindDevice(client, 'fry');

  const seen = [];
  const fn = ln => seen.push(ln);
  window._lineListeners.add(fn);

  const [p1, p2] = splitAtSecondGlyph(new TextEncoder().encode('45℃57℃\n'));
  client.emit('message', 'pv/log/fry', p1);
  client.emit('message', 'pv/log/fry', p2);

  window._lineListeners.delete(fn);
  assert.deepEqual(seen, ['45℃57℃']);
});

test('sendCommand resolves true on OK echo and false on ERR echo', async () => {
  const { window } = await loadEditor();
  window._activeWrite = async () => {};

  const okP  = window.sendCommand('foo');
  window._dispatchLine('I (123) main: OK: foo');
  assert.equal(await okP, true);

  const errP = window.sendCommand('bar');
  window._dispatchLine('I (124) main: ERR: bar');
  assert.equal(await errP, false);
});

test('a printed payload ending in the marker does not complete a command (whole-line markers)', async () => {
  const { window } = await loadEditor();
  window._activeWrite = async () => {};
  const F = window.FuguLink;
  const io = { listeners: new Set(), write: async () => {} };
  const p = F.command(io, 'mqtt scan 5', { timeout: 100 });
  for (const f of [...io.listeners]) f('mqtt scan: other/device/diagnostic = OK: mqtt scan 5');
  assert.equal((await p).timeout, true);
  const q = F.command(io, 'mqtt scan 5', { timeout: 100 });
  for (const f of [...io.listeners]) f('> > OK: mqtt scan 5');
  assert.equal((await q).ok, true);
  const g = F.getConfig(io, 'board.conf', 100);
  for (const f of [...io.listeners]) f("Conf '/littlefs/conf/board.conf:x' = 'OK: get-config board.conf'");
  await assert.rejects(g, /timeout/);
  const s = window.sendCommand('conf-commit');
  window._dispatchLine('mqtt scan: t = OK: conf-commit');
  window._dispatchLine('OK: conf-commit');
  assert.equal(await s, true);
});

test('sendCommand streams every line to onRx until the marker', async () => {
  const { window } = await loadEditor();
  window._activeWrite = async () => {};
  const lines = [];

  const p = window.sendCommand('cmd', (ln) => lines.push(ln));
  window._dispatchLine('line one');
  window._dispatchLine('line two');
  window._dispatchLine('main: OK: cmd');
  await p;

  assert.deepEqual(lines, ['line one', 'line two', 'main: OK: cmd']);
});

test('getConfig parses "Conf \'<path>:<key>\' = \'<value>\'" lines until the OK marker', async () => {
  const { window } = await loadEditor();
  window._activeWrite = async () => {};
  const p = window.getConfig('board.conf');
  window._dispatchLine("I (267894) main: received serial command: 'get-config board.conf'");
  window._dispatchLine("Conf '/littlefs/conf/board.conf:mcu' = 'esp32s3'");
  window._dispatchLine("Conf '/littlefs/conf/board.conf:pwm_freq' = '39000'");
  window._dispatchLine("Conf '/littlefs/conf/other.conf:ignored' = 'x'");   // wrong file → skipped
  window._dispatchLine("I (267988) main: OK: get-config board.conf");

  const got = await p;
  // deepStrictEqual would trip on cross-realm Object.prototype; compare entries.
  assert.deepEqual(Object.entries(got).sort(), [['mcu','esp32s3'], ['pwm_freq','39000']].sort());
});

test('mqttBindDevice filters topics: only `pv/log/<host>`, never `/cmd` echoes', async () => {
  const { window } = await loadEditor();
  const client = window.mqtt.connect('ws://broker/', {});
  await new Promise(r => setTimeout(r, 0));   // wait for CONNACK
  await window.mqttBindDevice(client, 'fugu139C');

  // bound: subscribe was issued, activeWrite is mqttWrite; the push target is
  // committed only by a successful read (importFromDevice), not by binding
  assert.ok(client._subscribes.includes('pv/log/#'));
  assert.equal(window._activeWrite, window.mqttWrite);
  assert.equal(window._lastTransport, null);

  // capture forwarded lines via our own lineListener
  const seen = [];
  const fn = ln => seen.push(ln);
  window._lineListeners.add(fn);

  const enc = new TextEncoder();
  client.emit('message', 'pv/log/fugu139C',         enc.encode('hello\n'));   // 3-part → kept
  client.emit('message', 'pv/log/fugu139C/cmd',     enc.encode('echo\n'));    // 4-part → ignored
  client.emit('message', 'pv/log/other-device',     enc.encode('nope\n'));    // different host → ignored

  window._lineListeners.delete(fn);
  assert.deepEqual(seen, ['hello']);
});

test('mqttWrite publishes one trimmed line to pv/log/<host>/cmd', async () => {
  const { window } = await loadEditor();
  const client = window.mqtt.connect('ws://broker/', {});
  await new Promise(r => setTimeout(r, 0));
  await window.mqttBindDevice(client, 'host-x');

  await window.mqttWrite('  get-config board.conf  \r\n');
  assert.equal(client._publishes.length, 1);
  assert.equal(client._publishes[0].topic, 'pv/log/host-x/cmd');
  assert.equal(client._publishes[0].msg,   'get-config board.conf');
});

// §5 — importFromDevice hardening: retry on timeout (lost reply over MQTT QoS 0),
// but trust an OK-with-zero-keys as authoritatively absent (no wasted retries).
// The read is pipelined: every get-config goes out through activeWrite and replies are
// matched by filename on the line stream, so the stub plays the device on that stream.
test('importFromDevice retries a lost reply but treats an empty OK as absent', async () => {
  const { window } = await loadEditor();
  window.fetchHostname = async () => 'fry';
  // compress the page's wait windows (6 s + 2×2.5 s) for the permanently-lost file
  const realNow = window.performance.now.bind(window.performance);
  window.performance.now = () => realNow() * 50;

  const attempts = {};
  const reply = (file, kv) => setTimeout(() => {
    for (const [k, v] of Object.entries(kv))
      window._dispatchLine(`Conf '/littlefs/conf/${file}:${k}' = '${v}'`);
    window._dispatchLine(`I (1) main: OK: get-config ${file}`);
  }, 0);
  window._activeWrite = async (s) => {
    const file = s.trim().replace(/^get-config /, '');
    attempts[file] = (attempts[file] || 0) + 1;
    if (file === 'board.conf')  return reply(file, { mcu: 'esp32s3' });  // present
    if (file === 'limits.conf') {                                        // dropped once, recovers
      if (attempts[file] < 2) return;
      return reply(file, { hv_max: '85' });
    }
    if (file === 'coil.conf')   return;                                  // permanently lost
    reply(file, {});                                                     // genuinely absent (fast OK)
  };

  await window.importFromDevice('fry');

  const f = p => window._state.files['conf/' + p];
  // a dropped reply is recovered by the retry → real file, not a synthetic "new" tab
  assert.ok(f('limits.conf') && !f('limits.conf').isNew, 'limits.conf should recover via retry');
  // a genuinely-absent file replies fast with zero keys → exactly one attempt, no retries
  assert.equal(attempts['sensor.conf'], 1);
  // a permanently-lost file stays "not on device" and is surfaced in the status line
  assert.ok(f('coil.conf').isNew, 'coil.conf should remain synthetic after retries');
  assert.match(window.document.getElementById('serial-status').textContent,
               /timed out, skipped:.*coil\.conf/);
  // a successful read marks state for the overlay path (§1.1)
  assert.equal(window._state.fromDevice, true);
});

test('MQTT modal: Scan connects to the broker and lists devices seen on pv/log/<host>', async () => {
  const { window } = await loadEditor();
  // open the modal and fill the URL
  window.mqttModalOpen();
  window.document.getElementById('mqtt-url').value = 'ws://broker:9001';
  window.document.getElementById('mqtt-scan').click();
  // the scan interval keeps node alive until the modal closes, also when an assertion fails
  try {
    // wait for the scan client to connect and subscribe
    const subscribed = () => (window._mqttClients || []).some(c => c._subscribes.length);
    for (let t = 0; t < 200 && !subscribed(); t++) await new Promise(r => setTimeout(r, 10));
    const clients = window._mqttClients || [];
    assert.equal(clients.length, 1, 'scan should open exactly one broker connection');
    const c = clients[0];
    assert.equal(c.url, 'ws://broker:9001');
    assert.ok(c._subscribes.flat().includes('pv/log/#'), 'scan should subscribe to pv/log/#');

    // Fake two devices publishing and one /cmd echo we should ignore
    c.emit('message', 'pv/log/fry',         new TextEncoder().encode('hi\n'));
    c.emit('message', 'pv/log/flat',        new TextEncoder().encode('hi\n'));
    c.emit('message', 'pv/log/fry/cmd',     new TextEncoder().encode('echo\n'));

    // poll-tick is 0.8 s in the page; advance enough to trigger a render
    await new Promise(r => setTimeout(r, 900));
    const names = [...window.document.querySelectorAll('#mqtt-devlist .dev')]
      .map(d => d.textContent);
    assert.deepEqual(names.sort(), ['flat', 'fry']);
  } finally {
    window.mqttModalClose();
  }
});

// A first BLE write held by a pairing prompt: a hint after ~2 s, cleared on the ack; a failed write
// names the missed pairing request.
test('BLE pairing hint while the first write is pending, and in the error when it fails', async () => {
  const { firmware, bleDevice } = require('./_fakes');
  const msg = w => w.document.getElementById('drop-msg').textContent;
  const until = async (pred, ms = 6000) => { const end = Date.now() + ms;
    while (!pred()) { if (Date.now() > end) throw new Error('timeout waiting'); await new Promise(r => setTimeout(r, 20)); } };
  for (const fail of [false, true]) {
    const { window } = await loadEditor();
      const p = window.bleConnectAndImport(bleDevice(window, { fw: firmware('devB'), pair: { ms: 2600, fail } }));
    await until(() => /^Waiting for pairing: accept the Bluetooth pairing request/.test(msg(window)));
    const r = await p;
    if (!fail) {
      assert.equal(r, true);
      assert.equal(window._state.deviceName, 'devB');
      assert.doesNotMatch(msg(window), /Waiting for pairing/);
    } else {
      assert.equal(r, false);
      assert.match(msg(window), /dropped the Bluetooth link while connecting \(GATT operation failed for unknown reason\.?\)/);
      assert.match(msg(window), /pairing request was missed or timed out/);
      assert.match(msg(window), /pair_window_s/);
    }
    window.close();
  }
});

test('BLE: a quickly acknowledged first write shows no pairing hint; other link failures do not blame pairing', async () => {
  const { firmware, bleDevice } = require('./_fakes');
  const { window } = await loadEditor();
  const shown = [];
  const orig = window.showStatus;
  window.showStatus = (m, ...a) => { shown.push(m); return orig(m, ...a); };
  assert.equal(await window.bleConnectAndImport(bleDevice(window, { fw: firmware('devB') })), true);
  assert.ok(!shown.some(m => /Waiting for pairing/.test(m)));
  assert.doesNotMatch(window.bleErrText(new Error('GATT Server is disconnected.'), { name: 'fugu-devB' }), /pairing request/);
  window.close();
});
