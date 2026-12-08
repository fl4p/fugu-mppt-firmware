// FuguLink: UI-independent console link to a Fugu converter over Web Serial, Web Bluetooth (NUS), MQTT or the
// setup portal's HTTP routes.
// Commands complete on the firmware's "OK: <cmd>" / "ERR: <cmd>" line (secrets masked, see maskSecrets).
// The helpers take an io {write(str) → Promise, listeners: Set<fn(line)>}; FuguLink.create() builds one per link.
(function (g) {
"use strict";

const NUS = {
  svc: "6e400001-b5a3-f393-e0a9-e50e24dcca9e",
  rx:  "6e400002-b5a3-f393-e0a9-e50e24dcca9e",   // write (client -> device)
  tx:  "6e400003-b5a3-f393-e0a9-e50e24dcca9e",   // notify (device -> client)
};
const MQTT_LOG_ROOT = "pv/log/";
const MQTT_CDN = "https://unpkg.com/mqtt@5.16.1/dist/mqtt.min.js";
// a get-config line, prefixed by an ESP log tag: I (941282) main: Conf '/littlefs/conf/board.conf:mcu' = 'esp32s3'
const CONF_LINE = /Conf '\/littlefs\/conf\/([^:']+):([^']+)' = '(.*)'\s*$/;

const escapeRe = s => s.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
const stripAnsi = s => s.replace(/\x1b\[[0-9;]*[A-Za-z]/g, "");
const sleep = ms => new Promise(r => setTimeout(r, ms));
// io.write(str) called synchronously (a throw becomes a rejection)
const send = (io, str) => { try { return Promise.resolve(io.write(str)); } catch(e){ return Promise.reject(e); } };

// The firmware's masked form of a console line (src/console/con_guard.h secretCut).
const isSecretKey = k => /pass|psk|key|secret|token|cred/i.test(k);
function maskSecrets(s){
  const k = s.replace(/^[#\s]+/, ""), m = k.match(/^([^=\s]*)\s*=/);
  if (m && isSecretKey(m[1])) return s.slice(0, s.length-k.length+m[0].length)+"***";
  let cut = -1;
  const w = s.match(/wifi-add|wifi[ \t]+add[ \t]/i);
  if (w){ const c = s.indexOf(":", w.index+w[0].length); if (c >= 0) cut = c+1; }
  const u = s.indexOf("://");
  if (u >= 0 && s.indexOf("@", u+3) >= 0 && (cut < 0 || u+3 < cut)) cut = u+3;
  const re = /[^ \t]+/g; let t, first = true;
  while ((t = re.exec(s))){
    if (first){ first = false; continue; }
    const e = t[0].indexOf("=");
    if (!isSecretKey(e >= 0 ? t[0].slice(0, e) : t[0])) continue;
    let v = t.index + (e >= 0 ? e+1 : t[0].length);
    if (e < 0) while (s[v]===" " || s[v]==="\t") v++;
    if (v < s.length && (cut < 0 || v < cut)) cut = v;
    break;
  }
  return cut < 0 ? s : s.slice(0, cut)+"***";
}

// Bytes (or text) in, one emit(line) per complete line. One streaming decoder, so a UTF-8 glyph split
// across two chunks survives.
function lineSplitter(emit){
  let buf = "", dec = new TextDecoder();
  return {
    feed(v){
      buf += typeof v === "string" ? v : dec.decode(v, {stream:true});
      let i;
      while ((i = buf.indexOf("\n")) >= 0){
        const ln = buf.slice(0, i).replace(/\r$/, "");
        buf = buf.slice(i+1);
        emit(ln);
      }
    },
    reset(){ buf = ""; dec = new TextDecoder(); },
  };
}

// The completion marker of cmd, plain or masked: the whole line (after stripAnsi), less a "> " prompt and the
// "I (<ms>) main: " prefix of older firmware, so a printed payload ending in "OK: <cmd>" never matches.
const MARK_PRE = "^\\s*(?:>\\s*)*(?:[IWE] \\(\\d+\\) )?(?:main: )?";
function markerRe(cmd){
  const c = cmd.trim();
  return new RegExp(MARK_PRE+"(OK|ERR): (?:"+escapeRe(c)+"|"+escapeRe(maskSecrets(c))+")\\s*$");
}

// Send cmd; resolve {ok, err, lines, timeout, error} at its OK/ERR marker. lines: every line seen meanwhile.
// err: on ERR the warning/error log lines before the marker (the firmware logs the reason first), else the last
// other line, else the marker; "timeout" after timeout ms; the write error's message. onRx(line) === true completes with ok.
function command(io, cmd, {timeout = 4000, onRx} = {}){
  const mark = markerRe(cmd), lines = [];
  return new Promise(resolve => {
    const fin = r => { clearTimeout(timer); io.listeners.delete(onLine); r.lines = lines; resolve(r); };
    const onLine = ln => {
      if (onRx && onRx(ln) === true){ fin({ok:true, err:null}); return; }
      const m = stripAnsi(ln).match(mark);
      if (!m){ lines.push(ln); return; }
      if (m[1] === "OK"){ fin({ok:true, err:null}); return; }
      const ls = lines.map(stripAnsi).filter(l => !/^V=|\bst=/.test(l)), ew = ls.filter(l => /^[EW] \(\d+\)/.test(l));
      fin({ok:false, err:(ew.length ? ew.map(l => l.replace(/^[EW] \(\d+\) [^:]*:\s*/, "")).join("; ") : ls.pop()) || stripAnsi(ln).trim()});
    };
    const timer = setTimeout(() => fin({ok:false, err:"timeout", timeout:true}), timeout);
    io.listeners.add(onLine);
    send(io, cmd+"\r\n").catch(e => fin({ok:false, err:String(e && e.message || e), error:e}));
  });
}

// `get-config <file>` → {key: value} (secret values read "***"); rejects on timeout or a failed write.
function getConfig(io, file, timeout = 3000){
  const mark = markerRe("get-config "+file);
  return new Promise((resolve, reject) => {
    const kv = {};
    const done = () => { clearTimeout(timer); io.listeners.delete(onLine); };
    const onLine = ln => {
      const m = ln.match(CONF_LINE);
      if (m && m[1] === file){ kv[m[2]] = m[3]; return; }
      if ((mark.exec(stripAnsi(ln)) || [])[1] === "OK"){ done(); resolve(kv); }
    };
    const timer = setTimeout(() => { done(); reject(new Error("timeout")); }, timeout);
    io.listeners.add(onLine);
    send(io, "get-config "+file+"\r\n").catch(e => { done(); reject(e); });
  });
}

// `hostname` → name, or null without a reply. The reply timeout starts once the write is acknowledged: a
// first BLE write can wait on an OS pairing prompt. onPending(true) after pendingMs of a pending write,
// onPending(false) when it completes. Rejects on a failed write.
function hostname(io, {timeout = 2500, pendingMs = 2000, onPending} = {}){
  return new Promise((resolve, reject) => {
    let name = null, wrote = false, timer = null, pend = false;
    const hint = onPending && setTimeout(() => { pend = true; onPending(true); }, pendingMs);
    const unhint = () => { clearTimeout(hint); if (pend){ pend = false; onPending(false); } };
    const done = () => { clearTimeout(timer); io.listeners.delete(onLine); };
    const finish = () => { if (wrote && name !== null){ done(); resolve(name); } };
    const onLine = ln => { const m = ln.match(/Hostname:\s*(.+?)\s*$/); if (m){ name = m[1]; finish(); } };
    io.listeners.add(onLine);
    send(io, "hostname\r\n").then(() => {
      unhint(); wrote = true;
      timer = setTimeout(() => { done(); resolve(null); }, timeout);
      finish();
    }, e => { clearTimeout(hint); done(); reject(e); });
  });
}

// Serial: read lines from an open port while alive(); re-acquires the reader after a recoverable error.
// onReader(reader) hands out the current reader so the caller can cancel it.
async function serialRead(port, alive, emit, onReader){
  const sp = lineSplitter(emit);
  while (port.readable && alive()){
    const reader = port.readable.getReader();
    if (onReader) onReader(reader);
    try {
      while (true){
        const {value, done} = await reader.read();
        if (done) break;
        sp.feed(value);
      }
    } catch(_){ /* recoverable: re-acquire */ }
    finally { try { reader.releaseLock(); } catch(_){} }
  }
}
function serialWriter(port){
  return async str => {
    const w = port.writable.getWriter();
    try { await w.write(new TextEncoder().encode(str)); }
    finally { w.releaseLock(); }
  };
}

// BLE: write in 20-byte chunks with response (an unencrypted write's ATT error is what triggers pairing).
function bleWriter(rx){
  return async str => {
    const data = new TextEncoder().encode(str);
    for (let off = 0; off < data.length; off += 20){
      const s = data.slice(off, off+20);
      if (rx.writeValueWithResponse) await rx.writeValueWithResponse(s); else await rx.writeValue(s);
    }
  };
}
// gatt.connect + NUS discovery, retried (the first try often fails on Chrome/macOS). onRetry(i, n, e).
async function bleDiscover(device, attempts = 4, onRetry){
  let last;
  for (let i = 1; i <= attempts; i++){
    try {
      const server = await device.gatt.connect();
      const svc = await server.getPrimaryService(NUS.svc);
      return { server, rx: await svc.getCharacteristic(NUS.rx), tx: await svc.getCharacteristic(NUS.tx) };
    } catch(e){
      last = e;
      try { device.gatt.disconnect(); } catch(_){}
      if (i < attempts){ if (onRetry) onRetry(i, attempts, e); await sleep(500*i); }
    }
  }
  throw last;
}

// mqtt.js: opts.mqtt, the page's global, else loaded from the CDN on first use.
function mqttLib(lib){
  if (lib || g.mqtt) return Promise.resolve(lib || g.mqtt);
  return new Promise((res, rej) => {
    const s = document.createElement("script");
    s.src = MQTT_CDN; s.crossOrigin = "anonymous";
    s.onload = () => g.mqtt ? res(g.mqtt) : rej(new Error("mqtt.js did not load"));
    s.onerror = () => rej(new Error("could not load mqtt.js"));
    document.head.appendChild(s);
  });
}

// A link: connect(kind, opts) with kind "serial" (opts.port, else the chooser), "ble" (opts.device, else
// the chooser), "mqtt" (opts {url, user, pass, device, mqtt}) or "http" (opts {base, retryMs}: the setup
// portal, POST /cmd and GET /log). onLine / onDisconnect return an unsubscribe.
function create(){
  const listeners = new Set(), downs = new Set();
  let write = null, close = null, kind = null;
  const emit = ln => listeners.forEach(fn => fn(ln));
  const io = { listeners, write: s => write ? write(s) : Promise.reject(new Error("not connected")) };
  const dropped = why => { if (!write) return; write = null; close = null; downs.forEach(fn => fn(why)); };

  async function openSerial(opts){
    const port = opts.port || await navigator.serial.requestPort();
    await port.open({ baudRate: opts.baud || 115200 });
    let reader = null, alive = true;
    serialRead(port, () => alive, emit, r => { reader = r; }).then(() => { if (alive) dropped("serial port closed"); });
    write = serialWriter(port);
    close = async () => { alive = false; try { if (reader) await reader.cancel(); } catch(_){} try { await port.close(); } catch(_){} };
    return port;
  }
  async function openBle(opts){
    const dev = opts.device || await navigator.bluetooth.requestDevice({ filters:[{services:[NUS.svc]}], optionalServices:[NUS.svc] });
    const { server, rx, tx } = await bleDiscover(dev, opts.attempts, opts.onRetry);
    const sp = lineSplitter(emit), onVal = e => sp.feed(e.target.value);
    const onGone = () => dropped("Bluetooth link lost");
    await tx.startNotifications();
    tx.addEventListener("characteristicvaluechanged", onVal);
    if (dev.addEventListener) dev.addEventListener("gattserverdisconnected", onGone);
    write = bleWriter(rx);
    close = async () => {
      if (dev.removeEventListener) dev.removeEventListener("gattserverdisconnected", onGone);
      try { tx.removeEventListener("characteristicvaluechanged", onVal); await tx.stopNotifications(); } catch(_){}
      try { if (server.connected) server.disconnect(); } catch(_){}
    };
    return dev;
  }
  async function openMqtt(opts){
    const lib = await mqttLib(opts.mqtt);
    const c = await new Promise((res, rej) => {
      const c = lib.connect(opts.url, { username: opts.user || undefined, password: opts.pass || undefined,
        reconnectPeriod: 0, connectTimeout: 5000 });
      c.once("connect", () => res(c));
      c.once("error", e => { try { c.end(true); } catch(_){} rej(e); });
      c.once("close", () => rej(new Error("connection to "+opts.url+" closed")));
    });
    const topic = MQTT_LOG_ROOT + opts.device, sp = lineSplitter(emit);
    c.on("message", (t, p) => { if (t === topic) sp.feed(p); });
    c.on("close", () => dropped("MQTT connection closed"));
    c.subscribe(topic, {qos:0});
    write = str => new Promise((res, rej) => {
      const cmd = str.replace(/[\r\n]+$/, "").trim();
      if (!cmd){ res(); return; }
      c.publish(topic+"/cmd", cmd, {qos:0}, e => e ? rej(e) : res());
    });
    close = async () => { try { c.end(true); } catch(_){} };
    return c;
  }
  // /log streams from a byte offset; a dropped stream reopens there, so no line is lost or repeated
  async function openHttp(opts){
    const base = opts.base || "", sp = lineSplitter(emit);
    let off = null, alive = true, ctl = null;
    const open = async () => {
      ctl = new AbortController();
      const r = await fetch(base + "/log" + (off === null ? "" : "?from=" + off), {signal:ctl.signal, cache:"no-store"});
      if (!r.ok || !r.body) throw new Error("log stream: HTTP " + r.status);
      const o = +r.headers.get("X-Log-Offset") >>> 0;
      if (off !== null && o !== off) sp.reset();   // lost bytes, or a new boot
      off = o;
      return r.body.getReader();
    };
    let rd = await open();
    (async () => {
      while (alive){
        try { for (let v; !(v = await rd.read()).done;){ off = (off + v.value.length) >>> 0; sp.feed(v.value); } } catch(_){}
        while (alive){ await sleep(opts.retryMs || 1000); try { if (alive) rd = await open(); break; } catch(_){} }
      }
    })();
    write = async str => {
      const cmd = str.replace(/[\r\n]+$/, "").trim();
      if (!cmd) return;
      const r = await fetch(base + "/cmd", {method:"POST", headers:{"X-Fugu":"1"}, body:cmd});   // the device refuses /cmd without it
      if (!r.ok) throw new Error("HTTP " + r.status);
    };
    close = async () => { alive = false; try { ctl.abort(); } catch(_){} };
    return base;
  }

  return {
    io,
    get kind(){ return kind; },
    get connected(){ return !!write; },
    onLine(fn){ listeners.add(fn); return () => listeners.delete(fn); },
    onDisconnect(fn){ downs.add(fn); return () => downs.delete(fn); },
    async connect(k, opts = {}){
      await this.close();
      const open = {serial: openSerial, ble: openBle, mqtt: openMqtt, http: openHttp}[k];
      if (!open) throw new Error("unknown transport "+k);
      kind = k;
      return open(opts);
    },
    async close(){ const c = close; write = null; close = null; if (c) await c(); },
    command: (cmd, o) => command(io, cmd, o),
    getConfig: (file, o) => getConfig(io, file, o && o.timeout),
    hostname: o => hostname(io, o),
  };
}

g.FuguLink = { NUS, MQTT_LOG_ROOT, CONF_LINE, isSecretKey, maskSecrets, stripAnsi, escapeRe, lineSplitter, markerRe,
  command, getConfig, hostname, serialRead, serialWriter, bleWriter, bleDiscover, mqttLib, create };
})(typeof window !== "undefined" ? window : globalThis);
