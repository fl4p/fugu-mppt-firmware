// One MQTT.js client per broker and credential pair, shared by same-origin pages.
"use strict";
const MQTT_URL = "https://unpkg.com/mqtt@5.16.1/dist/mqtt.min.js";
const MQTT_INTEGRITY = "sha384-ilRYg/zm2XqUafLvBoGVk40UfNRnvUkYMy+e/JPo4YgsFR6X9Q3jYEkqFQXquX4r";
const sessions = new Map();
let library;

async function loadLibrary() {
  const response = await fetch(MQTT_URL, {integrity:MQTT_INTEGRITY, credentials:"omit"});
  if (!response.ok) throw new Error("Could not load MQTT.js");
  const script = URL.createObjectURL(new Blob([await response.arrayBuffer()], {type:"text/javascript"}));
  try { importScripts(script); } finally { URL.revokeObjectURL(script); }
  if (!self.mqtt?.connect) throw new Error("MQTT.js unavailable");
}

function matches(filter, topic) {
  const levels = filter.split("/"), parts = topic.split("/");
  if (topic.startsWith("$") && ["#", "+"].includes(levels[0])) return false;
  for (let i = 0; i < levels.length; i++) {
    if (levels[i] === "#") return true;
    if (i >= parts.length || (levels[i] !== "+" && levels[i] !== parts[i])) return false;
  }
  return parts.length === levels.length;
}

function notify(session, event) {
  for (const peer of session.peers) peer.port.postMessage({type:"event", ...event});
}

function newSession(url, options) {
  const token = Array.from(crypto.getRandomValues(new Uint8Array(24)), n => n.toString(16).padStart(2, "0")).join("");
  const client = self.mqtt.connect(url, {...options, timerVariant:"native"});
  const session = {url, token, username:options.username, password:options.password, client, peers:new Set()};
  sessions.set(token, session);
  client.on("connect", packet => notify(session, {name:"connect", session:token, args:[packet]}));
  for (const name of ["reconnect","close","offline","packetreceive"]) {
    client.on(name, () => notify(session, {name}));
  }
  client.on("error", err => notify(session, {name:"error", message:err.message, code:err.code}));
  client.on("message", (topic, bytes, packet) => {
    const event = {type:"event", name:"message", args:[topic, bytes, {retain:packet.retain, qos:packet.qos, dup:packet.dup}]};
    for (const peer of session.peers) {
      if ([...peer.filters].some(f => matches(f, topic))) peer.port.postMessage(event);
    }
  });
  return session;
}

function attach(peer, {url, options, sharedSession}) {
  let session;
  if (sharedSession) {
    session = sessions.get(sharedSession);
    if (!session || session.url !== url ||
        (options.username !== undefined && session.username !== options.username) ||
        (options.password !== undefined && session.password !== options.password)) {
      throw Object.assign(new Error("The shared MQTT session is unavailable"), {code:"SHARED_SESSION_UNAVAILABLE"});
    }
  } else {
    session = [...sessions.values()].find(s => s.url === url &&
      s.username === options.username && s.password === options.password) || newSession(url, options);
  }
  peer.session = session;
  peer.retry = options.reconnectPeriod ?? 1000;
  session.peers.add(peer);
  updateRetry(session);
  if (session.client.connected) peer.port.postMessage({type:"event", name:"connect", session:session.token});
}

function updateRetry(session) {
  const intervals = [...session.peers].map(p => p.retry).filter(n => n > 0);
  session.client.options.reconnectPeriod = intervals.length ? Math.min(...intervals) : 0;
}

function removeFilters(peer, filters, done) {
  const session = peer.session;
  const unused = filters.filter(f => {
    const removed = peer.filters.delete(f);
    return removed && ![...session.peers].some(other => other.filters.has(f));
  });
  if (unused.length) session.client.unsubscribe(unused, done);
  else done();
}

function detach(peer) {
  const session = peer.session;
  if (session) {
    session.peers.delete(peer);
    if (session.peers.size) {
      updateRetry(session);
      removeFilters(peer, [...peer.filters], () => {});
    } else {
      sessions.delete(session.token);
      session.client.end(true);
    }
    peer.session = null;
  }
  peer.port.close();
}

function handle(peer, m) {
  const reply = (error, result) => {
    if (m.id && peer.session) peer.port.postMessage({type:"reply", id:m.id, error:error?.message, result});
  };
  try {
    if (m.action === "end") { detach(peer); return; }
    if (m.action === "attach") { if (!peer.session) attach(peer, m); return; }
    const client = peer.session.client;
    if (m.action === "reconnect") { if (!client.connected) client.reconnect(); return; }
    if (m.action === "publish") { client.publish(...m.args, reply); return; }
    const [topics, options = {}] = m.args;
    const filters = Array.isArray(topics) ? topics : [topics];
    if (m.action === "unsubscribe") { removeFilters(peer, filters, reply); return; }
    if (m.action === "subscribe") {
      // MQTT 3.1.1 does not identify a live retained update as retained. Ask the
      // broker for its current retained values whenever a logical client subscribes.
      const subscriptions = Object.create(null);
      subscriptions.resubscribe = true;
      for (const f of filters) {
        subscriptions[f] = {qos:options.qos ?? 0};
        peer.filters.add(f);
      }
      client.subscribe(subscriptions, reply);
    }
  } catch (e) {
    if (m.id) reply(e);
    else peer.port.postMessage({type:"fatal", message:e.message, code:e.code});
  }
}

self.onconnect = ({ports:[port]}) => {
  const peer = {port, session:null, filters:new Set()};
  port.onmessage = ({data}) => handle(peer, data);
  port.addEventListener("close", () => detach(peer));
  // A transient CDN failure may recover on the next page's attempt.
  library ||= loadLibrary().catch(e => { library = null; throw e; });
  library.then(() => port.postMessage({type:"ready"}), () => port.postMessage({type:"unavailable"}));
};
