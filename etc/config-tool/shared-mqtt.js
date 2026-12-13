// The dashboard and editor each own a logical MQTT client. Their same-origin
// SharedWorker owns the socket. file: pages and browsers without workers use MQTT.js directly.
(() => {
  "use strict";
  const workerUrl = new URL("mqtt-worker.js", document.currentScript?.src || location.href);
  const clients = new Set();
  window.addEventListener("pagehide", event => {
    if (!event.persisted) for (const client of clients) client.end(true);
  });

  function sessionError() {
    return Object.assign(new Error("The shared MQTT session is unavailable"), {code:"SHARED_SESSION_UNAVAILABLE"});
  }

  function connect(url, {sharedSession, ...options} = {}) {
    let worker;
    if (location.protocol !== "file:" && window.SharedWorker) {
      try { worker = new SharedWorker(workerUrl.href, "fugu-mqtt-v1"); } catch (_) {}
    }
    if (!worker && !sharedSession) return window.mqtt.connect(url, options);

    const handlers = new Map(), pending = new Map(), queue = [];
    let direct, ready = false, ended = false, brokerAnswered = false, nextId = 0, timer;
    function emit(name, ...args) {
      for (const fn of [...(handlers.get(name) || [])]) fn(...args);
    }
    function invoke(action, args, callback) {
      if (ended) { callback?.(new Error("MQTT client closed")); return client; }
      if (direct) { direct[action](...args, ...(callback ? [callback] : [])); return client; }
      const id = callback ? ++nextId : 0;
      if (callback) pending.set(id, callback);
      const message = {action, args, id};
      if (ready) worker.port.postMessage(message);
      else queue.push(message);
      return client;
    }
    function optional(action, args) {
      const callback = typeof args.at(-1) === "function" ? args.pop() : null;
      return invoke(action, args, callback);
    }
    const client = {
      connected:false, sharedSession:null,
      on(name, fn) {
        if (!handlers.has(name)) handlers.set(name, []);
        handlers.get(name).push(fn);
        return this;
      },
      once(name, fn) {
        const once = (...args) => { this.off(name, once); fn(...args); };
        once.original = fn;
        return this.on(name, once);
      },
      off(name, fn) {
        handlers.set(name, (handlers.get(name) || []).filter(f => f !== fn && f.original !== fn));
        return this;
      },
      removeAllListeners(name) { if (name) handlers.delete(name); else handlers.clear(); return this; },
      publish(...args) { return optional("publish", args); },
      subscribe(...args) { return optional("subscribe", args); },
      unsubscribe(...args) { return optional("unsubscribe", args); },
      reconnect() { return invoke("reconnect", []); },
      end(force) {
        if (ended) return this;
        ended = true;
        clearTimeout(timer);
        clients.delete(this);
        this.connected = false;
        this.sharedSession = null;
        if (worker) { worker.port.postMessage({action:"end"}); worker.port.close(); }
        if (direct) direct.end(force);
        for (const cb of pending.values()) cb(new Error("MQTT client closed"));
        pending.clear();
        queue.length = 0;
        return this;
      }
    };
    clients.add(client);

    function failed(error) {
      client.end(true);
      emit("error", error);
      emit("close");
    }
    function fallback() {
      if (ended || ready || direct) return;
      clearTimeout(timer);
      if (worker) { worker.port.postMessage({action:"end"}); worker.port.close(); worker = null; }
      if (sharedSession) { failed(sessionError()); return; }
      try { direct = window.mqtt.connect(url, options); }
      catch (e) { failed(e); return; }
      for (const name of ["connect","close","reconnect","offline","message","packetreceive","error"]) {
        direct.on(name, (...args) => {
          if (ended) return;
          client.connected = direct.connected;
          emit(name, ...args);
        });
      }
      for (const {action, args, id} of queue.splice(0)) {
        const cb = pending.get(id);
        pending.delete(id);
        invoke(action, args, cb);
      }
    }
    if (!worker) { queueMicrotask(fallback); return client; }
    worker.onerror = () => {
      if (ended || !worker) return;
      if (ready) failed(new Error("MQTT worker stopped"));
      else fallback();
    };
    worker.port.onmessage = ({data:m}) => {
      if (ended || !worker) return;
      if (m.type === "unavailable") { fallback(); return; }
      if (m.type === "ready") {
        clearTimeout(timer);
        ready = true;
        worker.port.postMessage({action:"attach", url, options, sharedSession});
        for (const op of queue.splice(0)) worker.port.postMessage(op);
      } else if (m.type === "fatal") {
        failed(Object.assign(new Error(m.message), {code:m.code}));
      } else if (m.type === "reply") {
        const cb = pending.get(m.id);
        pending.delete(m.id);
        cb?.(m.error ? new Error(m.error) : null, m.result);
      } else if (m.type === "event") {
        // Chromium may restrict a self-signed WSS exception to documents.
        // On a socket that closed before any MQTT response, try this page's
        // normal certificate context once. Broker refusals remain authoritative.
        if (m.name === "packetreceive" || m.name === "connect") brokerAnswered = true;
        if (m.name === "close" && !brokerAnswered && !sharedSession && /^wss:/i.test(url)) {
          ready = false;
          fallback();
          return;
        }
        if (m.name === "connect") { client.connected = true; client.sharedSession = m.session; }
        if (m.name === "close" || m.name === "offline") client.connected = false;
        if (m.name === "error") emit("error", Object.assign(new Error(m.message), {code:m.code}));
        else if (m.name === "message") {
          const [topic, bytes, packet] = m.args;
          // MQTT.js normally supplies a Buffer. Keep its UTF-8 toString for discovery.
          bytes.toString = () => new TextDecoder().decode(bytes);
          emit("message", topic, bytes, packet);
        } else emit(m.name, ...(m.args || []));
      }
    };
    timer = setTimeout(fallback, 5000);
    return client;
  }
  window.SharedMqtt = {connect};
})();
