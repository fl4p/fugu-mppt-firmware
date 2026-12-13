// A loopback broker and static-page proxy. Serve the pinned MQTT.js npm bundle at a local
// URL in both pages and the SharedWorker, keeping their original integrity checks in place.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const mqtt = require('mqtt-packet');
const { WebSocketServer } = require('ws');
const { CONF } = require('./_fake_mqtt');

const cdn = 'https://unpkg.com/mqtt@5.16.1/dist/mqtt.min.js';
const bundle = fs.readFileSync(path.join(path.dirname(require.resolve('mqtt/package.json')), 'dist/mqtt.min.js'));
const log = 'pv/log/devA';
const password = 'transient-test-password';

function matches(filter, topic) {
  const pattern = filter.split('/'), levels = topic.split('/');
  return pattern.every((part, i) => part === '#' || (i < levels.length && (part === '+' || part === levels[i])))
    && (pattern.at(-1) === '#' || pattern.length === levels.length);
}

async function startHandoffBroker(baseURL) {
  const clients = new Map(), commands = [];
  let sockets = 0, connects = 0, watts = '118.4';
  const server = http.createServer(async (req, res) => {
    try {
      if (req.url === '/mqtt.min.js') {
        res.writeHead(200, { 'Content-Type': 'application/javascript' });
        res.end(bundle);
        return;
      }
      const upstreamUrl = new URL(baseURL);
      upstreamUrl.pathname = new URL(req.url, baseURL).pathname;
      const upstream = await fetch(upstreamUrl);
      const source = await upstream.text();
      res.writeHead(upstream.status, { 'Content-Type': upstream.headers.get('content-type') || 'text/plain' });
      res.end(source.replaceAll(cdn, '/mqtt.min.js'));
    } catch (e) {
      res.writeHead(500);
      res.end(e.message);
    }
  });
  const wss = new WebSocketServer({ server });
  const send = (socket, packet) => socket.send(mqtt.generate(packet));
  function line(text) {
    for (const [socket, filters] of clients) {
      if ([...filters].some(filter => matches(filter, log)))
        send(socket, { cmd: 'publish', topic: log, payload: text + '\n' });
    }
  }
  function status() {
    line(`V=38.2/27.10 I=3.10/4.20A ${watts}W 31℃40℃ 99sps  0㎅/s CCM(H|L|Lm)=1200|1100|1100 st=↑MPPT,1 lag=120㎲ N=1000 rssi=-60`);
  }
  wss.on('connection', socket => {
    sockets++;
    const parser = mqtt.parser(), filters = new Set();
    socket.on('message', data => parser.parse(data));
    socket.on('close', () => clients.delete(socket));
    parser.on('packet', packet => {
      switch (packet.cmd) {
        case 'connect': {
          connects++;
          const ok = packet.username === 'pv' && packet.password?.toString() === password;
          send(socket, { cmd: 'connack', returnCode: ok ? 0 : 5 });
          if (ok) clients.set(socket, filters);
          else socket.close();
          break;
        }
        case 'subscribe':
          for (const sub of packet.subscriptions) filters.add(sub.topic);
          send(socket, { cmd: 'suback', messageId: packet.messageId, granted: packet.subscriptions.map(() => 0) });
          status();
          break;
        case 'unsubscribe':
          for (const topic of packet.unsubscriptions) filters.delete(topic);
          send(socket, { cmd: 'unsuback', messageId: packet.messageId });
          break;
        case 'publish': {
          if (packet.topic !== log + '/cmd') break;
          const command = packet.payload.toString().trim();
          commands.push(command);
          if (command === 'hostname') line('I (5) main: Hostname: devA');
          if (command.startsWith('get-config ')) {
            const file = command.slice('get-config '.length);
            for (const [key, value] of Object.entries(CONF[file] || {}))
              line(`I (6) main: Conf '/littlefs/conf/${file}:${key}' = '${value}'`);
          }
          line('I (6) main: OK: ' + command);
          break;
        }
        case 'pingreq': send(socket, { cmd: 'pingresp' }); break;
        case 'disconnect': socket.close(); break;
      }
    });
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  const port = server.address().port;
  return {
    origin: `http://127.0.0.1:${port}`, url: `ws://127.0.0.1:${port}`, commands, password,
    get sockets() { return sockets; },
    get connects() { return connects; },
    get active() { return clients.size; },
    status(newWatts) { watts = newWatts; status(); },
    close() {
      for (const socket of wss.clients) socket.terminate();
      wss.close();
      server.closeAllConnections();
      return new Promise(resolve => server.close(resolve));
    },
  };
}

module.exports = { startHandoffBroker };
