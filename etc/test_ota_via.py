#!/usr/bin/env python3
"""Host tests for etc/ota.py's --via transports, targets, bootloader verify and the ota_mqtt.py shim; no device.
Run: .venv/bin/python3 etc/test_ota_via.py"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.modules.setdefault("serial", types.ModuleType("serial"))

import ota as M  # noqa: E402
import ota_mqtt  # noqa: E402
from etc.fugu.console import Reply  # noqa: E402

ETC = os.path.dirname(os.path.abspath(__file__))
OLD = ('reset reason: SW\nrunning: ota_0 @0x10000 (1920KB)  rollback=VALID\n'
       'uptime: 9000 s, app fugu-firmware v1.0 fry-110-gaaaaaaa (built Nov 1 2026 10:00:00, IDF v6.0.3)\n'
       'bootloader: idf v6.0.3 v1, Nov 1 2026, len 1, sha {sha}').splitlines()
IMAGE = dict(project='fugu-firmware', version='fry-120-geecc43a', date='Nov 12 2026', time='10:00:00')


def quiet():
    return contextlib.redirect_stdout(io.StringIO())


class FakeDev:
    """Console of a device named `host`: canned replies, every command sent in `sent`."""

    def __init__(self, host='fry', boots=None, bl_reply=None, bl_sha='00'):
        self.host, self.sent, self.closed = host, [], False
        self.boots = list(boots or [])
        self.bl_reply, self.bl_sha = bl_reply, bl_sha

    def command(self, cmd, timeout=None):
        self.sent.append(cmd)
        if cmd == 'hostname':
            return Reply([f'Hostname: {self.host}'], ok=True)
        if cmd == 'bootinfo':
            if len(self.boots) > 1:
                return self.boots.pop(0)
            return self.boots[0] if self.boots else Reply([l.format(sha=self.bl_sha) for l in OLD], ok=True)
        if cmd.startswith('ota bootloader '):
            return self.bl_reply if self.bl_reply is not None else Reply(ok=True)
        return Reply(ok=True)

    def close(self):
        self.closed = True


def args(**kw):
    a = dict(via='ip', wait=1, force=False, dry_run=False, check=[], match=None, bootloader=False, verify=True,
             retries=0, retry_backoff=[0.0], who='test', bin_sha='ab' * 32, dirt=[], snap=None, yes=False,
             lock_wait=0.0, ignore_device_lock=False, would_refuse=False, tools_refused=False, relay='never',
             src=None, broker='b', allow_dirty=False, no_driver_check=True, allow_driver_change=False,
             img='/nonexistent', bin='/nonexistent')
    a.update(kw)
    return NS(**a)


class Locks:
    def __init__(self):
        self.taken = []

    def take(self, name, note):
        self.taken.append(name)
        return True

    def release(self, *n):
        pass


class Server:
    url = 'http://10.0.0.1:9000/x.bin'

    def stage(self):
        return self.url

    def status(self):
        return 'up'


class Servers:
    def __init__(self):
        self.picked = 0

    def pick(self, a, con):
        self.picked += 1
        return Server()


class ViaTransport(unittest.TestCase):
    def test_each_via_builds_its_transport(self):
        made = {}
        for cls in ('ExactMqtt', 'SocketTransport', 'SerialTransport'):
            made[cls] = patch.object(M, cls, side_effect=lambda *a, _c=cls, **k: (_c, a, k))
        with made['ExactMqtt'] as mq, made['SocketTransport'] as so, made['SerialTransport'] as se:
            env = {'MQTT_USER': 'u', 'MQTT_PASS': 'p'}
            with patch.dict(os.environ, env):
                M.open_transport(NS(via='mqtt', host='127.0.0.1', mport=1999, wait=7), 'fry', None)
            M.open_transport(NS(via='ip'), 'fry', ('192.168.1.5', 2323))
            M.open_transport(NS(via='serial', baud=921600), None, '/dev/cu.x')
        mq.assert_called_once_with('127.0.0.1', port=1999, username='u', password='p', device='fry',
                                   discover_timeout=7)
        so.assert_called_once_with('192.168.1.5', port=2323, timeout=5)
        se.assert_called_once_with('/dev/cu.x', baud=921600, timeout=0.2)

    def test_link_console_settings(self):
        got = []
        with patch.object(M, 'open_transport', lambda *a: 't'), \
                patch.object(M, 'Console', lambda t, **k: got.append(k) or NS(close=lambda: None)):
            M.Link(NS(via='ip'), 'fry', ('h', 23), None)
            M.Link(NS(via='serial'), 'fry', '/dev/x', None)
            M.Link(NS(via='mqtt'), 'fry', None, None)
        self.assertEqual([(k['eol'], k['wait_banner']) for k in got], [('\n', True), ('\r\n', False), ('\r\n', False)])

    def test_rejoin_reopens_a_dead_link_after_ota_only(self):
        class Con:
            def __init__(self, alive=True, host='fry'):
                self.alive, self.closed, self.host = alive, False, host

            def is_alive(self):
                return self.alive

            def command(self, cmd, timeout=None):
                if not self.alive:
                    raise ConnectionError('closed')
                return Reply([f'Hostname: {self.host}' if cmd == 'hostname' else 'x'], ok=True)

            def close(self):
                self.closed = True
        opened = [Con(alive=False)]
        with patch.object(M.Link, '_open', lambda self: opened[-1]), patch.object(M.time, 'sleep'):
            link = M.Link(NS(via='ip'), 'fry', ('h', 23), None)
            self.assertRaises(ConnectionError, link.command, 'bootinfo')  # before `ota`: a lost link is an error
            link.rejoin = True
            opened.append(Con())
            self.assertTrue(link.command('bootinfo').ok)
            self.assertTrue(opened[0].closed)

            def down(self):
                raise ConnectionRefusedError('rebooting')
            link.con.alive = False
            with patch.object(M.Link, '_open', down):
                self.assertTrue(link.command('bootinfo').dropped)  # a rebooting device: no reply, no traceback
            link.con.alive = False
            opened.append(Con(host='flat'))  # the port now reaches another device
            with patch.object(M.Link, '_open', lambda self: opened[-1]):
                self.assertTrue(link.command('bootinfo').dropped)
            mq = M.Link.__new__(M.Link)
            mq.args, mq.rejoin, mq.con = NS(via='mqtt'), True, Con(alive=False)
            self.assertRaises(ConnectionError, mq.command, 'bootinfo')  # mqtt keeps raising (relink path)


class AttemptReopen(unittest.TestCase):
    def test_dead_link_is_reopened_before_ota_is_sent(self):
        # a failed try rebooted the device: the retry must not write `ota` into the dead link
        order = []
        link = M.Link.__new__(M.Link)
        link.args, link.name, link.rejoin, link.reopened = NS(via='ip'), 'fry', False, 0
        link.con = NS(is_alive=lambda: False, close=lambda: order.append('close'))
        fresh = NS(is_alive=lambda: True, close=lambda: None,
                   command=lambda c, timeout=None: Reply(['Hostname: fry' if c == 'hostname' else
                                                          'uptime: 1 s'], ok=True))
        with patch.object(M.Link, '_open', lambda self: order.append('open') or fresh), \
                patch.object(M, 'run_ota', lambda con, cmd, **k: order.append(('ota', con is fresh)) or
                             ('failed', [], 1)), patch.object(M.time, 'sleep'), quiet():
            M.attempt(NS(via='ip', cur='fry', silence=1, reboot_timeout=0, img=__file__), link, M.Tap(),
                      'http://h/x.bin', IMAGE, dict(uptime=1, version='old'))
        self.assertEqual(order[:3], ['close', 'open', ('ota', True)])


class AttemptUpdateFailed(unittest.TestCase):
    def test_device_failure_line_is_the_reason_not_a_rollback(self):
        # bench139c 2026-12-15: ESP_ERR_HTTP_CONNECT, then the radio-release reboot; reported as "(rollback?)"
        fail = 'E (71964) ota: update failed: ESP_ERR_HTTP_CONNECT at 0 % (0/0 B) after 10.0 s, old image kept'
        before = M.parse_bootinfo([l.format(sha='00') for l in OLD])
        after = Reply([l.format(sha='00').replace('9000 s', '20 s') for l in OLD], ok=True)
        dev = FakeDev(boots=[after])
        with patch.object(M, 'run_ota', lambda con, cmd, **k: ('failed', [fail], 0)), \
                patch.object(M.time, 'sleep'), quiet():
            res, text, info, _ = M.attempt(NS(via='serial', cur='fry', silence=1, reboot_timeout=5, img=__file__),
                                           dev, M.Tap(), 'http://h/x.bin', dict(IMAGE, version=before['version']),
                                           before)
        self.assertEqual(res, 'failed')
        self.assertIn('download failed on the device (ESP_ERR_HTTP_CONNECT at 0 %', text)
        self.assertIn('rebooted into the running image', text)
        self.assertNotIn('rollback', text)
        dev = FakeDev(boots=[Reply([l.format(sha='00') for l in OLD], ok=True)])  # no BLE release: no reboot
        with patch.object(M, 'run_ota', lambda con, cmd, **k: ('failed', [fail], 0)), \
                patch.object(M.time, 'sleep'), quiet():
            res, text, _, _ = M.attempt(NS(via='serial', cur='fry', silence=1, reboot_timeout=5, img=__file__),
                                        dev, M.Tap(), 'http://h/x.bin', IMAGE, before)
        self.assertEqual((res, text), ('failed', 'download failed on the device (ESP_ERR_HTTP_CONNECT at 0 % '
                                                 '(0/0 B) after 10.0 s)'))


class VerifyIp(unittest.TestCase):
    def test_reconnect_window_counts_as_a_gap(self):
        # telnet: no lines from `OTA Succeed` until the link came back 90 s later
        boot = [l.replace('uptime: 7 s', 'uptime: 200 s') for l in OLD]
        boot = [l.replace('fry-110-gaaaaaaa', IMAGE['version']).replace('Nov 1 2026', 'Nov 12 2026') for l in boot]
        con = NS(command=lambda c, timeout=None: Reply(boot, ok=True), reopened=1)
        tap = M.Tap()
        t = M.time.monotonic()
        tap.append((t - 200, 'I (16944) ota: OTA Succeed, Rebooting...'))
        tap.extend((t - 110 + k, 'V=60.0/27.0 I=1.0/2.0A 54.0W st=MPPT') for k in range(0, 110, 3))
        a = NS(via='ip', valid_timeout=5, watch=0, cur='fry', relay_log='x')
        with quiet():
            ok, text = M.verify(a, con, tap, IMAGE, t - 205)
        self.assertFalse(ok)
        self.assertIn('UNVERIFIED', text)


class NameInjection(unittest.TestCase):
    """A device name reaches the relay host's shell (relay_log): only hostname characters may pass."""
    BAD = 'fry; touch /tmp/x'

    def test_invalid_names_refused_where_targets_are_taken(self):
        base = dict(via='mqtt', name=None, match=None, ip=None, serial_port=None, host='h', mport=1)
        with quiet():
            self.assertIn('refusing invalid device name', M.targets(NS(**dict(base, name=self.BAD))))
            self.assertIn('refusing invalid device name', M.targets(NS(**dict(base, name='fry,$(id)'))))
            with patch.object(M, 'scan_mqtt', return_value=['fry', self.BAD, "x'y"]):
                self.assertEqual(M.targets(NS(**dict(base, match='.'))), [('fry', None)])
            with patch.object(M, 'discover_ip', return_value={self.BAD: ('h', 23), 'flat': ('h', 24)}):
                self.assertEqual(M.targets(NS(**dict(base, via='ip', match='.'))), [('flat', ('h', 24))])
            self.assertIsNone(M.check_hostname(args(), FakeDev(self.BAD), None))  # device-reported hostname
            self.assertIsNone(M.check_hostname(args(), FakeDev(self.BAD), self.BAD))
        self.assertTrue(M.valid_name('fugu-esp32s3-1a2b'))
        for bad in ('-h', '--force', 'fry-', 'a' * 64, 'fry.lan', ''):
            self.assertFalse(M.valid_name(bad), bad)

    def test_relay_log_quotes_the_pattern_and_refuses_bad_names(self):
        with patch.object(M.subprocess, 'run', return_value=NS(returncode=0, stdout='', stderr='')) as run:
            M.relay_log(NS(relay_log='pv/fugu console.log'), 'fry', 'http://h/x.bin')
        remote = run.call_args[0][0][-1]
        self.assertIn("grep -a -F -- ' fry: ' 'pv/fugu console.log'", remote)
        with patch.object(M.subprocess, 'run') as run:
            self.assertRaises(RuntimeError, M.relay_log, NS(relay_log='x'), self.BAD, 'u')
        run.assert_not_called()

    def test_relay_script_refuses_shell_metachars_in_the_image_name(self):
        d = tempfile.mkdtemp()
        self.addCleanup(__import__('shutil').rmtree, d, True)
        bad = os.path.join(d, 'x;touch $HOME-pwned;.bin')
        open(bad, 'wb').write(b'x')
        r = subprocess.run(['bash', os.path.join(ETC, 'ota-via-relay.sh'), bad], capture_output=True, text=True,
                           env=dict(os.environ, OTA_RELAY_IP='10.0.0.1', OTA_RELAY_SSH='nohost.invalid'), timeout=30)
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn('not usable on the relay', r.stderr)

    def test_gateway_curl_args_are_quoted(self):
        gw = M.GatewayTx.__new__(M.GatewayTx)
        gw.host, gw.ssh_dest, gw.direct = "gw'; touch /tmp/x; '", 'relay', False
        with patch.object(M.subprocess, 'run', return_value=NS(returncode=0, stdout='{}\n200', stderr='')) as run:
            gw._call('GET')
        import shlex
        words = shlex.split(run.call_args[0][0][-1])
        self.assertEqual(words[-1], "http://gw'; touch /tmp/x; '/txpower")


class Targets(unittest.TestCase):
    def t(self, **kw):
        a = dict(via='mqtt', name=None, match=None, ip=None, serial_port=None, host='127.0.0.1', mport=1883)
        a.update(kw)
        with quiet():
            return M.targets(NS(**a))

    def test_mqtt(self):
        self.assertEqual(self.t(name='fry, flat'), [('fry', None), ('flat', None)])
        with patch.object(M, 'scan_mqtt', return_value=['bench139c', 'flat', 'fry']) as sc:
            self.assertEqual(self.t(match='^f', host='127.0.0.1', mport=40001), [('flat', None), ('fry', None)])
        sc.assert_called_once_with(host='127.0.0.1', port=40001)  # the tunnel endpoint, not $MQTT_HOST
        with patch.object(M, 'scan_mqtt', return_value=[]):
            self.assertIsInstance(self.t(match='x'), str)

    def test_ip(self):
        self.assertEqual(self.t(via='ip', ip='127.0.0.1:12232', name='fry'), [('fry', ('127.0.0.1', 12232))])
        self.assertEqual(self.t(via='ip', ip='10.0.0.5'), [(None, ('10.0.0.5', 23))])
        self.assertIsInstance(self.t(via='ip', ip='10.0.0.5', name='fry,flat'), str)
        found = {'fry': ('10.0.0.2', 23), 'flat': ('10.0.0.3', 234), 'bench139c': ('10.0.0.9', 23)}
        with patch.object(M, 'discover_ip', return_value=found):
            self.assertEqual(self.t(via='ip', match='^f'), [('flat', ('10.0.0.3', 234)), ('fry', ('10.0.0.2', 23))])
            self.assertEqual(self.t(via='ip', name='fry'), [('fry', ('10.0.0.2', 23))])
            self.assertIn('not discovered', self.t(via='ip', name='fry,flu'))

    def test_serial(self):
        self.assertEqual(self.t(via='serial', serial_port='/dev/x'), [(None, '/dev/x')])
        with patch.object(M, 'autodetect_port', return_value='/dev/auto'):
            self.assertEqual(self.t(via='serial', name='fry'), [('fry', '/dev/auto')])

    def test_hostname_lock_on(self):
        with quiet():
            self.assertEqual(M.check_hostname(args(), FakeDev('fry'), 'fry'), 'fry')
            self.assertIsNone(M.check_hostname(args(), FakeDev('fry2'), 'fry'))
            self.assertEqual(M.check_hostname(args(), FakeDev('fry'), None), 'fry')  # --ip/serial: learned
            self.assertIsNone(M.check_hostname(args(match='^flat$'), FakeDev('fry'), None))
            self.assertIsNone(M.check_hostname(args(match='^flat$'), FakeDev('fry'), 'fry'))  # --name and -m


class ServerRoute(unittest.TestCase):
    def test_route_per_via(self):
        s = M.Servers('/x.bin', {})
        self.assertEqual(s.route(NS(via='mqtt', src='192.168.1.9', broker='192.168.1.2'), None), ('192.168.1.9', True))
        con = NS(con=NS(transport=NS(sock=NS(getsockname=lambda: ('192.168.1.9', 5000)))))
        self.assertEqual(s.route(NS(via='ip'), con), ('192.168.1.9', True))  # the address the device sees
        con = NS(con=NS(transport=NS(sock=NS(getsockname=lambda: ('127.0.0.1', 5000)))))
        self.assertEqual(s.route(NS(via='ip'), con), ('127.0.0.1', False))  # ssh tunnel: relay
        dev = NS(command=lambda c, timeout=None: Reply(['Local IP Address: 192.168.1.101'], ok=True))
        with patch.object(M, 'route_src', return_value='192.168.1.9'), \
                patch.object(M, 'lan_unreachable', return_value=None):
            self.assertEqual(s.route(NS(via='serial'), dev), ('192.168.1.9', True))
        dev = NS(command=lambda c, timeout=None: Reply(['Local IP Address: 0.0.0.0'], ok=True))
        self.assertFalse(s.route(NS(via='serial'), dev)[1])

    def test_serial_same_24_unreachable_uses_relay(self):
        # bench139c 2026-12-15: same /24, but macOS Local Network privacy blocked this host; the device got
        # ESP_ERR_HTTP_CONNECT from the local server
        s = M.Servers('/x.bin', {})
        dev = NS(command=lambda c, timeout=None: Reply(['Local IP Address: 192.168.1.125'], ok=True))
        probes = []

        def probe(host):
            probes.append(host)
            return 'TCP probe to :23 failed: No route to host'
        with patch.object(M, 'route_src', return_value='192.168.1.81'), patch.object(M, 'lan_unreachable', probe):
            with quiet() as out:
                self.assertEqual(s.route(NS(via='serial', relay='auto'), dev), ('192.168.1.81', False))
            self.assertIn('No route to host', out.getvalue())
            self.assertEqual(probes, ['192.168.1.125'])
            self.assertTrue(s.route(NS(via='serial', relay='never'), dev)[1])  # never: no probe, served here
            self.assertEqual(probes, ['192.168.1.125'])

    def test_lan_unreachable(self):
        import errno
        for exc, want in ((None, None), (ConnectionRefusedError(errno.ECONNREFUSED, 'refused'), None),
                          (OSError(errno.EHOSTUNREACH, 'No route to host'), 'No route to host'),
                          (TimeoutError(), 'TimeoutError')):
            def conn(addr, timeout=None, _e=exc):
                if _e:
                    raise _e
                return contextlib.nullcontext()
            with self.subTest(exc=exc), patch.object(M.socket, 'create_connection', conn):
                got = M.lan_unreachable('192.168.1.125')
                self.assertTrue(got is None if want is None else want in got, got)

    def test_pick_caches_per_route(self):
        s = M.Servers('/x.bin', {})
        with patch.object(M, 'LocalServer', lambda img, src: ('local', src)), \
                patch.object(M, 'Relay', lambda img, env: ('relay',)), quiet():
            with patch.object(s, 'route', return_value=('10.0.0.1', True)):
                a = s.pick(NS(via='ip', relay='auto'), None)
                self.assertIs(a, s.pick(NS(via='ip', relay='auto'), None))
                self.assertEqual(s.pick(NS(via='ip', relay='always'), None), ('relay',))
            with patch.object(s, 'route', return_value=('127.0.0.1', False)):
                self.assertEqual(s.pick(NS(via='ip', relay='auto'), None), ('relay',))


class DeviceIp(unittest.TestCase):
    """--via ip runs the same device lock, pre-flight, verify and record as mqtt (the old ota.py had none)."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.lock = os.path.join(self.dir.name, 'lock.sh')
        with open(self.lock, 'w') as f:  # fry's lock: holder gone, parked for a trial
            f.write('#!/bin/sh\ncase "$1" in status) echo "HELD fry by pid 1, session <none> '
                    '[stale — holder pid dead]"; exit 1;; *) exit 1;; esac\n')
        os.chmod(self.lock, 0o755)
        os.mkdir(os.path.join(self.dir.name, 'fry.lock'))
        with open(os.path.join(self.dir.name, 'fry.lock', 'parked'), 'w') as f:
            f.write('1797300000\ntele trial until 12-16\n')
        for p in (patch.dict(os.environ, {'AGENT_LOCK_DIR': self.dir.name}), patch.object(M, 'LOCK_SH', self.lock),
                  patch.object(M, 'print_channel_mentions', lambda n: None),
                  patch.object(M, 'guards', lambda *a, **k: True),
                  patch.object(M, 'conf_keys_check', lambda *a: True),
                  patch.object(M, 'rtc_layout_check', lambda *a: None),
                  patch.object(M, 'last_record', lambda n: None)):
            p.start()
            self.addCleanup(p.stop)

    def run_dev(self, a, dev):
        locks, servers = Locks(), Servers()
        out = io.StringIO()
        with patch.object(M, 'connect', lambda *x: dev), contextlib.redirect_stdout(out):
            rc = M.ota_device(a, 'fry', IMAGE, servers, None, locks, addr=('10.0.0.2', 23))
        return rc, locks, servers, out.getvalue()

    def test_parked_device_lock_refuses_on_via_ip(self):
        # known-bad: the old etc/ota.py telnet path never read the device lock and pushed regardless
        dev = FakeDev()
        rc, locks, servers, out = self.run_dev(args(via='ip'), dev)
        self.assertEqual(rc, 1, out)
        self.assertIn('PARKED', out)
        self.assertFalse([c for c in dev.sent if c.startswith('ota')], dev.sent)
        self.assertEqual(locks.taken, [])
        self.assertEqual(servers.picked, 0)

    def test_parked_lock_dry_run_reports_refusal(self):
        a = args(via='ip', dry_run=True)
        with patch.object(M, 'bootguard_check', lambda *x: True):
            rc, _, _, out = self.run_dev(a, FakeDev())
        self.assertTrue(a.would_refuse, out)
        self.assertIn('the real run stops at a guard above', out)

    def test_ip_push_locks_verifies_and_records_without_mqtt_steps(self):
        os.unlink(os.path.join(self.dir.name, 'fry.lock', 'parked'))
        for via in ('ip', 'serial', 'mqtt'):
            with self.subTest(via=via):
                recs, seen = [], {}

                def verify(a, con, tap, image, t_ota, log=None, relay=None):
                    seen['relay'] = relay
                    return True, 'VALID, clean log'
                after = M.parse_bootinfo([l.replace('ota_0 @0x10000', 'ota_1 @0x1f0000').replace('9000 s', '20 s')
                                          .replace('110-gaaaaaaa', '120-geecc43a') for l in OLD])
                dev = FakeDev()
                dev.reopened = 1  # the reboot ended the link and it was reopened
                with patch.object(M, 'attempt', lambda *x: ('ok', 'ok', after, 0.0)), \
                        patch.object(M, 'verify', verify), patch.object(M, 'archive_elf', lambda *x, **k: None), \
                        patch.object(M, 'record', recs.append), \
                        patch.object(M, 'relink', side_effect=AssertionError('relink is mqtt only')), \
                        patch.object(M, 'bootguard_check', lambda *x: True):
                    rc, locks, servers, out = self.run_dev(args(via=via), dev)
                self.assertEqual(rc, 0, out)
                self.assertEqual(locks.taken, ['ota-fry', 'ota-relay'])
                self.assertEqual(recs[-1]['method'], f'ota-{via}')
                self.assertTrue(recs[-1]['result'].startswith('ok, '), recs[-1])
                if via == 'mqtt':
                    self.assertTrue(callable(seen['relay']))
                else:
                    self.assertIsNone(seen['relay'])  # no relay-log fallback off MQTT
                    self.assertIn('not seen', recs[-1]['result'])

    def test_ip_link_lost_after_ota_never_relinks_through_the_broker(self):
        os.unlink(os.path.join(self.dir.name, 'fry.lock', 'parked'))
        recs = []

        def lost(*x):
            raise ConnectionError('socket closed')
        with patch.object(M, 'attempt', lost), patch.object(M, 'archive_elf', lambda *x, **k: None), \
                patch.object(M, 'record', recs.append), \
                patch.object(M, 'relink', side_effect=AssertionError('relink is mqtt only')), \
                patch.object(M, 'bootguard_check', lambda *x: True):
            rc, _, _, out = self.run_dev(args(via='ip'), FakeDev())
        self.assertEqual(rc, 1, out)
        self.assertIn('telnet link lost after `ota` was sent', recs[-1]['result'])


BANNER = ['Welcome to fry (10.0.0.2)', 'fugu-firmware v1.0 fry-110-gaaaaaaa',
          'Read-only console (telnet.conf trusted=0).', '(Use ^] + q  to disconnect.)']
REFUSED = 'W (1234) main: refused: read-only console (telnet.conf trusted=0)'
ECHO = "I (1233) main: received serial command: '{cmd}'"


class ReadOnlyConsole(unittest.TestCase):
    """bench139c 2026-12-15: a telnet console with trusted=0 passed `-n`, answered `ota` with ERR, and the
    real run retried it 3 times with backoff."""

    def setUp(self):
        DeviceIp.setUp(self)
        os.unlink(os.path.join(self.dir.name, 'fry.lock', 'parked'))
        p = patch.object(M, 'bootguard_check', lambda *x: True)
        p.start()
        self.addCleanup(p.stop)

    def run_dev(self, a, dev, tap_lines=()):
        locks, servers = Locks(), Servers()
        out = io.StringIO()

        def connect(args, name, tap, addr=None):
            tap.extend((0.0, l) for l in tap_lines)
            dev.tap = tap
            return dev
        with patch.object(M, 'connect', connect), contextlib.redirect_stdout(out):
            rc = M.ota_device(a, 'fry', IMAGE, servers, None, locks, addr=('10.0.0.2', 23))
        return rc, locks, servers, out.getvalue()

    def test_banner_refuses_before_ota(self):
        dev = FakeDev()
        rc, locks, servers, out = self.run_dev(args(via='ip'), dev, BANNER)
        self.assertEqual(rc, 1, out)
        self.assertIn('telnet console is read-only', out)
        self.assertIn('set-config telnet.conf trusted 1', out)
        self.assertFalse([c for c in dev.sent if c.startswith('ota')], dev.sent)
        self.assertEqual((locks.taken, servers.picked), ([], 0))

    def test_banner_dry_run_would_refuse(self):
        a = args(via='ip', dry_run=True)
        rc, _, _, out = self.run_dev(a, FakeDev(), BANNER)
        self.assertTrue(a.would_refuse, out)
        self.assertIn('telnet console is read-only', out)
        self.assertIn('the real run stops at a guard above', out)

    def test_trusted_telnet_and_other_vias_pass(self):
        trusted = [l for l in BANNER if 'Read-only' not in l]
        for via, lines in (('ip', trusted), ('mqtt', BANNER + [REFUSED]), ('serial', [REFUSED])):
            with self.subTest(via=via):
                a = args(via=via, dry_run=True)
                rc, _, _, out = self.run_dev(a, FakeDev(), lines)
                self.assertFalse(a.would_refuse, out)
                self.assertNotIn('read-only', out)

    def push(self, via, ota_lines, tap_lines=(), late=()):
        """A real run whose `ota` gets `ota_lines` (run_ota's lines) and `late` lines in the tap after it."""
        recs, calls = [], []
        dev = FakeDev()

        def run_ota(con, cmd, **k):
            calls.append(cmd)
            dev.tap.extend((M.time.monotonic(), l.format(cmd=cmd)) for l in list(ota_lines) + list(late))
            pct = max([int(m[1]) for l in ota_lines if (m := M.re.search(r'Progress: (\d+)', l))] or [-1])
            return 'failed', [l.format(cmd=cmd) for l in ota_lines], pct
        with patch.object(M, 'run_ota', run_ota), patch.object(M, 'archive_elf', lambda *x, **k: None), \
                patch.object(M, 'record', recs.append), patch.object(M.time, 'sleep'):
            rc, _, _, out = self.run_dev(args(via=via, retries=2, silence=1, reboot_timeout=1, img=__file__),
                                         dev, tap_lines)
        return rc, calls, recs, out

    def test_refusal_after_the_echo_is_not_retried(self):
        for via, why in (('serial', "E (5) main: Command not found at 'ota'"),  # image without `ota`
                         ('mqtt', REFUSED)):
            with self.subTest(via=via):
                rc, calls, recs, out = self.push(via, [ECHO, why, 'ERR: {cmd}'])
                self.assertEqual((rc, len(calls)), (1, 1), out)
                self.assertTrue(recs[-1]['result'].startswith('refused: '), recs[-1])
                self.assertIn(why.split('main: ')[1], recs[-1]['result'])

    def test_read_only_telnet_refusal(self):
        cmd, a = 'ota http://h/x.bin', args(via='ip')
        tap = M.Tap()
        tap.extend((0.0, l) for l in BANNER)
        tap.extend((5.0, l.format(cmd=cmd)) for l in ('ERR: {cmd}', REFUSED))  # the reason came after the ERR
        self.assertEqual(M.console_refusal(a, tap, [], cmd, 1.0),
                         'refused: read-only console (telnet.conf trusted=0)')
        self.assertIn('read-only console', M.console_refusal(a, M.Tap(tap[:-1]), [], cmd, 1.0))
        self.assertIsNone(M.console_refusal(args(via='mqtt'), M.Tap(tap[:-1]), [], cmd, 1.0))

    def test_download_failure_still_retried(self):
        for ota in ([ECHO, 'ota: running fry-110, downloading x', 'Download Progress: 40 %', 'Firmware upgrade failed'],
                    [ECHO, 'ota: running fry-110, downloading x', REFUSED, 'ERR: {cmd}'],
                    [ECHO, 'W (1) main: ota: selftest running', "received serial command: 'dc 5'", REFUSED,
                     'ERR: {cmd}'],  # another console's refusal before our ERR
                    [REFUSED, ECHO, 'W (1) main: ota: WiFi not connected', 'ERR: {cmd}'],  # one before our echo
                    [ECHO, 'ERR: {cmd}', REFUSED],  # one after our ERR, console not read-only
                    ['ERR: {cmd}']):  # no reason seen
            with self.subTest(ota=ota):
                rc, calls, recs, out = self.push('mqtt', ota)
                self.assertEqual((rc, len(calls)), (1, 3), out)
                self.assertTrue(recs[-1]['result'].startswith('failed: '), recs[-1])


class Bootloader(unittest.TestCase):
    NEW = 'cd' * 4
    BL = dict(text=f'idf v6.0.3 v1, Dec 1 2026, len 1, sha {NEW}', sha=NEW)

    def run_bl(self, dev, **kw):
        recs = []
        with patch.object(M, 'connect', lambda *x: dev), patch.object(M, 'device_lock_check', lambda *a: True), \
                patch.object(M, 'print_channel_mentions', lambda n: None), patch.object(M, 'yes_no', lambda *a, **k: True), \
                patch.object(M, 'last_record', lambda n: None), patch.object(M, 'record', recs.append), \
                patch.object(M.time, 'sleep'), quiet() as out:
            rc = M.ota_bootloader(args(via='ip', **kw), 'fry', self.BL, Servers(), None, Locks(), addr=('h', 23))
        return rc, recs, out.getvalue()

    def boot(self, sha=None, line=True):
        lines = [l.format(sha=sha) for l in OLD]
        return Reply(lines if line else lines[:-1], ok=True)

    def test_success_only_when_flash_shows_the_new_sha(self):
        rc, recs, out = self.run_bl(FakeDev(boots=[self.boot('00'), self.boot(self.NEW)]))
        self.assertEqual(rc, 0, out)
        self.assertTrue(recs[-1]['result'].startswith('ok, '))
        self.assertEqual(recs[-1]['method'], 'ota-bootloader-ip')

    def test_ok_reply_with_old_sha_on_flash_fails(self):
        rc, recs, out = self.run_bl(FakeDev(boots=[self.boot('00'), self.boot('00')]))
        self.assertEqual(rc, 1, out)
        self.assertIn('FAILED', recs[-1]['result'])

    def test_ok_reply_without_bootloader_line_is_unverified(self):
        rc, recs, out = self.run_bl(FakeDev(boots=[self.boot('00'), self.boot(line=False)]))
        self.assertEqual(rc, 1, out)
        self.assertIn('UNVERIFIED', recs[-1]['result'])
        self.assertNotIn('✅', out)

    def test_no_bootinfo_after_the_push_is_unverified(self):
        dev = FakeDev(boots=[self.boot('00')])
        first = dev.command

        def cmd(c, timeout=None):
            if c == 'bootinfo' and any(s.startswith('ota bootloader') for s in dev.sent):
                dev.sent.append(c)
                return Reply(timed_out=True)
            return first(c, timeout)
        dev.command = cmd
        with patch.object(M, 'ask', lambda con, c, parse, budget, sent=None: parse(con.command(c))):
            rc, recs, out = self.run_bl(dev)
        self.assertEqual(rc, 1, out)
        self.assertIn('UNVERIFIED', recs[-1]['result'])

    def test_dry_run_and_current(self):
        dev = FakeDev(boots=[self.boot('00')])
        rc, recs, out = self.run_bl(dev, dry_run=True)
        self.assertEqual((rc, recs), (0, []), out)
        self.assertIn('stops at the bootloader prompt', out)  # stdin is no terminal here
        self.assertIn('NEW BOOTLOADER', out)
        self.assertIn('dry-run: would send `ota bootloader', out)
        self.assertFalse([c for c in dev.sent if c.startswith('ota')])
        rc, recs, out = self.run_bl(FakeDev(boots=[self.boot(self.NEW)]))
        self.assertEqual((rc, recs), (0, []))
        self.assertIn('already has this bootloader', out)

    def test_read_only_telnet_refused(self):
        for dry in (False, True):
            with self.subTest(dry_run=dry):
                dev = FakeDev(boots=[self.boot('00')])
                a = args(via='ip', dry_run=dry)
                with patch.object(M, 'connect', lambda x, n, tap, addr=None: tap.extend((0.0, l) for l in BANNER)
                                  or dev), patch.object(M, 'device_lock_check', lambda *x: True), \
                        patch.object(M, 'print_channel_mentions', lambda n: None), \
                        patch.object(M, 'bootloader_bootguard_check', lambda *x: True), \
                        patch.object(M, 'last_record', lambda n: None), quiet() as out:
                    rc = M.ota_bootloader(a, 'fry', self.BL, Servers(), None, Locks(), addr=('h', 23))
                self.assertIn('telnet console is read-only', out.getvalue())
                self.assertFalse([c for c in dev.sent if c.startswith('ota')])
                self.assertEqual((rc, a.would_refuse), (0, True) if dry else (1, False))

    def test_pending_verify_refused(self):
        b = Reply([l.format(sha='00').replace('rollback=VALID', 'rollback=PENDING_VERIFY') for l in OLD], ok=True)
        dev = FakeDev(boots=[b])
        rc, recs, out = self.run_bl(dev)
        self.assertEqual(rc, 1, out)
        self.assertFalse([c for c in dev.sent if c.startswith('ota')])


class Cli(unittest.TestCase):
    OLD_FLAGS = ['--name', 'fry,flat', '--bin', 'x.bin', '-n', '-f', '--check', 'wire', '--check', 'rect-cal status',
                 '--no-verify', '--valid-timeout', '45', '--watch', '30', '--allow-dirty', '--lock-wait', '60',
                 '--ignore-device-lock', '--relay', 'always', '--broker', 'brk', '--port', '1884', '--wait', '20',
                 '--retries', '1', '--retry-backoff', '5,6', '--silence', '40', '--reboot-timeout', '100',
                 '--relink-timeout', '300', '--relay-log', 'log.txt', '--no-driver-check', '--yes',
                 '--allow-driver-change', '--gw', 'gw', '--gw-tx-dbm', '18', '--no-gw-boost', '--allow-stale-tools']

    def test_shim_forwards_every_flag_with_via_mqtt(self):
        got = []
        with patch.object(M, 'main', lambda argv=None: got.append(argv) or 0):
            self.assertEqual(ota_mqtt.main(self.OLD_FLAGS), 0)
        self.assertEqual(got, [['--via', 'mqtt', *self.OLD_FLAGS]])
        a = M.parse_args(got[0])
        self.assertEqual((a.via, a.name, a.bin, a.dry_run, a.force, a.check, a.verify, a.valid_timeout, a.watch,
                          a.allow_dirty, a.lock_wait, a.ignore_device_lock, a.relay, a.broker, a.port, a.wait,
                          a.retries, a.retry_backoff, a.silence, a.reboot_timeout, a.relink_timeout, a.relay_log,
                          a.no_driver_check, a.yes, a.allow_driver_change, a.gw, a.gw_tx_dbm, a.no_gw_boost,
                          a.allow_stale_tools),
                         ('mqtt', 'fry,flat', 'x.bin', True, True, ['wire', 'rect-cal status'], False, 45.0, 30.0,
                          True, 60.0, True, 'always', 'brk', 1884, 20.0, 1, [5.0, 6.0], 40.0, 100.0, 300.0,
                          'log.txt', True, True, True, 'gw', 18, True, True))

    def test_shim_refuses_another_via(self):
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(ota_mqtt.main(['--via', 'ip', '--name', 'fry']), 2)
            self.assertEqual(ota_mqtt.main(['--via=serial']), 2)

    def test_old_ota_py_flags(self):
        a = M.parse_args(['-f', '-n', '-m', 'fl', '--bootloader', '--allow-driver-change'])
        self.assertEqual((a.via, a.force, a.dry_run, a.match, a.bootloader, a.allow_driver_change),
                         ('mqtt', True, True, 'fl', True, True))
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertRaises(SystemExit, M.parse_args, ['--ip', '1.2.3.4'])  # needs --via ip
            self.assertRaises(SystemExit, M.parse_args, ['-p', '/dev/x'])

    def test_unscoped_real_run_refused(self):
        with patch.dict(os.environ, {'MQTT_HOST': 'b'}), quiet() as out:
            self.assertEqual(M.main(['--bin', '/nonexistent.bin']), 2)
        self.assertIn('unscoped', out.getvalue())

    def test_via_ip_main_skips_the_broker(self):
        seen = {}

        def run_device(a, name, image, servers, gw, locks, addr=None):
            seen.update(name=name, addr=addr, via=a.via)
            return 0
        with patch.object(M, 'load_image', lambda a: setattr(a, 'img', '/x.bin') or IMAGE), \
                patch.object(M, 'firmware_dirt', lambda b: []), patch.object(M, 'tools_fresh', lambda *a: True), \
                patch.object(M, 'broker_endpoint', side_effect=AssertionError('mqtt only')), \
                patch.object(M, 'run_device', run_device), quiet():
            rc = M.main(['--via', 'ip', '--ip', '127.0.0.1:12232', '--name', 'fry', '-n', '--broker', ''])
        self.assertEqual(rc, 0)
        self.assertEqual(seen, dict(name='fry', addr=('127.0.0.1', 12232), via='ip'))

    def test_ota_sh_refuses_unscoped(self):
        r = subprocess.run(['bash', os.path.join(os.path.dirname(ETC), 'ota.sh'), '-f'], capture_output=True, text=True)
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn('refusing an unscoped OTA', r.stderr)


BG_ON = 'bootguard: on crashes=0 trips=0 rom=0x0c hint=0 wdt_pc1=0x00000000'
BG_NONE = 'bootguard: no record (stock bootloader?)'
RUNNING = 'fry-110-gaaaaaaa'
RETAIN16 = {'s_bootloader_retain_mem$0': ('.rtc_reserved', 0x600fffe0, 32)}
RETAIN8 = {'s_bootloader_retain_mem$0': ('.rtc_reserved', 0x600fffe8, 24)}


def bg_cfg(guard=True, reserve=16, crc=True):
    c = dict(BOOTLOADER_CUSTOM_RESERVE_RTC=reserve > 0, BOOTLOADER_RESERVE_RTC_MEM=True,
             BOOTLOADER_CUSTOM_RESERVE_RTC_IN_CRC=crc)
    if reserve:
        c['BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE'] = reserve
    if guard:
        c.update(BOOTGUARD_ENABLE=True, BOOTGUARD_ACTION_COUNT=True)
    return c


def put_image(path, cfg, data=b'image'):
    """A .bin at path plus its sha-bound sidecar (no sidecar when cfg is None)."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as f:
        f.write(data)
    if cfg is not None:
        import hashlib
        import json
        with open(M.build_config_sidecar(path), 'w') as f:
            json.dump({'bin_sha256': hashlib.sha256(data).hexdigest(), 'sdkconfig': cfg}, f)
    return path


class BgBase(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.root = self.dir.name
        for p in (patch.object(M, 'main_checkout', lambda: self.root), patch.object(M, 'REPO_ROOT', self.root),
                  patch.object(M, 'OWNERS', os.path.join(self.root, 'ota-owners.jsonl'))):
            p.start()
            self.addCleanup(p.stop)

    def keep(self, cfg, version=RUNNING, sha8='abcd1234'):
        return put_image(os.path.join(self.root, 'build', 'fleet-keep', f'{version}-{sha8}', 'fugu-firmware.bin'),
                         cfg, data=sha8.encode())

    def image(self, cfg):
        return put_image(os.path.join(self.root, 'new', 'fugu-firmware.bin'), cfg, data=b'new')

    def before(self, bg=BG_ON):
        lines = [l.format(sha='00') for l in OLD] + ([bg] if bg else [])
        return M.parse_bootinfo(lines)

    def check(self, img_cfg, bg=BG_ON, rtc=None, **kw):
        a = args(bin=self.image(img_cfg), dry_run=True, **kw)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            ok = M.bootguard_check(a, 'fry', self.before(bg), rtc)
        return ok, a, out.getvalue()



class Bootguard(BgBase):
    """bootinfo `bootguard:` + the image's build config vs the device's bootguard bootloader (2026-12-15: guard-less
    and 16-byte apps under an 8-byte ACTION_DOWNLOAD bootloader parked a board in download mode)."""

    def test_parse_bootguard_line(self):
        self.assertEqual(self.before(BG_ON)['bootguard'], 'on')
        self.assertEqual(self.before(BG_NONE)['bootguard'], 'none')
        self.assertNotIn('bootguard', self.before(None))
        self.assertEqual(self.before(None)['bootloader'], 'idf v6.0.3 v1, Nov 1 2026, len 1, sha 00')

    def test_guardless_image_to_guarded_device_refused(self):
        # known-bad: ota.py before this check pushed it (preflight read no bootguard line)
        self.keep(bg_cfg())
        for dry in (True, False):
            with self.subTest(dry_run=dry):
                a = args(bin=self.image(bg_cfg(guard=False)), dry_run=dry, yes=True)
                with quiet() as out:
                    ok = M.bootguard_check(a, 'fry', self.before(), None)
                self.assertFalse(ok)
                self.assertTrue(a.would_refuse)
                self.assertIn('lacks the bootguard component', out.getvalue())

    def test_guardless_image_refused_through_preflight(self):
        self.keep(bg_cfg())
        a = args(bin=self.image(bg_cfg(guard=False)), dry_run=True)
        dev = FakeDev(boots=[Reply([l.format(sha='00') for l in OLD] + [BG_ON], ok=True)])
        out = io.StringIO()
        with patch.object(M, 'connect', lambda *x: dev), patch.object(M, 'device_lock_check', lambda *x: True), \
                patch.object(M, 'print_channel_mentions', lambda n: None), \
                patch.object(M, 'guards', lambda *x, **k: True), patch.object(M, 'conf_keys_check', lambda *x: True), \
                patch.object(M, 'rtc_layout_check', lambda *x: None), patch.object(M, 'last_record', lambda n: None), \
                contextlib.redirect_stdout(out):
            rc = M.ota_device(a, 'fry', IMAGE, Servers(), None, Locks(), addr=('10.0.0.2', 23))
        self.assertEqual(rc, 1, out.getvalue())
        self.assertTrue(a.would_refuse)
        self.assertIn('lacks the bootguard component', out.getvalue())
        self.assertFalse([c for c in dev.sent if c.startswith('ota')], dev.sent)

    def test_reserve_mismatch_refused(self):
        self.keep(bg_cfg(reserve=8))
        ok, a, out = self.check(bg_cfg(reserve=16), yes=True)
        self.assertFalse(ok, out)
        self.assertIn('image RTC reserve 16 bytes, bootloader reserve 8 bytes', out)

    def test_crc_coverage_mismatch_refused(self):
        self.keep(bg_cfg())
        ok, _, out = self.check(bg_cfg(crc=False))
        self.assertFalse(ok, out)
        self.assertIn('(not in the CRC)', out)

    def test_matching_image_passes(self):
        self.keep(bg_cfg())
        ok, a, out = self.check(bg_cfg())
        self.assertTrue(ok, out)
        self.assertFalse(a.would_refuse)
        self.assertIn('bootguard: ok', out)
        self.assertIn('fleet-keep', out)

    def test_owner_record_is_a_source(self):
        with open(M.OWNERS, 'w') as f:
            f.write('{"version": "%s", "bootguard": true, "rtc_reserve": 16, "ts": "t0"}\n' % RUNNING)  # no rtc_in_crc
            f.write('{"version": "%s", "bootguard": true, "rtc_reserve": 8, "rtc_in_crc": true, "ts": "t1"}\n'
                    % RUNNING)
        ok, _, out = self.check(bg_cfg(reserve=16))
        self.assertFalse(ok, out)
        self.assertIn('ota record t1', out)

    def test_disagreeing_sources_unverified(self):
        self.keep(bg_cfg(reserve=16), sha8='11111111')
        self.keep(bg_cfg(reserve=8), sha8='22222222')
        ok, a, out = self.check(bg_cfg())
        self.assertIn('UNVERIFIED', out)
        self.assertIn('disagree', out)
        self.assertNotIn('bootguard: ok', out)
        self.assertTrue(a.would_refuse)  # dry run, non-interactive: the real run would stop at the prompt

    def test_other_version_keep_not_used(self):
        self.keep(bg_cfg(), version=RUNNING + '-dirty')
        ok, _, out = self.check(bg_cfg())
        self.assertIn('UNVERIFIED', out)
        self.assertNotIn('bootguard: ok', out)

    def assert_asks(self, a, bg):
        # known-bad: these used to pass silently; 3 hung OTAs on bench139c 2026-12-15 ran such apps
        self.assertTrue(a.would_refuse)
        a.dry_run = False
        with quiet() as o:
            self.assertFalse(M.bootguard_check(a, 'fry', self.before(bg), None))
        self.assertIn('refused non-interactively', o.getvalue())
        a.yes = True
        with quiet():
            self.assertTrue(M.bootguard_check(a, 'fry', self.before(bg), None))

    def test_no_record_asks(self):
        ok, a, out = self.check(bg_cfg(guard=False), bg=BG_NONE)
        self.assertTrue(ok)
        self.assertIn('reports no record', out)
        self.assertIn('bootguard: UNVERIFIED', out)
        self.assertNotIn('bootguard: ok', out)
        self.assert_asks(a, BG_NONE)

    def test_absent_line_asks(self):
        ok, a, out = self.check(bg_cfg(), bg=None)
        self.assertTrue(ok)
        self.assertIn('bootguard: UNVERIFIED (no bootguard line', out)
        self.assert_asks(a, None)

    def test_image_without_sidecar_unverified(self):
        self.keep(bg_cfg())
        ok, a, out = self.check(None)
        self.assertIn('bootguard: UNVERIFIED', out)
        self.assertNotIn('bootguard: ok', out)
        self.assertTrue(a.would_refuse)
        a.dry_run = False
        with quiet() as o2:
            self.assertFalse(M.bootguard_check(a, 'fry', self.before(), None))  # non-interactive real run stops
        self.assertIn('refused non-interactively', o2.getvalue())

    def test_running_config_unknown_unverified(self):
        ok, a, out = self.check(bg_cfg())
        self.assertIn('bootguard: UNVERIFIED', out)
        self.assertIn('no build config of the running', out)

    def test_archived_elf_fallback(self):
        ok, _, out = self.check(bg_cfg(), rtc=dict(old=RETAIN16, new=RETAIN16))
        self.assertTrue(ok, out)
        self.assertIn('archived ELF', out)
        ok, _, out = self.check(bg_cfg(), rtc=dict(old=RETAIN8, new=RETAIN16))
        self.assertFalse(ok, out)
        self.assertIn('0x600fffe0+32', out)
        ok, a, out = self.check(bg_cfg(), rtc=dict(old=RETAIN16, new=RETAIN16, builds=2))
        self.assertIn('UNVERIFIED', out)
        self.assertIn('several archived builds', out)
        self.assertTrue(a.would_refuse)

    def test_override_flag_and_not_yes(self):
        self.keep(bg_cfg())
        ok, _, out = self.check(bg_cfg(guard=False), yes=True)
        self.assertFalse(ok)
        ok, a, out = self.check(bg_cfg(guard=False), allow_bootguard_mismatch=True)
        self.assertTrue(ok, out)
        self.assertFalse(a.would_refuse)
        self.assertIn('--allow-bootguard-mismatch: going ahead', out)
        self.assertTrue(M.parse_args(['--allow-bootguard-mismatch', '-n']).allow_bootguard_mismatch)


class BootloaderBootguard(BgBase):
    """--bootloader: the new bootloader's reserve vs the running app's (an 8-byte app under a 16-byte bootloader
    overlaps the record with its RTC timer data)."""

    def bl(self, cfg, bg=BG_ON, **kw):
        d = os.path.join(self.root, 'blbuild', 'bootloader')
        b = put_image(os.path.join(d, 'bootloader.bin'), None, data=b'bl')
        if cfg is not None:
            os.makedirs(os.path.join(d, 'config'), exist_ok=True)
            import json
            with open(os.path.join(d, 'config', 'sdkconfig.json'), 'w') as f:
                json.dump(cfg, f)
        a = args(bin=b, dry_run=True, bootloader=True, **kw)
        with quiet() as out:
            ok = M.bootloader_bootguard_check(a, 'fry', self.before(bg))
        return ok, a, out.getvalue()

    def test_reserve_mismatch_refused(self):
        self.keep(bg_cfg(reserve=8))
        ok, a, out = self.bl(bg_cfg(reserve=16), yes=True)
        self.assertFalse(ok, out)
        self.assertIn('new bootloader RTC reserve 16 bytes, running app reserve 8 bytes', out)

    def test_stock_bootloader_mismatch_only_warns(self):
        self.keep(bg_cfg(reserve=8))
        ok, a, out = self.bl(bg_cfg(guard=False, reserve=16))
        self.assertTrue(ok, out)
        self.assertIn('stock bootloader', out)
        self.assertFalse(a.would_refuse)

    def test_running_config_contradicts_device(self):
        self.keep(bg_cfg(guard=False))
        ok, a, out = self.bl(bg_cfg())
        self.assertIn('UNVERIFIED', out)
        self.assertNotIn('bootguard: ok', out)

    def test_matching_bootloader_passes(self):
        self.keep(bg_cfg())
        ok, a, out = self.bl(bg_cfg())
        self.assertTrue(ok, out)
        self.assertIn('bootguard: ok', out)

    def test_guarded_bootloader_under_guardless_app_refused(self):
        self.keep(bg_cfg())
        ok, _, out = self.bl(bg_cfg(), bg=None)
        self.assertFalse(ok, out)
        ok, _, out = self.bl(bg_cfg(), bg=None, allow_bootguard_mismatch=True)
        self.assertTrue(ok, out)

    def test_unknown_unverified(self):
        ok, a, out = self.bl(None)
        self.assertIn('bootguard: UNVERIFIED (no build config for the bootloader', out)
        ok, a, out = self.bl(bg_cfg())
        self.assertIn('bootguard: UNVERIFIED (new bootloader reserve 16 bytes, running app unknown', out)
        self.assertTrue(a.would_refuse)


class RecordWhat(unittest.TestCase):
    def test_bootloader_record_names_the_bootloader(self):
        # known-bad: printed "None" for a bootloader push (2026-12-15, bench139c)
        r = {'method': 'ota-bootloader-mqtt', 'app_version': 'fry-brk1-1804-g5a2cd5f2',
             'bootloader': 'idf v6.0.3 v1, Dec 15 2026 19:19:42, len 22704, sha 2ff104f0fab29287'}
        self.assertEqual(M.record_what(r), 'bootloader sha 2ff104f0fab29287')

    def test_app_record_and_unknown(self):
        self.assertEqual(M.record_what({'version': 'v1'}), 'v1')
        self.assertEqual(M.record_what({}), '?')


if __name__ == '__main__':
    unittest.main()
