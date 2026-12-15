#!/usr/bin/env python3
"""Host tests for etc/ota.py (the MQTT pipeline) and fugu_console's app-OTA handling; no device.
Run: .venv/bin/python3 etc/test_ota_mqtt.py"""
import contextlib
import io
import os
import queue
import re
import sys
import tempfile
import threading
import time
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.modules.setdefault("serial", types.ModuleType("serial"))

import ota as M  # noqa: E402
import fugu_console as F  # noqa: E402
from etc.fugu.console import Console  # noqa: E402
from etc.fugu.transport import Transport  # noqa: E402

BOOTINFO = """\
reset reason: SW
running: ota_1 @0x1f0000 (1920KB)  rollback=VALID
heap: free=100 min-ever=50 largest=40
uptime: 7 s, app fugu-firmware v1.0 fry-brk1-120-geecc43a (built Nov 12 2026 10:00:00, IDF v6.0.3)
bootloader: idf v6.0.3 v1, Nov 12 2026, len 1, sha 00
""".splitlines()


class Bootinfo(unittest.TestCase):
    def test_parse(self):
        b = M.parse_bootinfo(BOOTINFO)
        self.assertEqual(b, dict(uptime=7, project='fugu-firmware', version='fry-brk1-120-geecc43a',
                                 built='Nov 12 2026 10:00:00', idf='v6.0.3',
                                 partition='ota_1', rollback='VALID',
                                 bootloader='idf v6.0.3 v1, Nov 12 2026, len 1, sha 00'))
        self.assertIsNone(M.parse_bootinfo(['reset reason: SW', 'OK: bootinfo']))

    def test_judge(self):
        before = dict(uptime=5000, version='old', partition='ota_0')
        new = 'new'
        cases = [  # after, elapsed, verdict
            (dict(uptime=20, version='new', partition='ota_1'), 60, 'ok'),
            (dict(uptime=20, version='new'), 60, 'ok'),                       # slot unknown
            (dict(uptime=20, version='old', partition='ota_0'), 60, 'old-image'),
            (dict(uptime=20, version='new', partition='ota_0'), 60, 'old-image'),  # same slot
            (dict(uptime=5060, version='old', partition='ota_0'), 60, 'no-reboot'),
            (dict(uptime=5060, version='new', partition='ota_1'), 60, 'no-reboot'),
            (dict(uptime=5070, version='new', partition='ota_1'), 60, 'no-reboot'),  # uptime kept growing
            (dict(uptime=70, version='new', partition='ota_1'), 60, 'ok'),  # uptime fell below before's
        ]
        for after, elapsed, want in cases:
            self.assertEqual(M.judge(before, after, new, elapsed)[0], want, after)

    def test_forced_same_version_needs_slot_change(self):
        before = dict(uptime=900, version='v', partition='ota_0')
        self.assertEqual(M.judge(before, dict(uptime=3, version='v', partition='ota_1'), 'v', 50)[0], 'ok')
        self.assertEqual(M.judge(before, dict(uptime=3, version='v', partition='ota_0'), 'v', 50)[0],
                         'old-image')


class Summary(unittest.TestCase):
    def test_dry_run_refusal_is_not_ok(self):
        s = M.summary(['a', 'b', 'c'], {'a': 0, 'b': 'refuse'})
        self.assertIn('a ok', s)
        self.assertIn('b would refuse', s)
        self.assertIn('c not run', s)


class Guards(unittest.TestCase):
    def test_unconfirmed_running_image_refused_non_interactively(self):
        a = NS(bin='/nonexistent/fugu-firmware.bin', no_driver_check=True, dry_run=False, yes=False)
        img = dict(version='v1')
        stdin = sys.stdin
        sys.stdin = open(os.devnull)
        try:
            self.assertFalse(M.guards(a, None, img, dict(rollback='PENDING_VERIFY')))
            self.assertTrue(M.guards(a, None, img, dict(rollback='VALID')))
            a.dry_run = True
            a.would_refuse = False
            self.assertTrue(M.guards(a, None, img, dict(rollback='VALID')))
            self.assertFalse(a.would_refuse)
            self.assertTrue(M.guards(a, None, img, dict(rollback='PENDING_VERIFY')))
            self.assertTrue(a.would_refuse)  # -n must not pass where the real run would stop
            a.would_refuse, a.yes = False, True
            self.assertTrue(M.guards(a, None, img, dict(rollback='PENDING_VERIFY')))
            self.assertFalse(a.would_refuse)
            a.yes = False
            self.assertTrue(M.guards(a, None, dict(version='v1-dirty'), {}))
        finally:
            sys.stdin.close()
            sys.stdin = stdin


class DeviceLock(unittest.TestCase):
    """device_lock_check against a fake lock.sh: (status exit, status text, mine exit)."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        os.mkdir(os.path.join(self.dir.name, 'x.lock'))
        p = patch.dict(os.environ, {'AGENT_LOCK_DIR': self.dir.name})
        p.start()
        self.addCleanup(p.stop)

    def park(self, reason='tele trial until 12-16 12:00Z'):
        with open(os.path.join(self.dir.name, 'x.lock', 'parked'), 'w') as f:
            f.write(f'1797300000\n{reason}\n')

    @staticmethod
    def fake(st_rc, st_out, mine_rc=1, boom=False):
        calls = []

        def run(cmd, **kw):
            calls.append(cmd[1])
            if boom:
                raise OSError('lock.sh missing')
            if cmd[1] == 'status':
                return NS(returncode=st_rc, stdout=st_out, stderr='')
            return NS(returncode=mine_rc, stdout='', stderr='')
        return run, calls

    def check(self, dry, *fk, **kw):
        a = NS(dry_run=dry, would_refuse=False, lock_wait=0.0, ignore_device_lock=False)
        run, calls = self.fake(*fk, **kw)
        with contextlib.redirect_stdout(io.StringIO()):
            ok = M.device_lock_check(a, 'bench139c', run=run)
        return ok, a.would_refuse, calls

    def test_free_stale_unregistered_and_mine_pass(self):
        self.assertEqual(self.check(False, 0, 'FREE bench-139c')[:2], (True, False))
        self.assertEqual(self.check(False, 1, 'HELD x by pid 1 [stale — holder pid dead]')[:2], (True, False))
        self.assertEqual(self.check(False, 2, "REFUSED 'x': not a registered resource.")[:2], (True, False))
        self.assertEqual(self.check(False, 1, 'HELD bench-139c by pid 5', mine_rc=0)[:2], (True, False))

    def test_held_by_another_caller_refused(self):
        held = (1, 'HELD bench-139c by pid 5124, session <none> [idle 19m]')
        self.assertEqual(self.check(False, *held)[:2], (False, False))
        self.assertEqual(self.check(True, *held)[:2], (True, True))  # -n reports the refusal

    def test_stale_word_elsewhere_and_flags(self):
        live = 'HELD bench-139c by pid 5, session stale-full-fix [PARKED 3m: testing stale BMS]'
        self.assertFalse(self.check(False, 1, live)[0])
        flag = 'FLAGGED bench-139c:\n  reason: rig rewired\n'
        self.assertTrue(self.check(False, 1, flag + 'HELD bench-139c by pid 5', mine_rc=0)[0])  # the holder
        self.assertFalse(self.check(False, 1, flag + 'HELD bench-139c by pid 5')[0])
        self.assertFalse(self.check(False, 1, flag + 'HELD x by pid 1 [stale — holder pid dead]')[0])
        self.assertFalse(self.check(False, 1, 'FREE bench-139c (but FLAGGED — acquire will refuse)')[0])
        self.assertFalse(self.check(False, 1, 'HELD x by pid 5 [lease EXPIRED 3m ago -- takeable]')[0])

    def test_stale_parked_refused(self):
        stale = 'HELD x by pid 1, session <none> [stale — holder pid dead]'
        self.assertTrue(self.check(False, 1, stale)[0])  # unparked, unflagged: free to take
        self.park()
        a = NS(dry_run=False, would_refuse=False, lock_wait=0.0, ignore_device_lock=False)
        run, _ = self.fake(1, stale)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.assertFalse(M.device_lock_check(a, 'x', run=run))
        self.assertIn('tele trial until 12-16 12:00Z', buf.getvalue())
        self.assertIn('ask its owner', buf.getvalue())
        self.assertEqual(self.check(True, 1, stale)[:2], (True, True))
        self.assertTrue(self.check(False, 1, stale, mine_rc=0)[0])  # the parker itself
        a.ignore_device_lock = True
        self.assertTrue(M.device_lock_check(a, 'x', run=run))

    def test_stale_park_state_unevaluable_refused(self):
        stale = 'HELD {} by pid 1 [stale — holder pid dead]'
        self.assertFalse(self.check(False, 1, stale.format('gone'))[0])  # lock dir vanished
        self.assertFalse(self.check(False, 1, stale.format('a/b'))[0])
        os.mkdir(os.path.join(self.dir.name, 'x.lock', 'parked'))  # unreadable as a file
        self.assertFalse(self.check(False, 1, stale.format('x'))[0])

    def test_lock_wait_polls_until_free(self):
        a = NS(dry_run=False, would_refuse=False, lock_wait=5.0, ignore_device_lock=False)
        seq = iter([NS(returncode=1, stdout='HELD x by pid 5', stderr=''), NS(returncode=1, stdout='', stderr=''),
                    NS(returncode=0, stdout='FREE x', stderr='')])
        with patch.object(M.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(M.device_lock_check(a, 'x', run=lambda *c, **k: next(seq)))

    def test_lock_wait_gives_up_at_the_deadline(self):
        a = NS(dry_run=False, would_refuse=False, lock_wait=0.05, ignore_device_lock=False)
        run, calls = self.fake(1, 'HELD x by pid 5')
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(M.device_lock_check(a, 'x', run=run))
        self.assertGreaterEqual(calls.count('status'), 1)

    def test_unevaluable_is_refused_not_ok(self):
        self.assertFalse(self.check(False, 1, 'HELD x by pid 5', mine_rc=3)[0])  # mine: cannot tell yet
        self.assertFalse(self.check(False, 0, '')[0])
        self.assertFalse(self.check(False, 7, 'garbage')[0])
        self.assertFalse(self.check(False, 0, '', boom=True)[0])

    def test_override(self):
        a = NS(dry_run=False, would_refuse=False, lock_wait=0.0, ignore_device_lock=True)
        run, calls = self.fake(1, 'HELD x by pid 5')
        self.assertTrue(M.device_lock_check(a, 'bench139c', run=run))
        self.assertEqual(calls, [])


class ChannelMentions(unittest.TestCase):
    def log(self, rows):
        fd, p = tempfile.mkstemp(suffix='.ndjson')
        with os.fdopen(fd, 'w') as f:
            for r in rows:
                f.write((r if isinstance(r, str) else __import__('json').dumps(r)) + '\n')
        self.addCleanup(os.unlink, p)
        return p

    def test_filter_window_and_last(self):
        now = 1_800_000_000
        p = self.log([{'from': 'a', 'ts': now - 80 * 3600, 'text': 'fry trial old'},
                      {'from': 'b', 'ts': now - 3600, 'text': 'started tele trial on fry until Tue'},
                      {'from': 'c', 'ts': now - 60, 'text': 'flat OTA done; frying pan, fryer'},
                      'not json', '{"ts": "x"}',
                      {'from': 'd', 'ts': now - 30, 'text': 'FRY: OTA after 14:13Z'},
                      {'from': 'e', 'ts': now - 20, 'text': 'image fry-brk1-1754 on bench139c'},
                      {'from': 'f', 'ts': 1e20, 'text': 'fry far future'}, '{"ts": Infinity, "text": "fry"}'])
        hits = M.channel_mentions('fry', p, now=now)
        self.assertEqual([h[1] for h in hits], ['b', 'd', 'e'])
        self.assertEqual([h[1] for h in M.channel_mentions('fry', p, now=now, last=1)], ['e'])
        self.assertEqual(M.channel_mentions('flu', p, now=now), [])

    def test_missing_file_is_unverified_not_empty(self):
        self.assertIsNone(M.channel_mentions('fry', '/nonexistent/fugu.ndjson'))
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            M.print_channel_mentions('fry', '/nonexistent/fugu.ndjson')
        self.assertEqual(buf.getvalue().count('\n'), 1)
        self.assertIn('channel: unverified', buf.getvalue())

    def test_print_lists_messages(self):
        p = self.log([{'from': 'pmini', 'ts': time.time() - 60, 'text': 'fry tele trial\nwatched by havan'}])
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            M.print_channel_mentions('fry', p)
        self.assertIn('pmini: fry tele trial watched by havan', buf.getvalue())


class FakeConfCon:
    """get-config replies from a {file: text} map; a file mapped to None never completes."""
    def __init__(self, files):
        self.files, self.sent = files, []

    def command(self, cmd, timeout=None):
        self.sent.append(cmd)
        f = cmd.split()[1]
        text = self.files.get(f, f"W (1) conf: cannot read ConfFile /littlefs/conf/{f}")
        return Dropped() if text is None else Ok(text.splitlines())


class Ok(list):
    ok = True


class Dropped(list):
    ok = False


class ConfKeys(unittest.TestCase):
    def run_check(self, files, image=b"adc_fake_freq was renamed to adc_freq\0", yes=False):
        with tempfile.NamedTemporaryFile(suffix=".bin") as f:
            f.write(image)
            f.flush()
            a = NS(bin=f.name, img=f.name, dry_run=False, yes=yes, would_refuse=False)
            con = FakeConfCon(files)
            stdin = sys.stdin
            sys.stdin = open(os.devnull)
            try:
                return M.conf_keys_check(a, con, "dev"), a
            finally:
                sys.stdin.close()
                sys.stdin = stdin

    def test_leftover_key_refused_even_with_yes(self):
        ok, a = self.run_check({"board.conf": "I (1) main: Conf '/littlefs/conf/board.conf:adc_fake_freq' = '1'"},
                               yes=True)
        self.assertFalse(ok)
        self.assertTrue(a.would_refuse)

    def test_clean_and_missing_files_pass(self):
        ok, a = self.run_check({"board.conf": "I (1) main: Conf '/littlefs/conf/board.conf:adc_freq' = '1'"})
        self.assertTrue(ok)
        self.assertFalse(a.would_refuse)

    def test_wire_protect_2_refused_for_guardless_image(self):
        conf = {"limits.conf": "I (1) main: Conf '/littlefs/conf/limits.conf:wire_protect' = '2'"}
        guardless = b"wire_protect=2 needs CONFIG_FUGU_WITH_WIRE_GUARD (m != 2) is false\0"
        ok, a = self.run_check(conf, image=guardless, yes=True)
        self.assertFalse(ok)
        self.assertTrue(a.would_refuse)
        ok, a = self.run_check(conf)
        self.assertTrue(ok)
        one = {"limits.conf": conf["limits.conf"].replace("'2'", "'1'")}
        ok, a = self.run_check(one, image=guardless)
        self.assertTrue(ok)
        for v in ("0x2", "02", "0b10", "258"):
            ok, a = self.run_check({"limits.conf": conf["limits.conf"].replace("'2'", f"'{v}'")}, image=guardless)
            self.assertFalse(ok, v)

    def test_bms_source_ha_refused_for_image_without_ha_bms(self):
        conf = {"charger.conf": "I (1) main: Conf '/littlefs/conf/charger.conf:bms_source' = 'ha'"}
        no_ha = b"bms_source=ha needs a build with CONFIG_FUGU_WITH_HA_BMS (src != \"ha\") is false\0"
        ok, a = self.run_check(conf, image=no_ha, yes=True)
        self.assertFalse(ok)
        self.assertTrue(a.would_refuse)
        ok, a = self.run_check(conf)
        self.assertTrue(ok)
        mqtt = {"charger.conf": conf["charger.conf"].replace("'ha'", "'mqtt'")}
        ok, a = self.run_check(mqtt, image=no_ha)
        self.assertTrue(ok)

    def test_unread_file_is_unverified_not_clean(self):
        ok, a = self.run_check({"sensor.conf": None})
        self.assertFalse(ok)
        ok, a = self.run_check({"sensor.conf": None}, yes=True)
        self.assertTrue(ok)


def havan_log(path):
    """(t, line)s of a pv/fugu_console.log excerpt ('YYYY-MM-DD HH:MM:SS,mmm  <dev>: <line>')."""
    out = []
    for raw in open(path, encoding='utf-8'):
        if m := re.match(r'\S+ (\d+):(\d+):(\d+),(\d+)\s+[\w.-]+: (.*)$', raw.rstrip('\n')):
            out.append((int(m[1]) * 3600 + int(m[2]) * 60 + int(m[3]) + int(m[4]) / 1000, m[5]))
    return out


class BootWatch(unittest.TestCase):
    """Post-OTA fault watch, calibrated on fry's real OTA boot 2026-11-23 10:46 (a clean boot)."""
    LOG = havan_log(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'testdata',
                                 'ota_boot_fry_20261123.txt'))

    def test_fixture_has_the_lines_that_were_flagged(self):
        text = [l for _, l in self.LOG]
        for want in ('Rebooting', 'I (9992) mppt: backoff 30s [sweep-no-mpp]'):
            self.assertIn(want, text)
        self.assertTrue(any(l.startswith('ina22x: i2c_hs_freq') for l in text))
        self.assertTrue(any('START blocked: backoff' in l for l in text))

    def test_clean_boot_has_no_faults(self):
        self.assertEqual(M.boot_faults(self.LOG), [])
        self.assertTrue(M.new_boot(self.LOG)[0][1].startswith('ina22x: i2c_hs_freq'))

    def test_faults_after_the_boot(self):
        t = self.LOG[-1][0]
        bad = ['E (30000) ina22x: 3 timeout!', 'W (31000) mppt: backoff 5s [Vout-OV]',
               'E (32000) main: ADC stall 250 ms, shutdown (nSamples=1)', 'reset reason: TASK_WDT',
               'W (33000) mppt: PSU escalated backoff 60s [supply-UV] (trip 3)',
               'E (34000) main: Loop latency high (10<50 Hz), shutdown! (nSamples=1 D=0 rt=1.0s)',
               "Guru Meditation Error: Core  1 panic'ed (LoadProhibited)", 'Rebooting']
        ok = ['I (35000) mppt: backoff 30s [sweep-no-mpp]', 'reset reason: SW',
              'W (35500) mppt: backoff 4s [term-restored] mid-sweep', 'W (35600) mppt: backoff 4s [term-restored]',
              'W (35700) mppt: backoff 4s [stale-full]',
              'I (36000) mppt: START blocked: backoff (Vin=1 Vout=2 ntc=3 mcu=4)',
              'netguard: mqtt down 0 s, re-inits 0, guard reboots 0 since power-on']
        lines = self.LOG + [(t + 1 + k * 0.1, l) for k, l in enumerate(bad + ok)]
        self.assertEqual(M.boot_faults(lines), bad)

    def test_pre_boot_lines_ignored_and_fallback(self):
        k = next(i for i, (_, l) in enumerate(self.LOG) if 'OTA Succeed' in l)
        t = self.LOG[k][0]
        lines = self.LOG[:k + 1] + [(t, 'W (2116950) mppt: backoff 5s [Vout-OV]')] + self.LOG[k + 1:]
        self.assertEqual(M.boot_faults(lines), [])
        no_succeed = [x for x in self.LOG if 'OTA Succeed' not in x[1]]
        self.assertIsNone(M.new_boot(no_succeed))
        boot_t = next(x[0] for x in self.LOG if x[1].startswith('ina22x')) - 1
        self.assertEqual(M.boot_faults(no_succeed, boot_t), [])
        self.assertEqual(M.boot_faults(no_succeed, None), ['no new boot found in the log (unverified)'])

    def test_summary_names_devices_not_run(self):
        self.assertEqual(M.summary(['fry', 'flat'], {'fry': 1}), '\nsummary: fry FAILED, flat not run')
        self.assertEqual(M.summary(['fry', 'flat'], {'fry': 0, 'flat': 0}), '\nsummary: fry ok, flat ok')


class OtaLines(unittest.TestCase):
    cmd = 'ota http://192.168.1.200:9000/fugu-firmware.bin'

    def test_is_app_ota(self):
        self.assertTrue(F.is_app_ota(self.cmd))
        self.assertFalse(F.is_app_ota('ota bootloader http://x/b.bin'))
        self.assertFalse(F.is_app_ota('ota'))
        self.assertFalse(F.is_app_ota('otab begin 1 2'))

    def test_classify(self):
        c = lambda l: F.classify_ota_line(l, self.cmd)
        self.assertEqual(c('I (123) ota: OTA Succeed, Rebooting...'), 'succeeded')
        self.assertEqual(c('E (123) ota: Firmware upgrade failed'), 'failed')
        self.assertEqual(c('W (123) main: ota: update failed'), 'failed')
        # src/sys/ota.cpp doOta (bench139c 2026-12-15: missed, the run waited the full 330 s)
        self.assertEqual(c('E (71964) ota: update failed: ESP_ERR_HTTP_CONNECT at 0 % (0/0 B) after 10.0 s, '
                           'old image kept'), 'failed')
        self.assertEqual(c('W (1) main: ota: RT shutdown transition timed out'), 'failed')
        self.assertEqual(c('E (9) ota: Ota timeout after 300.0 seconds'), 'failed')
        self.assertEqual(c('ERR: ' + self.cmd), 'failed')
        for benign in ('I (1) ota: Download Progress:   42 %', 'I (1) ota: Watchdog task started',
                       'App: fugu-firmware v1.0 old (built x, IDF y)', 'Uptime: 5 s',
                       'I (1) ota: Attempting to download update from http://x'):
            self.assertIsNone(c(benign), benign)

    def test_relevant_filter(self):
        self.assertTrue(M.is_relevant('I (1) ota: Download Progress:  3 %'))
        self.assertFalse(M.is_relevant('Vin 40.1V Vout 27.2V P 120W'))


class FakeTransport(Transport):
    """Replays scripted lines after the first write; optionally goes dead."""

    def __init__(self, script, die=False):
        self.script, self.die, self.rx, self.sent, self.alive = script, die, queue.Queue(), [], True

    def open(self):
        pass

    def is_alive(self):
        return self.alive

    def write(self, data):
        self.sent.append(data.decode())

        def play():
            for delay, line in self.script:
                time.sleep(delay)
                self.rx.put((line + '\n').encode())
            if self.die:
                self.alive = False
        threading.Thread(target=play, daemon=True).start()

    def read(self):
        try:
            return self.rx.get(timeout=0.05)
        except queue.Empty:
            return b''

    def close(self):
        pass


class RunOta(unittest.TestCase):
    cmd = 'ota http://h/f.bin'

    def run_script(self, script, **kw):
        t = FakeTransport(script, die=kw.pop('die', False))
        con = Console(t)
        try:
            return F.run_ota(con, self.cmd, **kw), t
        finally:
            con.close()

    def test_success_returns_at_succeed_line(self):
        t0 = time.monotonic()
        (out, lines, pct), t = self.run_script(
            [(0, 'App: old'), (0, 'I (1) ota: Download Progress:  99 %'),
             (0, 'I (1) ota: Download Progress: 100 %'), (0, 'I (2) ota: OTA Succeed, Rebooting...')],
            timeout=10)
        self.assertEqual((out, pct), ('succeeded', 100))
        self.assertLess(time.monotonic() - t0, 3)
        self.assertEqual(t.sent, [self.cmd + '\r\n'])

    def test_failure(self):
        (out, _, pct), _ = self.run_script(
            [(0, 'I (1) ota: Download Progress:   1 %'), (0, 'E (2) ota: Firmware upgrade failed')],
            timeout=10)
        self.assertEqual((out, pct), ('failed', 1))

    def test_silence_and_timeout_and_drop(self):
        self.assertEqual(self.run_script([(0, 'x')], timeout=10, silence=1)[0][0], 'silent')
        self.assertEqual(self.run_script([], timeout=1)[0][0], 'timeout')
        self.assertEqual(self.run_script([(0, 'x')], timeout=10, die=True)[0][0], 'dropped')


class EnvAndFilter(unittest.TestCase):
    def test_etc_file_prefers_local(self):
        self.assertEqual(F.etc_file('ota_mqtt.py'), os.path.join(os.path.dirname(F.__file__), 'ota_mqtt.py'))

    def test_load_env_shell_wins(self):
        with tempfile.NamedTemporaryFile('w', suffix='.env', delete=False) as f:
            f.write('# c\nZZ_OTA_A=file\nZZ_OTA_B=file\n')
        os.environ['ZZ_OTA_A'] = 'shell'
        try:
            F.load_env_file(f.name)
            self.assertEqual((os.environ['ZZ_OTA_A'], os.environ['ZZ_OTA_B']), ('shell', 'file'))
        finally:
            os.unlink(f.name)
            for k in ('ZZ_OTA_A', 'ZZ_OTA_B'):
                os.environ.pop(k, None)

    def test_exact_hostname_match(self):
        t = M.ExactMqtt('h', device='flat')
        for topic in ('pv/log/flat2', 'pv/log/xflat', 'pv/log/flat/cmd', 'pv/log/flat'):
            t._on_message(None, None, NS(topic=topic, payload=b'x\n'))
        self.assertEqual(t.hostname, 'flat')
        self.assertEqual(t._rx.qsize(), 1)

    def test_same_24(self):
        self.assertTrue(M.same_24('192.168.1.204', '192.168.1.200'))
        self.assertFalse(M.same_24('100.64.0.3', '192.168.1.200'))
        self.assertFalse(M.same_24(None, '192.168.1.200'))


class RunDeviceTest(unittest.TestCase):
    def test_lost_link_is_a_failure_not_a_traceback(self):
        def boom(*a):
            raise ConnectionError("MQTT broker did not acknowledge command 'get-config sensor.conf'")
        orig, M.ota_device = M.ota_device, boom
        try:
            self.assertEqual(2, M.run_device(NS(), 'fry', None, None, None, None))
        finally:
            M.ota_device = orig

    def test_lost_link_message_says_nothing_was_sent(self):
        import io, contextlib
        def boom(*a):
            raise ConnectionError('x')
        orig, M.ota_device = M.ota_device, boom
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                M.run_device(NS(), 'fry', None, None, None, None)
        finally:
            M.ota_device = orig
        self.assertIn('before `ota` was sent', buf.getvalue())

    def test_other_errors_still_raise(self):
        def boom(*a):
            raise ValueError('bug')
        orig, M.ota_device = M.ota_device, boom
        try:
            self.assertRaises(ValueError, M.run_device, NS(), 'fry', None, None, None, None)
        finally:
            M.ota_device = orig


class FakeBootCon:
    """Answers bootinfo with `infos` in turn (the last one repeats)."""

    def __init__(self, *infos):
        self.infos, self.closed = list(infos), False

    def command(self, cmd, timeout=None):
        return self.infos.pop(0) if len(self.infos) > 1 else self.infos[0]

    def close(self):
        self.closed = True


NEW_IMAGE = dict(version='fry-brk1-120-geecc43a', date='Nov 12 2026', time='10:00:00')
OLD_BOOT = [l.replace('ota_1 @0x1f0000', 'ota_0 @0x10000').replace('uptime: 7 s', 'uptime: 9000 s')
            .replace('120-geecc43a', '110-gaaaaaaa') for l in BOOTINFO]


class LostLink(unittest.TestCase):
    """Link lost after `ota` was sent (flat 2026-12-08: the OTA worked, the run reported it failed)."""
    URL = 'http://192.168.1.200:9000/fugu-firmware-811d37e8.bin'

    def args(self, **kw):
        return NS(**dict(dict(relink_timeout=60, broker='b', port=1, wait=1, cur='fry', valid_timeout=5, watch=0,
                              relay_log='pv/fugu_console.log'), **kw))

    def test_relink_reads_the_new_boot(self):
        tries = []

        def endpoint(host, port):
            tries.append(1)
            if len(tries) == 1:
                raise RuntimeError('ssh tunnel did not come up')
            return '127.0.0.1', 5, None
        con = FakeBootCon(BOOTINFO)
        before = M.parse_bootinfo(OLD_BOOT)
        with patch.object(M, 'broker_endpoint', endpoint), patch.object(M, 'connect', lambda *a: con), \
                patch.object(M.time, 'sleep', lambda s: None), contextlib.redirect_stdout(io.StringIO()):
            r = M.relink(self.args(), 'fry', before, NEW_IMAGE, time.monotonic() - 200)
        self.assertIsNotNone(r)
        self.assertIs(r[0], con)
        self.assertEqual('ok', r[2], r[3])
        self.assertEqual(2, len(tries))

    def test_relink_gives_up_as_lost(self):
        clock = iter(range(0, 10000, 20))
        with patch.object(M, 'broker_endpoint', side_effect=RuntimeError('down')), \
                patch.object(M.time, 'monotonic', lambda: next(clock)), patch.object(M.time, 'sleep', lambda s: None), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertIsNone(M.relink(self.args(), 'fry', M.parse_bootinfo(OLD_BOOT), NEW_IMAGE, 0))

    def relay_text(self, with_cmd=True):
        lines = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'testdata',
                                  'ota_boot_fry_20261123.txt'), encoding='utf-8').read().splitlines()
        head = [f"2026-11-23 10:44:00,000      fry: I (2000000) main: received serial command: 'ota {u}'"
                for u in ('http://old/x.bin', self.URL)] if with_cmd else []
        other = ['2026-11-23 10:44:00,500     flat: W (1) mppt: backoff 5s [Vout-OV]']
        return '\n'.join(head + other + lines) + '\n'

    def run_log(self, text):
        with patch.object(M.subprocess, 'run', return_value=NS(returncode=0, stdout=text, stderr='')):
            return M.relay_log(self.args(), 'fry', self.URL)

    def test_relay_log_missing_file_is_an_error(self):
        with patch.object(M.subprocess, 'run', return_value=NS(returncode=3, stdout='', stderr='no such file')) as run:
            self.assertRaises(RuntimeError, M.relay_log, self.args(relay_log='a b'), 'fry', self.URL)
        self.assertIn("test -r 'a b'", run.call_args[0][0][-1])

    def test_relay_log_starts_at_this_ota_command(self):
        lines = self.run_log(self.relay_text())
        self.assertIn(self.URL, lines[0][1])
        self.assertFalse(any('Vout-OV' in l for _, l in lines))  # flat's line is not fry's
        self.assertEqual([], M.boot_faults(lines))
        self.assertIsNone(self.run_log(self.relay_text(with_cmd=False)))

    def test_verify_with_relay_log(self):
        con = FakeBootCon(BOOTINFO)
        with contextlib.redirect_stdout(io.StringIO()):
            ok, text = M.verify(self.args(), con, M.Tap(), NEW_IMAGE, 0.0,
                                lambda: self.run_log(self.relay_text()))
            self.assertTrue(ok, text)
            ok, text = M.verify(self.args(), con, M.Tap(), NEW_IMAGE, 0.0, lambda: None)
            self.assertFalse(ok)
            self.assertIn('UNVERIFIED', text)

            boot = self.run_log(self.relay_text())
            k = boot.index(M.new_boot(boot)[3])  # the writer stalled 4 lines into the new boot
            with patch.object(M.time, 'sleep', lambda s: None):
                ok, text = M.verify(self.args(watch=120), con, M.Tap(), NEW_IMAGE, 0.0, lambda: boot[:k + 1])
            self.assertFalse(ok)
            self.assertIn('UNVERIFIED', text)

            def unreachable():
                raise RuntimeError('ssh exit 255')
            ok, text = M.verify(self.args(), con, M.Tap(), NEW_IMAGE, 0.0, unreachable)
            self.assertFalse(ok)
            self.assertIn('UNVERIFIED', text)


class Clock:
    """monotonic/time/sleep for verify(); `slept` s of host sleep pass during the first sleep() (macOS: monotonic
    stands still then, the wall clock does not)."""

    def __init__(self, slept=0.0):
        self.mono, self.wall, self.slept = 1000.0, 5000.0, slept

    def sleep(self, s):
        self.mono += s
        self.wall += s + self.slept
        self.slept = 0.0


class WatchGaps(unittest.TestCase):
    """A tap with a hole (this host asleep, link down) must not pass as a clean boot log (2026-12-12: the Mac
    slept 80 min in the middle of a watch)."""
    CLEAN = [(0.0, 'I (16944) ota: OTA Succeed, Rebooting...'), (1.0, 'I (100) main: boot')] + \
        [(1.0 + k, f'I ({100 + 1000 * k}) main: V=60/27') for k in range(1, 5000, 50)]
    FAULT = CLEAN[:30] + [(1380.0, 'E (1380000) main: ADC stall 300 ms, shutdown')] + CLEAN[30:]

    def run_verify(self, slept, relay, tap_until=120, end_uptime=None, watch=120, pending=False, end_reply_s=0.0,
                   end_drops=0):
        clock = Clock(slept)
        tap = M.Tap()
        tap.extend((clock.mono + k, 'V=60.0/27.0 I=1.0/2.0A 54.0W st=MPPT') for k in range(0, tap_until, 3))
        end = [l.replace('uptime: 7 s', f'uptime: {end_uptime or 7 + watch} s') for l in BOOTINFO]
        infos = [[l.replace('rollback=VALID', 'rollback=PENDING_VERIFY') for l in BOOTINFO]] if pending else []
        con = FakeBootCon(*infos, BOOTINFO, *[[]] * end_drops, end)
        if end_drops:  # each dropped end request costs ask() its 8 s reply window
            cmd1 = con.command

            def dropping(*a, **k):
                r = cmd1(*a, **k)
                if r == []:
                    clock.sleep(8.0)
                return r
            con.command = dropping
        if end_reply_s:  # the end bootinfo reply comes back `end_reply_s` after it was sent
            cmd0 = con.command

            def slow(*a, **k):
                r = cmd0(*a, **k)
                if r is end:
                    clock.sleep(end_reply_s)
                return r
            con.command = slow
        args = NS(cur='fry', valid_timeout=90, watch=watch, relay_log='pv/fugu_console.log')
        with patch.object(M.time, 'monotonic', lambda: clock.mono), patch.object(M.time, 'time', lambda: clock.wall), \
                patch.object(M.time, 'sleep', clock.sleep), contextlib.redirect_stdout(io.StringIO()) as out:
            ok, text = M.verify(args, con, tap, NEW_IMAGE, 0.0, None, relay)
        return ok, text, out.getvalue()

    def test_no_gap_judges_the_tap(self):
        ok, text, out = self.run_verify(0, lambda: self.fail('relay log read without a gap'))
        self.assertTrue(ok, text)
        self.assertNotIn('relay host', out)

    def test_host_sleep_reads_the_relay_log(self):
        ok, text, out = self.run_verify(4800, lambda: self.FAULT, end_uptime=4930)
        self.assertFalse(ok, text)  # old code: the tap had no hole in monotonic time and passed it
        self.assertIn('this host slept 4800 s', out)
        self.assertIn('1 fault line', text)
        ok, text, _ = self.run_verify(4800, lambda: self.CLEAN, end_uptime=4930)
        self.assertTrue(ok, text)

    def test_host_sleep_without_relay_log_is_unverified(self):
        ok, text, _ = self.run_verify(4800, lambda: None, end_uptime=4930)
        self.assertFalse(ok)
        self.assertIn('UNVERIFIED: boot log incomplete (this host slept 4800 s)', text)

    def test_link_gap_reads_the_relay_log(self):
        ok, text, out = self.run_verify(0, lambda: self.FAULT, tap_until=30)  # silent for the last 93 s
        self.assertIn('no console line for 93 s', out)
        self.assertFalse(ok, text)
        self.assertIn('1 fault line', text)

    def test_host_sleep_before_valid_reads_the_relay_log(self):
        # asleep while waiting for rollback=VALID, i.e. right after the boot
        ok, text, out = self.run_verify(4800, lambda: self.FAULT, pending=True)
        self.assertIn('this host slept 4800 s', out)
        self.assertFalse(ok, text)
        self.assertIn('1 fault line', text)

    def test_no_relay_is_unverified(self):
        ok, text, _ = self.run_verify(4800, None, end_uptime=4930)
        self.assertFalse(ok)
        self.assertIn('UNVERIFIED: boot log incomplete (this host slept 4800 s), no relay log', text)

    def test_relay_log_ending_before_the_slept_watch_is_unverified(self):
        ok, text, _ = self.run_verify(4800, lambda: self.CLEAN[:12], end_uptime=4930)  # reaches uptime ~500 s
        self.assertFalse(ok)
        self.assertIn('UNVERIFIED: the relay log reaches uptime', text)

    def test_relay_log_with_a_hole_is_unverified(self):
        holed = self.CLEAN[:20] + self.CLEAN[25:]  # the device link was down: 300 s missing on the relay too
        ok, text, _ = self.run_verify(4800, lambda: holed, end_uptime=4930)
        self.assertFalse(ok)
        self.assertIn('UNVERIFIED: the relay log has no line for 300 s', text)

    def test_slow_end_reply_is_no_restart(self):
        # 2026-12-13 fry: VALID at uptime 21 s, end bootinfo answered at 142 s, but returned ~8 s later
        ok, text, out = self.run_verify(0, lambda: self.fail('relay log read without a gap'), end_reply_s=8.0)
        self.assertTrue(ok, text)  # old code: 127 + 5 < 7 + 128 -> "device restarted during the watch"
        self.assertNotIn('device restarted', out)

    def test_restart_behind_retried_end_request(self):
        # three dropped end requests (24 s): a restart 20 s into the watch must still be caught
        ok, text, out = self.run_verify(0, lambda: self.fail('relay log read without a gap'), end_drops=3,
                                        end_uptime=120 - 20 + 24)
        self.assertFalse(ok, text)
        self.assertIn('device restarted during the watch', out)
        ok, text, out = self.run_verify(0, lambda: self.fail('relay log read without a gap'), end_drops=3,
                                        end_uptime=7 + 120 + 24)
        self.assertTrue(ok, text)

    def test_restart_while_host_slept(self):
        # restarted ~1000 s before the end of an 80 min sleep: uptime 1000 > 7 + 120 monotonic s
        ok, text, out = self.run_verify(4800, lambda: self.CLEAN, end_uptime=1000)
        self.assertFalse(ok, text)
        self.assertIn('device restarted during the watch', out)


class RtcLayout(unittest.TestCase):
    """rtc_layout_check must say UNVERIFIED, not 'unchanged', when it cannot compare."""
    SYMS = {'g_rtc_state': ('.rtc.data', 0x50000000, 56)}

    def setUp(self):
        import hashlib
        import json
        import struct
        ea = M.elf_archive
        self.tmp = tempfile.mkdtemp()
        self.saved = (ea.ARCHIVE_DIR, ea.BLOBS_DIR, ea.INDEX, ea.PRUNED)
        ea.ARCHIVE_DIR = os.path.join(self.tmp, 'arch')
        ea.BLOBS_DIR = os.path.join(ea.ARCHIVE_DIR, 'blobs')
        ea.INDEX = os.path.join(ea.ARCHIVE_DIR, 'index.jsonl')
        ea.PRUNED = os.path.join(ea.ARCHIVE_DIR, 'pruned.jsonl')
        os.makedirs(ea.BLOBS_DIR)
        self.bd = os.path.join(self.tmp, 'build')
        os.makedirs(self.bd)
        elf = b'\x7fELF-new'
        open(os.path.join(self.bd, 'fugu-firmware.elf'), 'wb').write(elf)
        desc = bytearray(0x100)
        struct.pack_into('<I', desc, 0, ea.APP_DESC_MAGIC)
        desc[0x10:0x15] = b'v1290'
        desc[0x90:0xb0] = hashlib.sha256(elf).digest()
        self.bin = os.path.join(self.bd, 'fugu-firmware.bin')
        open(self.bin, 'wb').write(bytes(desc))

        def row(version, meta_version, sha):
            json.dump({'sha': sha, 'version': meta_version},
                      open(os.path.join(ea.BLOBS_DIR, f'{sha[:8]}.json'), 'w'))
            open(os.path.join(ea.BLOBS_DIR, f'{sha[:8]}.elf.zst'), 'wb').close()
            with open(ea.INDEX, 'a') as f:
                f.write(json.dumps(dict(ts='2026-11-29T10:49:54', device='fry', method='ota-mqtt',
                                        version=version, sha=sha)) + '\n')
        self.row = row

    def tearDown(self):
        import shutil
        ea = M.elf_archive
        ea.ARCHIVE_DIR, ea.BLOBS_DIR, ea.INDEX, ea.PRUNED = self.saved
        shutil.rmtree(self.tmp, ignore_errors=True)

    def check(self, syms=None):
        def extract(sha):
            p = os.path.join(self.tmp, f'old-{sha[:8]}.elf')
            open(p, 'wb').write(b'old')
            return p
        with patch.object(M, 'find_objdump', lambda: '/bin/true'), \
                patch.object(M, 'rtc_symbols', lambda od, elf: dict(syms if syms is not None else self.SYMS)), \
                patch.object(M.elf_archive, 'extract', extract), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            return M.rtc_layout_check('fry', 'v1286', self.bin), out.getvalue()

    def test_row_of_another_build_is_unverified(self):
        # 2026-11-29: the v1286 row held v1289's sha and ELF; "8 RTC symbols unchanged" was wrong
        self.row('v1286', 'v1289', 'ab' * 32)
        res, out = self.check()
        self.assertIsNone(res, out)
        self.assertIn('UNVERIFIED', out)

    def test_not_archived_is_unverified(self):
        res, out = self.check()
        self.assertIsNone(res, out)

    def test_no_symbols_is_unverified(self):
        self.row('v1286', 'v1286', 'cd' * 32)
        res, out = self.check(syms={})
        self.assertIsNone(res, out)

    def test_image_elf_of_another_build_is_unverified(self):
        self.row('v1286', 'v1286', 'cd' * 32)
        open(os.path.join(self.bd, 'fugu-firmware.elf'), 'wb').write(b'\x7fELF-relinked')
        res, out = self.check()
        self.assertIsNone(res, out)

    def test_main_refuses_image_whose_elf_is_another_build(self):
        open(os.path.join(self.bd, 'fugu-firmware.elf'), 'wb').write(b'\x7fELF-relinked')
        argv = ['ota_mqtt.py', '--name', 'bench-x', '--bin', self.bin, '--broker', '127.0.0.1', '-n']
        class Out(io.StringIO):
            def reconfigure(self, **kw):
                pass
        with patch.object(sys, 'argv', argv), contextlib.redirect_stdout(Out()) as out:
            rc = M.main()
        self.assertEqual(rc, 2, out.getvalue())
        self.assertIn('refusing', out.getvalue())

    def _main_killed_mid_push(self, *flags):
        """main() up to the first device, which dies as if the process were killed there."""
        class Out(io.StringIO):
            def reconfigure(self, **kw):
                pass
        def killed(*a, **k):
            raise KeyboardInterrupt
        stub = lambda *a, **k: NS(stop=lambda: None, release=lambda: None)
        argv = ['ota_mqtt.py', '--name', 'bench-x', '--bin', self.bin, '--broker', '127.0.0.1',
                '--no-gw-boost', '--relay', 'never', *flags]
        with patch.object(sys, 'argv', argv), patch.object(M, 'tools_fresh', lambda *a: True), \
                patch.object(M, 'firmware_dirt', lambda *a: []), \
                patch.object(M, 'broker_endpoint', lambda h, p: (h, 1883, None)), \
                patch.object(M, 'route_src', lambda h: '127.0.0.1'), \
                patch.object(M, 'LocalServer', stub), patch.object(M, 'Locks', stub), \
                patch.object(M, 'run_device', killed), contextlib.redirect_stdout(Out()) as out, \
                contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                M.main()
        return out.getvalue()

    def _blob(self):
        import hashlib
        sha = hashlib.sha256(open(os.path.join(self.bd, 'fugu-firmware.elf'), 'rb').read()).hexdigest()
        return sha, os.path.join(M.elf_archive.BLOBS_DIR, f'{sha[:8]}.elf.zst')

    def test_push_killed_after_pick_leaves_elf(self):
        # known-bad: the ELF was stored only by archive_elf() after the push; a killed push left none
        sha, blob = self._blob()
        out = self._main_killed_mid_push()
        for _ in range(200):
            if os.path.exists(blob):
                break
            time.sleep(0.05)
        self.assertTrue(os.path.exists(blob), out)
        self.assertEqual(M.elf_archive.lookup(sha=sha), sha)
        self.assertFalse([r for r in M.elf_archive._read_index() if r['sha'] == sha], 'no flash row')

    def test_dry_run_stores_nothing(self):
        sha, blob = self._blob()
        self._main_killed_mid_push('-n')
        time.sleep(0.3)
        self.assertFalse(os.path.exists(blob))
        self.assertFalse(os.path.exists(blob + '.src.tmp'))

    def test_failed_store_refuses_the_push(self):
        with patch.object(M.elf_archive, 'store', lambda *a, **k: None):
            argv = ['ota_mqtt.py', '--name', 'bench-x', '--bin', self.bin, '--broker', '127.0.0.1']
            class Out(io.StringIO):
                def reconfigure(self, **kw):
                    pass
            with patch.object(sys, 'argv', argv), contextlib.redirect_stdout(Out()) as out:
                self.assertEqual(M.main(), 2)
        self.assertIn('ERROR: the ELF of this image is not in the archive', out.getvalue())

    def test_matching_row_compares(self):
        self.row('v1286', 'v1286', 'cd' * 32)
        res, out = self.check()
        self.assertEqual(res, [], out)
        self.assertIn('1 RTC symbols unchanged', out)


if __name__ == '__main__':
    unittest.main()
