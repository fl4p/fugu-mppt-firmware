#!/usr/bin/env python3
"""OTA devices through their console (MQTT, telnet or serial), one after the other, and verify each.

    etc/fleet-build.sh                    # fry/flat image from a clean worktree (sdkconfig.d/fleet, IDF 6.0.3)
    etc/ota.py --name fry,flat --bin ../fugu-fleet-wt/build/fleet/fugu-firmware.bin -n
    etc/ota.py --name fry,flat --bin ... [--check wire --check "rect-cal status"]
    etc/ota.py --via ip -m <regex> -n     # telnet, devices found by discovery (scope broadcast + NAT scan)
    etc/ota.py --via serial -p /dev/cu.usbmodem1101 -n
    etc/ota.py --bootloader --name <dev> -n   # build/bootloader/bootloader.bin, current vs new

Setup: broker and credentials from etc/mqtt.env (relay/ssh settings from etc/nat.env; a worktree
falls back to the main checkout's files); with --via mqtt an ssh tunnel when the broker is not
directly reachable. Per device: lock onto the exact hostname, read `bootinfo`, run the pre-flight
checks (read-only telnet console, device lock, image flags, -dirty image, rect-cal/sweep/balance activity, RTC no-init layout
vs the running build's archived ELF, the device's previous OTA record, the --check commands). Then,
holding the system locks ota-<device> and ota-relay (lock.sh): serve the image (locally when the
device can reach this host, else staged on the relay with etc/ota-via-relay.sh), raise the NAT
gateway's Wi-Fi TX power, send `ota <url>`, follow the download and the reboot into the new image
(failed downloads are retried with backoff; a console refusal is not). --verify then waits for rollback=VALID, watches the
log for faults, compares power and the --check outputs, and every OTA is recorded in
elf-archive/ota-owners.jsonl. A device that fails stops the rest. `--dry-run` does everything up
to sending `ota` (no locks). MQTT only: broker tunnel, relink after a lost broker link, the relay
host's console log for the boot. Run from the repo root with .venv/bin/python3.
"""
import argparse
import asyncio
import atexit
import datetime
import difflib
import glob
import hashlib
import json
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import signal
import tempfile
import time
import urllib.error
import urllib.request

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from etc.fugu.console import Console, Reply, REJECT  # noqa: E402
from etc.fugu.transport import MqttTransport, SerialTransport, SocketTransport  # noqa: E402
from etc.fugu_console import (LOCK_SH, Locks, autodetect_port, broker_endpoint, etc_file, free_port,  # noqa: E402
                              load_env_file, owner, relay_ssh_dest, run_ota, scan_mqtt, scan_nat_async, tcp_ok)
from ota_common import (archive_elf, bootinfo_row, build_bootguard, build_config, build_config_hint,  # noqa: E402
                        build_config_sidecar, build_gate_driver, fmt_rtc_layout,
                        build_has_networking, build_is_plant_sim, device_driver_label,
                        gate_driver_verdict, image_is_dirty, is_current, is_pending_verify, judge, rebooted,
                        parse_bootinfo, parse_bootloader_line, parse_device_gate_driver, print_table,
                        read_local_app_desc, read_local_bootloader, require_elf_archive, store_image)
from ota_common import confirm as yes_no  # noqa: E402
import migrate_side_keys as msk  # noqa: E402
import checkout_fresh  # noqa: E402
import rich  # noqa: E402,F401  (result table; fail before the OTA, not after it)

elf_archive = require_elf_archive()  # vendored submodule (etc/idf-devtools); fail before any OTA

RE_HOSTNAME = re.compile(r'Hostname:\s*(\S+)')
RE_OTA_URL = re.compile(r'^ota\s+(https?://\S+)\s*$', re.M)
RE_TOKEN = re.compile(r'^token\s+(\S+)\s*$', re.M)
RE_STATUS = re.compile(r'V=\s*([\d.]+)/\s*([\d.]+) I=\s*([\d.]+)/\s*([\d.]+)A\s+([-\d.]+)W.*?st=\s*([^,\s]+)')
RE_DL_TOOK = re.compile(r'Download took (\d+) ms \((\d+) KB/s\)')
RE_RO_BANNER = re.compile(r'^\s*Read-only console\b')  # telnet banner, telnet.conf trusted=0
RE_RO_REFUSED = re.compile(r'refused: read-only console.*')
RE_REFUSAL = re.compile(RE_RO_REFUSED.pattern + r'|Command not found.*|' + re.escape(REJECT) + '.*')
RE_OTA_STARTED = re.compile(r'ota: running|Download|HTTP_|Firmware upgrade failed|Ota timeout|ota: update failed')
RE_UPDATE_FAILED = re.compile(r'ota: update failed: (.*?)(?:, old image kept)?\s*$')  # src/sys/ota.cpp doOta
# fault lines of a new boot (src/: main.cpp ADC/latency watchdogs, ina22x, mppt.h shutdownDcdc); the
# sweep-no-mpp backoff, the term-restored and stale-full stops (a kept termination, BMS cells stale near full;
# charge_watch flags the stale BMS itself), `START blocked: backoff` and
# the ina22x self-test line are normal at boot
RE_FAULT = re.compile(r'ADC stall|Never got a sample|ina22x.*timeout|timeout!|Loop latency high|ADC error|'
                      r'mppt: (PSU escalated )?backoff \d+s \[(?!sweep-no-mpp\]|term-restored\]|stale-full\])|PSU latch|'
                      r'Guru Meditation|panic|abort\(\)|Backtrace:|assert failed|Rebooting|'
                      r'reset reason: (?!SW\b)', re.I)
LOG_GAP = 60  # s without a console line before a log counts as incomplete (status line every 3 s, 24 s with the converter off)
RE_LOGTS = re.compile(r'^[EWIDV] \((\d+)\) ')
RE_LOGPFX = re.compile(r'^([EWI]) \(\d+\) ')
OTA_BUDGET = 330.0  # firmware OTA watchdog (300 s) + margin
LIVE = ('fry', 'flat')  # live converters: no -dirty firmware without --allow-dirty
FW_INPUTS = ('src/', 'main/', 'components/', 'lib/', 'sdkconfig', 'CMakeLists.txt', 'partitions.csv')
OWNERS = os.path.join(elf_archive.ARCHIVE_DIR, 'ota-owners.jsonl')


def is_relevant(line):
    """Log lines worth echoing during an OTA (the status stream is noise here)."""
    return bool(re.search(r'\bota\b|OTA|Download|HTTP_|main: ota', line, re.I))


def route_src(host):
    """Local address this host would use to reach `host`, or None."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as u:
            u.connect((host, 9))
            return u.getsockname()[0]
    except OSError:
        return None


def same_24(a, b):
    return bool(a and b) and a.split('.')[:3] == b.split('.')[:3]


def lan_unreachable(host, port=23, timeout=2.0):
    """Why a TCP connect to host:port fails without an answer from the host (timeout, no route), else None. A
    refused connect is an answer. Same /24 proves nothing: macOS Local Network privacy blocks some processes."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return None
    except ConnectionRefusedError:
        return None
    except OSError as e:
        return f'TCP probe to :{port} failed: {e.strerror or type(e).__name__}'


class LocalServer:
    """http.server on this host's LAN address, serving the image's directory."""

    def __init__(self, bin_path, addr):
        self.bin, self.addr, self.proc = bin_path, addr, None

    def stage(self):
        if self.proc is None or self.proc.poll() is not None:
            port = free_port(9000)
            self.proc = subprocess.Popen(
                [sys.executable, '-m', 'http.server', str(port), '--bind', self.addr,
                 '--directory', os.path.dirname(self.bin)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.url = f'http://{self.addr}:{port}/{os.path.basename(self.bin)}'
            time.sleep(0.7)
        with urllib.request.urlopen(urllib.request.Request(self.url, method='HEAD'), timeout=5) as r:
            if int(r.headers.get('Content-Length', -1)) != os.path.getsize(self.bin):
                raise RuntimeError(f'{self.url}: size mismatch')
        return self.url

    def status(self):
        return 'up' if self.proc and self.proc.poll() is None else 'down'

    def stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


class Relay:
    """Stage and serve the image on the relay host with etc/ota-via-relay.sh (own dir + port)."""

    def __init__(self, bin_path, env):
        self.bin, self.env, self.token, self.url = bin_path, env, None, None

    def _run(self, *a):
        return subprocess.run([os.path.join(REPO_ROOT, 'etc', 'ota-via-relay.sh'), *a],
                              env=self.env, capture_output=True, text=True, timeout=180)

    def status(self):
        if not self.token:
            return 'not staged'
        return (self._run('status', self.token).stdout.strip().splitlines() or ['?'])[-1]

    def stage(self):
        if self.token and self.status().startswith('up'):
            return self.url
        self.stop()
        r = self._run(self.bin)
        m, t = RE_OTA_URL.search(r.stdout), RE_TOKEN.search(r.stdout)
        self.token = t and t[1]
        if r.returncode or not m:
            raise RuntimeError(f'relay staging failed (exit {r.returncode}): '
                               f'{(r.stderr or r.stdout).strip()[-300:]}')
        self.url = m[1]
        return self.url

    def stop(self):
        if self.token:
            self._run('stop', self.token)
            self.token = None


def default_gateway():
    """$OTA_GW, else the host of the first $NAT_TELNET entry, else 192.168.1.231."""
    nat = (os.environ.get('NAT_TELNET') or '').split(',')[0].strip()
    return os.environ.get('OTA_GW') or nat.rsplit(':', 1)[0] or '192.168.1.231'


class GatewayTx:
    """Raise the Wi-Fi TX power of the NAT gateway (nimble-ble-proxy) for a transfer as a timed
    boost and cancel it afterwards (a plain set of the persisted level). Talks HTTP directly when
    port 80 is reachable, else runs curl on `ssh_dest`. Failures only warn."""

    def __init__(self, host, ssh_dest, dbm, hold_s):
        self.host, self.ssh_dest, self.dbm, self.hold_s = host, ssh_dest, dbm, min(int(hold_s), 900)
        self.direct = tcp_ok(host, 80, 1.5)
        self.orig = None

    def _call(self, method, query=''):
        url = f'http://{self.host}/txpower' + (f'?{query}' if query else '')
        if self.direct:
            req = urllib.request.Request(url, method=method,
                                         headers={'X-NBP-Confirm': 'yes'} if method == 'POST' else {})
            try:
                with urllib.request.urlopen(req, timeout=6) as r:
                    return r.status, r.read().decode(errors='replace')
            except urllib.error.HTTPError as e:
                return e.code, e.read().decode(errors='replace')
        cmd = ['curl', '-sS', '-m', '6', '-w', r'\n%{http_code}']
        if method == 'POST':
            cmd += ['-X', 'POST', '-H', 'X-NBP-Confirm: yes']
        # own session: a second Ctrl-C must not kill the restore
        r = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '--', self.ssh_dest,
                            ' '.join(map(shlex.quote, cmd + [url]))],
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=25,
                           start_new_session=True)
        body, _, code = r.stdout.rpartition('\n')
        if r.returncode or not code.isdigit():
            raise RuntimeError(f'ssh/curl exit {r.returncode}: {(r.stderr or r.stdout).strip()[-200:]}')
        return int(code), body.strip()

    def get(self):
        code, body = self._call('GET')
        if code != 200:
            raise RuntimeError(f'GET /txpower: HTTP {code} {body[:120]}')
        return json.loads(body)

    def boost(self):
        try:
            cur = self.get()
            wifi, cfg = cur.get('wifi'), cur.get('wifi_cfg', cur.get('wifi'))
            if not isinstance(wifi, int) or wifi < 2:
                print(f'gw {self.host}: tx boost skipped, wifi={wifi!r} ({cur})')
                return
            if cur.get('revert_s'):
                print(f'gw {self.host}: another boost is active ({cur}), leaving it')
                return
            if wifi >= self.dbm:
                print(f'gw {self.host}: tx already {wifi} dBm, no boost')
                return
            timed = 'revert_s' in cur
            q = f'wifi={self.dbm}' + (f'&for={self.hold_s}' if timed else '')
            code, body = self._call('POST', q)
            got = self.get()
            if got.get('wifi') != self.dbm:
                raise RuntimeError(f'POST /txpower?{q}: HTTP {code} {body[:120]}, GET {got}')
            self.orig = cfg
            print(f'gw {self.host}: tx boost {wifi} -> {self.dbm} dBm ({q}), GET {got}')
        except Exception as e:
            print(f'⚠️  gw {self.host}: tx boost failed ({type(e).__name__}: {e}); continuing')

    def restore(self):
        if self.orig is None:
            return
        try:
            # a plain set of the persisted level cancels the timed boost
            code, body = self._call('POST', f'wifi={self.orig}')
            got = self.get()
            if got.get('revert_s'):  # older gateway firmware: replace it by a 1 s boost at the old level
                self._call('POST', f'wifi={self.orig}&for=1')
                time.sleep(1.5)
                got = self.get()
            if got.get('wifi') != self.orig or got.get('revert_s'):
                raise RuntimeError(f'HTTP {code} {body[:80]}, GET {got}')
            print(f'gw {self.host}: tx restored, boost cancelled: GET {got}')
            self.orig = None
        except Exception as e:
            print(f'⚠️  gw {self.host}: tx restore to {self.orig} dBm FAILED '
                  f'({type(e).__name__}: {e}); set it by hand: POST /txpower?wifi={self.orig}')


class ExactMqtt(MqttTransport):
    """MqttTransport that only accepts `pv/log/<device>` exactly, not a substring match."""

    def _on_message(self, client, userdata, msg):
        parts = msg.topic.split('/')
        if len(parts) == 3 and parts[2] == self.device:
            super()._on_message(client, userdata, msg)


VIAS = ('mqtt', 'ip', 'serial')
RE_NAME = re.compile(r'[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?')  # RFC 1123 label


def valid_name(name):
    """A device hostname as the firmware allows it (letters, digits, '-'); others never reach a command line."""
    return isinstance(name, str) and bool(RE_NAME.fullmatch(name))


def open_transport(args, name, addr):
    """Console transport of --via: MQTT (exact hostname), telnet to addr (host, port), or serial port addr."""
    if args.via == 'mqtt':
        return ExactMqtt(args.host, port=args.mport, username=os.environ.get('MQTT_USER'),
                         password=os.environ.get('MQTT_PASS'), device=name, discover_timeout=args.wait)
    if args.via == 'ip':
        return SocketTransport(addr[0], port=addr[1], timeout=5)
    return SerialTransport(addr, baud=args.baud, timeout=0.2)


class Link:
    """Console of one device. Once `rejoin` is set (`ota` sent over telnet or serial, where the reboot ends the
    link) a dead link is reopened on the next command (only to a device answering with `name`), and a failed reopen
    answers like a silent device. `reopened`: how often that happened."""

    def __init__(self, args, name, addr, tap):
        self.args, self.name, self.addr, self.tap, self.rejoin, self.reopened = args, name, addr, tap, False, 0
        self.con = self._open()

    def reopen(self):
        """Reopen a dead link; ConnectionError when it cannot be opened or another device answers."""
        if self.con.is_alive():
            return
        self.con.close()
        self.con = self._open()
        self.reopened += 1
        hn = parse_hostname(self.con.command('hostname', timeout=5))
        if hn != self.name:
            self.con.close()
            raise ConnectionError(f'reopened link answered hostname {hn!r}, not {self.name!r}')

    def _open(self):
        ip = self.args.via == 'ip'
        return Console(open_transport(self.args, self.name, self.addr), eol='\n' if ip else '\r\n',
                       wait_banner=ip, on_line=self.tap)

    def command(self, cmd, timeout=4.0):
        if not self.rejoin or self.args.via == 'mqtt':
            return self.con.command(cmd, timeout=timeout)
        try:
            self.reopen()
            return self.con.command(cmd, timeout=timeout)
        except (ConnectionError, OSError):
            time.sleep(min(timeout, 3.0))
            return Reply(dropped=True)

    def close(self):
        self.con.close()


def parse_ip_target(s):
    host, _, port = s.partition(':')
    return host, int(port) if port else SocketTransport.DEFAULT_PORT


def discover_scope_hosts(match=None, attempts=4, timeout=3, min_attempts=2):
    """mDNS _scope._tcp browse, retried and accumulated (a weak node misses a single window). Stops early once a
    `match` target shows up, or, without one, once results are stable after min_attempts. [(host, 23, name)]."""
    from etc.fugu.discover import discover_scope_servers
    pat = re.compile(match) if match else None
    seen = {}
    for i in range(attempts):
        before = len(seen)
        for h, _port, name in discover_scope_servers(timeout=timeout):
            name = name.rstrip('.')
            if name.endswith('.local'):
                name = name[:-len('.local')]
            seen[(h, name)] = (h, SocketTransport.DEFAULT_PORT, name)
        if pat and any(pat.search(n) for _, _, n in seen.values()):
            break
        if not pat and i + 1 >= min_attempts and len(seen) == before and seen:
            break
    return list(seen.values())


def discover_ip(match=None):
    """{hostname: (host, port)} from the scope broadcast and the NAT endpoints (first address wins)."""
    out = {}
    for h, p, n in discover_scope_hosts(match) + asyncio.run(scan_nat_async(reachable_only=True)):
        out.setdefault(n, (h, p))
    return out


def targets(args):
    """[(hostname or None (learned from the device), addr)] of the run, or a str saying why there are none.
    addr: None (mqtt), (host, port) (ip), a serial port (serial)."""
    names = [n.strip() for n in (args.name or '').split(',') if n.strip()]
    if bad := [n for n in names if not valid_name(n)]:
        return f"refusing invalid device name(s) {', '.join(map(repr, bad))} (letters, digits and '-' only)"
    pat = re.compile(args.match) if args.match else None
    single = args.via == 'serial' or (args.via == 'ip' and args.ip)
    if single and len(names) > 1:
        return f'--via {args.via} with {"--ip" if args.ip else "a serial port"} takes one --name'
    if args.via == 'serial':
        try:
            port = args.serial_port or autodetect_port()
        except SystemExit:
            return 'no serial port found: pass -p PORT'
        return [(names[0] if names else None, port)]
    if args.via == 'ip' and args.ip:
        return [(names[0] if names else None, parse_ip_target(args.ip))]
    if args.via == 'mqtt' and names:
        return [(n, None) for n in names]
    if args.via == 'ip':
        found = discover_ip(args.match or (names and '|'.join(map(re.escape, names))) or None)
        print(f"discovered: {', '.join(f'{n} {h}:{p}' for n, (h, p) in sorted(found.items())) or 'nothing'}")
        if names:
            missing = [n for n in names if n not in found]
            if missing:
                return f"not discovered: {', '.join(missing)} (pass --ip HOST[:PORT])"
            return [(n, found[n]) for n in names]
        hosts = [(n, a) for n, a in sorted(found.items()) if n]
    else:
        seen = scan_mqtt(host=args.host, port=args.mport)
        print(f"on the broker: {', '.join(seen or []) or 'nothing'}")
        hosts = [(n, None) for n in seen or []]
    for n in [n for n, _ in hosts if not valid_name(n)]:
        print(f'skipping invalid device name {n!r}')
    hosts = [(n, a) for n, a in hosts if valid_name(n) and (not pat or pat.search(n))]
    return hosts or (f'no device matches {args.match!r}' if pat else 'no device found')


class Tap(list):
    """Every console line with its monotonic receive time."""

    def __call__(self, line):
        self.append((time.monotonic(), line))

    def __bool__(self):  # Console tests on_line for truth
        return True

    def status(self, since=0.0):
        """Fields of the newest status line received after `since`, or None."""
        for t, l in reversed(self):
            if t < since:
                break
            if m := RE_STATUS.search(l):
                return dict(vin=float(m[1]), vout=float(m[2]), iin=float(m[3]), iout=float(m[4]),
                            p=float(m[5]), st=m[6])
        return None


def fmt_status(s):
    return (f"{s['p']:.0f} W, Vin {s['vin']:.1f} V, Vout {s['vout']:.2f} V, Iout {s['iout']:.2f} A, "
            f"st={s['st']}") if s else 'no status line'


def ask(con, cmd, parse, budget, sent=None):
    """Repeat `cmd` until `parse(reply)` is truthy or `budget` s pass (a busy console, e.g. one
    blocked in another client's `sleep`, answers late or drops the command). `sent`: a list that gets
    the (wall, monotonic) time of the last request sent, the one the accepted reply answers at the latest."""
    deadline = time.monotonic() + budget
    while True:
        if sent is not None:
            sent[:] = [time.time(), time.monotonic()]
        if out := parse(con.command(cmd, timeout=8)):
            return out
        if time.monotonic() > deadline:
            return None


def parse_hostname(lines):
    return next((m[1] for l in lines if (m := RE_HOSTNAME.search(l))), None)


def confirm(prompt, args):
    if args.dry_run:
        if not (getattr(args, 'yes', False) or sys.stdin.isatty()):
            print(f'dry-run: the real run stops here (non-interactive, no --yes): {prompt}')
            args.would_refuse = True
        return True
    return yes_no(f'{prompt} — proceed? [y/N] ', f'aborting: {prompt} (refused non-interactively)',
                  accept=args.yes and f'{prompt}: accepted (--yes)')


def git(*a, cwd=REPO_ROOT):
    r = subprocess.run(['git', '-C', cwd, *a], capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None


def firmware_dirt(bin_path):
    """Uncommitted firmware inputs of the git tree bin_path was built in; None if not in a tree or
    a copied image (config from its sidecar): the tree it sits in did not build it."""
    if build_config(bin_path)[1] == build_config_sidecar(bin_path):
        return None
    top = git('rev-parse', '--show-toplevel', cwd=os.path.dirname(bin_path))
    if top is None:
        return None
    out = git('status', '--porcelain', '--ignore-submodules=none', cwd=top.strip()) or ''
    return [p for p in (l[3:] for l in out.splitlines()) if p.startswith(FW_INPUTS)]


def image_git_sha(version):
    m = re.search(r'-g([0-9a-f]{7,})', version or '')
    return m[1] if m else None


def tools_fresh(args, image):
    """Refuse OTA tooling older than origin/main (warn with --allow-stale-tools); warn on an old image."""
    head = checkout_fresh.compare(REPO_ROOT)
    why = checkout_fresh.stale_tools(REPO_ROOT, head)
    if why is None:
        why = [f'cannot compare {REPO_ROOT} with origin/main (or a tooling submodule is not checked out), '
               'OTA tooling freshness unverified']
    elif head['fetch_error']:
        print(f'WARNING: compared with {checkout_fresh.provenance(head)}')
    for w in why or ():
        print(f"{'WARNING' if args.allow_stale_tools else 'refusing'}: {w}")
    sha = image_git_sha(image['version']) if image else None
    c = checkout_fresh.compare(REPO_ROOT, sha, do_fetch=False) if sha and head else None
    if c is not None:
        c['fetch_error'] = head['fetch_error']
    if image is None:
        pass  # a bootloader image carries no commit
    elif c is None:
        print(f"WARNING: image commit {sha or '?'} unknown here, cannot compare it with origin/main")
    elif c['behind'] or c['ahead']:
        print(f"WARNING: image commit {sha} is {c['behind']} behind and {c['ahead']} ahead of "
              f"{checkout_fresh.provenance(c)}")
    if not why or args.allow_stale_tools:
        return True
    print('update the checkout (or run from a worktree at origin/main), or pass --allow-stale-tools')
    if args.dry_run:
        args.would_refuse = args.tools_refused = True
        return True
    return False


def record_what(r):
    """What an ota-owners/flash record put on the device: its app version, or the bootloader it wrote."""
    if r.get('version'):
        return r['version']
    if r.get('bootloader'):
        return f"bootloader {r['bootloader'].rsplit(', ', 1)[-1]}"
    return '?'


def last_record(device):
    """Newest ota-owners.jsonl record of `device`, else its newest ELF-archive flash entry."""
    for path in (OWNERS, elf_archive.INDEX):
        try:
            with open(path) as f:
                rows = [r for r in map(json.loads, filter(str.strip, f)) if r.get('device') == device]
        except (OSError, ValueError):
            rows = []
        if rows:
            return rows[-1]
    return None


def record(entry):
    try:
        with open(OWNERS, 'a') as f:
            f.write(json.dumps(entry) + '\n')
    except OSError as e:
        print(f'⚠️  owner record not written ({e})')


def find_objdump():
    if p := shutil.which('xtensa-esp32s3-elf-objdump'):
        return p
    c = sorted(glob.glob(os.path.expanduser(
        '~/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-objdump')))
    return c[-1] if c else None


def rtc_symbols(od, elf):
    """{name: (section, addr, size)} of the data objects in .rtc* sections."""
    out = {}
    for l in subprocess.run([od, '-t', elf], capture_output=True, text=True, check=True).stdout.splitlines():
        p = l.split()
        if len(p) >= 5 and p[-3].startswith('.rtc') and p[-3] != '.rtc.text' and 'O' in p[1:-3]:
            name = p[-1] if p[-1] not in out else f'{p[-1]}#{len(out)}'
            out[name] = (p[-3], int(p[0], 16), int(p[-2], 16))
    return out


def rtc_layout_check(device, running_version, bin_path, snap=None, seen=None):
    """Warn when RTC symbols (no-init state survives the OTA reboot) moved or changed size between
    the running build (from the ELF archive) and the image's ELF (`snap`, else a snapshot of
    bin_path's build dir). Returns the warnings, or None when the layout could not be compared.
    `seen` (dict) gets both symbol maps (old, new) when they were read."""
    def unverified(why):
        print(f'⚠️  rtc layout: UNVERIFIED ({why})')
        return None

    od = find_objdump()
    if not od:
        return unverified('no objdump')
    own = snap is None
    try:
        if own:
            snap = elf_archive.snapshot(bin_path)
    except (elf_archive.ShaMismatch, FileNotFoundError) as e:
        return unverified(f'image ELF: {e}')
    try:
        rows = [r for r in elf_archive._read_index() if r.get('version') == running_version]
        bad = [r for r in rows if elf_archive.row_problem(r)]
        rows = [r for r in rows if r not in bad and elf_archive._blob_for_sha(r['sha'])]
        rows.sort(key=lambda r: (r.get('device') == device, r['ts']))
        skip = f', skipped {len(bad)} record(s) whose ELF is another build' if bad else ''
        if not rows:
            return unverified(f'running {running_version} not in the ELF archive{skip}')
        try:
            old_elf = elf_archive.extract(rows[-1]['sha'])
        except Exception as e:
            return unverified(f'archived ELF {rows[-1]["sha"][:8]}: {e}')
        try:
            old, new = rtc_symbols(od, old_elf), rtc_symbols(od, snap.elf)
        except Exception as e:
            return unverified(f'objdump: {e}')
        finally:
            os.unlink(old_elf)
    finally:
        if own:
            snap.close()
    if not old or not new:
        return unverified(f'no RTC symbols read from the {"running" if not old else "new"} build')
    if seen is not None:
        seen.update(old=old, new=new, builds=len({r['sha'] for r in rows}))
    shas = {r['sha'] for r in rows}
    note = f', {len(shas)} archived builds share this version, used the newest' if len(shas) > 1 else ''
    warns = []
    for n in sorted(old.keys() | new.keys()):
        a, b = old.get(n), new.get(n)
        if a != b:
            fa = f'{a[0]} 0x{a[1]:08x}+{a[2]}' if a else 'absent'
            fb = f'{b[0]} 0x{b[1]:08x}+{b[2]}' if b else 'absent'
            warns.append(f'{n}: {fa} -> {fb}')
    print(f'rtc layout vs running build {rows[-1]["sha"][:8]}{note}{skip}: '
          + (f'{len(warns)} RTC symbol(s) moved/resized/added/removed' if warns else
             f'{len(new)} RTC symbols unchanged'))
    for w in warns:
        print(f'  ⚠️  {w}')
    return warns


def main_checkout():
    gd = git('rev-parse', '--path-format=absolute', '--git-common-dir')
    return os.path.dirname(gd.strip()) if gd else REPO_ROOT


def running_bootguard(version):
    """(component linked, record layout, source) of build `version` from its config: sha-bound fleet-keep
    sidecars and ota-owners.jsonl records. (None, None, why) when none has it or they disagree."""
    found = {}
    for root in dict.fromkeys((main_checkout(), REPO_ROOT)):
        for b in glob.glob(os.path.join(root, 'build', 'fleet-keep', '*', 'fugu-firmware.bin')):
            if os.path.basename(os.path.dirname(b)).rsplit('-', 1)[0] != version:
                continue
            cfg, src = build_config(b)
            if cfg is not None and src == build_config_sidecar(b):
                found.setdefault(build_bootguard(cfg), []).append(os.path.relpath(src, root))
    try:
        with open(OWNERS) as f:
            for r in map(json.loads, filter(str.strip, f)):
                if r.get('version') == version and isinstance(r.get('rtc_reserve'), int) \
                        and isinstance(r.get('rtc_in_crc'), bool) and isinstance(r.get('bootguard'), bool):
                    found.setdefault((r['bootguard'], (r['rtc_reserve'], r['rtc_in_crc'])), []).append(
                        f"ota record {r.get('ts')}")
    except (OSError, ValueError):
        pass
    if not found:
        return None, None, f'no build config of the running {version} (fleet-keep sidecar or ota-owners record)'
    if len(found) > 1:
        return None, None, f'build configs of the running {version} disagree: ' + '; '.join(
            f'{v} in {", ".join(w)}' for v, w in found.items())
    (guard, lay), where = next(iter(found.items()))
    return guard, lay, where[-1]


def retain_sym(syms):
    """(section, addr, size) of ESP-IDF's retained RTC record (where the guard record lives) in rtc_symbols()."""
    return next((v for k, v in (syms or {}).items() if k.startswith('s_bootloader_retain_mem')), None)


def bootguard_refuse(args, name, why):
    print(f'⛔  {name}: bootguard: {why}. Such an app never clears the crash count: every software restart '
          f'counts as a crash, and a bootloader built with ACTION_DOWNLOAD parks the chip at the limit')
    if getattr(args, 'allow_bootguard_mismatch', False):
        print('   --allow-bootguard-mismatch: going ahead')
        return True
    print('   rebuild with esp-bootguard (CMake prints `esp-bootguard: <dir>`) and the same reserve, '
          'or pass --allow-bootguard-mismatch')
    args.would_refuse = True
    return False


def image_bootguard(args):
    """build_bootguard() of the image, read once (the build dir may be reconfigured during the push)."""
    if not hasattr(args, 'bg'):
        args.bg = build_bootguard(build_config(args.bin)[0])
    return args.bg


def bootguard_check(args, name, before, rtc=None):
    """App image vs the device's bootguard bootloader. `bootguard: on` means a guarded bootloader whose record
    layout is the running app's. Refuses (False) when the image then lacks the component or uses another record
    layout; prints UNVERIFIED when it cannot tell. `rtc`: rtc_layout_check()'s symbol maps (ELF fallback)."""
    bl, state = before.get('bootloader') or '?', before.get('bootguard')

    def unverified(why, ask=False):
        print(f'⚠️  bootguard: UNVERIFIED ({why})')
        return confirm('bootguard unverified', args) if ask else True

    if state is None:
        return unverified(f'no bootguard line in bootinfo: the running app lacks the component, bootloader {bl}',
                          ask=True)
    if state == 'none':
        print(f"⚠️  {name}: bootguard: the running app reports no record: its RTC reserve differs from the "
              f"bootloader's ({bl}), or the bootloader is stock. Under a guarded bootloader every software "
              f"restart counts as a crash now")
        return unverified('device says no record, the bootloader layout is unknown', ask=True)
    if state != 'on':
        return unverified(f'device says {state}: a record but no guarded hand-over this boot, bootloader {bl}')
    img_guard, img_lay = image_bootguard(args)
    if img_guard is None:
        return unverified(f'the device runs a guarded bootloader; {build_config_hint(args.bin)}', ask=True)
    if not img_guard:
        return bootguard_refuse(args, name, 'the device runs a guarded bootloader and the image lacks the '
                                            'bootguard component (CONFIG_BOOTGUARD_ENABLE unset)')
    run_guard, run_lay, src = running_bootguard(before['version'])
    if run_lay is not None and run_guard:
        if run_lay != img_lay:
            return bootguard_refuse(args, name, f'image RTC {fmt_rtc_layout(img_lay)}, bootloader '
                                                f'{fmt_rtc_layout(run_lay)} (the running app\'s, {src})')
        print(f"{name}: bootguard: ok (guarded bootloader {bl}; the image links the component, "
              f"{fmt_rtc_layout(img_lay)} as the running app, {src})")
        return True
    if run_lay is not None:
        src = f'the config of the running {before["version"]} ({src}) has no bootguard, the device says on'
    rtc = rtc or {}
    old, new = retain_sym(rtc.get('old')), retain_sym(rtc.get('new'))
    if old and new and rtc.get('builds', 1) == 1:
        if old[1:] != new[1:]:
            return bootguard_refuse(args, name, f'the image keeps the retained record at 0x{new[1]:08x}+{new[2]}, '
                                                f'the bootloader at 0x{old[1]:08x}+{old[2]} (the running app\'s '
                                                f'archived ELF)')
        print(f"{name}: bootguard: ok (guarded bootloader {bl}; the image links the component, retained record "
              f"at 0x{new[1]:08x}+{new[2]} as the running app's archived ELF; CRC coverage not compared)")
        return True
    elf = 'several archived builds share the running version' if old and new else 'no archived ELF compared'
    return unverified(f'layout of the guarded bootloader {bl} unknown: {src}; {elf}', ask=True)


def bootloader_bootguard_check(args, name, before):
    """--bootloader: the new bootloader vs the running app. Refuses (False) when a guarded bootloader's record
    layout differs from the app's (with a smaller app reserve the app's RTC timer data also overwrites the
    record) or it guards an app without the component; prints UNVERIFIED when it cannot tell."""
    bl_guard, bl_lay = build_bootguard(build_config(args.bin)[0])
    if bl_guard is None:
        print(f'⚠️  bootguard: UNVERIFIED (no build config for the bootloader: {build_config_hint(args.bin)})')
        return confirm('bootguard unverified', args)
    if bl_guard and before.get('bootguard') is None:
        return bootguard_refuse(args, name, 'the new bootloader is guarded and the running app has no bootguard '
                                            'line (it lacks the component)')
    run_guard, run_lay, src = running_bootguard(before['version'])
    if run_lay is not None and run_guard is False and before.get('bootguard') is not None:
        run_lay, src = None, f'the config of the running {before["version"]} ({src}) has no bootguard, the ' \
                             f'device prints a bootguard line'
    if run_lay is None:
        print(f'⚠️  bootguard: UNVERIFIED (new bootloader {fmt_rtc_layout(bl_lay)}, running app unknown: {src})')
        return confirm('bootguard unverified', args)
    if run_lay != bl_lay:
        why = (f'new bootloader RTC {fmt_rtc_layout(bl_lay)}, running app {fmt_rtc_layout(run_lay)} ({src}): '
               f'they place the record differently')
        if bl_guard:
            return bootguard_refuse(args, name, why)
        print(f'⚠️  {name}: bootguard: {why} (stock bootloader: nothing counts crashes)')
        return True
    print(f"{name}: bootguard: ok (new bootloader {'guarded' if bl_guard else 'stock'}, {fmt_rtc_layout(bl_lay)} "
          f"as the running app, {src})")
    return True


def norm(lines):
    return [RE_LOGPFX.sub(r'\1 ', l) for l in lines
            if not RE_STATUS.search(l) and 'received serial command' not in l]


def run_checks(con, cmds):
    out = {}
    for c in cmds:
        r = con.command(c, timeout=10)
        out[c] = norm(r) + ([] if r.ok else ['<rejected>' if r.rejected else '<no reply>'])
    return out


def print_checks(before, after):
    for c, a in before.items():
        b = after.get(c, [])
        if a == b:
            print(f'check `{c}`: unchanged')
            for l in a:
                print(f'  {l}')
        else:
            print(f'check `{c}`: before -> after')
            for l in list(difflib.unified_diff(a, b, lineterm='', n=99))[2:]:
                print(f'  {l}')


def guards(args, con, image, before, name=''):
    """Image safety checks plus the device's rollback state; False aborts (a dry run prints all)."""
    ok = True
    if is_pending_verify(before):
        print('⚠️  the running image is not confirmed yet (PENDING_VERIFY): this OTA overwrites the '
              'other slot, which holds the last confirmed image (the rollback target)')
        ok = confirm('unconfirmed running image', args) and ok
    if build_has_networking(args.bin) is False:
        print('⚠️  image has networking DISABLED (CONFIG_FUGU_WITH_NETW=n): the device loses Wi-Fi')
        ok = confirm('no-network image', args) and ok
    if build_is_plant_sim(args.bin):
        print('⛔  PLANT-SIMULATION image (CONFIG_FUGU_WITH_VCONV=y): a real converter makes 0 W')
        ok = confirm('plant-sim image', args) and ok
    if image_is_dirty(image['version']):
        fw = getattr(args, 'dirt', None)
        if fw == [] and name in LIVE:
            print(f"note: {image['version']} is -dirty, but the tree it was built in has no "
                  f"uncommitted firmware inputs (as of now)")
        elif name in LIVE and not getattr(args, 'allow_dirty', False):
            print(f"⛔  {image['version']} is a -dirty build; refused for {name} without --allow-dirty. "
                  + ('Uncommitted firmware inputs: ' + ' '.join(fw) if fw else
                     'Build it clean: etc/fleet-build.sh'))
            args.would_refuse = True
            ok = False
        else:
            print(f"⚠️  uncommitted build {image['version']}")
    if not args.no_driver_check:
        r = con.command('pwm-freq', timeout=6)
        dev = parse_device_gate_driver(r, r.ok, r.rejected)
        img = build_gate_driver(args.bin)
        verdict = gate_driver_verdict(img, dev)
        if verdict != 'ok':
            print(f'⚠️  gate driver {verdict.upper()}: image {img or "unknown"}, device {device_driver_label(dev)}')
            if img is None:
                print(f'   {build_config_hint(args.bin)}')
            ok = (args.allow_driver_change or confirm('gate-driver change', args)) and ok
    return ok


CONF_FILES = ('board.conf', 'sensor.conf', 'limits.conf', 'converter.conf', 'vconv.conf', 'charger.conf',
              'bsync.conf', 'sync.conf')


def conf_keys_check(args, con, name):
    """Refuses (False) when the device's conf files hold keys the image fails setup on; a conf file
    that could not be read asks first (unverified, not clean)."""
    text, unread = [], []
    for f in CONF_FILES:
        r = None
        for _ in range(2):
            if (r := con.command(f'get-config {f}', timeout=8)).ok:
                break
        if r.ok:
            text += r
        else:
            unread.append(f)
    with open(args.img, 'rb') as fh:
        image = fh.read()
    joined = '\n'.join(text)
    blockers = msk.setup_blockers(msk.parse_get_config(joined), image)
    for b in blockers:
        print(f'⛔  {name}: {b} (the new image fails setup and stays off until rollback)')
    if blockers:
        try:
            now, after = msk.live_steps(joined)
            if now or after:
                print(f'   fix before the OTA: ' + '; '.join(now) + (f'\n   after it is VALID: ' + '; '.join(after)
                                                                     if after else ''))
        except msk.MigrationError as e:
            print(f'   etc/migrate_side_keys.py live: {e}')
        args.would_refuse = True
        return False
    if unread:
        print(f"⚠️  {name}: could not read {', '.join(unread)}: renamed keys unchecked")
        return confirm('conf keys unverified', args)
    print(f'{name}: conf keys ok for this image')
    return True


def run_device(args, name, *rest, **kw):
    """ota_device() (ota_bootloader() with --bootloader) with a link lost before `ota` was sent (preflight reads
    only) reported as that device's failure (2) instead of a traceback; ota_device() handles a loss after it."""
    try:
        return (ota_bootloader if getattr(args, 'bootloader', False) else ota_device)(args, name, *rest, **kw)
    except (ConnectionError, OSError) as e:
        if not isinstance(e, ConnectionError) and getattr(args, 'via', 'mqtt') != 'serial':
            raise
        print(f'❌ {name}: link lost before `ota` was sent, nothing changed ({type(e).__name__}: {e})')
        return 2


def lock_parked(held):
    """Park reason (non-empty str) when the lock named in a `HELD <name> ...` line is parked, False when not,
    None when that cannot be told."""
    try:
        canon = held.split()[1]
        if not re.fullmatch(r'[A-Za-z0-9._-]+', canon):
            return None
        lp = os.path.join(os.environ.get('AGENT_LOCK_DIR', '/tmp/claude-locks'), f'{canon}.lock')
        if not os.path.isdir(lp):
            return None
        with open(os.path.join(lp, 'parked')) as f:
            return ' '.join(f.read().splitlines()[1:]).strip() or 'no reason given'
    except FileNotFoundError:
        return False
    except (OSError, IndexError, UnicodeDecodeError):
        return None


CHANNEL_LOG = '/tmp/claude-channels/fugu.ndjson'


def channel_mentions(name, path=CHANNEL_LOG, hours=72.0, last=4, now=None):
    """The last `last` (ts, from, text) messages of the channel log from the past `hours` that mention `name`;
    None when the log cannot be read."""
    pat = re.compile(rf'(?<![A-Za-z0-9]){re.escape(name)}(?![A-Za-z0-9])', re.I)
    since = (time.time() if now is None else now) - hours * 3600
    hits = []
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            for line in f:
                try:
                    m = json.loads(line)
                    ts, text = float(m.get('ts', 0)), str(m.get('text', ''))
                except (ValueError, TypeError, AttributeError):
                    continue
                if since <= ts < since + (hours + 24) * 3600 and pat.search(text):
                    hits.append((ts, str(m.get('from', '?')), text))
    except OSError:
        return None
    return hits[-last:]


def print_channel_mentions(name, path=CHANNEL_LOG):
    try:
        hits = channel_mentions(name, path)
    except Exception:  # information only: never stops the OTA
        hits = None
    if hits is None:
        print(f'channel: unverified (cannot read {path})')
        return
    if not hits:
        print(f'channel fugu: nothing about {name} in the past 72 h')
        return
    print(f'channel fugu: last {len(hits)} message(s) about {name} (72 h), check for a running trial:')
    for ts, frm, text in hits:
        t = datetime.datetime.fromtimestamp(ts, datetime.timezone.utc).strftime('%m-%d %H:%MZ')
        text = ' '.join(text.split())
        print(f'  {t} {frm}: {text[:240]}{"…" if len(text) > 240 else ""}')


def device_lock_check(args, name, run=subprocess.run):
    """False (dry-run: would_refuse) when the device's own lock.sh lock is held by someone other than the caller
    (the agent running this tool, so no AGENT_LOCK_OWNER_PID), parked (also with a dead holder pid), or its state
    cannot be told."""
    if getattr(args, 'ignore_device_lock', False):
        return True
    deadline = time.monotonic() + getattr(args, 'lock_wait', 0.0)
    while True:
        why = None
        try:
            env = {k: v for k, v in os.environ.items() if k != 'AGENT_LOCK_OWNER_PID'}
            r = run([LOCK_SH, 'status', name], capture_output=True, text=True, timeout=30, env=env)
            out = (r.stdout + r.stderr).strip()
            lines = out.splitlines()
            held = next((l for l in lines if l.startswith('HELD ')), None)
            flagged = any(l.startswith('FLAGGED ') for l in lines)
            if r.returncode == 2 and 'not a registered resource' in out:
                return True  # the device has no lock
            if r.returncode == 0 and lines and lines[0].startswith('FREE '):
                return True
            stale = r.returncode == 1 and held and held.endswith('[stale — holder pid dead]')
            parked = lock_parked(held) if stale else None  # status hides parking of a stale lock
            if stale and not flagged and parked is False:
                return True
            if r.returncode == 1 and held:
                m = run([LOCK_SH, 'mine', name, '--quiet'], capture_output=True, text=True, timeout=30, env=env)
                if m.returncode == 0:
                    return True
                if stale:
                    out += f'\nPARKED, holder pid dead (a trial may still run): {parked}' if parked else \
                        '\npark state unverified' if parked is None else ''
                why = f'held by another caller:\n{out}' if m.returncode == 1 else \
                    f'held, ownership unverified (mine exit {m.returncode}):\n{out}'
            else:
                why = f'state unverified (status exit {r.returncode}): {out}'
        except Exception as e:
            why = f'state unverified: {type(e).__name__}: {e}'
        if time.monotonic() >= deadline:
            break
        time.sleep(min(10.0, max(0.0, deadline - time.monotonic())))
    hint = 'a trial or experiment is parked on it: ask its owner (channel fugu) before taking it' \
        if 'PARKED' in (why or '') else f'take it (lock.sh acquire {name}) or ask its holder'
    print(f'⛔ device lock {name} {why}\n   {hint}; --ignore-device-lock overrides')
    if args.dry_run:
        args.would_refuse = True
        return True
    return False


def ro_banner(args, tap):
    """The telnet banner line announcing a read-only console (it refuses `ota`), else None."""
    return next((l.strip() for _, l in tap if RE_RO_BANNER.search(l)), None) if args.via == 'ip' else None


def ro_console_check(args, tap, name):
    """False (dry-run: would_refuse) when the telnet console is read-only."""
    line = ro_banner(args, tap)
    if not line:
        return True
    print(f'⛔ {name}: the telnet console is read-only ({line}): it refuses `ota`\n'
          f'   set telnet.conf trusted 1 (over --via mqtt or serial: `set-config telnet.conf trusted 1`, '
          f'then `svc rs telnet`), or use --via mqtt / --via serial')
    if args.dry_run:
        args.would_refuse = True
        return True
    return False


def console_refusal(args, tap, lines, cmd, since):
    """The reason when the console refused `cmd` before the OTA started, else None: `ERR: <cmd>`, no download
    line, and either a refusal line between the device's echo of `cmd` and that ERR (none from other consoles'
    commands) or a read-only telnet banner. Reads the tap's lines from `since` on, else `lines`."""
    seq = [l for t, l in tap if t >= since]
    err = f'ERR: {cmd}'
    if not any(err in l for l in seq):
        seq = list(lines)
    if any(RE_OTA_STARTED.search(l) for l in seq) or not any(err in l for l in seq):
        return None
    echo = f"received serial command: '{cmd}'"
    i = next((k for k, l in enumerate(seq) if echo in l), None)
    for l in seq[i + 1:] if i is not None else ():
        if err in l or 'received serial command:' in l:
            break
        if m := RE_REFUSAL.search(l):
            return m[0].strip()
    if b := ro_banner(args, tap):
        m = next((m for l in seq if (m := RE_RO_REFUSED.search(l))), None)
        return m[0].strip() if m else f'refused by a read-only console ({b})'
    return None


def preflight(args, con, tap, name, image, before):
    """guards() plus read-only console, device lock, activity, RTC layout, bootguard and the last OTA record.
    Returns False to stop."""
    ok = ro_console_check(args, tap, name)
    ok = device_lock_check(args, name) and ok
    print_channel_mentions(name)
    ok = guards(args, con, image, before, name) and ok
    ok = conf_keys_check(args, con, name) and ok
    busy = []
    rc = ' '.join(con.command('rect-cal status', timeout=8))
    if m := re.search(r'state=(running|fitting)', rc):
        busy.append(f'rect-cal {m[1]}')
    if 'unsaved=1' in rc:
        busy.append('rect-cal result not saved yet (unsaved=1)')
    if 'running' in ' '.join(con.command('balance', timeout=8)):
        busy.append('top-balance run in progress')
    st = tap.status(time.monotonic() - 30)
    if st and 'SWEEP' in st['st']:
        busy.append('MPPT sweep in progress')
    print(f'{name}: now {fmt_status(st)}')
    for b in busy:
        print(f'⚠️  {b}: the reboot interrupts it')
    if busy:
        ok = confirm(', '.join(busy), args) and ok
    rtc = {}
    rtc_layout_check(name, before['version'], args.bin, args.snap, rtc)
    ok = bootguard_check(args, name, before, rtc) and ok
    prev = last_record(name)
    if prev:
        print(f"{name}: last OTA record {prev.get('ts')} {record_what(prev)} by "
              f"{prev.get('who') or prev.get('method')} ({prev.get('result', 'flashed')})")
    return ok


def attempt(args, con, tap, url, image, before):
    """Send `ota <url>` and wait for the device. Returns ('ok'|'failed'|'refused'|'lost', text, bootinfo, t_send);
    'refused': the console refused `ota` before the download (console_refusal), not worth a retry."""
    cmd = f'ota {url}'
    print(f'> {cmd}')
    t_send = time.monotonic()
    if isinstance(con, Link) and args.via != 'mqtt':
        for _ in range(int(args.reboot_timeout // 3) + 1):  # a failed try may have rebooted the device
            try:
                con.reopen()
                break
            except (ConnectionError, OSError) as e:
                print(f'  {args.cur}: {LINK[args.via]} link down ({e}), retrying')
                time.sleep(3)
        con.rejoin = True  # the reboot ends the link
    try:
        outcome, lines, pct = run_ota(getattr(con, 'con', con), cmd, timeout=OTA_BUDGET, silence=args.silence,
                                      echo=lambda l: is_relevant(l) and print(f'  {args.cur}: {l}'))
    except (ConnectionError, OSError):
        if args.via == 'mqtt':
            raise
        outcome, lines, pct = 'dropped', [], -1
    dt = time.monotonic() - t_send
    m = next((m for l in lines if (m := RE_DL_TOOK.search(l))), None)
    rate = f'{m[2]} KB/s (device)' if m else (
        f'~{os.path.getsize(args.img) * max(pct, 0) / 100 / 1024 / dt:.1f} KB/s' if pct > 0 else '-')
    print(f'download: {outcome} after {dt:.0f} s, last progress {pct if pct >= 0 else "-"} %, {rate}')
    if any('Ota timeout' in l for l in lines):
        print('  the firmware OTA watchdog (300 s) gave up and restarts the device')
    # a device that is still downloading cannot answer (commands queue behind `ota`), so any
    # bootinfo reply means the OTA is over; poll until it answers or the reboot budget is spent
    budget = args.reboot_timeout + (0 if outcome in ('succeeded', 'failed') else
                                    max(0.0, OTA_BUDGET - dt))
    deadline = time.monotonic() + budget
    time.sleep(3 if outcome == 'succeeded' else 0)
    while time.monotonic() < deadline:
        info = parse_bootinfo(con.command('bootinfo', timeout=5))
        if info:
            if outcome == 'failed' and (why := console_refusal(args, tap, lines, cmd, t_send)):
                fix = '; set telnet.conf trusted 1 (then `svc rs telnet`) or use --via mqtt/serial' \
                    if 'read-only' in why else ''
                return 'refused', f'the console refused `ota` ({why}), not retried{fix}', info, t_send
            verdict, text = judge(before, info, image['version'], time.monotonic() - t_send)
            if verdict != 'ok' and (f := next((f for l in lines if (f := RE_UPDATE_FAILED.search(l))), None)):
                text = f'download failed on the device ({f[1]})' + (
                    '; it rebooted into the running image (a failure after the radio release reboots)'
                    if verdict != 'no-reboot' else '')
            return ('ok' if verdict == 'ok' else 'failed'), text, info, t_send
        time.sleep(3)
    return 'lost', f'no bootinfo reply within {budget:.0f} s after `ota` ({outcome})', None, t_send


def new_boot(lines):
    """The (t, line)s logged by the new boot after an `OTA Succeed`: they start at the first line
    whose ESP log time is below that line's, or after a 2 s silence (the reboot plus Wi-Fi/MQTT
    reconnect take longer). None without an `OTA Succeed` line or a boot."""
    i = next((k for k, (_, l) in enumerate(lines) if 'OTA Succeed' in l), None)
    if i is None or not (m := RE_LOGTS.match(lines[i][1])):
        return None
    ts0, prev = int(m[1]), lines[i][0]
    for k in range(i + 1, len(lines)):
        t, l = lines[k]
        m = RE_LOGTS.match(l)
        if (m and int(m[1]) < ts0) or t - prev >= 2.0:
            return lines[k:]
        prev = t
    return None


def boot_faults(lines, boot_t=None):
    """Fault lines of the new boot in `lines` ((t, line)s since `ota` was sent); without a boundary
    in the log, those received after `boot_t` (the boot time estimated from bootinfo)."""
    nb = new_boot(lines)
    if nb is None:
        if boot_t is None:
            return ['no new boot found in the log (unverified)']
        nb = [x for x in lines if x[0] > boot_t]
    return [l for _, l in nb if RE_FAULT.search(l)]


def connect(args, name, tap, addr=None):
    return Link(args, name, addr, tap)


LINK = dict(mqtt='MQTT', ip='telnet', serial='serial')


def check_hostname(args, con, name):
    """The device's hostname when it is `name` (or, without one, matches -m), else None."""
    hn = ask(con, 'hostname', parse_hostname, args.wait)
    if hn is not None and not valid_name(hn):
        print(f'hostname check failed: device answered an invalid hostname {hn!r}')
        return None
    if name is None and hn and (not args.match or re.search(args.match, hn)):
        if isinstance(con, Link):
            con.name = hn
        return hn
    if hn != name or name is None or (args.match and not re.search(args.match, hn)):
        want = ' and '.join(([repr(name)] if name else []) + ([f'a match of {args.match!r}'] if args.match else []))
        print(f'hostname check failed: device answered {hn or "nothing"}, expected {want}')
        return None
    if isinstance(con, Link):
        con.name = hn
    return hn


class Servers:
    """The image server per route: this host (LocalServer on the address the device reaches) or the relay."""

    def __init__(self, img, env):
        self.img, self.env, self.made = img, env, {}

    def route(self, args, con):
        """(this host's address as the device sees it, or None; whether the device can reach it)."""
        if args.via == 'mqtt':
            return args.src, same_24(args.src, args.broker)
        if args.via == 'ip':
            try:
                src = con.con.transport.sock.getsockname()[0]
            except (AttributeError, OSError):
                src = None
            return src, bool(src) and not src.startswith('127.')  # 127.x: an ssh tunnel
        m = re.search(r'Local IP Address: (\d+\.\d+\.\d+\.\d+)', ' '.join(con.command('ip', timeout=6)))
        dev = m[1] if m and m[1] != '0.0.0.0' else None
        src = route_src(dev) if dev else None
        if not same_24(src, dev):
            return src, False
        if getattr(args, 'relay', 'auto') == 'auto' and (err := lan_unreachable(dev)):
            print(f'image server: this host ({src}) cannot reach {dev} ({err}) despite the same /24, using the relay')
            return src, False
        return src, True

    def pick(self, args, con):
        src, reach = self.route(args, con)
        relay = args.relay == 'always' or (args.relay == 'auto' and not reach)
        key = 'relay' if relay else src
        if key not in self.made:
            self.made[key] = Relay(self.img, self.env) if relay else LocalServer(self.img, src)
        if args.via != 'mqtt':
            print(f"image server: {'relay host' if relay else f'this host ({src})'}")
        return self.made[key]

    def stop(self):
        for s in self.made.values():
            s.stop()


def relink(args, name, before, image, t_ota):
    """After the link was lost with `ota` sent: reconnect (a new tunnel when the broker needs one) until the
    device answers bootinfo or --relink-timeout s pass. A device still downloading cannot answer, so a reply
    means the OTA is over. Returns (con, tap, result, text, bootinfo) or None."""
    deadline = time.monotonic() + args.relink_timeout
    while time.monotonic() < deadline:
        tap, con, tun = Tap(), None, None
        try:
            args.host, args.mport, tun = broker_endpoint(args.broker, args.port)
            con = connect(args, name, tap)
            info = ask(con, 'bootinfo', parse_bootinfo, 30)
        except Exception as e:
            print(f'relink: {type(e).__name__}: {e}')
            info = None
        if info:
            verdict, text = judge(before, info, image['version'], time.monotonic() - t_ota)
            print(f'relink: {name} answered {time.monotonic() - t_ota:.0f} s after `ota`')
            return con, tap, ('ok' if verdict == 'ok' else 'failed'), text, info
        for c in (con, tun):
            if c:
                c.close()
        time.sleep(15)
    return None


def relay_log(args, name, url):
    """(t, line)s of `name` in the relay host's console log (--relay-log) from the last `ota <url>` command on,
    or None when that command is not in it (rotated, other host)."""
    if not valid_name(name):
        raise RuntimeError(f'refusing an invalid device name {name!r}')
    r = subprocess.run(['ssh', '-o', 'ConnectTimeout=15', '-o', 'BatchMode=yes', '--', relay_ssh_dest(),
                        f"test -r {shlex.quote(args.relay_log)} || {{ echo 'no such file' >&2; exit 3; }}; "
                        f"grep -a -F -- {shlex.quote(f' {name}: ')} {shlex.quote(args.relay_log)} | tail -n 20000"],
                       capture_output=True, text=True, timeout=120)
    if r.returncode:
        raise RuntimeError(f'ssh exit {r.returncode}: {r.stderr.strip()[-200:]}')
    out = []
    for raw in r.stdout.splitlines():
        if m := re.match(r'(\S+ \d+:\d+:\d+),(\d+)\s+' + re.escape(name) + r': (.*)$', raw):
            t = datetime.datetime.strptime(m[1], '%Y-%m-%d %H:%M:%S').timestamp() + int(m[2]) / 1000
            out.append((t, m[3]))
    i = max((k for k, (_, l) in enumerate(out) if f"'ota {url}'" in l), default=None)
    return None if i is None else out[i:]


def log_reach(lines):
    """Device uptime [s] the last of `lines` was logged at, from the first new-boot line with an ESP log time
    plus the log's own clock since then; None without a new boot."""
    nb = new_boot(lines)
    t, ms = next(((t, int(m[1])) for t, l in nb or [] if (m := RE_LOGTS.match(l))), (None, None))
    return None if t is None else ms / 1000 + lines[-1][0] - t


def line_gap(lines, t0=None, t1=None):
    """Longest stretch of [t0, t1] (default: the first and last line's time) without a line in (t, line)s."""
    t0, t1 = lines[0][0] if t0 is None else t0, lines[-1][0] if t1 is None else t1
    ts = [t0] + [t for t, _ in lines if t0 < t < t1] + [t1]
    return max(b - a for a, b in zip(ts, ts[1:]))


def verify(args, con, tap, image, t_ota, log=None, relay=None):
    """Wait for rollback=VALID on the image's version, then watch the log. Returns (ok, text). `log`: a
    callable returning the (t, line)s since `ota` from another source, for a link lost during the OTA (the
    tap then misses the boot); `relay`: the same, used when the tap has a gap since the new boot."""
    deadline, info, boot_t = time.monotonic() + args.valid_timeout, None, None
    w_in, m_in = time.time(), time.monotonic()
    while time.monotonic() < deadline:
        info = parse_bootinfo(con.command('bootinfo', timeout=6)) or info
        if info and boot_t is None:
            boot_t = time.monotonic() - info['uptime']
        if info and info['version'] != image['version']:
            return False, f"running {info['version']}, not {image['version']} (rolled back?)"
        if info and ' '.join(info['built'].split()) != ' '.join(f"{image['date']} {image['time']}".split()):
            return False, f"running {info['version']} built {info['built']}, not this image's build"
        if info and info.get('rollback') == 'VALID':
            break
        time.sleep(5)
    else:
        return False, f"still {info.get('rollback') if info else 'silent'} after {args.valid_timeout:.0f} s"
    print(f"{args.cur}: rollback=VALID after uptime {info['uptime']} s")
    t0, w0, up0 = time.monotonic(), time.time(), info['uptime']
    if args.watch > 0:
        print(f'watching the log for {args.watch:.0f} s ...')
        time.sleep(args.watch)
    # monotonic stops while this host sleeps (macOS), and the link is down then: the tap misses those lines
    watched = max(args.watch, time.time() - w0, time.monotonic() - t0)
    nb = new_boot([x for x in tap if x[0] > t_ota])
    slept = time.time() - w_in - (time.monotonic() - m_in)
    if getattr(args, 'via', 'mqtt') != 'mqtt':  # the link was down from the reboot on: count that window too
        ts = next((t for t, l in tap if t > t_ota and 'OTA Succeed' in l), t_ota)
        gap = line_gap([x for x in tap if x[0] >= ts] or [(ts, '')], ts, time.monotonic())
    else:
        gap = line_gap(tap, nb[0][0] if nb else t0, time.monotonic())
    why = 'the link was down during the OTA'
    if not log and (slept > 10 or gap > LOG_GAP):
        why = f'this host slept {slept:.0f} s' if slept > 10 else f'no console line for {gap:.0f} s'
        if not relay:
            return False, f'UNVERIFIED: boot log incomplete ({why}), no relay log'
        print(f'{why} since the new boot: reading the boot log on the relay host')
        log = relay
    if log:
        try:
            lines = log()
        except Exception as e:
            lines, err = None, f'{type(e).__name__}: {e}'
        else:
            err = 'no `ota` command in it'
        if lines is None:
            return False, f'UNVERIFIED: boot log incomplete ({why}), relay log unreadable ({err})'
        faults = boot_faults(lines)
        print(f'boot log from {args.relay_log} on the relay host ({len(lines)} lines since `ota`)')
        cov = log_reach(lines)
        if cov is not None and cov < up0 + watched - 30:
            return False, (f'UNVERIFIED: the relay log reaches uptime {cov:.0f} s, the watch ended at '
                           f'{up0 + watched:.0f} s (log writer stalled?)')
        if (rb := new_boot(lines)) and (g := line_gap(rb)) > LOG_GAP:
            return False, f'UNVERIFIED: the relay log has no line for {g:.0f} s of the new boot (device link down?)'
    else:
        faults = boot_faults([x for x in tap if x[0] > t_ota], boot_t)
    sent = []  # the reply cannot predate the request it answers
    end = parse_bootinfo(ask(con, 'bootinfo', lambda r: r if parse_bootinfo(r) else None, 30, sent) or [])
    if not end or end['uptime'] + 5 < up0 + max(sent[0] - w0, sent[1] - t0):
        faults.append(f'device restarted during the watch (uptime {end and end["uptime"]} s)')
    for f in faults:
        print(f'  ❌ {f}')
    return not faults, (f'{len(faults)} fault line(s) after the OTA' if faults else
                        f'VALID, clean log since the new boot ({args.watch:.0f} s watch)')


def ota_device(args, name, image, servers, gw, locks, addr=None):
    """One device: 0 ok / current / dry-run passed, 1 failed or refused, 2 setup error."""
    args.cur = name
    print(f'\n━━ {name or addr} ━━')
    tap = Tap()
    try:
        con = connect(args, name, tap, addr)
    except Exception as e:
        print(f'{LINK[args.via]} connect failed: {type(e).__name__}: {e}')
        return 2
    try:
        name = args.cur = check_hostname(args, con, name)
        if not name:
            return 2
        before = ask(con, 'bootinfo', parse_bootinfo, args.wait)
        if not before:
            print('no bootinfo reply')
            return 2
        print(f"{name}: {before['version']}, up {before['uptime']} s, "
              f"slot {before.get('partition', '?')} ({before.get('rollback', '?')})")
        if before['project'] != image['project']:
            print(f"project mismatch: device {before['project']}, image {image['project']}")
            return 2
        if is_current(image['version'], before['version']) and not args.force:
            print(f"already at {image['version']} (-f to push anyway)")
            return 0
        ok = preflight(args, con, tap, name, image, before)
        checks = run_checks(con, args.check)
        for c, out in checks.items():
            print(f'check `{c}`:')
            for l in out:
                print(f'  {l}')
        if not ok:
            return 1
        rows = [bootinfo_row('before', before)]

        def table(*extra):
            print_table(rows + list(extra) + [dict(state='image', version=image['version'])],
                        [('state', 'STATE'), ('uptime', 'UPTIME', {'justify': 'right'}),
                         ('version', 'VERSION', {'no_wrap': True}), ('slot', 'SLOT'),
                         ('rollback', 'ROLLBACK')], title=f'{name}:')

        server = servers.pick(args, con)
        if args.dry_run:
            try:
                url = server.stage()
            except Exception as e:
                print(f'staging failed: {e}')
                return 2
            table()
            print(f'dry-run: would send `ota {url}` to {name}'
                  + (', but the real run stops at a guard above' if args.would_refuse else ''))
            return 0

        note = f"OTA {image['version']} by {args.who}"
        if not (locks.take(f'ota-{name}', note) and locks.take('ota-relay', f'{note} -> {name}')):
            return 1
        st_before = tap.status(time.monotonic() - 30)
        entry = dict(ts=datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
                     device=name, who=args.who, method=f'ota-{args.via}', from_version=before['version'],
                     version=image['version'], bin_sha256=args.bin_sha, git=image_git_sha(image['version']),
                     dirty=args.dirt, result=None)
        g, lay = image_bootguard(args)
        entry.update(bootguard=g, rtc_reserve=lay and lay[0], rtc_in_crc=lay and lay[1])
        result, text, after, t_ota, log = 'failed', '', None, 0.0, None
        tries = 1 + max(0, args.retries)
        for n in range(tries):
            try:
                url = server.stage()
            except Exception as e:
                print(f'staging failed: {e}')
                entry['result'] = 'staging failed'
                record(entry)
                return 2
            print(f'serving {url}')
            try:
                if gw:
                    gw.boost()
                t_ota, log = time.monotonic(), None
                result, text, after, t_ota = attempt(args, con, tap, url, image, before)
            except ConnectionError as e:  # mqtt: `ota` may have gone out: no retry, ask again once the link is back
                r = None
                if args.via == 'mqtt':
                    print(f'MQTT link lost after `ota` was sent ({e}); reconnecting for up to '
                          f'{args.relink_timeout:.0f} s')
                    con.close()
                    r = relink(args, name, before, image, t_ota)
                if r:
                    con, tap, result, text, after = r
                    log = lambda u=url: relay_log(args, name, u)  # noqa: E731
                elif args.via != 'mqtt':
                    result, text = 'lost', f'{LINK[args.via]} link lost after `ota` was sent ({e}): check bootinfo'
                else:
                    result, text = 'lost', f'MQTT link lost after `ota` was sent ({e}), no bootinfo after ' \
                                           f'{args.relink_timeout:.0f} s: check bootinfo'
            finally:
                if gw:
                    gw.restore()
            print(f'attempt {n + 1}/{tries}: {result}: {text}')
            if result != 'failed' or n + 1 == tries:
                break
            if after:
                rb = rebooted(before, after, time.monotonic() - t_ota)
                print(f"  device {'REBOOTED' if rb else 'did not reboot'} (uptime {after['uptime']} s, "
                      f"{after['version']}); image server: {server.status()}")
                before = after
            pause = args.retry_backoff[min(n, len(args.retry_backoff) - 1)]
            print(f'retrying in {pause:.0f} s ...')
            time.sleep(pause)
        locks.release('ota-relay')
        table(bootinfo_row('after', after))
        if result != 'ok':
            print(f'❌ {name}: {text}')
            if result != 'refused':  # it may have run and dumped
                archive_elf(name, f'ota-{args.via}-failed', image['version'], snap=args.snap)
            entry['result'] = f'{result}: {text}'
            record(entry)
            return 1
        print(f'✅ {name}: {text}')
        archive_elf(name, f'ota-{args.via}', image['version'], snap=args.snap)
        if args.verify:
            relay = (lambda u=url: relay_log(args, name, u)) if args.via == 'mqtt' else None
            try:
                vok, vtext = verify(args, con, tap, image, t_ota, log, relay)
            except ConnectionError as e:
                vok, vtext = False, f'{LINK[args.via]} link lost during verify ({e}): check bootinfo'
            print(f"{name}: power before {fmt_status(st_before)}")
            print(f"{name}: power after  {fmt_status(tap.status(time.monotonic() - 30))}")
            if args.check:
                try:
                    print_checks(checks, run_checks(con, args.check))
                except ConnectionError as e:
                    print(f'checks skipped: {LINK[args.via]} link lost ({e})')
            if vok and getattr(con, 'reopened', 0):
                vtext += f' (lines before the {LINK[args.via]} link came back are not seen)'
            entry['result'] = ('ok, ' if vok else 'VERIFY FAILED, ') + vtext
            record(entry)
            print(f"{'✅' if vok else '❌'} {name}: {vtext}")
            return 0 if vok else 1
        entry['result'] = 'ok, not verified'
        record(entry)
        return 0
    finally:
        locks.release(f'ota-{name}', 'ota-relay')
        con.close()


def bootloader_line(reply):
    return parse_bootloader_line(reply) if parse_bootinfo(reply) else None


def ota_bootloader(args, name, bl, servers, gw, locks, addr=None):
    """`ota bootloader <url>` to one device, verified by the `bootinfo` bootloader line (read from flash) showing
    the image's sha. 0 ok / current / dry-run passed, 1 failed, refused or unverified, 2 setup error."""
    args.cur = name
    print(f'\n━━ {name or addr} ━━')
    tap = Tap()
    try:
        con = connect(args, name, tap, addr)
    except Exception as e:
        print(f'{LINK[args.via]} connect failed: {type(e).__name__}: {e}')
        return 2
    try:
        name = args.cur = check_hostname(args, con, name)
        if not name:
            return 2
        reply = ask(con, 'bootinfo', lambda r: r if parse_bootinfo(r) else None, args.wait)
        before = parse_bootinfo(reply or [])
        if not before:
            print('no bootinfo reply')
            return 2
        cur = parse_bootloader_line(reply)
        print_table([dict(name=name, cur=cur or '?', new=bl['text'])], [
            ('name', 'NAME', {'no_wrap': True}), ('cur', 'CURRENT BOOTLOADER', {'min_width': 40}),
            ('new', 'NEW BOOTLOADER', {'min_width': 40})], title='bootloader:')
        if cur is None:
            print(f'❌ {name}: no bootloader line in bootinfo (old firmware?), skipped')
            return 2
        if f"sha {bl['sha']}" in cur and not args.force:
            print(f'{name}: already has this bootloader (-f to push anyway)')
            return 0
        ok = ro_console_check(args, tap, name)
        ok = device_lock_check(args, name) and ok
        print_channel_mentions(name)
        if is_pending_verify(before):
            print('⛔  the running image is not confirmed yet (PENDING_VERIFY): the device refuses a bootloader OTA')
            args.would_refuse = True
            ok = False
        ok = bootloader_bootguard_check(args, name, before) and ok
        print('⚠️  the final copy rewrites the bootloader region in place: a reset or power loss during it '
              '(about half a second) leaves the device unbootable until it is reflashed over serial. '
              'The device refuses unless conversion was stopped with `dc 0`.')
        prev = last_record(name)
        if prev:
            print(f"{name}: last OTA record {prev.get('ts')} {record_what(prev)} by "
                  f"{prev.get('who') or prev.get('method')} ({prev.get('result', 'flashed')})")
        if not ok and not args.dry_run:
            return 1
        server = servers.pick(args, con)
        if args.dry_run:
            if not sys.stdin.isatty():
                print('dry-run: the real run stops at the bootloader prompt (non-interactive)')
                args.would_refuse = True
            try:
                url = server.stage()
            except Exception as e:
                print(f'staging failed: {e}')
                return 2
            print(f'dry-run: would send `ota bootloader {url}` to {name}'
                  + (', but the real run stops at a guard above' if args.would_refuse else ''))
            return 0
        if not yes_no(f'update the bootloader of {name}? [y/N] ',
                      'aborting: refusing a bootloader update non-interactively', aborted='aborted'):
            return 1
        note = f"bootloader OTA {bl['sha']} by {args.who}"
        if not (locks.take(f'ota-{name}', note) and locks.take('ota-relay', f'{note} -> {name}')):
            return 1
        entry = dict(ts=datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
                     device=name, who=args.who, method=f'ota-bootloader-{args.via}', app_version=before['version'],
                     from_bootloader=cur, bootloader=bl['text'], bin_sha256=args.bin_sha, result=None)
        try:
            url = server.stage()
        except Exception as e:
            print(f'staging failed: {e}')
            entry['result'] = 'staging failed'
            record(entry)
            return 2
        print(f'serving {url}')
        cmd = f'ota bootloader {url}'
        print(f'> {cmd}')
        try:
            if gw:
                gw.boost()
            t_sent = time.monotonic()
            r = con.command(cmd, timeout=180)
        except (ConnectionError, OSError) as e:
            r = Reply(dropped=True)
            print(f'{LINK[args.via]} link lost after `{cmd}` was sent ({e})')
        finally:
            if gw:
                gw.restore()
        locks.release('ota-relay')
        for l in r:
            print(f'  {name}: {l}')
        sent = 'OK' if r.ok else 'ERR' if r.rejected or not r.timed_out else 'no reply'
        try:
            after = bootloader_line(ask(con, 'bootinfo', lambda x: x if parse_bootinfo(x) else None, 60) or [])
        except (ConnectionError, OSError) as e:
            after, sent = None, f'{sent}, link lost ({e})'
        if r.rejected and (why := console_refusal(args, tap, r, cmd, t_sent)):
            sent = f'ERR, the console refused it ({why})'
        if after and f"sha {bl['sha']}" in after:
            res, text = 0, f'bootloader on flash is the image (bootinfo: {after}); device said {sent}'
        elif after:
            res, text = 1, f'FAILED: bootloader on flash is not the image (bootinfo: {after}); device said {sent}'
        else:
            res, text = 1, f'UNVERIFIED: no bootinfo bootloader line after the push; device said {sent}'
        print(f"{'✅' if res == 0 else '❌'} {name}: {text}")
        print('the new bootloader runs after the next reset (`restart`); `bootinfo` reads it from flash.')
        entry['result'] = ('ok, ' if res == 0 else '') + text
        record(entry)
        return res
    finally:
        locks.release(f'ota-{name}', 'ota-relay')
        con.close()


def summary(names, results):
    return '\nsummary: ' + ', '.join(
        f"{n} {'not run' if n not in results else 'would refuse' if results[n] == 'refuse' else 'ok' if results[n] == 0 else 'FAILED'}"
        for n in names)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description='OTA devices through their console, one after the other, and verify each. '
                    '--via picks the console: mqtt (default), ip (telnet) or serial. '
                    'Build the fry/flat image with etc/fleet-build.sh [rev] (clean cached worktree '
                    '../fugu-fleet-wt, sdkconfig.d/fleet, IDF 6.0.3) and pass its .bin. '
                    'Broker and credentials come from etc/mqtt.env; with --via mqtt an ssh tunnel (via '
                    '$OTA_RELAY_SSH / $NAT_TUNNEL_HOST / havan-ts) is opened when the broker is '
                    'not directly reachable. The image is served from this host when the device can reach it, '
                    'else staged on the relay host (etc/ota-via-relay.sh, $OTA_RELAY_IP default $MQTT_HOST). '
                    'Real OTAs hold the lock.sh locks ota-<device> and ota-relay and are recorded in '
                    'elf-archive/ota-owners.jsonl.',
        epilog='Exit status: 0 updated / already current / dry-run passed, 1 OTA or verification '
               'failed or refused, 2 setup error.')
    ap.add_argument('--via', choices=VIAS, default='mqtt',
                    help='console transport: mqtt (default), ip (telnet, --ip or discovery) or serial (-p)')
    ap.add_argument('--name',
                    help='exact device hostname(s), comma-separated: updated in this order, '
                         'stopping at the first failure')
    ap.add_argument('-m', '--match', metavar='REGEX',
                    help='devices whose hostname matches REGEX (re.search): from the broker (mqtt) or '
                         'discovery (ip: scope broadcast + NAT scan); with --ip/serial, the device must match')
    ap.add_argument('--ip', metavar='HOST[:PORT]', help='--via ip: telnet address of one device (port 23)')
    ap.add_argument('-p', '--serial-port', metavar='PORT', help='--via serial: port (default $ESPPORT or autodetect)')
    ap.add_argument('--baud', type=int, default=115200, help='--via serial: baud rate (115200)')
    ap.add_argument('--bin', default=None,
                    help='image (default build/fugu-firmware.bin, with --bootloader build/bootloader/bootloader.bin; '
                         'for fry/flat use etc/fleet-build.sh)')
    ap.add_argument('--bootloader', action='store_true',
                    help='push a bootloader with `ota bootloader <url>` instead of the app (conversion must be '
                         'stopped with `dc 0`; a power loss during the final copy bricks the device; asks first, '
                         'refused non-interactively)')
    ap.add_argument('-n', '--dry-run', action='store_true',
                    help='connect, read bootinfo, run the checks and stage the image, '
                         'but do not send `ota`')
    ap.add_argument('-f', '--force', action='store_true',
                    help='update even when the device already runs the image version (bootloader)')
    ap.add_argument('--check', action='append', default=[], metavar='CMD',
                    help='read-only console command run before the OTA and after verification, '
                         'shown as a diff (repeatable)')
    ap.add_argument('--no-verify', dest='verify', action='store_false',
                    help='skip waiting for rollback=VALID and the log watch')
    ap.add_argument('--valid-timeout', type=float, default=90.0,
                    help='s to wait for rollback=VALID after the reboot (90)')
    ap.add_argument('--watch', type=float, default=120.0,
                    help='s to watch the log for faults once VALID (120)')
    ap.add_argument('--allow-dirty', action='store_true',
                    help=f'push a -dirty image with uncommitted firmware inputs to {"/".join(LIVE)}')
    ap.add_argument('--lock-wait', type=float, default=0.0,
                    help='s to wait for a held device/ota-<device>/ota-relay lock (default 0: refuse)')
    ap.add_argument('--ignore-device-lock', action='store_true',
                    help="push although another caller holds the device's own lock.sh lock")
    ap.add_argument('--relay', choices=('auto', 'always', 'never'), default='auto',
                    help='serve via the relay host: auto (when the device cannot reach this host)')
    ap.add_argument('--broker', default=os.environ.get('MQTT_HOST'), help='default $MQTT_HOST')
    ap.add_argument('--port', type=int, default=int(os.environ.get('MQTT_PORT', '1883')),
                    help='broker port, default $MQTT_PORT')
    ap.add_argument('--wait', type=float, default=90.0,
                    help='s to wait for the device to show up and answer before the OTA (90)')
    ap.add_argument('--retries', type=int, default=2, help='re-tries after a failed download (2)')
    ap.add_argument('--retry-backoff', type=lambda s: [float(x) for x in s.split(',')],
                    default=[30.0, 90.0], help='s to wait before each retry, comma-separated (30,90)')
    ap.add_argument('--silence', type=float, default=60.0,
                    help='s without any device line before a download counts as silent (60)')
    ap.add_argument('--reboot-timeout', type=float, default=120.0,
                    help='s to wait for bootinfo after the download ended (120)')
    ap.add_argument('--relink-timeout', type=float, default=900.0,
                    help='mqtt: s (about: a last try may run over) to reconnect and wait for bootinfo when the '
                         'broker link is lost after `ota` (900)')
    ap.add_argument('--relay-log', default='pv/fugu_console.log',
                    help='mqtt: console log on the relay host, read for the boot when the link was lost '
                         '(pv/fugu_console.log)')
    ap.add_argument('--no-driver-check', action='store_true',
                    help='skip the gate-driver probe (a no-arg `pwm-freq`)')
    ap.add_argument('--yes', action='store_true',
                    help='accept the guard prompts (plant-sim image, unconfirmed running image, '
                         'rect-cal/sweep/balance in progress, ...; not the bootloader prompt)')
    ap.add_argument('--allow-bootguard-mismatch', action='store_true',
                    help='push an image that does not match the device\'s bootguard bootloader (no guard component, '
                         'another RTC reserve; with --bootloader: a reserve other than the running app\'s); --yes '
                         'does not cover this')
    ap.add_argument('--allow-driver-change', action='store_true',
                    help='push even if the gate driver differs or is unverified')
    ap.add_argument('--gw', default=default_gateway(),
                    help='NAT gateway whose Wi-Fi TX power is raised during the transfer '
                         '(default $OTA_GW, else the $NAT_TELNET host, else 192.168.1.231)')
    ap.add_argument('--gw-tx-dbm', type=int, default=20,
                    help='gateway Wi-Fi TX power during the transfer, dBm (20)')
    ap.add_argument('--no-gw-boost', action='store_true',
                    help='leave the gateway TX power alone')
    ap.add_argument('--allow-stale-tools', action='store_true',
                    help='run although this checkout\'s OTA tooling is behind origin/main')
    args = ap.parse_args(argv)
    if args.ip and args.via != 'ip':
        ap.error('--ip needs --via ip')
    if args.serial_port and args.via != 'serial':
        ap.error('-p/--serial-port needs --via serial')
    return args


def load_image(args):
    """The image to push: app {project, version, ...} (args.snap: private copy of image + ELF) or, with
    --bootloader, {text, sha} (private copy). None after printing why not."""
    if args.bootloader:
        d = tempfile.mkdtemp(prefix='fugu-ota-bl-')
        atexit.register(shutil.rmtree, d, True)
        args.img = os.path.join(d, 'bootloader.bin')
        try:
            shutil.copyfile(args.bin, args.img)
        except OSError as e:
            print(f'{args.bin}: {e}')
            return None
        bl = read_local_bootloader(args.img)
        if not bl:
            print(f'{args.bin}: missing, or not a bootloader with a valid appended SHA-256')
            return None
        with open(args.img, 'rb') as f:
            args.bin_sha = hashlib.sha256(f.read()).hexdigest()
        print(f"bootloader: {bl['text']}, sha256 {args.bin_sha[:16]}, {args.bin}")
        return bl
    try:  # private copy of the image and its ELF: the build dir may be rebuilt during the push
        args.snap = elf_archive.snapshot(args.bin)
    except (elf_archive.ShaMismatch, FileNotFoundError) as e:
        print(f'{args.bin}: {e}; refusing (let the build finish, or rebuild)')
        return None
    atexit.register(args.snap.close)
    if not args.dry_run and not store_image(args.snap):  # before anything is sent
        print('refusing: the ELF must be archived before the push')
        return None
    args.img, args.bin_sha = args.snap.bin, args.snap.bin_sha256
    image_bootguard(args)
    image = read_local_app_desc(args.img)
    if not image:
        print(f'{args.bin}: missing or no app descriptor')
        return None
    print(f"image: {image['project']} {image['version']} (built {image['date']} {image['time']}, "
          f"IDF {image['idf']}), sha256 {args.bin_sha[:16]}, {args.bin}")
    return image


def main(argv=None):
    load_env_file(etc_file('mqtt.env'))
    load_env_file(etc_file('nat.env'))
    args = parse_args(argv)
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: sys.exit(143))  # run the finally blocks and atexit
    args.bin = os.path.abspath(args.bin or os.path.join(
        REPO_ROOT, 'build', *(('bootloader', 'bootloader.bin') if args.bootloader else ('fugu-firmware.bin',))))
    args.would_refuse = args.tools_refused = False
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(line_buffering=True)

    if args.via == 'mqtt' and not args.broker:
        print('no broker: set MQTT_HOST in etc/mqtt.env or pass --broker')
        return 2
    if not (args.dry_run or args.name or args.match or args.ip or args.via == 'serial'):
        print('refusing an unscoped OTA: pass --name or -m (or -n)')
        return 2
    if args.bootloader and (args.check or args.allow_dirty or not args.verify):
        print('note: --check, --allow-dirty and --no-verify do not apply to --bootloader')
    image = load_image(args)
    if not image:
        return 2
    args.dirt = None if args.bootloader else firmware_dirt(args.bin)
    args.who = owner()
    print(f'owner: {args.who}')
    if not tools_fresh(args, None if args.bootloader else image):
        return 1

    ssh_dest = relay_ssh_dest()
    args.host, args.mport, args.src = args.broker, args.port, None
    if args.via == 'mqtt':
        try:
            args.host, args.mport, tun = broker_endpoint(args.broker, args.port)
        except RuntimeError as e:
            print(e)
            return 2
        args.src = route_src(args.broker) if tun is None else None
    env = dict(os.environ)
    if args.broker:
        env.setdefault('OTA_RELAY_IP', args.broker)
    env.setdefault('OTA_RELAY_SSH', ssh_dest)
    env.setdefault('OTA_RELAY_TTL', str(int(OTA_BUDGET + args.reboot_timeout + 300)))
    servers = Servers(args.img, env)
    locks = Locks(args.lock_wait)
    atexit.register(servers.stop)
    atexit.register(locks.release)
    gw = None if args.no_gw_boost or args.dry_run else GatewayTx(
        args.gw, ssh_dest, args.gw_tx_dbm, OTA_BUDGET + args.reboot_timeout + 60)

    tg = targets(args)
    if isinstance(tg, str):
        print(tg)
        return 2
    keys = [n or (f'{a[0]}:{a[1]}' if isinstance(a, tuple) else a) for n, a in tg]
    results = {}
    for key, (name, addr) in zip(keys, tg):
        prior, args.would_refuse = args.would_refuse, args.tools_refused
        results[key] = run_device(args, name, image, servers, gw, locks, addr=addr)
        if args.would_refuse and not results[key]:
            results[key] = 'refuse'
        args.would_refuse = prior or args.would_refuse
        if results[key] and not args.dry_run:
            break
    if len(keys) > 1:
        print(summary(keys, results))
    return max(results.values(), default=2) if not args.would_refuse else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
