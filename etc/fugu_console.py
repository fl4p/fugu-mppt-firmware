#!/usr/bin/env python3
"""Console client for the Fugu MPPT firmware.

Talks the device's string command protocol (the same one served on UART/USB-CDC/telnet/MQTT/BLE,
see `website/docs/reference/console.md`) over any transport. Modes: one command or several (`-c`, repeatable; or
`--stdin` to read newline-separated commands — both run over a single connection; stdin batch mode
is auto-selected when no mode flag is given and stdin is piped), or — given a transport but no mode
flag — an interactive REPL (the default). With *no arguments at all* it scans every transport for
reachable devices (serial port globs, mDNS scope/telnet hosts, the NAT-forwarded telnet endpoints
in `nat.env`, local BLE NUS, BLE NUS seen through the ESPHome bluetooth_proxy in `$BLE_PROXY`, and —
when `$MQTT_HOST` is set — hostnames seen on the broker's `pv/log/`) and prints what to pass to
connect, without connecting. The transport and the line-console mechanics live in the `fugu`
package (`fugu.transport`, `fugu.console.Console`); this file is the CLI.
Defaults to serial; `--ble`/`--ip` select BLE or TCP/telnet, `--ble-proxy HOST` reaches BLE NUS
through an ESPHome bluetooth_proxy (plaintext API, no noise encryption).

Lock guard: state-changing commands to a hostname in etc/protected-devices need its lock.sh lock
(`--take-lock`, `--no-lock-guard`) and are recorded in elf-archive/console-commands.jsonl; to other devices
they are refused only while another live caller holds the device's lock.

The PASS/FAIL/SKIP command exerciser that used to be this client's `--test`/`--mock` mode now lives
in the e2e suite: `python etc/e2e-test/test_console_plan.py --serial … [--mock] [--include-network]`.

Requires `pyserial` (serial) and/or `bleak` (BLE):  pip install pyserial bleak

Examples:
    python etc/fugu_console.py                           # discover devices on all transports
    python etc/fugu_console.py -p /dev/cu.usbmodem1101   # interactive REPL over serial (default)
    python etc/fugu_console.py --ip 192.168.4.2          # interactive REPL over TCP/telnet
    python etc/fugu_console.py --ble fry                 # interactive REPL over BLE by device name
    python etc/fugu_console.py --ble-proxy 192.168.1.50  # BLE via ESPHome bluetooth_proxy (by name)
    python etc/fugu_console.py --ble-proxy 192.168.1.50 --address AA:BB:CC:DD:EE:FF  # by MAC
    python etc/fugu_console.py --mqtt 192.168.1.134 --mqtt-port 1882 -c "svc list"   # over MQTT
    python etc/fugu_console.py --mqtt --name flat -c bootinfo  # broker + credentials from etc/mqtt.env
    python etc/fugu_console.py --mqtt 192.168.1.134 --mqtt-readonly  # passive log monitor (REPL)
    python etc/fugu_console.py -c "svc list"             # run one command, print the reply
    python etc/fugu_console.py --ip 192.168.4.2 -c status -c sensor   # several commands, one connection
    python etc/fugu_console.py --ble --name fry --stdin  # commands from stdin (one per line), one connection
"""

import argparse
import asyncio
import atexit
import glob
import os
import queue
import re
import signal
import socket
import subprocess
import tempfile
import sys
import threading
import time

try:  # works both as `python etc/fugu_console.py` and `python -m etc.fugu_console`
    from fugu.transport import (SerialTransport, SocketTransport, BleTransport,
                                EspHomeBleTransport, MqttTransport, TlsPskTransport)
    from fugu.console import Console, Reply, REJECT, mask_secrets
    from fugu.discover import discover_scope_servers
except ImportError:
    from etc.fugu.transport import (SerialTransport, SocketTransport, BleTransport,
                                    EspHomeBleTransport, MqttTransport, TlsPskTransport)
    from etc.fugu.console import Console, Reply, REJECT, mask_secrets
    from etc.fugu.discover import discover_scope_servers

# `peek <symbol>` resolver + `sym <pattern>` need the build ELF; the implementation lives in the
# vendored idf-devtools submodule (generic ESP-IDF symbol lookup).
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'idf-devtools'))
import peek_symbols  # noqa: E402

_PORT_GLOBS = [
    "/dev/cu.usbmodem*", "/dev/cu.usbserial*", "/dev/cu.wchusbserial*", "/dev/cu.SLAB_USBtoUART*",
    "/dev/ttyUSB*", "/dev/ttyACM*",
]


def etc_file(name):
    """Path of the gitignored `etc/<name>` (mqtt.env, nat.env); a git worktree without one falls
    back to the main checkout's copy."""
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, name)
    if os.path.exists(path):
        return path
    try:
        common = subprocess.run(["git", "-C", here, "rev-parse", "--path-format=absolute",
                                 "--git-common-dir"], capture_output=True, text=True,
                                timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return path
    alt = os.path.join(os.path.dirname(common), "etc", name) if common else ""
    return alt if alt and os.path.exists(alt) else path


def tcp_ok(host, port, timeout=2.0):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def free_port(start=None):
    for p in ([start] if start else []) + [0]:
        with socket.socket() as s:
            try:
                s.bind(('', p))
                return s.getsockname()[1]
            except OSError:
                continue


class Tunnel:
    """`ssh -N -L <free port>:host:port dest`, owned and closed by this process."""

    def __init__(self, dest, host, port, timeout=20.0, attempts=2):
        atexit.register(self.close)
        why = ''
        for attempt in range(1, attempts + 1):
            why = self._open(dest, host, port, timeout)
            if not why:
                return
            print(f'ssh tunnel to {host}:{port} via {dest}, attempt {attempt}/{attempts}: {why}', file=sys.stderr)
            if attempt < attempts:
                time.sleep(2)
        raise RuntimeError(f'ssh tunnel to {host}:{port} via {dest} did not come up: {why}')

    def _open(self, dest, host, port, timeout):
        """Start ssh and wait for the forward; '' when up, else why not (ssh's exit code and last stderr line)."""
        self.port = free_port()
        err = tempfile.TemporaryFile()
        self.proc = subprocess.Popen(
            ['ssh', '-N', '-o', 'ExitOnForwardFailure=yes', '-o', 'BatchMode=yes',
             '-L', f'{self.port}:{host}:{port}', dest], stdin=subprocess.DEVNULL, stderr=err)
        deadline = time.monotonic() + timeout
        while not tcp_ok('127.0.0.1', self.port, 1.0):
            rc = self.proc.poll()
            if rc is not None or time.monotonic() > deadline:
                self.close()
                err.seek(0)
                last = (err.read().decode(errors='replace').strip().splitlines() or [''])[-1]
                return (f'ssh exited {rc}' if rc is not None else f'no forward after {timeout:.0f} s') + \
                    (f': {last}' if last else '')
            time.sleep(0.3)
        self._err = err
        return ''

    def close(self):
        if getattr(self, 'proc', None) and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        err, self._err = getattr(self, '_err', None), None
        if err:  # what ssh reported while the tunnel was up
            err.seek(0)
            for ln in err.read().decode(errors='replace').splitlines():
                print(f'ssh: {ln}', file=sys.stderr)


def relay_ssh_dest():
    return os.environ.get('OTA_RELAY_SSH') or os.environ.get('NAT_TUNNEL_HOST') or 'havan-ts'


def broker_endpoint(host, port):
    """(host, port, tunnel) to reach host:port: direct when it answers, else through an ssh tunnel
    via relay_ssh_dest() (tunnel is then not None). RuntimeError if the tunnel fails."""
    if tcp_ok(host, port):
        return host, port, None
    dest = relay_ssh_dest()
    print(f'broker {host}:{port} not reachable, tunnelling via {dest}')
    tun = Tunnel(dest, host, port)
    return '127.0.0.1', tun.port, tun


def load_env_file(path=None):
    """Populate os.environ from a KEY=VALUE file (default `etc_file("mqtt.env")`).

    Shell-set vars win — only keys not already in the environment are filled, so an explicit
    `MQTT_HOST=… fugu_console.py` or exported value overrides the file.
    """
    if path is None:
        path = etc_file("mqtt.env")
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, _, val = line.partition("=")
                os.environ.setdefault(key.strip(), val.strip())
    except FileNotFoundError:
        pass


def autodetect_port() -> str:
    if os.environ.get("ESPPORT"):
        return os.environ["ESPPORT"]
    for pat in _PORT_GLOBS:
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    sys.exit("no serial port found; pass --port or set $ESPPORT")


def scan_serial():
    """Glob the serial ports, then probe each for its hostname (`hn`) concurrently.

    Returns a list of (port, hostname|None); None means the port is busy or didn't answer.
    """
    from concurrent.futures import ThreadPoolExecutor
    ports = []
    for pat in _PORT_GLOBS:
        ports.extend(sorted(glob.glob(pat)))
    if not ports:
        return []
    with ThreadPoolExecutor(max_workers=len(ports)) as ex:
        names = ex.map(probe_serial_hostname, ports)
    return list(zip(ports, names))


_ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
_WELCOME_RE = re.compile(r"Welcome to (\S+)")  # banner: "Welcome to <hostname> (192.168.4.2)"
_HOSTNAME_RE = re.compile(r"Hostname:\s*(\S+)")  # reply of the bare `hostname` command


def query_hostname(con: Console, timeout: float = 2.0) -> str | None:
    """Ask the device for its hostname (the `hn` command), or None on failure."""
    for ln in con.command("hn", timeout=timeout):
        m = _HOSTNAME_RE.search(ln)
        if m:
            return m.group(1)
    return None


LOCK_SH = os.path.expanduser('~/bin/lock.sh')
_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Host-side reads on top of the firmware's kRoCmds (same entry syntax, see roCmdAllowed).
_RO_HOST = ("peek|*", "sym|*", "peek-struct|*", "coredump|,info,get", "pwr|,locks,pmwin,gap")


def _c_strings(path, pattern):
    try:
        with open(path) as f:
            src = f.read()
    except OSError:
        return []
    return [s for m in re.finditer(pattern, src, re.S) for s in re.findall(r'"([^"]*)"', m.group(1))]


def load_ro_list():
    """Read-only command entries: the firmware's kRoCmds (src/console/con_guard.h) plus _RO_HOST."""
    pat = r"kRoCmds\[\]\s*=\s*\{(.*?)\};"
    # src/etc/: layout before 2026-11-30, still in crash-watch installs
    fw = (_c_strings(os.path.join(_REPO, "src", "console", "con_guard.h"), pat)
          or _c_strings(os.path.join(_REPO, "src", "etc", "con_guard.h"), pat))
    if not fw:
        print("lock guard: kRoCmds not found in src/console/con_guard.h, every device command counts as "
              "state-changing", file=sys.stderr)
    return list(fw) + list(_RO_HOST)


def load_known_verbs():
    names = _c_strings(os.path.join(_REPO, "src", "console", "cli.cpp"), r'cli\.add\w+\(("[^"]+")')
    return {v for n in names for v in n.split(",")} | {"sym", "peek-struct"}


def ro_allowed(entries, verb, args):
    """Python twin of the firmware's roCmdAllowed() (`v *`: v and any further arguments), matching `verb` against
    every alias; any matching entry may allow (so _RO_HOST can widen a firmware entry)."""
    for e in entries:
        names, bar, vals = e.partition("|")
        if verb not in names.split(","):
            continue
        a0 = args[0] if args else ""
        if (not args if not bar else vals == "*" or
                any(v[:-2] == a0 and args if len(v) > 2 and v.endswith(" *") else len(args) <= 1 and v == a0
                    for v in vals.split(","))):
            return True
    return False


def classify(cmd, entries, known=None):
    """('ro'|'rw'|'unknown', reason) for one console line; `;;` separates commands."""
    worst = ("ro", "")
    for part in (p.strip() for p in re.split(r";;|[\r\n]", cmd)):
        if not part:
            continue
        if part[0] in "+-":
            return "rw", f"{part!r} steps the PWM"
        verb, *args = part.split()
        if ro_allowed(entries, verb, args):
            continue
        if known is not None and verb not in known:
            return "unknown", f"{mask_secrets(verb)!r} is not a known command, treated as state-changing"
        worst = ("rw", f"{mask_secrets(part)!r} is state-changing (not on the read-only list)")
    return worst


def protected_devices():
    """Hostnames the lock guard protects: $FUGU_PROTECTED (comma-separated), else etc/protected-devices."""
    env = os.environ.get("FUGU_PROTECTED")
    if env is not None:
        return {h.strip().lower() for h in env.split(",") if h.strip()}
    try:
        with open(os.path.join(_REPO, "etc", "protected-devices")) as f:
            return {ln.split("#")[0].strip().lower() for ln in f} - {""}
    except OSError:
        return set()


def owner():
    """Who runs this: $OTA_OWNER, else the Claude session name, else user@host."""
    if v := os.environ.get('OTA_OWNER'):
        return v
    sid = os.environ.get('CLAUDE_CODE_SESSION_ID')
    finder = os.path.expanduser('~/dev/bin/session-find')
    if sid and os.access(finder, os.X_OK):
        try:
            out = subprocess.run([finder, sid], capture_output=True, text=True, timeout=10).stdout.split()
            if out:
                return f'{out[0]} ({sid[:8]})'
        except Exception:
            pass
    import getpass
    return f'{getpass.getuser()}@{socket.gethostname().split(".")[0]}'


class Locks:
    """System-wide lock.sh locks owned by this process (stale, so takeable, once it dies)."""

    def __init__(self, wait, label='ota'):
        self.wait, self.held, self.sid, self.label = wait, [], None, label
        self.env = dict(os.environ, AGENT_LOCK_OWNER_PID=str(os.getpid()))

    def _run(self, *a):
        return subprocess.run([LOCK_SH, *a], env=self.env, capture_output=True, text=True,
                              timeout=self.wait + 60)

    def take(self, name, note):
        if name in self.held:
            return True
        if self.sid is None:
            r = self._run('newsession', self.label)
            if r.returncode or not r.stdout.strip():
                print(f'⛔ lock.sh newsession failed (exit {r.returncode}): {r.stderr.strip()}')
                return False
            self.sid = r.stdout.strip()
        if self._run('resolve', name).returncode:
            r = self._run('acquire', name, note, '--new', '--session', self.sid)
        elif self.wait:
            print(f'waiting up to {self.wait:.0f} s for lock {name} ...')
            r = self._run('wait', name, note, str(int(self.wait)), '--session', self.sid)
        else:
            r = self._run('acquire', name, note, '--session', self.sid)
        if r.returncode == 0:
            self.held.append(name)
            return True
        print(f'⛔ lock {name} not taken (exit {r.returncode}; --lock-wait S to queue):\n'
              f'{(r.stdout + r.stderr).strip()}')
        return False

    def mine(self, name):
        return name in self.held and self._run('mine', name, '--quiet', '--session', self.sid).returncode == 0

    def release(self, *names):
        for n in [n for n in reversed(self.held) if not names or n in names]:
            r = self._run('release', n, '--session', self.sid)
            if r.returncode:
                print(f'⚠️  lock {n} not released (exit {r.returncode}): {(r.stdout + r.stderr).strip()}')
            self.held.remove(n)


def console_log_path():
    """elf-archive/console-commands.jsonl of the main checkout (also from a worktree)."""
    if p := os.environ.get("FUGU_CONSOLE_LOG"):
        return p
    root = _REPO
    try:
        common = subprocess.run(["git", "-C", _REPO, "rev-parse", "--path-format=absolute",
                                 "--git-common-dir"], capture_output=True, text=True, timeout=5).stdout.strip()
        if common:
            root = os.path.dirname(common)
    except (OSError, subprocess.SubprocessError):
        pass
    return os.path.join(root, "elf-archive", "console-commands.jsonl")


class LockGuard:
    """Refuses state-changing commands to protected hostnames unless the caller holds the device
    lock (lock.sh `mine <host>`; `ota-<host>` also counts for ota/ota-ble), and records every
    state-changing command sent to a protected host in console_log_path()."""

    OTA_VERBS = ("ota", "ota-ble")

    def __init__(self, enabled=True, take=False, note=None, transport="?", protected=None,
                 run=subprocess.run, log_path=None, who=None):
        self.enabled, self.take, self.transport, self.run = enabled, take, transport, run
        self.note = note
        self.protected = protected_devices() if protected is None else set(protected)
        self.entries, self.known = load_ro_list(), load_known_verbs()
        self.locks = Locks(0, label='console')
        self._ota_cache = {}
        self.log_path = log_path
        self._who = who

    @property
    def who(self):
        if self._who is None:
            self._who = owner()
        return self._who

    def state_changing(self, cmd):
        return classify(cmd, self.entries, self.known)[0] != "ro"

    def protected_host(self, hint):
        """The protected hostname `hint` (exact, or a --name substring filter) points at, or None."""
        h = (hint or "").lower()
        if not h:
            return None
        if h in self.protected:
            return h
        return next((p for p in sorted(self.protected) if h in p or p in h), None)

    def _lock_names(self, host, cmd):
        verb = cmd.split(None, 1)[0] if cmd.strip() else ""
        return [host] + ([f"ota-{host}"] if verb in self.OTA_VERBS else [])

    def holds(self, host, cmd):
        for n in self._lock_names(host, cmd):
            if self.locks.mine(n):
                return True
            try:
                if self.run([LOCK_SH, "mine", n, "--quiet"], capture_output=True, text=True,
                            timeout=30).returncode == 0:
                    return True
            except (OSError, subprocess.SubprocessError) as e:
                print(f"lock guard: lock.sh mine {n} failed ({e})", file=sys.stderr)
        return False

    def holder(self, name):
        try:
            r = self.run([LOCK_SH, "status", name, "--brief"], capture_output=True, text=True, timeout=30)
            return (r.stdout + r.stderr).strip() or "unknown"
        except Exception as e:
            return f"unknown ({e})"

    def ota_busy(self, host):
        """Holder line of `ota-<host>` when another owner holds it, else None (cached 10 s)."""
        return self.busy(f"ota-{host}", stale_ok=False)

    def busy(self, n, stale_ok=True):
        """Holder line of lock `n` when another owner holds it, else None (cached 10 s). With stale_ok a dead,
        parked or lease-expired holder counts as free."""
        hit = self._ota_cache.get(n)
        if hit and time.monotonic() - hit[0] < 10:
            return hit[1]
        busy = None
        if not self.locks.mine(n):
            try:
                out = self.run([LOCK_SH, "status", n, "--brief"], capture_output=True, text=True,
                               timeout=30).stdout
                held = next((ln for ln in out.splitlines() if ln.startswith("HELD ")), None)
                if held and stale_ok and any(m in held for m in ("holder pid dead", "[PARKED", "takeable]")):
                    held = None
                if held and self.run([LOCK_SH, "mine", n, "--quiet"], capture_output=True, text=True,
                                     timeout=30).returncode != 0:
                    note = next((ln[5:] for ln in out.splitlines() if ln.startswith("note=")), "")
                    busy = held + (f" ({note})" if note else "")
            except (OSError, subprocess.SubprocessError):
                pass
        self._ota_cache[n] = (time.monotonic(), busy)
        return busy

    def allowed(self, cmd, host, confirmed=True):
        """True if `cmd` may go to `host` (None = hostname not confirmed). Prints why not."""
        kind, why = classify(cmd, self.entries, self.known)
        if kind == "ro" or not self.enabled:
            return True
        if host is None:
            print(f"⛔ lock guard: refusing {mask_secrets(cmd)!r}: could not confirm the device hostname "
                  f"({why}); --no-lock-guard to send anyway", file=sys.stderr)
            return False
        host = host.lower()
        if host not in self.protected:
            busy = self.busy(host)  # a bench device: only its lock held by someone else refuses
            if busy:
                print(f"⛔ lock guard: refusing {mask_secrets(cmd)!r}: device lock {host} is held by another "
                      f"caller: {busy}\n   ask its holder; a lock you took with --session counts once AGENT_LOCK_SESSION=<id> "
                      f"is exported; --no-lock-guard sends anyway", file=sys.stderr)
            return not busy
        busy = self.ota_busy(host)
        if busy:
            print(f"⛔ lock guard: refusing {mask_secrets(cmd)!r}: an OTA to {host} is in progress: {busy}\n"
                  f"   (a stale OTA lock: --no-lock-guard sends anyway, logged)", file=sys.stderr)
            return False
        if self.holds(host, cmd):
            return True
        if self.take and self.locks.take(host, self.note or f"fugu_console by {self.who}: {cmd.split()[0]}"):
            print(f"lock guard: took lock {host} for this run", file=sys.stderr)
            return True
        names = " or ".join(self._lock_names(host, cmd))
        where = "" if confirmed else f" (--name points at {host})"
        print(f"⛔ lock guard: refusing {mask_secrets(cmd)!r} to protected device {host}{where}: {why}.\n"
              f"   needs lock {names} (~/bin/lock.sh acquire {host} \"<why>\"), now: {self.holder(host)}\n"
              f"   or pass --take-lock [--lock-note \"<why>\"]; --no-lock-guard sends without it (logged)",
              file=sys.stderr)
        return False

    def record(self, cmd, host):
        """Append a state-changing command sent to a protected host to the attribution log."""
        if not host or host.lower() not in self.protected or not self.state_changing(cmd):
            return
        import datetime
        import json
        host = host.lower()
        held = any(n in self.locks.held for n in self._lock_names(host, cmd)) or self.holds(host, cmd)
        rec = dict(ts=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
                   device=host, command=mask_secrets(cmd), transport=self.transport, who=self.who,
                   lock_held=held, guard=self.enabled)
        if self.note:
            rec["note"] = self.note
        path = self.log_path or console_log_path()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "a") as f:
                f.write(json.dumps(rec) + "\n")
        except OSError as e:
            print(f"⚠️  lock guard: attribution not written to {path} ({e})", file=sys.stderr)
        if not held:
            print(f"⚠️  lock guard: {host} sent {mask_secrets(cmd)!r} without its lock (recorded)",
                  file=sys.stderr)

    def close(self):
        self.locks.release()


def probe_serial_hostname(port, baud=115200, timeout=2.0) -> str | None:
    """Briefly open a serial port, run `hn`, and return the device hostname (or None if the
    port is busy / not a Fugu / unresponsive within `timeout`)."""
    try:
        con = Console(SerialTransport(port, baud=baud, timeout=0.2))
    except Exception:
        return None
    try:
        return query_hostname(con)
    finally:
        con.close()


def nat_endpoints():
    """Telnet endpoints behind the NAT router, from `$NAT_TELNET` (comma-separated host:port).

    Filled from `nat.env` beside this script (see the device table in CLAUDE.md). Returns a list
    of (host, port); empty when unset.
    """
    out = []
    if not os.environ.get("NAT_TELNET"):
        load_env_file(etc_file("nat.env"))  # NAT_TELNET
    for ep in (os.environ.get("NAT_TELNET") or "").split(","):
        ep = ep.strip()
        if not ep:
            continue
        host, _, port = ep.partition(":")
        out.append((host.strip(), int(port) if port else SocketTransport.DEFAULT_PORT))
    return out


async def probe_welcome(host, port, timeout=4.0):
    """Connect to a telnet endpoint and return the hostname from its welcome banner (or None)."""
    try:
        writer: asyncio.StreamWriter
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection(host, port), timeout)
    except (OSError, asyncio.TimeoutError):
        return None
    buf = b""
    deadline = time.monotonic() + timeout
    try:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                chunk = await asyncio.wait_for(reader.read(1024), remaining)
            except (OSError, asyncio.TimeoutError):
                break
            if not chunk:
                break
            buf += chunk
            m = _WELCOME_RE.search(_ANSI.sub("", buf.decode("utf-8", "replace")))
            if m:
                return m.group(1)
    finally:
        writer.close()
        try:
            await writer.wait_closed()
        except OSError:
            pass
    return None


async def scan_nat_async(timeout=4.0, reachable_only=False):
    """asyncio twin of `scan_nat`: probe all NAT endpoints concurrently.

    Returns a list of (host, port, hostname|None) for every configured endpoint (None = no
    banner / unreachable), or None when none are configured.
    """
    endpoints = nat_endpoints()
    if not endpoints:
        return []
    names = await asyncio.gather(
        *(probe_welcome(host, port, timeout) for host, port in endpoints))
    return [(host, port, name) for (host, port), name in zip(endpoints, names) if
            not reachable_only or name is not None]


def scan_nat(timeout=4.0):
    """Probe the NAT-forwarded telnet endpoints in `nat.env`, resolving each hostname.

    Returns a list of (host, port, hostname|None) for every configured endpoint (None = no
    banner / unreachable), or None when none are configured.
    """
    return asyncio.run(scan_nat_async(timeout))


def scan_telnet(timeout=2.0):
    """mDNS-advertised scope/telnet hosts; None if zeroconf isn't installed."""
    try:
        return sorted(set(discover_scope_servers(timeout=timeout)))
    except ImportError:
        return None


def scan_ble(timeout=5.0):
    """BLE peripherals advertising the NUS console; None if bleak isn't installed."""
    try:
        from bleak import BleakScanner
    except ImportError:
        return None
    nus = BleTransport.NUS_SERVICE

    async def _scan():
        found = []
        for dev, adv in (await BleakScanner.discover(timeout=timeout, return_adv=True)).values():
            if nus in (s.lower() for s in (adv.service_uuids or [])) \
                    or BleTransport.is_tele_adv(adv.manufacturer_data):
                found.append((dev.name or "?", dev.address))
        return found

    return asyncio.run(_scan())


def scan_mqtt(timeout=5.0, host=None, port=None):
    """ Returns Hostnames a broker has seen publishing under `pv/log/<hostname>`.

    Needs a broker (no default is compiled in): `host`/`port`, else `$MQTT_HOST` (`$MQTT_PORT`/`$MQTT_USER`/`$MQTT_PASS`
    refine it). Returns None when no broker is configured or `paho-mqtt` isn't installed.
    """
    host = host or os.environ.get("MQTT_HOST")
    if not host:
        return None
    try:
        import paho.mqtt.client as mqtt
        from paho.mqtt.enums import CallbackAPIVersion
    except ImportError:
        return None
    hosts = set()

    def on_message(_c, _u, msg):
        parts = msg.topic.split("/")
        if len(parts) == 3:  # pv/log/<hostname>, not the deeper .../cmd echo
            hosts.add(parts[2])

    c = mqtt.Client(CallbackAPIVersion.VERSION2)
    user = os.environ.get("MQTT_USER", "pv")
    if user:
        c.username_pw_set(user, os.environ.get("MQTT_PASS") or "")
    c.on_message = on_message
    try:
        c.connect(host, int(port or os.environ.get("MQTT_PORT", "1883")), 60)
        c.subscribe(MqttTransport.LOG_ROOT + "#")
        c.loop_start()
        time.sleep(timeout)
        c.loop_stop()
        c.disconnect()
    except OSError as e:
        print(f"  (mqtt {host}: {e})")
        return []
    return sorted(hosts)


def scan_ble_proxy(timeout=8.0):
    """BLE NUS devices seen through the ESPHome bluetooth_proxy in `$BLE_PROXY` (host[:port]).

    Filled from `nat.env` beside this script. Connects to the proxy over the plaintext native API,
    collects raw advertisements, and returns a list of (name, mac, address_type) for every NUS
    peripheral in range. None when no `$BLE_PROXY` is set or `aioesphomeapi` isn't installed.
    """
    if not os.environ.get("BLE_PROXY"):
        load_env_file(etc_file("nat.env"))  # BLE_PROXY
    proxy = os.environ.get("BLE_PROXY")
    if not proxy:
        return None
    try:
        from aioesphomeapi import APIClient
    except ImportError:
        return None
    host, _, port = proxy.partition(":")
    port = int(port) if port else EspHomeBleTransport.API_PORT

    def mac(a):
        return ":".join(f"{(a >> (8 * i)) & 0xff:02x}" for i in reversed(range(6)))

    async def _scan():
        cli = APIClient(host, port, None)  # plaintext, no noise PSK
        try:
            # aioesphomeapi's own connect timeout is ~60 s; bound it to our budget so an
            # unreachable proxy can't stall the whole discovery scan.
            await asyncio.wait_for(cli.connect(login=True), timeout)
        except Exception as e:
            print(f"  (ble-proxy {proxy}: {e})")
            return []
        found = {}

        def on_raw(resp):
            for a in resp.advertisements:
                name, uuids, mfr = EspHomeBleTransport._parse_adv(bytes(a.data))
                if EspHomeBleTransport.NUS_SERVICE in uuids or BleTransport.is_tele_adv(mfr):
                    found[a.address] = (name, a.address_type)

        unsub = cli.subscribe_bluetooth_le_raw_advertisements(on_raw)
        try:
            await asyncio.sleep(timeout)
        finally:
            unsub()
            await cli.disconnect()
        return [(n or "?", mac(a), at) for a, (n, at) in sorted(found.items())]

    return asyncio.run(_scan())


def _print_serial(ports):
    print("\nserial:")
    for p, name in ports:
        label = name or "(no reply / busy)"
        print(f"  {label:<24} {p:<32} →  -p {p}")
    if not ports:
        print("  (none)")


def _print_telnet(hosts):
    print("\ntelnet/scope (mDNS):")
    if hosts is None:
        print("  (skipped — `pip install zeroconf`)")
    else:
        for addr, port, name in hosts:
            print(f"  {name} {addr}:{port:<8} →  --ip {addr}")
        if not hosts:
            print("  (none)")


def _print_nat(nat):
    print("\ntelnet via NAT (nat.env):")
    if nat is None:
        print("  (skipped — set $NAT_TELNET, or edit etc/nat.env)")
    else:
        for host, port, name in nat:
            label = name or "(unreachable)"
            print(f"  {label:<24} {host}:{port:<8} →  --ip {host}:{port}")
        if not nat:
            print("  (none)")


def _print_ble(devs):
    print("\nBLE (NUS):")
    if devs is None:
        print("  (skipped — `pip install bleak`)")
    else:
        for name, address in devs:
            print(f"  {name:<24} {address}  →  --ble --address {address}")
        if not devs:
            print("  (none)")


def _print_ble_proxy(proxy_devs):
    print("\nBLE via ESPHome proxy ($BLE_PROXY):")
    if proxy_devs is None:
        print("  (skipped — set $BLE_PROXY in nat.env, and `pip install aioesphomeapi`)")
    else:
        proxy = os.environ.get("BLE_PROXY")
        for name, address, _atype in proxy_devs:
            print(f"  {name:<24} {address}  →  --ble-proxy {proxy} --address {address}")
        if not proxy_devs:
            print("  (none)")


def _print_mqtt(mqtt_hosts):
    print("\nMQTT (pv/log):")
    if mqtt_hosts is None:
        print("  (skipped — set $MQTT_HOST, or pass --mqtt to connect)")
    else:
        broker = os.environ.get("MQTT_HOST")
        for h in mqtt_hosts:
            print(f"  {h:<24} →  --mqtt {broker} --name {h}")
        if not mqtt_hosts:
            print("  (none)")


def discover_devices():
    """Scan every transport for reachable Fugu devices and print what to pass to connect.

    The scans block for different durations (serial is instant, mDNS ~2 s, BLE/MQTT/proxy ~5-8 s),
    so run them concurrently and print each section the moment its scan returns (completion order,
    fast transports first) instead of joining all of them. Total time is still the slowest scan,
    but useful results appear immediately rather than after the slowest one finishes.
    """
    from concurrent.futures import ThreadPoolExecutor, as_completed
    print("scanning for Fugu devices on all transports …")

    jobs = [
        (scan_serial, _print_serial),
        (scan_telnet, _print_telnet),
        (scan_nat, _print_nat),
        (scan_ble, _print_ble),
        (scan_ble_proxy, _print_ble_proxy),
        (scan_mqtt, _print_mqtt),
    ]
    # The BLE/socket scans block in worker threads that can't be cancelled synchronously, so a
    # KeyboardInterrupt in the main thread can't unwind the executor's join (Ctrl+C would otherwise
    # hang until the slowest scan returns). Install a SIGINT handler that exits immediately — the
    # scan is read-only, nothing to clean up.
    def _on_sigint(*_):
        print("\nscan interrupted", file=sys.stderr, flush=True)
        os._exit(130)

    prev = signal.signal(signal.SIGINT, _on_sigint)
    try:
        with ThreadPoolExecutor(max_workers=len(jobs)) as ex:
            futs = {ex.submit(scan): printer for scan, printer in jobs}
            for fut in as_completed(futs):
                futs[fut](fut.result())
    finally:
        signal.signal(signal.SIGINT, prev)
    return 0


# Per-command timeout overrides (seconds), keyed by command verb (first token). The default 4 s
# fits most commands; the I2C bus scan is slower, and `ota <url>` blocks until the firmware
# finishes downloading and reboots; run_ota() returns at `OTA Succeed`/a failure line, so this only
# bounds a download that says nothing (the firmware's own OTA watchdog fires at 300 s).
TIMEOUT_OVERRIDE = {"scan-i2c": 12.0, "ota": 330.0, "curl": 15.0, "ping": 8.0, "tcpconnect": 8.0, "run": 180.0, "rtprof": 60.0}


MQTT_REPLY_TIMEOUT = 10.0


def _timeout_for(cmd: str, default: float = 4.0) -> float:
    verb = cmd.split(None, 1)[0] if cmd else cmd
    if verb == "ha" and cmd.split()[1:2] == ["find"]:
        try:
            ms = int(cmd.split()[2])
        except (IndexError, ValueError):
            ms = 3000
        return min(max(ms, 500), 10000) / 1000 + 5.0
    if verb == "ha" and cmd.split()[1:2] == ["scan"]:
        return max(default, 20.0)  # 5 s HTTP timeout, then up to ~60 lines paced to the console
    if verb == "sleep":
        try:
            return min(max(float(cmd.split(None, 1)[1]) + 2.0, default), 62.0)
        except (IndexError, ValueError):
            return default
    return TIMEOUT_OVERRIDE.get(verb, default)


_OTA_PROGRESS_RE = re.compile(r"Download Progress:\s*(\d+)\s*%")
_OTA_FAIL = ("Firmware upgrade failed", "main: ota:", "Ota timeout", "HTTP_UPDATE_FAILED", "ota: update failed:")


def is_app_ota(cmd: str) -> bool:
    """`ota <url>` (ends in a reboot on success), not `ota bootloader <url>` (ends in OK/ERR)."""
    head = cmd.split()
    return len(head) >= 2 and head[0] == "ota" and head[1] != "bootloader"


def classify_ota_line(line: str, cmd: str):
    """'succeeded', 'failed' or None for one console line seen while `cmd` (an app OTA) runs."""
    if "OTA Succeed" in line:
        return "succeeded"
    if "ERR: " + cmd in line or REJECT in line or any(s in line for s in _OTA_FAIL):
        return "failed"
    return None


def run_ota(con: Console, cmd: str, timeout: float = 330.0, silence: float | None = None,
            echo=None):
    """Send an app `ota <url>` and wait for its outcome instead of an OK/ERR that never comes.

    Returns (outcome, lines, pct): outcome is 'succeeded' (`OTA Succeed`, the device reboots),
    'failed' (a failure line), 'dropped' (link went down), 'silent' (no line for `silence` s) or
    'timeout'; pct is the last download progress seen (-1 if none).
    """
    got: "queue.Queue[str]" = queue.Queue()
    prev = con.on_line

    def tap(line):
        got.put(line)
        if prev:
            prev(line)

    if getattr(con, "_needs_banner", False):  # same telnet handshake settle as Console.command()
        con._needs_banner = False
        con.wait_for_banner()
    con.on_line = tap
    lines, pct = [], -1
    try:
        con.drain()
        con.write(cmd + con.eol)
        t0 = last = time.monotonic()
        while True:
            now = time.monotonic()
            if now - t0 > timeout:
                return "timeout", lines, pct
            if silence and now - last > silence:
                return "silent", lines, pct
            try:
                line = got.get(timeout=0.5)
            except queue.Empty:
                if not con.is_alive():
                    return "dropped", lines, pct
                continue
            last = time.monotonic()
            lines.append(line)
            if echo:
                echo(line)
            if m := _OTA_PROGRESS_RE.search(line):
                pct = int(m.group(1))
            if outcome := classify_ota_line(line, cmd):
                return outcome, lines, pct
    finally:
        con.on_line = prev
        con.drain()


_PEEK_TYPED_RE = re.compile(r"peek\s+0x[0-9a-fA-F]+\s+=\s+0x([0-9a-fA-F]+)")
_PEEK_DUMP_RE = re.compile(r"0x[0-9a-fA-F]+:\s*((?:[0-9a-fA-F]{2}(?:\s+|$))+)")


def _parse_peek_bytes(reply_lines, want_bytes: int) -> bytes:
    """Parse one `peek` reply into raw little-endian bytes — handles typed + dump formats."""
    buf = bytearray()
    for ln in reply_lines:
        m = _PEEK_TYPED_RE.search(ln)
        if m:
            val = int(m.group(1), 16)
            return val.to_bytes(want_bytes, 'little')
        m = _PEEK_DUMP_RE.search(ln)
        if m:
            for tok in m.group(1).split():
                if len(tok) == 2:
                    buf.append(int(tok, 16))
    return bytes(buf[:want_bytes])


def _chunked_peek(con: Console, addr: int, size: int, chunk: int = 256) -> bytes:
    """Read `size` bytes from `addr` via repeated peek calls; reassemble in order."""
    out = bytearray()
    while len(out) < size:
        n = min(chunk, size - len(out))
        cmd = f"peek 0x{addr + len(out):08x} {n}"
        reply = con.command(cmd, timeout=_timeout_for(cmd))
        if not reply.ok:
            raise RuntimeError(f"peek {cmd!r} failed: {reply.text.strip()[:200]}")
        out.extend(_parse_peek_bytes(reply, n))
    return bytes(out[:size])


def _handle_peek_struct(con: Console, args: str, elf_path: str | None) -> None:
    parts = args.strip().split()
    if not parts:
        print("peek-struct: expected <symbol>[.field…] [depth]", file=sys.stderr)
        return
    target = parts[0]
    depth = 2
    if len(parts) >= 2:
        try:
            depth = int(parts[1])
        except ValueError:
            print(f"peek-struct: bad depth {parts[1]!r}", file=sys.stderr)
            return
        if not 0 <= depth <= 16:
            print("peek-struct: depth out of range [0,16]", file=sys.stderr)
            return
    if not elf_path:
        print("peek-struct: no firmware ELF — build, set $FUGU_ELF, or pass --elf",
              file=sys.stderr)
        return
    try:
        addr, size, type_die, _ = peek_symbols.resolve_for_dump(elf_path, target)
    except (KeyError, ValueError) as e:
        print(f"peek-struct: {e}", file=sys.stderr)
        return
    if type_die.tag not in ('DW_TAG_structure_type', 'DW_TAG_class_type',
                            'DW_TAG_union_type'):
        print(f"peek-struct: {target} is not a struct/class/union "
              f"({peek_symbols._type_name(type_die)}); use `peek {target}` instead.",
              file=sys.stderr)
        return
    if size <= 0:
        print(f"peek-struct: {target} has zero size", file=sys.stderr)
        return
    if size > 4096:
        print(f"peek-struct: {target} is {size} B ({(size + 255) // 256} round-trips)",
              file=sys.stderr)
    try:
        image = _chunked_peek(con, addr, size)
    except RuntimeError as e:
        print(f"peek-struct: {e}", file=sys.stderr)
        return
    print(peek_symbols.format_struct_dump(elf_path, target, image, addr, max_depth=depth))


def resolve_command_mode(explicit_cmds, use_stdin, want_coredump, stdin_is_tty):
    """Decide how a non-discovery run dispatches commands. Pure (no I/O) so it's unit-testable.

    Returns (read_stdin, active, delimit):
      active     — run a command sequence and exit; False falls through to --coredump/REPL.
      read_stdin — append newline-separated stdin lines to the command list.
      delimit    — tag each reply with `=== cmd ===` (when running more than a lone `-c`).
    With no mode flag and stdin not a terminal (piped/heredoc), batch from stdin instead of the REPL.
    """
    auto_batch = (not explicit_cmds and not use_stdin
                  and not want_coredump and not stdin_is_tty)
    read_stdin = use_stdin or auto_batch
    active = bool(explicit_cmds) or read_stdin
    delimit = use_stdin or auto_batch or len(explicit_cmds) > 1
    return read_stdin, active, delimit


def dispatch_command(con: Console, cmd: str, elf_path: str | None):
    """Send `cmd` to the device, intercepting host-side verbs first.

    `sym <pattern>` never goes on the wire — it lists matching ELF symbols locally.
    `peek <symbol>[+off] [len]` is rewritten to `peek 0x<addr> <len>` before send.
    `peek-struct <symbol>[.field…]` reads the byte image via repeated `peek`s and renders
    each DWARF-described member with its decoded value.
    Returns the device Reply, or None for host-side verbs.
    """
    head = cmd.strip().split(None, 1)
    verb = head[0] if head else ""
    if verb == "sym":
        pattern = head[1] if len(head) > 1 else ""
        print(peek_symbols.format_sym_list(elf_path, pattern))
        return
    if verb == "peek-struct":
        _handle_peek_struct(con, head[1] if len(head) > 1 else "", elf_path)
        return
    if verb == "peek":
        try:
            cmd = peek_symbols.preprocess_peek(cmd, elf_path)
        except (KeyError, FileNotFoundError, ValueError) as e:
            print(f"peek: {e}", file=sys.stderr)
            return
    mqtt = isinstance(con.transport, MqttTransport)
    # an MQTT round trip through a busy device can exceed 4 s
    timeout = _timeout_for(cmd, MQTT_REPLY_TIMEOUT if mqtt else 4.0)
    if is_app_ota(cmd):
        outcome, lines, _ = run_ota(con, cmd, timeout=timeout, echo=print)
        if outcome in ("timeout", "silent"):
            print(f"({mask_secrets(cmd)}: no outcome within {timeout:g} s)", file=sys.stderr)
        # the `App:` line `ota` prints is the version running BEFORE the update
        print(f"(ota {outcome}; check the running version with `bootinfo` after the reboot)",
              file=sys.stderr)
        return Reply(lines, ok=outcome == "succeeded", rejected=outcome == "failed",
                     timed_out=outcome in ("timeout", "silent"), dropped=outcome == "dropped")
    reply = con.command(cmd, timeout=timeout, echo=print)
    # the log stream fills reply lines anyway; resend only when the device never logged receipt
    if (mqtt and reply.timed_out and not reply.dropped
            and not any(f"command: '{cmd.strip()}'" in ln for ln in reply)
            and classify(cmd, load_ro_list())[0] == "ro"):
        print(f"({mask_secrets(cmd)}: no reply within {timeout:g} s, resending once)", file=sys.stderr)
        reply = con.command(cmd, timeout=timeout, echo=print)
    if reply.dropped:
        print(f"({mask_secrets(cmd)}: connection closed before the reply ended)", file=sys.stderr)
    elif reply.timed_out:
        print(f"({mask_secrets(cmd)}: no OK/ERR within {timeout:g} s)", file=sys.stderr)
    return reply


def _install_readline_history(path: str = "~/.fugu_console_history", maxlen: int = 1000) -> None:
    """Persist input history across runs (up-arrow recall). No-op if readline is missing."""
    try:
        import atexit
        import readline
    except ImportError:
        return
    path = os.path.expanduser(path)
    try:
        readline.read_history_file(path)
    except (FileNotFoundError, OSError):
        pass
    readline.set_history_length(maxlen)
    atexit.register(lambda: _safe_write_history(readline, path))


def _safe_write_history(readline_mod, path: str) -> None:
    for i in range(readline_mod.get_current_history_length()):  # no secrets on disk
        line = readline_mod.get_history_item(i + 1)
        if line and mask_secrets(line) != line:
            readline_mod.replace_history_item(i, mask_secrets(line))
    try:
        readline_mod.write_history_file(path)
    except OSError:
        pass


def _install_readline_completion(elf_path: str | None) -> None:
    """Tab-complete symbol names after `peek ` or `sym `. Silently no-ops if readline missing."""
    try:
        import readline
    except ImportError:
        return

    def completer(text: str, state: int):
        buf = readline.get_line_buffer()
        if not (buf.startswith("peek ") or buf.startswith("peek-struct ")
                or buf.startswith("sym ")):
            return None
        try:
            syms = peek_symbols.load_symbols(elf_path) if elf_path else {}
        except Exception:
            return None
        prefix = [s for s in syms if s.startswith(text)]
        if len(prefix) < 50 and text:
            prefix.extend(s for s in syms if text in s and not s.startswith(text))
        prefix.sort()
        return prefix[state] if state < len(prefix) else None

    readline.set_completer(completer)
    # default delim set includes '-' which appears in command names — narrow it to whitespace
    readline.set_completer_delims(" \t\n")
    readline.parse_and_bind("tab: complete")


class _PromptSafePrinter:
    """Print log lines from the reader thread without trampling the readline prompt.

    on_line fires both while `input()` is in flight (user typing — must not clobber) and between
    calls (during `con.command()` — no prompt on screen). The `active` flag gates the redraw so
    we only do the carriage-return / erase / reprint dance when there's actually a prompt to
    preserve.

    `last_command` defeats a libedit quirk (macOS Python's readline): `get_line_buffer()` keeps
    returning the previously *accepted* line while idle at the next prompt, so every status line
    would redraw `prompt + "<last cmd>"` until the user starts typing. We blank the buffer while
    it still equals that command — the user hasn't typed anything new yet.

    The trailing prompt is only re-drawn once the line stream goes quiet (`REDRAW_IDLE`). Erasing
    it costs nothing on a well-behaved TTY, but a device that floods (a protection trip looping at
    sample rate) emits hundreds of lines a second, and terminals that commit the pre-erase row to
    scrollback instead of dropping it — the JetBrains terminal does — then interleave a prompt copy
    between every log line. Deferring the redraw keeps a flood readable everywhere; the prompt is
    still restored as soon as the device stops talking, and readline redraws it on the first
    keypress regardless.
    """

    REDRAW_IDLE = 0.15  # s of silence before the prompt is painted back

    def __init__(self):
        self.prompt = ""
        self.active = False
        self.last_command = ""
        self._istty = sys.stdout.isatty()  # redraw only makes sense on a real terminal
        self._lock = threading.Lock()
        self._pending = None  # Timer that repaints the prompt once the flood stops

    def __call__(self, line: str) -> None:
        with self._lock:
            # The \r/\x1b[K dance erases the floating prompt before the next line, but only on a
            # TTY. Piped/captured (tee, file, ssh), those escapes are no-ops and each redraw would
            # commit another `prompt + buffer` copy — print plainly instead.
            if self.active and self._istty:
                try:
                    import readline
                except ImportError:
                    pass
                else:
                    if self._pending is not None:
                        self._pending.cancel()
                    sys.stdout.write("\r\x1b[K" + line + "\n")
                    sys.stdout.flush()
                    self._pending = threading.Timer(self.REDRAW_IDLE, self._redraw_prompt)
                    self._pending.daemon = True
                    self._pending.start()
                    return
            print(line)

    def _redraw_prompt(self) -> None:
        with self._lock:
            self._pending = None
            if not self.active:
                return
            try:
                import readline
                buf = readline.get_line_buffer()
            except ImportError:
                buf = ""
            if buf == self.last_command:  # stale leftover, not fresh typing
                buf = ""
            sys.stdout.write("\r\x1b[K" + self.prompt + buf)
            sys.stdout.flush()


def interactive(con: Console, elf_path: str | None = None, guard: "LockGuard | None" = None):
    print("interactive console — type commands, Ctrl-C / EOF to quit (live output streams below)")
    hostname = query_hostname(con, timeout=6.0 if guard else 2.0)
    prompt = f"{hostname}> " if hostname else "> "
    _install_readline_history()
    _install_readline_completion(elf_path)
    # Tap the reader's line stream so periodic status lines (and command replies) print as they
    # arrive, instead of being thrown away by command()'s drain() while we wait at the prompt.
    redisp = _PromptSafePrinter()
    redisp.prompt = prompt
    con.on_line = redisp
    try:
        while True:
            redisp.active = True
            try:
                raw = input(prompt)
            except (EOFError, KeyboardInterrupt):
                print()
                return
            finally:
                redisp.active = False
            redisp.last_command = raw  # libedit keeps reporting this until the next line is typed
            cmd = raw.strip()
            if not cmd:
                continue
            head = cmd.split(None, 1)
            verb = head[0] if head else ""
            if verb == "sym":
                pattern = head[1] if len(head) > 1 else ""
                print(peek_symbols.format_sym_list(elf_path, pattern))
                continue
            if verb == "peek-struct":
                # on_line will keep echoing status lines while chunked reads run, which is fine
                _handle_peek_struct(con, head[1] if len(head) > 1 else "", elf_path)
                continue
            if verb == "peek":
                try:
                    cmd = peek_symbols.preprocess_peek(cmd, elf_path)
                except (KeyError, FileNotFoundError, ValueError) as e:
                    print(f"peek: {e}", file=sys.stderr)
                    continue
            if guard:
                if not guard.allowed(raw.strip(), hostname):
                    continue
                guard.record(raw.strip(), hostname)
            con.command(cmd)  # reply lines print via on_line
    finally:
        con.on_line = None


def pull_coredump(con, action, elf_path):
    """`coredump info|get|erase` over the console. `get` collects the base64 stream the firmware
    emits between ==COREDUMP-BEGIN size=N== / ==COREDUMP-END==, decodes it to coredump.bin, and
    runs esp-coredump (the streamed bytes are the raw partition image, hence --core-format raw)."""
    action = action or "info"
    if action in ("info", "erase"):
        rep = con.command(f"coredump {action}", timeout=8.0)
        print(rep.text or "(no reply)")
        return 0 if rep.ok else 1
    if action != "get":
        print(f"coredump: unknown action {action!r} (use info|get|erase)")
        return 2

    import base64, shutil, subprocess
    print("requesting core dump (base64 stream over the console, may take a while)…")
    rep = con.command("coredump get", timeout=180.0)
    size, b64, capturing = None, [], False
    for ln in rep:
        m = re.search(r"==COREDUMP-BEGIN size=(\d+)==", ln)
        if m:
            size, b64, capturing = int(m.group(1)), [], True
            continue
        if "==COREDUMP-END==" in ln:
            capturing = False
            continue
        if capturing:
            s = ln.strip()
            if s and re.fullmatch(r"[A-Za-z0-9+/=]+", s):  # skip any interleaved status lines
                b64.append(s)
    if size is None:
        print("coredump: no dump in reply (try `--coredump info`; device may have none)")
        print(rep.text)
        return 1
    data = base64.b64decode("".join(b64))
    if len(data) != size:
        print(f"coredump: WARNING decoded {len(data)} B, header said {size} B")
    out = "coredump.bin"
    with open(out, "wb") as f:
        f.write(data)
    print(f"coredump: wrote {len(data)} bytes to {out}")
    if not shutil.which("esp-coredump"):
        print("esp-coredump not on PATH — in the ESP-IDF env (. ./idf-export.sh) run:")
        print(f"  esp-coredump info_corefile --core-format raw -c {out} "
              f"{elf_path or 'build/fugu-firmware.elf'}")
        return 0
    # Without an explicit --elf, let the ELF archive match the dump to its build by the
    # app-SHA the dump embeds — esp-coredump is SHA-gated and a guessed build/ rarely matches.
    archiver = os.path.join(os.path.dirname(__file__), "idf-devtools", "elf_archive.py")
    if not elf_path and os.path.exists(archiver):
        cmd = [sys.executable, archiver, "decode", out]
        print("+ " + " ".join(cmd))
        if subprocess.run(cmd).returncode == 0:
            return 0
        print("elf-archive could not match this dump; falling back to build/ ELF")
    elf = elf_path or "build/fugu-firmware.elf"
    cmd = ["esp-coredump", "info_corefile", "--core-format", "raw", "-c", out, elf]
    print("+ " + " ".join(cmd))
    subprocess.run(cmd)
    return 0


def _ble_target_name(args):
    return args.ble if isinstance(args.ble, str) else args.name


def transport_label(args):
    for attr, label in (("ble_proxy", "ble-proxy"), ("ble", "ble"), ("mqtt", "mqtt"), ("tls", "tls"),
                        ("ip", "telnet")):
        if getattr(args, attr, None):
            return label
    return "serial"


def target_hint(args):
    """Device name the arguments point at before connecting (--name/--ble NAME), or None."""
    if args.ble_proxy or args.mqtt:
        return args.name
    if args.ble:
        return _ble_target_name(args)
    return None


def make_transport(args):
    if args.ble_proxy:
        host, _, port = args.ble_proxy.partition(":")
        port = int(port) if port else EspHomeBleTransport.API_PORT
        target = args.address or f"name~{args.name!r}"
        print(f"connecting via ESPHome bluetooth_proxy {host}:{port} → BLE NUS ({target})")
        return EspHomeBleTransport(host, proxy_port=port, password=args.proxy_password,
                                   address=args.address, name=args.name)
    if args.ble:
        name = _ble_target_name(args)
        print(f"scanning for BLE NUS (name contains {name!r}) …")
        tele_cb = None
        if getattr(args, "tele", False):
            try:
                from fugu.teledec import TeleStream
            except ImportError:
                from etc.fugu.teledec import TeleStream
            stream = TeleStream(on_error=lambda e: print(f"tele decode error: {e} (resync)",
                                                         file=sys.stderr))
            tele_cb = lambda data: [print("tele| " + ln) for ln in stream.feed(data)]
        return BleTransport(name=name, address=args.address, tele_cb=tele_cb,
                            adapter=args.adapter)
    if args.mqtt:
        ro = " (read-only)" if args.mqtt_readonly else ""
        print(f"connecting to MQTT broker {args.mqtt}:{args.mqtt_port}, device ~{args.name!r}{ro}")
        host, port, _ = broker_endpoint(args.mqtt, args.mqtt_port)
        return MqttTransport(host, port=port,
                             username=args.mqtt_user, password=args.mqtt_pass,
                             device=args.name, writable=not args.mqtt_readonly)
    if args.tls:
        host, _, port = args.tls.partition(":")
        port = int(port) if port else TlsPskTransport.DEFAULT_PORT
        if not args.psk:
            raise SystemExit("--tls needs --psk (or $FUGU_PSK)")
        print(f"connecting to {host}:{port} (TLS-PSK, identity {args.psk_id!r})")
        return TlsPskTransport(host, args.psk_id, args.psk, port=port)
    if args.ip:
        host, _, port = args.ip.partition(":")  # host:port for NAT-forwarded endpoints
        port = int(port) if port else SocketTransport.DEFAULT_PORT
        print(f"connecting to {host}:{port} (telnet)")
        return SocketTransport(host, port=port)
    port = args.port or autodetect_port()
    print(f"opening {port} @ {args.baud}")
    return SerialTransport(port, baud=args.baud, timeout=0.2)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Console client + exerciser for Fugu MPPT firmware")
    ap.add_argument("-p", "--port", default=None, help="serial port (default: $ESPPORT or autodetect)")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="baud rate (default 115200)")
    ap.add_argument("--ble", nargs="?", const=True, metavar="NAME",
                    help="use BLE NUS instead of serial; optionally filter by advertised name")
    ap.add_argument("--name", default="fugu",
                    help="device-name substring filter (with --ble: advertised name; with --mqtt: hostname)")
    ap.add_argument("--address", help="BLE address to connect to (with --ble / --ble-proxy)")
    ap.add_argument("--adapter", default=None, metavar="hciN",
                    help="BlueZ adapter for --ble (default $BLE_ADAPTER, else hci0). A host whose\n"
                         "on-board controller shares its antenna with wlan0 connects far more\n"
                         "reliably on a separate dongle.")
    ap.add_argument("--ble-proxy", metavar="HOST[:PORT]",
                    help="reach BLE NUS through an ESPHome bluetooth_proxy at this host "
                         "(plaintext API, no noise); scans by --name unless --address is given")
    ap.add_argument("--proxy-password", default=os.environ.get("ESPHOME_API_PASSWORD", ""),
                    help="ESPHome API password for --ble-proxy (default: $ESPHOME_API_PASSWORD)")
    ap.add_argument("--ip", help="use TCP/telnet to this address instead of serial")
    ap.add_argument("--tls", metavar="HOST[:PORT]",
                    help="TLS-PSK console (tlscon service, default port 992); key from --psk/--psk-id")
    ap.add_argument("--psk-id", default=os.environ.get("FUGU_PSK_ID", "fugu"),
                    help="TLS-PSK identity, tlscon.conf psk_id (default $FUGU_PSK_ID or 'fugu')")
    ap.add_argument("--psk", default=os.environ.get("FUGU_PSK"),
                    help="TLS-PSK key as hex, tlscon.conf psk (default $FUGU_PSK)")
    ap.add_argument("--mqtt", metavar="BROKER", nargs="?", const=os.environ.get("MQTT_HOST"),
                    help="use MQTT via this broker host instead of serial (bare --mqtt: $MQTT_HOST); "
                         "port and credentials default to $MQTT_PORT/$MQTT_USER/$MQTT_PASS from "
                         "etc/mqtt.env (the main checkout's when a worktree has none)")
    ap.add_argument("--mqtt-port", type=int, default=int(os.environ.get("MQTT_PORT", "1883")),
                    help="MQTT broker port (default: $MQTT_PORT or 1883)")
    ap.add_argument("--mqtt-user", default=os.environ.get("MQTT_USER", "pv"), help="MQTT username")
    ap.add_argument("--mqtt-pass", default=os.environ.get("MQTT_PASS"), help="MQTT password")
    ap.add_argument("--mqtt-readonly", action="store_true",
                    help="read-only MQTT monitor: stream output, never publish commands")
    ap.add_argument("-c", "--command", action="append", metavar="CMD",
                    help="send a command and print the reply, then exit; repeat -c to run several "
                         "commands over one connection")
    ap.add_argument("--stdin", action="store_true",
                    help="read newline-separated commands from stdin and run them over one "
                         "connection (blank lines and # comments skipped); exits on EOF. "
                         "Auto-enabled when no mode flag is given and stdin is not a terminal")
    ap.add_argument("--elf", default=None,
                    help="firmware ELF for `peek <symbol>`/`sym` resolution (default: $FUGU_ELF or "
                         "newest build*/fugu-firmware.elf)")
    ap.add_argument("--tele", action="store_true",
                    help="with --ble: subscribe the telemetry stream (sends set-time + tele-ble 1) "
                         "and print decoded points as 'tele| <influx line>' (needs "
                         "CONFIG_FUGU_WITH_BLE_TELE firmware)")
    ap.add_argument("--coredump", nargs="?", const="info", metavar="info|get|erase",
                    help="pull the saved panic core dump: `info` (default) shows presence/size, "
                         "`get` streams it (base64), decodes to coredump.bin and runs esp-coredump, "
                         "`erase` clears it")
    ap.add_argument("--take-lock", action="store_true",
                    help="for a protected device: take its lock.sh lock for this run when free "
                         "(released on exit) instead of refusing state-changing commands")
    ap.add_argument("--lock-note", metavar="WHY", help="note for the lock --take-lock takes")
    ap.add_argument("--no-lock-guard", action="store_true",
                    help="send state-changing commands to protected devices without their lock "
                         "(still recorded in elf-archive/console-commands.jsonl)")
    return ap.parse_args(argv)


def main():
    load_env_file()  # fill MQTT_* from etc/mqtt.env (shell-set vars still win)
    args = parse_args()
    # keep replies visible when stdout is a file and the run is killed (e.g. by `timeout`)
    sys.stdout.reconfigure(line_buffering=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))

    if len(sys.argv) == 1:  # no arguments: search every transport, don't connect
        return discover_devices()
    if "--mqtt" in sys.argv and not args.mqtt:
        print("--mqtt without a broker needs $MQTT_HOST (etc/mqtt.env)", file=sys.stderr)
        return 1

    if args.tele and not args.ble:
        print("--tele requires --ble", file=sys.stderr)
        return 1
    if args.mqtt_readonly and (args.command or args.stdin or args.coredump):
        print("--mqtt-readonly never sends commands: drop it to run -c/--stdin/--coredump",
              file=sys.stderr)
        return 1

    guard = LockGuard(enabled=not args.no_lock_guard, take=args.take_lock, note=args.lock_note,
                      transport=transport_label(args))
    atexit.register(guard.close)
    commands = list(args.command or [])
    read_stdin, active, delimit = resolve_command_mode(
        commands, args.stdin, bool(args.coredump), sys.stdin.isatty())
    if read_stdin:
        commands += [ln for ln in (raw.strip() for raw in sys.stdin)
                     if ln and not ln.startswith("#")]
    guarded = [] if args.mqtt_readonly else (
        (["set-time 0", "tele-ble 1"] if args.tele else [])
        + (commands if active else [f"coredump {args.coredump}"] if args.coredump else []))
    hint = guard.protected_host(target_hint(args))
    if hint and not all(guard.allowed(c, hint, confirmed=False) for c in guarded):
        return 1  # refused before connecting
    host = None
    try:
        transport = make_transport(args)
        # Telnet drops the first byte sent during the post-connect handshake; wait for the banner.
        con = Console(transport, wait_banner=isinstance(transport, SocketTransport))
        if isinstance(transport, SerialTransport):
            con.write(con.eol)  # end a partial line the device may still hold, else it prefixes our first command
    except Exception as e:
        print(e)
        return 1
    elf_path = peek_symbols.find_elf(args.elf)
    try:
        if any(guard.state_changing(c) for c in guarded):
            host = query_hostname(con, timeout=6.0)
            if not all(guard.allowed(c, host) for c in guarded):
                return 1  # refused before sending
        if args.tele:
            for cmd in (f"set-time {int(time.time() * 1000)}", "tele-ble 1"):
                guard.record(cmd, host)
                r = con.command(cmd)
                print(f"{cmd} -> {'OK' if r.ok else 'ERR'}: {r.text.strip()}")
                if not r.ok:
                    return 1
        if active:
            for cmd in commands:
                if delimit:
                    print(f"=== {mask_secrets(cmd)} ===")
                if not guard.allowed(cmd, host):  # the lock can be lost mid-batch
                    return 1
                guard.record(cmd, host)
                reply = dispatch_command(con, cmd, elf_path)
                if reply is not None and is_app_ota(cmd):
                    return 0 if reply.ok or reply.dropped else 1  # the device reboots on success
                if reply is not None and reply.dropped:
                    # a reboot is the expected end of ota/restart
                    return 0 if cmd.split()[0] in ("ota", "restart") else 1
            return 0
        if args.coredump:
            guard.record(f"coredump {args.coredump}", host)
            return pull_coredump(con, args.coredump, elf_path)

        interactive(con, elf_path, None if args.mqtt_readonly else guard)  # default
        return 0
    except (OSError, EOFError, ConnectionError) as e:
        # A mid-session connection drop (e.g. the firmware's single-client telnet server reused
        # while a prior client lingers) should exit cleanly, not dump a traceback.
        print(f"connection error: {mask_secrets(str(e))}", file=sys.stderr)  # transports quote the command
        return 1
    finally:
        con.close()
        guard.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
