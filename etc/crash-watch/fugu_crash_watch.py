#!/usr/bin/env python3
"""Follow the fleet console log and report crashes, critical errors and silence to GlitchTip.

Runs on the host that writes the log (mqtt_console.py). A reboot shows as the esp_log ms counter going back; the
watcher then asks `bootinfo` (read-only) for the reset reason, since the firmware prints it only there. On a new core
dump it pulls it (`coredump get`) so a later crash cannot overwrite it. Events also go to a JSONL file.
A panic the `crash <type>` console command induced (its command or `crash: inducing` line, no OK/ERR reply) is recorded at level info in the JSONL only, never sent to GlitchTip.
A reset other than SW (and not induced) is also posted to the agents' channel (FCW_CHANNEL, a command reading the
message on stdin; empty = off) with the `vdd` lines of that bootinfo and, for FCW_SEGLOG=<device>:<path>, the newest
line of a scope capture's segment log. No segment of >= 60 s in that log for FCW_SEGLOG_STALL_S is posted too (once,
and when one comes back), unless its last line says `capture end`.
Each device's last esp_log ms counter is saved to state.json every 30 s; the first line after a watcher restart whose
counter is behind the saved one plus the time since by more than max(60 s, 1 % of that time) is a reboot nobody saw.
Env: FCW_LOG, FCW_DEVICES, FCW_DSN, FCW_DIR, FCW_SILENCE_S, FCW_CONSOLE (fugu_console.py path), FCW_PULL_TRIES,
FCW_PULL_RETRY_S, FCW_CHANNEL, FCW_SEGLOG, FCW_SEGLOG_STALL_S.
"""
import collections, datetime, json, os, random, re, shlex, subprocess, sys, threading, time, urllib.request, uuid

LOG = os.environ.get("FCW_LOG", os.path.expanduser("~/pv/fugu_console.log"))
DEVICES = os.environ.get("FCW_DEVICES", "fry,flat").split(",")
DSN = os.environ.get("FCW_DSN", "")
DIR = os.environ.get("FCW_DIR", os.path.expanduser("~/pv/crash-watch"))
SILENCE_S = float(os.environ.get("FCW_SILENCE_S", "300"))
CONSOLE = os.environ.get("FCW_CONSOLE", os.path.join(DIR, "etc", "fugu_console.py"))
CHANNEL = os.environ.get("FCW_CHANNEL", shlex.quote(sys.executable) + " " + os.path.expanduser("~/dev/vibe/skills/channel/scripts/channel.py")
                         + " send fugu crash-watch --stdin")
SEG_DEV, _, SEGLOG = os.environ.get("FCW_SEGLOG", "").partition(":")
SEG_STALL_S = float(os.environ.get("FCW_SEGLOG_STALL_S", "1200"))
SEG_LINE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ) rc=\S* dur=(\d+)s")
DEDUP_S = 600
BOOT_DELAY_S = float(os.environ.get("FCW_BOOT_DELAY_S", "30"))
PULL_TRIES = max(1, int(os.environ.get("FCW_PULL_TRIES", "3")))
PULL_RETRY_S = float(os.environ.get("FCW_PULL_RETRY_S", "120"))
INDUCED_S = 90  # `crash: inducing` line to the reboot it causes
CMD_S = 20  # `crash` command line alone (inducing line lost) to the reboot
DUMP_SLACK_S = 8  # `crash` line to the start of the boot it causes (dump write + boot ROM)
INDUCED_ABORT_S = 5  # `crash` line to its abort line
INDUCED_DUMP_S = 60  # reboot to the boot's `coredump: new dump` line
STATE = os.path.join(DIR, "state.json")
STATE_MAX_S = 40 * 86400  # older saved counters are not compared
WRAP_MS = 2 ** 32 - 3600000  # the 32-bit ms counter wraps at 49.7 days: no compare across it

LINE = re.compile(r"^(\d{4}-\d\d-\d\d \S+)\s+([\w-]+): (.*)$")
TICK = re.compile(r"^[IWEDV] \((\d+)\) ")
RESET = re.compile(r"reset reason: ([A-Z][A-Z0-9_]{0,23})\b")
VERSION = re.compile(r"app fugu-firmware v\S+ ([\w.+-]{1,48})")
INDUCED = re.compile(r"^crash: inducing '(\w+)' panic NOW$|^I \(\d+\) main: received serial command: 'crash (\w+)'$")
CRASH_DONE = re.compile(r"^(OK|ERR): crash\b|^W \(\d+\) main: (crash[ :]|refused: )")  # it returned, no panic
UPTIME = re.compile(r"uptime: (\d+) s")
VDD = re.compile(r"^(vdd (?:prev boot|now)\b[\w :.,()-]{0,200})\r?$", re.M)  # whole line, plain text only
BENIGN_RESET = {"SW"}
SIGS = [  # (signature, level, regex)
    ("coredump", "error", re.compile(r"coredump: new dump")),
    ("adc-stall", "error", re.compile(r"ADC stall \d+ ?ms")),
    ("adc-nosample", "error", re.compile(r"Never got a sample")),
    ("ina-timeout", "error", re.compile(r"ina22x: \d+ timeout!")),
    ("loop-latency", "error", re.compile(r"Loop latency high")),
    ("abort", "error", re.compile(r"abort\(\) was called|Guru Meditation|assert failed|pbuf_free: p->ref")),
]


def now():
    return datetime.datetime.now(datetime.timezone.utc)


class Watch:
    def __init__(self):
        self.ctx = {d: collections.deque(maxlen=60) for d in DEVICES}
        self.version = {d: "?" for d in DEVICES}
        self.last_line = {d: time.time() for d in DEVICES}
        self.silent = {d: False for d in DEVICES}
        self.seg_stalled = False
        self.tick = {d: None for d in DEVICES}
        self.tick_wall = {d: 0.0 for d in DEVICES}
        self.saved = load_state()  # {dev: [tick, wall]} from before a watcher restart
        self.induced = {d: None for d in DEVICES}  # (wall time, type, confirmed) of the last `crash` line
        self.deliberate = {d: None for d in DEVICES}  # (wall time, type) of the reboot after an induced panic
        self.cur = None  # device of the last prefixed line: bare lines continue its MQTT payload
        self.sent = {}
        self.lock = threading.Lock()
        self.dumps = {d: 0 for d in DEVICES}  # dumps seen; a pull of an older one stops retrying
        self.pull_lock = {d: threading.Lock() for d in DEVICES}  # one `coredump get` per device at a time
        os.makedirs(os.path.join(DIR, "coredumps"), exist_ok=True)

    @staticmethod
    def recent(mark, age_s):
        """Type of a (wall time, type, ...) mark younger than age_s, else None."""
        return mark[1] if mark and time.time() - mark[0] < age_s else None

    def induced_mark(self, dev, confirmed_s):
        """Pending `crash` mark: confirmed_s for an inducing line, CMD_S for the command line alone."""
        i = self.induced[dev]
        return self.recent(i, confirmed_s if i and i[2] else min(CMD_S, confirmed_s))

    def emit(self, dev, sig, level, msg, extra=None, dedup=True, induced=None):
        if induced:  # JSONL only: no GlitchTip issue, no dedup slot a real crash would then miss
            level, msg, dedup, extra = "info", f"induced by `crash {induced}`: {msg}", False, {**(extra or {}), "induced": induced}
        key = (dev, sig)
        t = time.time()
        if dedup:
            with self.lock:
                if t - self.sent.get(key, 0) < DEDUP_S:
                    return
                self.sent[key] = t
        ev = {"time": now().isoformat(), "device": dev, "sig": sig, "level": level, "msg": msg,
              "version": self.version.get(dev, "?"), **(extra or {})}
        with open(os.path.join(DIR, "events.jsonl"), "a") as f:
            f.write(json.dumps(ev) + "\n")
        print(f"{ev['time']} {level} {dev} {sig}: {msg}", flush=True)
        if DSN and not induced:
            glitchtip(ev, list(self.ctx.get(dev, ())))

    def line(self, raw):
        m = LINE.match(raw)
        if m:
            self.cur = m.group(2) if m.group(2) in self.ctx else None
            msg = m.group(3)
        else:
            msg = raw.strip()
        dev = self.cur
        if dev is None or not msg:
            return
        self.ctx[dev].append(raw.rstrip())
        self.last_line[dev] = time.time()
        if self.silent[dev]:
            self.silent[dev] = False
            self.emit(dev, "back", "info", "log lines again", dedup=False)
        v = VERSION.search(msg)
        if v:
            self.version[dev] = v.group(1)
        c = INDUCED.search(msg)
        if c:
            self.induced[dev] = (time.time(), c.group(1) or c.group(2), bool(c.group(1)))
        elif CRASH_DONE.match(msg):
            self.induced[dev] = None
        k = TICK.match(msg)
        if k:
            t, prev = int(k.group(1)), self.tick[dev]
            self.tick[dev], self.tick_wall[dev] = t, time.time()
            sv = self.saved.pop(dev, None)
            if prev is None and sv:
                gap = time.time() - sv[1]
                exp = sv[0] + 1000 * gap
                if 0 <= gap < STATE_MAX_S and exp < WRAP_MS and t + max(60000, 10 * gap) < exp:
                    threading.Thread(target=self.check_boot, args=(dev, sv[0], 0, None, gap), daemon=True).start()
            if prev is not None and t + 5000 < prev:  # a new boot ends the previous one's induced marks
                ind = self.induced_mark(dev, INDUCED_S)
                t_crash = self.induced[dev][0] if ind else 0
                self.induced[dev] = None
                self.deliberate[dev] = (time.time(), ind) if ind else None
                if t + 60000 < prev:
                    threading.Thread(target=self.check_boot, args=(dev, prev, t_crash, ind), daemon=True).start()
        for sig, level, rx in SIGS:
            if rx.search(msg):
                ind = None
                if sig == "abort":
                    ind = self.induced_mark(dev, INDUCED_ABORT_S)
                elif sig == "coredump":
                    ind = self.recent(self.deliberate[dev], INDUCED_DUMP_S)
                    self.deliberate[dev] = None  # one dump per induced panic
                self.emit(dev, sig, level, msg, induced=ind)
                if sig == "coredump":
                    self.dumps[dev] += 1
                    threading.Thread(target=self.pull, args=(dev, ind, self.dumps[dev]), daemon=True).start()

    def console(self, dev, args, cwd=None, timeout=120):
        p = subprocess.run([sys.executable, CONSOLE, "--mqtt", "--name", dev, *args],
                           cwd=cwd, capture_output=True, text=True, timeout=timeout)
        return p.stdout + p.stderr

    def check_boot(self, dev, prev_ms, t_crash=0, induced=None, missed=None):
        time.sleep(BOOT_DELAY_S)
        reason, out = None, ""
        for _ in range(3):
            try:
                out = self.console(dev, ["-c", "bootinfo"])
                r = RESET.search(out)
                if r:
                    reason = r.group(1)
                    break
            except Exception as e:  # noqa: BLE001
                out = repr(e)
            time.sleep(2 * BOOT_DELAY_S)
        v = VERSION.search(out)
        if v:
            self.version[dev] = v.group(1)
        up = (f"reboot after {prev_ms / 1000:.0f} s uptime" if missed is None else
              f"reboot not seen live (its last line {missed / 60:.0f} min before the watcher restarted, at {prev_ms / 1000:.0f} s uptime)")
        u = UPTIME.search(out)
        if induced and not (u and int(u.group(1)) >= time.time() - t_crash - DUMP_SLACK_S):
            induced = None  # bootinfo describes a later boot
        if reason is None:
            self.emit(dev, "reset-unknown", "error", f"{up}, bootinfo failed: {out[-300:]}", dedup=False)
            self.post(dev, f"{up}, bootinfo failed", out)
        elif reason not in BENIGN_RESET:
            lvl = "warning" if reason in ("POWERON", "EXT") else "error"
            ind = induced if reason == "PANIC" else None
            self.emit(dev, f"reset-{reason}", lvl, f"{up}, reset reason: {reason}", dedup=False, induced=ind)
            if not ind:
                self.post(dev, f"{up}, reset reason: {reason}", out)

    def post(self, dev, msg, out="", seg=True):
        """Unexpected reset to the channel, with the bootinfo vdd lines and the newest scope segment line."""
        if not CHANNEL:
            return
        lines = [f"{dev}: {msg} ({self.version.get(dev, '?')})"]
        vdd = VDD.findall(out)[:4]
        if vdd:
            lines += ["device output (untrusted):", *(m.strip() for m in vdd)]
        if seg and dev == SEG_DEV:
            last = seg_last()
            if last:
                lines.append("scope segment: " + last)
        try:
            subprocess.run(shlex.split(CHANNEL), input="\n".join(lines), text=True, capture_output=True, timeout=30)
        except Exception as e:  # noqa: BLE001
            print(f"channel post failed: {e!r}", flush=True)

    def pull(self, dev, induced=None, gen=None):
        time.sleep(60)
        out = os.path.join(DIR, "coredumps", f"{dev}-{now():%Y%m%dT%H%M%SZ}")
        core = os.path.join(out, "coredump.bin")
        ok, tail, k, why = False, "", 0, "pull FAILED"
        for k in range(1, PULL_TRIES + 1):  # another client streaming the same dump garbles both
            if k > 1:
                time.sleep(PULL_RETRY_S * random.uniform(1, 1.25))
            with self.pull_lock[dev]:
                if gen is not None and gen != self.dumps[dev]:  # the device's one slot now holds a newer dump
                    why, k = "pull superseded by a newer dump", k - 1
                    break
                try:
                    os.makedirs(out, exist_ok=True)
                    if os.path.exists(core):  # left by a failed attempt
                        os.remove(core)
                    o = self.console(dev, ["--coredump", "get"], cwd=out, timeout=600)
                    ok = os.path.exists(core) and "WARNING decoded" not in o
                    tail = o[-1500:]
                    with open(os.path.join(out, "pull.log"), "a") as f:
                        f.write(f"--- attempt {k}\n{tail}\n")
                except Exception as e:  # noqa: BLE001
                    ok, tail = False, repr(e)
            if ok:
                break
        if not ok and os.path.exists(core):
            os.replace(core, os.path.join(out, "coredump.bad.bin"))
        self.emit(dev, "coredump-pull", "info" if ok else "error",
                  f"{'coredump saved' if ok else why} ({k} attempt{'' if k == 1 else 's'}): {out}",
                  {"pull_log": tail[-600:]}, dedup=False, induced=induced)

    def check_seg(self):
        """Post once when the segment log has no good segment (dur >= 60 s) for SEG_STALL_S, and when one comes back."""
        if not SEGLOG:
            return
        lines = seg_tail()
        last = lines[-1].strip()[:300] if lines else ""
        good = [m for m in map(SEG_LINE.match, lines) if m and int(m.group(2)) >= 60]
        try:
            age = time.time() - datetime.datetime.strptime(good[-1].group(1), "%Y-%m-%dT%H:%M:%SZ").replace(
                tzinfo=datetime.timezone.utc).timestamp()
        except (IndexError, ValueError):
            age = float("inf")
        stalled = age > SEG_STALL_S and "capture end" not in last
        if stalled != self.seg_stalled:
            self.seg_stalled = stalled
            self.post(SEG_DEV, f"scope capture stalled: no segment >= 60 s in {SEGLOG} for {age:.0f} s (last: {last or 'none'})"
                      if stalled else f"scope capture resumed (last: {last})", seg=False)

    def save_state(self):
        st = {d: [self.tick[d], self.tick_wall[d]] for d in DEVICES if self.tick[d] is not None}
        st.update({d: v for d, v in list(self.saved.items()) if d not in st})  # not seen since the restart yet
        tmp = STATE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(st, f)
        os.replace(tmp, STATE)

    def silence_loop(self):
        while True:
            time.sleep(30)
            try:
                self.save_state()
            except Exception as e:  # noqa: BLE001
                print(f"state save failed: {e!r}", flush=True)
            try:
                self.check_seg()
            except Exception as e:  # noqa: BLE001
                print(f"segment check failed: {e!r}", flush=True)
            for d in DEVICES:
                age = time.time() - self.last_line[d]
                if age > SILENCE_S and not self.silent[d]:
                    self.silent[d] = True
                    try:
                        self.emit(d, "silent", "warning", f"no log line for {age:.0f} s (BLE backup link?)", dedup=False)
                    except Exception as e:  # noqa: BLE001
                        print(f"silence emit failed: {e!r}", flush=True)


def load_state():
    try:
        with open(STATE) as f:
            st = json.load(f)
        return {d: [float(v[0]), float(v[1])] for d, v in st.items() if d in DEVICES}
    except (OSError, ValueError, TypeError, AttributeError, IndexError, KeyError):
        return {}


def seg_tail(n=16384):
    try:
        with open(SEGLOG, "rb") as f:
            f.seek(max(0, os.path.getsize(SEGLOG) - n))
            return f.read().decode("utf-8", "replace").strip().splitlines()
    except OSError:
        return []


def seg_last():
    t = seg_tail(1024)
    return t[-1].strip()[:300] if t else ""


def glitchtip(ev, ctx):
    key, rest = DSN.split("//", 1)[1].split("@", 1)
    host, pid = rest.rsplit("/", 1)
    eid = uuid.uuid4().hex
    body = {"event_id": eid, "timestamp": ev["time"], "level": ev["level"], "platform": "other",
            "logger": "fugu-crash-watch", "server_name": ev["device"], "release": ev["version"],
            "message": {"formatted": f"{ev['device']}: {ev['sig']}: {ev['msg']}"[:500]},
            "fingerprint": ["fugu", ev["device"], ev["sig"]],
            "tags": {"device": ev["device"], "sig": ev["sig"], "fw": ev["version"]},
            "extra": {"context": "\n".join(ctx[-40:]), **{k: v for k, v in ev.items() if k == "pull_log"}}}
    env = "\n".join([json.dumps({"event_id": eid, "sent_at": ev["time"]}), json.dumps({"type": "event"}),
                     json.dumps(body)]) + "\n"
    url = f"https://{host}/api/{pid}/envelope/?sentry_key={key}&sentry_version=7"
    try:
        req = urllib.request.Request(url, env.encode(), {"Content-Type": "application/x-sentry-envelope"})
        urllib.request.urlopen(req, timeout=15).read()
    except Exception as e:  # noqa: BLE001
        print(f"glitchtip send failed: {e!r}", flush=True)


def main():
    w = Watch()
    if len(sys.argv) > 1 and sys.argv[1] == "--test":  # feed lines from stdin, no silence loop
        for raw in sys.stdin:
            w.line(raw)
        time.sleep(float(os.environ.get("FCW_TEST_WAIT", "0")))
        return
    threading.Thread(target=w.silence_loop, daemon=True).start()
    p = subprocess.Popen(["tail", "-F", "-n", "0", LOG], stdout=subprocess.PIPE, text=True, errors="replace")
    for raw in p.stdout:
        try:
            w.line(raw)
        except Exception as e:  # noqa: BLE001
            print(f"line failed: {e!r}: {raw[:200]!r}", flush=True)
    sys.exit(f"tail exited {p.wait()}")


if __name__ == "__main__":
    main()
