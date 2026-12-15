#!/usr/bin/env python3
"""pmini trial watcher: one reading per call of the trial and the control device, auto-revert on a stop rule.

Run by a systemd timer every 30 min. Each call reads `heap`, `svc list`, `tasks`, `bootinfo` and
`get-config tele.conf pmini` from both devices over MQTT and appends one JSON line per device. Stop rules
for the trial device (any one reverts it to pmini=0 and restarts tele): INTERNAL min-ever < --min-int,
DMA min-ever < --min-dma, a new `heap: alloc failed` line in the console log, or --max-misses unreadable
calls in a row. After --until it posts a verdict once and writes the done file; later calls do nothing.
--dry-run decides but sends nothing. Exit 0 ok, 1 reverted or failed verdict, 2 bad reading.
"""
import argparse, datetime as dt, json, os, re, subprocess, sys

HOME = os.path.expanduser("~")
CHANNEL = ["python3", f"{HOME}/dev/vibe/skills/channel/scripts/channel.py", "send", "fugu", "pmini-trial", "--stdin"]


def now():
    return dt.datetime.now(dt.timezone.utc)


def con(args, dev, *cmds, timeout=150):
    cmd = [args.python, args.console, "--mqtt", "--name", dev, "--no-lock-guard"]
    for c in cmds:
        cmd += ["-c", c]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.stdout + r.stderr
    except subprocess.TimeoutExpired as e:
        out = e.stdout or ""
        return out.decode(errors="replace") if isinstance(out, bytes) else out


def parse(out):
    """Reading dict; missing keys mean the value was not in the reply."""
    r = {}
    m = re.search(r"^Hostname: (\S+)", out, re.M) or re.search(r"device hostname: (\S+)", out)
    if m: r["host"] = m.group(1)
    for cap in ("INTERNAL", "DMA"):
        m = re.search(rf"^\s*{cap}\s+(\d+)\s+(\d+)\s+(\d+)", out, re.M)
        if m: r[cap.lower()] = [int(m.group(1)), int(m.group(2)), int(m.group(3))]
    m = re.search(r"^teleflush\s+\S+\s+\d+\s+\d+\s+(\d+)", out, re.M)
    if m: r["teleflush_stk"] = int(m.group(1))
    m = re.search(r"^tele\s+(\S+).*$", out, re.M)
    if m: r["tele"] = m.group(0).strip()
    m = re.search(r"tele\.conf:pmini' = '(\d)'", out)
    if m: r["pmini"] = int(m.group(1))
    m = re.search(r"uptime: (\d+) s, app \S+ \S+ (\S+)", out)
    if m: r["uptime"], r["version"] = int(m.group(1)), m.group(2)
    m = re.search(r"^V=.*?\s([\d.]+)W\s", out, re.M)
    if m: r["W"] = float(m.group(1))
    return r


def complete(r, dev):
    return r.get("host") == dev and all(k in r for k in ("internal", "dma", "pmini", "uptime"))


def alloc_fails(log_path, dev, since, ota_window=900):
    """`heap: alloc failed` lines of dev logged after since (UTC), from the havan console log and its last rotation.
    Each hit is (line, time of an `ota:` line of dev up to ota_window s before it, or None)."""
    hits, ota_t = [], None
    try:
        for path in (log_path + ".1", log_path):
            if not os.path.exists(path) and path != log_path:
                continue
            with open(path, errors="replace") as f:
                for line in f:
                    if f" {dev}: " not in line:
                        continue
                    m = re.match(r"(\d{4}-\d\d-\d\d[ T]\d\d:\d\d:\d\d)", line)
                    t = dt.datetime.fromisoformat(m.group(1).replace(" ", "T")).replace(tzinfo=dt.timezone.utc) if m else None
                    if " ota: " in line and t:
                        ota_t = t
                    elif "alloc failed" in line and (t is None or t >= since):
                        near = ota_t if ota_t and t and (t - ota_t).total_seconds() <= ota_window else None
                        hits.append((line.strip()[:200], near))
    except OSError as e:
        return None, str(e)
    return hits, None


def post(args, msg):
    print(msg, flush=True)
    if not args.dry_run:
        subprocess.run(CHANNEL, input=msg, text=True, capture_output=True, timeout=30)


def revert(args, why):
    if args.dry_run:
        post(args, f"[dry-run] would revert {args.trial} to pmini=0: {why}")
        return True
    out = con(args, args.trial, "set-config tele.conf pmini 0", "svc restart tele", "get-config tele.conf pmini", "svc list")
    ok = "tele.conf:pmini' = '0'" in out and re.search(r"^tele\s+Running", out, re.M) is not None
    post(args, f"pmini trial: {'REVERTED' if ok else 'REVERT NOT CONFIRMED, check by hand:'} {args.trial} "
               f"tele.conf pmini=0 + svc restart tele. Reason: {why}")
    return ok


def verdict(args, rows):
    lows = {}
    for d in (args.trial, args.control):
        rs = [x for x in rows if x.get("dev") == d and "internal" in x and x.get("t", "") >= args.start]
        if rs:
            lows[d] = (min(x["internal"][1] for x in rs), min(x["dma"][1] for x in rs), len(rs))
    if args.trial not in lows or args.control not in lows:
        return False, f"pmini trial verdict: UNVERIFIED, readings missing ({lows})"
    ti, td, tn = lows[args.trial]; ci, cd, cn = lows[args.control]
    ok = ti >= args.min_int and td >= args.min_dma and cd - td <= args.max_gap
    return ok, (f"pmini trial verdict: {'PASS' if ok else 'FAIL'}. {args.trial} (pmini=1) lowest min-ever "
                f"INTERNAL {ti} / DMA {td} B over {tn} readings; {args.control} (pmini=0) {ci} / {cd} B over {cn}. "
                f"Limits: >= {args.min_int} / {args.min_dma}, DMA at most {args.max_gap} B below the control. "
                f"Log: {args.out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trial", default="fry")
    ap.add_argument("--control", default="flat")
    ap.add_argument("--start", required=True, help="UTC ISO time pmini was enabled")
    ap.add_argument("--until", required=True, help="UTC ISO end of the trial")
    ap.add_argument("--min-int", type=int, default=10240)
    ap.add_argument("--min-dma", type=int, default=4096)
    ap.add_argument("--max-gap", type=int, default=3072, help="DMA: INTERNAL includes RTC RAM, pmini's scratch")
    ap.add_argument("--max-misses", type=int, default=3)
    ap.add_argument("--out", default=f"{HOME}/pv/pmini-trial.jsonl")
    ap.add_argument("--done", default=f"{HOME}/.cache/pmini-trial.done")
    ap.add_argument("--log", default=f"{HOME}/pv/fugu_console.log")
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--console", default=f"{HOME}/pv/fugu-src/etc/fugu_console.py")
    ap.add_argument("--fake", help="read this file as both devices' reply (test)")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    if os.path.exists(args.done):
        return 0
    rows = []
    if os.path.exists(args.out):
        with open(args.out) as f:
            rows = [json.loads(l) for l in f if l.strip()]
    t = now()
    start = dt.datetime.fromisoformat(args.start).astimezone(dt.timezone.utc)
    rc = 0
    cmds = ("hostname", "heap", "svc list", "tasks", "bootinfo", "get-config tele.conf pmini")
    for dev in (args.trial, args.control):
        out = open(args.fake).read().replace(": X\n", f": {dev}\n") if args.fake \
            else con(args, dev, *cmds)
        r = parse(out)
        r.update(dev=dev, t=t.isoformat(timespec="seconds"), ok=complete(r, dev))
        fails = []
        if dev == args.trial:
            fails, err = alloc_fails(args.log, dev, start)
            if fails is None:   # unreadable log: not evidence of no failures
                r.update(ok=False, log_err=err)
                fails = []
            r["alloc_fails"] = len(fails)
        prev = [x for x in rows if x.get("dev") == dev]
        if r["ok"] and prev and prev[-1].get("uptime") and r["uptime"] < prev[-1]["uptime"]:
            v0, v1 = prev[-1].get("version"), r.get("version")
            post(args, f"pmini trial: {dev} rebooted (uptime {prev[-1]['uptime']} -> {r['uptime']} s), min-ever restarted"
                       + (f"; new image {v0} -> {v1}: OTA during the trial, readings from here are on another build" if v0 != v1 else ""))
        rows.append(r)
        with open(args.out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print(json.dumps(r), flush=True)
        if dev != args.trial:
            if not r["ok"]: rc = max(rc, 2)
            continue
        if not r["ok"]:
            misses = 0
            for x in reversed([x for x in rows if x.get("dev") == dev]):
                if x.get("ok"): break
                misses += 1
            rc = max(rc, 2)
            if misses >= args.max_misses:
                rc = 1
                revert(args, f"{misses} unreadable readings in a row")
                break
            continue
        if r["pmini"] != 1:
            post(args, f"pmini trial: {dev} reads pmini={r['pmini']}, trial not active; stopping the watcher")
            if not args.dry_run:
                open(args.done, "w").write(f"{t.isoformat()} pmini={r['pmini']} on {dev}\n")
            return 1
        why = []
        if r["internal"][1] < args.min_int: why.append(f"INTERNAL min-ever {r['internal'][1]} < {args.min_int}")
        if r["dma"][1] < args.min_dma: why.append(f"DMA min-ever {r['dma'][1]} < {args.min_dma}")
        if r.get("alloc_fails"):
            line, ota = fails[-1]
            why.append(f"{r['alloc_fails']} alloc-failed lines: {line}" + (
                f" (OTA activity on {dev} at {ota:%H:%M:%S} UTC just before: confounded, not a pmini result)" if ota else ""))
        if why:
            rc = 1
            revert(args, "; ".join(why))
            if not args.dry_run:
                open(args.done, "w").write(f"{t.isoformat()} reverted: {'; '.join(why)}\n")
            return rc
    if t >= dt.datetime.fromisoformat(args.until).astimezone(dt.timezone.utc):
        ok, msg = verdict(args, rows)
        post(args, msg)
        if not args.dry_run:
            open(args.done, "w").write(f"{t.isoformat()} {msg}\n")
        rc = max(rc, 0 if ok else 1)
    return rc


if __name__ == "__main__":
    sys.exit(main())
