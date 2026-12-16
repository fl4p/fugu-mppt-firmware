"""Which mppt-sim scenarios the pre-push hook runs for a change (mppt-sim.sh --affected).

Unit part: mppt-sim.sh --affected on this tree (clang++ -MM). Hook part: pre-push-tests.sh --check in a throwaway
repo holding this tree's sim sources; ssh, rsync and offload are fakes, offload logs each hold.
"""
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
SIM = REPO / "test/host-stub/mppt-sim.sh"
HOOK = Path(os.environ.get("PREPUSH_HOOK_UNDER_TEST") or REPO / "etc/pre-push-tests.sh")
# the hook before dependency-based selection (known-bad: any src/ change ran all scenarios)
OLD_HOOK_REV = "199a103e"
need_clang = pytest.mark.skipif(not shutil.which("clang++"), reason="no clang++")


def affected(*files, env=None):
    p = subprocess.run([str(SIM), "--affected", *files], env=env, capture_output=True, text=True, check=True)
    lines = p.stdout.splitlines()
    return (lines[0] if lines else ""), lines[1:]


def lst(*flags):
    return subprocess.run([str(SIM), *flags, "--list"], capture_output=True, text=True, check=True).stdout.split()


@need_clang
def test_net_change_runs_nothing():
    assert affected("src/net/telnet_service.cpp") == ("", [])
    assert affected("config/fmetal/conf/board.conf", "website/docs/x.md") == ("", [])


@need_clang
def test_charge_change_runs_quick_plus_cv_hold_long():
    label, names = affected("src/charge/charger.h", "src/net/telnet_service.cpp")
    quick, long_ = lst("--quick"), lst("--long")
    assert label.startswith("# quick ") and "cv-hold-*" in label and "wx-hold-*" in label
    assert set(quick) <= set(names)
    assert "cv-hold-day" in names and "cv-hold-stale-sag" in names and "wx-bms-late" in names
    assert "wx-cloud-cv" in names and "wx-hold-shade" in names and "wx-hold-shade-low" in names and "wx-ovl-shade-hold" in names
    assert "wx-steady-20" not in names
    assert set(names) - set(quick) == {
        s for s in long_ if s.startswith(("cv-hold-", "wx-bms-", "wx-cloud-cv", "wx-hold-", "wx-ovl-"))
    }


@need_clang
def test_charge_change_without_wx_hold_misses_partial_hold_shade(tmp_path):
    """Known-bad calibration: dropping wx-hold-* from src/charge/* omits the long partial-hold shade weather runs."""
    bad = tmp_path / "mppt-sim.sh"
    src = SIM.read_text()
    assert "wx-hold-*" in src
    stripped = re.sub(r"\bwx-hold-\*\s*", "", src).replace('ROOT="$(cd "$(dirname "$0")/../.." && pwd)"', f'ROOT="{REPO}"')
    assert "wx-hold-*" not in stripped
    bad.write_text(stripped)
    bad.chmod(0o755)
    out = subprocess.run([str(bad), "--affected", "src/charge/charger.h"], capture_output=True, text=True, check=True).stdout.split()
    assert "wx-hold-shade" not in out and "wx-hold-shade-low" not in out


@need_clang
def test_family_patterns_are_not_globbed_against_cwd(tmp_path):
    (tmp_path / "cv-hold-x.csv").write_text("")
    p = subprocess.run([str(SIM), "--affected", "src/charge/charger.h"], cwd=tmp_path, capture_output=True, text=True, check=True)
    assert p.stdout.splitlines() == [affected("src/charge/charger.h")[0], *affected("src/charge/charger.h")[1]]


@need_clang
def test_converter_change_runs_all():
    # buck.h feeds every scenario (quick only before 2026-12-16)
    label, names = affected("src/converter/buck.h")
    assert label.startswith("# full ") and names == lst()


@need_clang
def test_selftest_change_runs_quick_only():
    label, names = affected("src/selftest/bflow_test.cpp")
    assert label == f"# quick {len(lst('--quick'))}" and names == lst("--quick")


@pytest.mark.parametrize("f", ["test/host-stub/mppt-sim.sh", "test/host-stub/mppt-sim-times.txt",
                               "test/host-stub/esp/sim_stubs.cpp", "config/lab/vconv_mock/conf/vconv.conf",
                               "test/host-stub/noise/fry.fnz"])
def test_sim_itself_and_its_data_run_all(f):
    label, names = affected(f)
    assert label.startswith("# full ") and names == lst()


@need_clang
def test_control_change_runs_all():
    label, names = affected("src/control/tracker.h")
    assert label.startswith("# full ") and names == lst()


def test_unknown_dependencies_run_all():
    label, names = affected("src/net/telnet_service.cpp", env=dict(os.environ, SIM_CXX="false"))
    assert label == f"# full {len(lst())} (unknown dependencies)" and names == lst()


def test_quick_long_partition_default():
    q, l, d = lst("--quick"), lst("--long"), lst()
    assert sorted(q + l) == sorted(d) and l and not set(q) & set(l)
    times = {s: float(t) for t, s in (x.split() for x in (REPO / "test/host-stub/mppt-sim-times.txt").read_text().splitlines())}
    assert all(times[s] >= 15 for s in l) and all(times.get(s, 0) < 15 for s in q)


def sh(cwd, *args, env=None):
    return subprocess.run(args, cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout


GIT_ENV = dict(GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")


@pytest.fixture(scope="module")
def origin(tmp_path_factory):
    """A bare main holding this tree's sim sources and two submodules, as the hook's checkout needs them."""
    t = tmp_path_factory.mktemp("origin")
    env = dict(os.environ, **GIT_ENV)
    sub, origin, seed = t / "sub", t / "origin.git", t / "seed"
    sh(t, "git", "init", "-q", str(sub))
    sh(sub, "git", "commit", "-q", "--allow-empty", "-m", "s", env=env)
    sh(t, "git", "init", "-q", "--bare", "-b", "main", str(origin))
    sh(t, "git", "clone", "-q", str(origin), str(seed), env=env)
    for d in ("src", "test/host-stub/esp", "config/lab/vconv_mock"):
        shutil.copytree(REPO / d, seed / d)
    for f in ["mppt-sim.sh", "mppt-sim.cpp", "mppt-sim-times.txt", *(h.name for h in (REPO / "test/host-stub").glob("*.h"))]:
        shutil.copy2(REPO / "test/host-stub" / f, seed / "test/host-stub" / f)
    for d in ("etc/fugu", "etc/idf-devtools"):
        sh(seed, "git", "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(sub), d, env=env)
    sh(seed, "git", "add", "-A", env=env)
    sh(seed, "git", "commit", "-qm", "base", env=env)
    sh(seed, "git", "push", "-q", "origin", "HEAD:main", env=env)
    return origin


@pytest.fixture
def rig(tmp_path, origin):
    b = tmp_path / "bin"
    b.mkdir()
    log = tmp_path / "log"
    log.mkdir()
    fakes = {"ssh": "exit 0",
             "rsync": f'for a; do case $a in */run.sh) cp "$a" {log}/;; esac; done; exit 0',
             # one file per call: concurrent appends of the long sim command line interleave
             "offload": f'printf "%s\\n" "$*" > "$(mktemp {log}/hold.XXXXXX)"; exit 0'}
    for name, body in fakes.items():
        (b / name).write_text("#!/bin/bash\n" + body + "\n")
        (b / name).chmod(0o755)
    host = tmp_path / "h"
    (tmp_path / "h:.cache").mkdir()
    sh(tmp_path, "git", "init", "-q", "--bare", str(tmp_path / "h:.cache" / "prepush-mirror.git"))
    env = dict(os.environ, HOME=str(tmp_path), PATH=f"{b}:{os.environ['PATH']}", OFFLOAD=str(b / "offload"),
               PREPUSH_HOST=str(host), PREPUSH_SIM_HOST=str(host), **GIT_ENV)
    for k in ("SKIP_PREPUSH_TESTS", "PREPUSH_FULL_SIM", "SIM_CXX"):
        env.pop(k, None)
    me = tmp_path / "me"
    sh(tmp_path, "git", "clone", "-q", str(origin), str(me), env=env)

    class R:
        repo = me

        def change(self, f):
            p = me / f
            p.write_text((p.read_text() if p.exists() else "") + "\n// x\n")
            sh(me, "git", "add", "-A", env=env)
            sh(me, "git", "commit", "-qm", f, env=env)

        def check(self, hook=HOOK, **extra):
            p = subprocess.run(["bash", str(hook), "--check"], cwd=me, env=dict(env, **extra), capture_output=True, text=True)
            assert p.returncode == 0, p.stderr
            return p.stderr

        def sim_holds(self):
            return [h for f in log.glob("hold.*") for h in f.read_text().splitlines() if "-sim " in h]

        def run_sh(self):
            f = log / "run.sh"
            return f.read_text() if f.exists() else ""

    return R()


def scenarios(hold):
    return hold.split("mppt-sim.sh -j $OFFLOAD_SLOTS", 1)[1].split(">")[0].split()


@need_clang
def test_hook_net_change_starts_no_sim(rig):
    rig.change("src/net/telnet_service.cpp")
    out = rig.check()
    assert rig.sim_holds() == [], out
    assert "mppt-sim" not in out


@need_clang
def test_old_hook_net_change_started_full_sim(rig, tmp_path):
    old = tmp_path / "old-pre-push-tests.sh"
    p = subprocess.run(["git", "-C", str(REPO), "show", f"{OLD_HOOK_REV}:etc/pre-push-tests.sh"], capture_output=True, text=True)
    if p.returncode:
        pytest.skip(f"{OLD_HOOK_REV} not in this clone")
    old.write_text(p.stdout)
    rig.change("src/net/telnet_service.cpp")
    rig.check(hook=old)
    holds = rig.sim_holds()
    assert len(holds) == 1 and scenarios(holds[0]) == []  # the whole default list


@need_clang
def test_hook_charge_change_runs_cv_hold_long(rig):
    rig.change("src/charge/charger.h")
    out = rig.check()
    holds = rig.sim_holds()
    assert len(holds) == 1, out
    names = scenarios(holds[0])
    assert "cv-hold-day" in names and "wx-hold-shade" in names and "sanity" in names and "wx-steady-20" not in names, out
    assert "PASS mppt-sim on" in out and "quick " in out and "cv-hold-*" in out and "wx-hold-*" in out
    shift = [l for l in rig.run_sh().splitlines() if "--shift" in l][0]
    assert "wx-bms-late" in shift and "wx-hold-shade" in shift and "wx-steady-20" not in shift and "cv-hold" not in shift


@need_clang
def test_hook_sim_script_change_runs_full(rig):
    rig.change("test/host-stub/mppt-sim.sh")
    out = rig.check()
    holds = rig.sim_holds()
    assert len(holds) == 1 and scenarios(holds[0]) == [], out
    assert "PASS mppt-sim on" in out and ": full " in out


def test_hook_unknown_dependencies_run_full(rig):
    rig.change("src/net/telnet_service.cpp")
    out = rig.check(SIM_CXX="false")
    holds = rig.sim_holds()
    assert len(holds) == 1 and scenarios(holds[0]) == [], out
    assert "full" in out and "unknown dependencies" in out


def test_hook_selection_failure_runs_full(rig):
    s = rig.repo / "test/host-stub/mppt-sim.sh"
    s.write_text(s.read_text().replace("set -e\n", 'set -e\n[ "$1" = --affected ] && exit 3\n', 1))
    sh(rig.repo, "git", "commit", "-qam", "failing --affected", env=dict(os.environ, **GIT_ENV))
    out = rig.check()
    holds = rig.sim_holds()
    assert len(holds) == 1 and scenarios(holds[0]) == [], out
    assert "full (selection failed)" in out


@need_clang
def test_hook_full_sim_opt_in(rig):
    rig.change("src/net/telnet_service.cpp")
    out = rig.check(PREPUSH_FULL_SIM="1")
    holds = rig.sim_holds()
    assert len(holds) == 1 and scenarios(holds[0]) == [], out
    assert "PREPUSH_FULL_SIM" in out
