"""pre-push-tests.sh --check: when a pass is reused and when the tests run again.

Runs the hook in a throwaway repo; ssh, rsync and offload are fakes that succeed, offload logs each run.
"""
import os
import subprocess
from pathlib import Path

import pytest

HOOK = os.environ.get("PREPUSH_HOOK_UNDER_TEST") or Path(__file__).resolve().parent / "pre-push-tests.sh"


def sh(cwd, *args, env=None):
    return subprocess.run(args, cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout


@pytest.fixture
def rig(tmp_path):
    b = tmp_path / "bin"
    b.mkdir()
    for name, body in {"ssh": "exit 0", "rsync": "exit 0",
                       "offload": f'case " $* " in *" hold --tag prepush-"*-sim" "*) ;; *" hold "*) echo run >> {tmp_path}/runs;; esac; exit 0'}.items():
        (b / name).write_text("#!/bin/bash\n" + body + "\n")
        (b / name).chmod(0o755)
    host = tmp_path / "h"
    (tmp_path / "h:.cache").mkdir()
    sh(tmp_path, "git", "init", "-q", "--bare", str(tmp_path / "h:.cache" / "prepush-mirror.git"))
    origin = tmp_path / "origin.git"
    sh(tmp_path, "git", "init", "-q", "--bare", "-b", "main", str(origin))
    env = dict(os.environ, HOME=str(tmp_path), PATH=f"{b}:{os.environ['PATH']}", OFFLOAD=str(b / "offload"),
               PREPUSH_HOST=str(host), PREPUSH_SIM_HOST=str(host), GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t",
               GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")
    env.pop("SKIP_PREPUSH_TESTS", None)
    me, other = tmp_path / "me", tmp_path / "other"
    sh(tmp_path, "git", "clone", "-q", str(origin), str(me), env=env)
    for f, t in {"test/host-stub/a.cpp": "1\n2\n3\n4\n5\n6\n", "test/host-stub/b.cpp": "b\n", "test/host-stub/\u00e4.cpp": "1\n2\n3\n4\n5\n6\n", "etc/x.py": "x\n"}.items():
        (me / f).parent.mkdir(parents=True, exist_ok=True)
        (me / f).write_text(t)
    sh(me, "git", "add", "-A", env=env)
    sh(me, "git", "commit", "-qm", "base", env=env)
    sh(me, "git", "push", "-q", "origin", "HEAD:main", env=env)
    sh(tmp_path, "git", "clone", "-q", str(origin), str(other), env=env)

    class R:
        def commit(self, repo, f, text, push=False):
            (repo / f).write_text(text)
            sh(repo, "git", "commit", "-qam", f, env=env)
            if push:
                sh(repo, "git", "push", "-q", "origin", "HEAD:main", env=env)

        def other_pushes(self, f, text):
            sh(other, "git", "pull", "-q", "--rebase", "origin", "main", env=env)
            self.commit(other, f, text, push=True)
            sh(self.repo, "git", "fetch", "-q", "origin", env=env)
            sh(self.repo, "git", "rebase", "-q", "origin/main", env=env)

        def other_rewrites_main(self, f, text):  # force-push: old main is no longer an ancestor
            sh(other, "git", "fetch", "-q", "origin", env=env)
            sh(other, "git", "reset", "-q", "--hard", "origin/main", env=env)
            (other / f).write_text(text)
            sh(other, "git", "commit", "-q", "--amend", "-am", "rewritten", env=env)
            sh(other, "git", "push", "-q", "-f", "origin", "HEAD:main", env=env)
            sh(self.repo, "git", "fetch", "-q", "origin", env=env)
            sh(self.repo, "git", "rebase", "-q", "--onto", "origin/main", "HEAD~1", env=env)

        def check(self):
            p = subprocess.run(["bash", str(HOOK), "--check"], cwd=me, env=env, capture_output=True, text=True)
            assert p.returncode == 0, p.stderr
            return p.stderr

        def runs(self):
            f = tmp_path / "runs"
            return len(f.read_text().split()) if f.exists() else 0

    R.repo = me
    return R()


def test_rebase_over_unrelated_main_commit_keeps_pass(rig):
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    assert rig.runs() == 1
    rig.other_pushes("etc/x.py", "x2\n")  # a tested path, not one of mine
    out = rig.check()
    assert rig.runs() == 1, out
    assert "not rerun" in out


def test_main_commit_touching_my_file_reruns(rig):
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    rig.other_pushes("test/host-stub/a.cpp", "1\n2\n3\n4\n5\n6y\n")  # same file, rebases cleanly
    out = rig.check()
    assert rig.runs() == 2, out


def test_changed_change_reruns(rig):
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1z\n2\n3\n4\n5\n6\n")
    rig.check()
    assert rig.runs() == 2


def test_whitespace_only_amend_reruns(rig):
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x \n2\n3\n4\n5\n6\n")
    rig.check()
    assert rig.runs() == 2


def test_overlap_on_non_ascii_file_reruns(rig):
    f = "test/host-stub/\u00e4.cpp"
    rig.commit(rig.repo, f, "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    rig.other_pushes(f, "1\n2\n3\n4\n5\n6y\n")
    rig.check()
    assert rig.runs() == 2


def test_rewritten_main_reruns(rig):
    rig.commit(rig.repo, "test/host-stub/a.cpp", "1x\n2\n3\n4\n5\n6\n")
    rig.check()
    rig.other_rewrites_main("etc/x.py", "x9\n")
    rig.check()
    assert rig.runs() == 2
