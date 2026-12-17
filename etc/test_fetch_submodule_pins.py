"""fetch-submodule-pins.sh: a worktree checks out a submodule pin the main checkout's module store lacks."""
import os
import subprocess
from pathlib import Path

HELPER = Path(__file__).resolve().parent / "fetch-submodule-pins.sh"
ENV = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t",
           GIT_CONFIG_GLOBAL="/dev/null", GIT_CONFIG_NOSYSTEM="1")


def git(cwd, *args, check=True):
    return subprocess.run(["git", "-c", "protocol.file.allow=always", *args], cwd=cwd, env=ENV, check=check,
                          capture_output=True, text=True)


def commit(repo, name):
    (repo / name).write_text(name)
    git(repo, "add", name)
    git(repo, "commit", "-q", "-m", name)
    return git(repo, "rev-parse", "HEAD").stdout.strip()


def rig(tmp_path):
    up = tmp_path / "sub-up"
    git(tmp_path, "init", "-q", "-b", "main", str(up))
    a = commit(up, "a")
    main = tmp_path / "main"
    git(tmp_path, "init", "-q", "-b", "main", str(main))
    git(main, "submodule", "add", "-q", str(up), "lib/sub")
    git(main, "commit", "-q", "-m", "pin a")
    return up, main, a


def test_missing_pin_fetched_into_store(tmp_path):
    up, main, _ = rig(tmp_path)
    b = commit(up, "b")  # upstream moves on; the main checkout's store has only a
    clone = tmp_path / "other"
    git(tmp_path, "clone", "-q", str(main), str(clone))
    git(clone, "-c", "protocol.file.allow=always", "submodule", "update", "-q", "--init")
    git(clone / "lib/sub", "fetch", "-q", "origin")
    git(clone / "lib/sub", "checkout", "-q", b)
    git(clone, "commit", "-q", "-am", "pin b")
    git(main, "fetch", "-q", "--no-recurse-submodules", str(clone), "main:pinb")  # as a worktree commit: no submodule fetch
    store = main / ".git/modules/lib/sub"
    assert git(main, "--git-dir", str(store), "cat-file", "-e", f"{b}^{{commit}}", check=False).returncode != 0
    git(main, "config", "submodule.lib/sub.url", str(store))  # the worktree's update clones from the store
    wt = tmp_path / "wt"
    git(main, "worktree", "add", "-q", "--detach", str(wt), "pinb")
    r = subprocess.run([str(HELPER), "pinb", "lib"], cwd=wt, env=ENV, capture_output=True, text=True)
    assert r.returncode == 0 and r.stderr == ""
    assert git(main, "--git-dir", str(store), "cat-file", "-e", f"{b}^{{commit}}", check=False).returncode == 0
    git(wt, "submodule", "update", "-q", "--init")
    assert git(wt / "lib/sub", "rev-parse", "HEAD").stdout.strip() == b


def test_unfetchable_pin_warns_and_path_filter_skips(tmp_path):
    _, main, _ = rig(tmp_path)
    store = main / ".git/modules/lib/sub"
    bogus = "1" * 40
    git(main, "update-index", "--cacheinfo", f"160000,{bogus},lib/sub")
    git(main, "commit", "-q", "-m", "bogus pin")
    r = subprocess.run([str(HELPER), "HEAD", "other"], cwd=main, env=ENV, capture_output=True, text=True)
    assert r.returncode == 0 and r.stderr == ""  # not in the PATH filter
    r = subprocess.run([str(HELPER), "HEAD"], cwd=main, env=ENV, capture_output=True, text=True)
    assert r.returncode == 0 and f"pin {bogus[:8]} not fetchable" in r.stderr
    assert store.is_dir()


def test_spaced_name_and_no_gitmodules(tmp_path):
    up = tmp_path / "sub-up"
    git(tmp_path, "init", "-q", "-b", "main", str(up))
    commit(up, "a")
    main = tmp_path / "main"
    git(tmp_path, "init", "-q", "-b", "main", str(main))
    commit(main, "base")
    r = subprocess.run([str(HELPER), "HEAD"], cwd=main, env=ENV, capture_output=True, text=True)
    assert r.returncode == 0 and r.stderr == ""  # no .gitmodules at REV
    git(main, "submodule", "add", "-q", str(up), "lib/my sub")
    git(main, "commit", "-q", "-m", "pin")
    b = commit(up, "b")
    git(main / "lib/my sub", "fetch", "-q", "origin")
    git(main / "lib/my sub", "checkout", "-q", b)
    git(main, "commit", "-q", "-am", "pin b")
    # drop b from the store again (checked out elsewhere, as in a worktree commit)
    git(main / "lib/my sub", "checkout", "-q", "--detach", "HEAD~1")
    git(main / "lib/my sub", "update-ref", "-d", "refs/remotes/origin/main")
    git(main / "lib/my sub", "reflog", "expire", "--expire=now", "--all")
    git(main / "lib/my sub", "gc", "-q", "--prune=now")
    store = main / ".git/modules/lib/my sub"
    assert git(main, "--git-dir", str(store), "cat-file", "-e", f"{b}^{{commit}}", check=False).returncode != 0
    r = subprocess.run([str(HELPER), "HEAD", "lib"], cwd=main, env=ENV, capture_output=True, text=True)
    assert r.returncode == 0 and r.stderr == ""
    assert git(main, "--git-dir", str(store), "cat-file", "-e", f"{b}^{{commit}}", check=False).returncode == 0
