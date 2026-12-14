import os
import pty
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
LOGGER = os.path.join(HERE, "havan", "serial_logger.py")


def _start(tmp_path, port, **kw):
    log = tmp_path / "dev.log"
    cmd = [sys.executable, LOGGER, "--port", port, "--log", str(log), "--partial-s", "0.2", "--retry-s", "0.2"]
    for k, v in kw.items():
        cmd += [f"--{k.replace('_', '-')}", str(v)]
    return subprocess.Popen(cmd), log


def _wait_for(log, text, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        if log.exists() and text in log.read_text(errors="replace"):
            return log.read_text(errors="replace")
        time.sleep(0.05)
    raise AssertionError(f"{text!r} not in {log.read_text(errors='replace') if log.exists() else '<no log>'}")


def test_lines_partial_and_crlf(tmp_path):
    master, slave = pty.openpty()
    p, log = _start(tmp_path, os.ttyname(slave))
    try:
        _wait_for(log, "opened")
        os.write(master, b"I (1) boot: hello\r\nGuru Meditation Error: Core 1 pan")
        txt = _wait_for(log, "##partial")
        assert "I (1) boot: hello\n" in txt and "\r" not in txt
        assert "Guru Meditation Error: Core 1 pan ##partial" in txt
    finally:
        p.terminate(); p.wait()
        os.close(master); os.close(slave)


def test_rotation(tmp_path):
    master, slave = pty.openpty()
    p, log = _start(tmp_path, os.ttyname(slave), max_bytes=400, backups=2)
    try:
        _wait_for(log, "opened")
        for i in range(40):
            os.write(master, f"line {i:03d} {'x' * 20}\n".encode())
        _wait_for(log, "line 039")
        assert (tmp_path / "dev.log.1").exists()
        assert not (tmp_path / "dev.log.3").exists()
    finally:
        p.terminate(); p.wait()
        os.close(master); os.close(slave)


def test_waits_for_missing_port_then_opens(tmp_path):
    link = tmp_path / "port"
    p, log = _start(tmp_path, str(link))
    master, slave = pty.openpty()
    try:
        time.sleep(0.5)
        assert p.poll() is None  # still running while the port is absent
        os.symlink(os.ttyname(slave), link)
        _wait_for(log, "opened")
        os.write(master, b"after\n")
        _wait_for(log, "after")
    finally:
        p.terminate(); p.wait()
        os.close(master); os.close(slave)
