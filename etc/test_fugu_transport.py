#!/usr/bin/env python3
"""SocketTransport after the peer hangs up: read() sees EOF and closes, then write()/read() must raise
ConnectionError (fugu_console reports it as a connection error), not AttributeError on the dropped socket.

    .venv/bin/python3 etc/test_fugu_transport.py              # the vendored etc/fugu
    FUGU_PY=/path/to/fugu-py .venv/bin/python3 etc/test_fugu_transport.py
"""
import importlib.util
import os
import socket
import sys
import threading
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.environ.get("FUGU_PY", os.path.join(HERE, "fugu"))
_spec = importlib.util.spec_from_file_location("fugu_under_test", os.path.join(SRC, "__init__.py"),
                                               submodule_search_locations=[SRC])
assert _spec and _spec.loader
sys.modules["fugu_under_test"] = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sys.modules["fugu_under_test"])
transport = importlib.import_module("fugu_under_test.transport")


def hangup_server():
    """Listening socket that accepts one client and closes it at once (a busy single-client telnet)."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)

    def run():
        c, _ = srv.accept()
        c.close()
        srv.close()

    threading.Thread(target=run, daemon=True).start()
    return srv.getsockname()[1]


class T(unittest.TestCase):
    def eof_transport(self):
        t = transport.SocketTransport("127.0.0.1", port=hangup_server(), timeout=2)
        t.open()
        for _ in range(50):
            if t.read() == b"" and t.sock is None:
                return t
        self.fail("no EOF seen")

    def test_write_after_peer_hangup(self):
        t = self.eof_transport()
        with self.assertRaises(ConnectionError) as cm:
            t.write(b"hn\r\n")
        self.assertIn("127.0.0.1", str(cm.exception))
        self.assertIn("one client at a time", str(cm.exception))

    def test_read_after_close(self):
        t = self.eof_transport()
        with self.assertRaises(ConnectionError):
            t.read()

    def test_write_before_open(self):
        with self.assertRaises(ConnectionError) as cm:
            transport.SocketTransport("127.0.0.1", port=1).write(b"x")
        self.assertNotIn("one client", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
