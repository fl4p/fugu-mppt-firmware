#!/usr/bin/env python3
"""Log an ESP32-S3 USB-Serial/JTAG console to a rotating file, without resetting the chip.

The S3 resets when the host holds RTS asserted with DTR deasserted. The kernel's cdc_acm driver
sets both lines in one control request on open (both on) and close (both off), so neither passes
through that state; setting them one by one (pyserial's dtr/rts, miniterm) can. This logger opens
the tty with os.open + termios only and never touches the modem lines.

Each line gets a host timestamp. A partial line is flushed after --partial-s, so a crash that
stops mid-line still lands. The port is reopened when it vanishes (unplug, re-enumeration).
"""
import argparse
import errno
import os
import select
import sys
import termios
import time


class RotatingFile:
    def __init__(self, path: str, max_bytes: int, backups: int):
        self.path, self.max_bytes, self.backups = path, max_bytes, backups
        self.f = open(path, "ab", buffering=0)

    def write(self, data: bytes):
        if self.f.tell() + len(data) > self.max_bytes:
            self.f.close()
            for i in range(self.backups - 1, 0, -1):
                if os.path.exists(f"{self.path}.{i}"):
                    os.replace(f"{self.path}.{i}", f"{self.path}.{i + 1}")
            if self.backups:
                os.replace(self.path, f"{self.path}.1")
            self.f = open(self.path, "ab", buffering=0)
        self.f.write(data)


def stamp() -> bytes:
    t = time.time()
    return (time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(t)) + f".{int(t * 1000) % 1000:03d} ").encode()


def open_tty(port: str) -> int:
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0  # iflag: raw
    a[1] = 0  # oflag
    a[2] = (a[2] | termios.CREAD | termios.CLOCAL) & ~termios.CRTSCTS  # cflag; HUPCL left as is
    a[3] = 0  # lflag: no echo, no canonical mode, no signals
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def run(args, out: RotatingFile):
    buf = b""
    last_rx = time.monotonic()
    while True:
        try:
            fd = open_tty(args.port)
        except OSError as e:
            if e.errno not in (errno.ENOENT, errno.ENODEV, errno.ENXIO, errno.EIO, errno.EBUSY, errno.EACCES):
                raise
            time.sleep(args.retry_s)
            continue
        out.write(stamp() + f"## serial_logger: opened {args.port}\n".encode())
        try:
            while True:
                r, _, _ = select.select([fd], [], [], args.partial_s)
                now = time.monotonic()
                if r:
                    chunk = os.read(fd, 4096)
                    if not chunk:  # EOF: device gone
                        raise OSError(errno.ENODEV, "eof")
                    buf += chunk
                    last_rx = now
                    *lines, buf = buf.split(b"\n")
                    for ln in lines:
                        out.write(stamp() + ln.rstrip(b"\r") + b"\n")
                if buf and (now - last_rx >= args.partial_s or len(buf) > 4096):
                    out.write(stamp() + buf + b" ##partial\n")
                    buf = b""
        except OSError as e:
            if buf:
                out.write(stamp() + buf + b" ##partial\n")
                buf = b""
            out.write(stamp() + f"## serial_logger: lost {args.port}: {e}\n".encode())
        finally:
            try:
                os.close(fd)
            except OSError:
                pass
        time.sleep(args.retry_s)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", required=True, help="tty, preferably /dev/serial/by-id/...")
    ap.add_argument("--log", required=True)
    ap.add_argument("--max-bytes", type=int, default=5_000_000)
    ap.add_argument("--backups", type=int, default=5)
    ap.add_argument("--partial-s", type=float, default=0.5)
    ap.add_argument("--retry-s", type=float, default=2.0)
    args = ap.parse_args()
    out = RotatingFile(args.log, args.max_bytes, args.backups)
    try:
        run(args, out)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
