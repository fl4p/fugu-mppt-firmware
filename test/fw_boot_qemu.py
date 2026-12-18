"""Boot the full firmware (src/main.cpp) in QEMU (esp32s3) with a board config and check setup().

  . ./idf-export.sh
  python3 test/fw_boot_qemu.py                       # dry_mock must set up ok, the bad variants must fail
  python3 test/fw_boot_qemu.py --config DIR --expect ok|fail[:TEXT] [--no-build] [--run 30]
  python3 test/fw_boot_qemu.py -B build/qemu-heaplow --defaults sdkconfig.d/heaplow   # extra overlays

One build (sdkconfig.d/qemu layered, build dir build/qemu-fw); each config gets its own littlefs image,
so changing configs needs no rebuild. After `setup() done.` the device runs --run seconds, then the
script sends `bootinfo` and checks its `setup:` line. A panic, abort, reset or a missing reply fails.
The default suite also boots dry_mock without lv_i_ch, which must fail with `no current channel`.
Exit 0 when every case passes, 1 otherwise.
"""
import argparse
import os
import re
import select
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CRASH = ('abort() was called', 'Guru Meditation', 'Rebooting...', 'assert failed', 'Backtrace:', 'rst:0x',
         'boot watchdog', 'Stack canary', 'stack overflow')
SETUP_DONE = 'setup() done.'
SETUP_DONE_RE = re.compile(r'\((\d+)\) main: setup\(\) done\.')
SETUP_RE = re.compile(r'setup: (ok|FAILED: .*)$')
UPTIME_RE = re.compile(r'^uptime: (\d+) s, app ')


def build(bdir, extra=()):
    env = dict(os.environ, IDF_TARGET='esp32s3')
    defaults = ';'.join(['sdkconfig.defaults', 'sdkconfig.d/qemu', *extra])
    subprocess.check_call(['idf.py', '-B', bdir, f'-DSDKCONFIG={bdir}/sdkconfig',
                           f'-DSDKCONFIG_DEFAULTS={defaults}', 'build'], cwd=ROOT, env=env)


def sdkconfig_val(bdir, key):
    with open(os.path.join(bdir, 'sdkconfig')) as f:
        m = re.search(rf'^{key}=(\S+)$', f.read(), re.M)
    return m and m.group(1)


def littlefs_image(bdir, conf_dir, out):
    """Same littlefs-python call as joltwallet__littlefs's littlefs_create_partition_image."""
    py = os.path.join(bdir, 'littlefs_py_venv', 'bin', 'python')
    size = os.path.getsize(os.path.join(bdir, 'littlefs.bin'))
    subprocess.check_call([py, '-m', 'littlefs', 'create', conf_dir, out, f'--fs-size={size}',
                           f'--name-max={sdkconfig_val(bdir, "CONFIG_LITTLEFS_OBJ_NAME_LEN")}', '--block-size=4096'],
                          stdout=subprocess.DEVNULL)


def images(bdir, conf_dir, tag):
    lfs = os.path.join(bdir, f'littlefs-{tag}.bin')
    littlefs_image(bdir, conf_dir, lfs)
    with open(os.path.join(bdir, 'flash_args')) as f:
        args = f.read().split()
    args = [lfs if a == 'littlefs.bin' else a for a in args]
    flash = os.path.join(bdir, f'qemu_flash-{tag}.bin')
    subprocess.check_call([sys.executable, '-m', 'esptool', '--chip=esp32s3', 'merge-bin', f'--output={flash}',
                           '--pad-to-size=4MB'] + args, cwd=bdir, stdout=subprocess.DEVNULL)
    sys.path.insert(0, os.path.join(os.environ['IDF_PATH'], 'tools'))
    from idf_py_actions.qemu_ext import QEMU_TARGETS
    efuse = bytearray(QEMU_TARGETS['esp32s3'].default_efuse)  # blank factory MAC: sys/qemu.h keys on it
    # BLK_VERSION_MAJOR=1 (BLOCK2 bit 128; QEMU's file has BLOCK0+1 = 12 words before BLOCK2): ADC init codes
    # come from efuse, as on calibrated silicon. With 0, esp_adc's constructor self-calibrates and spins
    # forever on QEMU's unmodelled SAR ADC.
    efuse[48 + 16] |= 1
    efuse_path = os.path.join(bdir, f'qemu_efuse-{tag}.bin')
    with open(efuse_path, 'wb') as f:
        f.write(efuse)
    return flash, efuse_path


def boot(flash, efuse, run_s, timeout, log):
    """Returns (setup line or None, failure or None). Done once bootinfo reports an uptime run_s past
    `setup() done.` in device time, which lags the wall clock on a loaded host."""
    qemu = shutil.which('qemu-system-xtensa') or sys.exit('qemu-system-xtensa not on PATH (idf_tools.py install qemu-xtensa)')
    args = [qemu, '-M', 'esp32s3', '-m', '32M', '-nographic', '-no-reboot',
            '-drive', f'file={flash},if=mtd,format=raw',
            '-drive', f'file={efuse},if=none,format=raw,id=efuse',
            '-global', 'driver=nvram.esp32s3.efuse,property=drive,value=efuse',
            '-global', 'driver=timer.esp32s3.timg,property=wdt_disable,value=true']
    t0 = time.time()
    p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    setup, fail, buf = None, None, b''
    t_done = t_sent = t_fail = uptime = None
    t_ask = None  # when to send the next bootinfo
    need = run_s  # uptime [s] to reach
    try:
        with open(log, 'w') as f:
            while t_fail is None or time.time() - t_fail < 3:  # keep the backtrace after a crash line
                now = time.time()
                if t_fail is None and t_done is None and now - t0 > timeout:
                    fail = f'no "{SETUP_DONE}" after {timeout:.0f} s'
                    break
                if t_fail is None and now - t0 > timeout + 3 * run_s:
                    fail = f'uptime {uptime} s < {need:.0f} s after {now - t0:.0f} s'
                    break
                if t_fail is None and t_ask is not None and now >= t_ask:
                    p.stdin.write(b'bootinfo\n')
                    p.stdin.flush()
                    t_sent, t_ask, setup, uptime = now, None, None, None
                if t_fail is None and t_sent is not None and t_ask is None:
                    if setup is not None and uptime is not None:
                        if uptime >= need:
                            if now - t_sent > 3:  # trailing output, a late crash
                                break
                        else:
                            t_ask = now + need - uptime
                    elif now - t_sent > 20:
                        fail = 'no reply to bootinfo'
                        break
                if not select.select([p.stdout], [], [], 0.5)[0]:
                    if p.poll() is not None:
                        fail = fail or f'qemu exited ({p.returncode})'
                        break
                    continue
                chunk = os.read(p.stdout.fileno(), 4096)
                if not chunk:
                    fail = fail or 'qemu output closed'
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    s = line.decode('utf-8', 'replace').rstrip('\r')
                    f.write(s + '\n')
                    print(s, flush=True)
                    if t_done is None and SETUP_DONE in s:
                        t_done = time.time()
                        t_ask = t_done + run_s
                        m = SETUP_DONE_RE.search(s)
                        need = run_s + (int(m.group(1)) / 1000 if m else 0)
                    m = SETUP_RE.search(s)
                    if t_sent is not None and m:
                        setup = m.group(1)
                    m = UPTIME_RE.match(s)
                    if t_sent is not None and m:
                        uptime = int(m.group(1))
                    if fail is None and any(c in s for c in CRASH) and not s.lstrip().startswith('rst:0x1 '):
                        fail, t_fail = s.strip(), time.time()
    finally:
        p.kill()
        p.wait()
    return setup, fail


def bad_variant(src, tmp):
    """dry_mock without a current channel: setup must fail with `no current channel`."""
    dst = os.path.join(tmp, 'no_current_ch')
    shutil.copytree(src, dst)
    p = os.path.join(dst, 'conf', 'sensor.conf')
    with open(p) as f:
        s = f.read()
    with open(p, 'w') as f:
        f.write(re.sub(r'^(hv|lv)_i_ch=.*$', '', s, flags=re.M))
    return dst


def partial_variant(src, tmp):
    """dry_mock with vdd_ch but no esp32adc1 keys: sensor setup fails after vin, which must not crash."""
    dst = os.path.join(tmp, 'vdd_no_adc_keys')
    shutil.copytree(src, dst)
    with open(os.path.join(dst, 'conf', 'sensor.conf'), 'a') as f:
        f.write('\nvdd_ch=9\n')
    return dst


def check(expect, setup, fail):
    if fail:
        return f'FAIL ({fail})'
    if setup is None:
        return 'FAIL (no setup line)'
    want, _, text = expect.partition(':')
    if want == 'ok' and setup != 'ok' or want == 'fail' and not setup.startswith('FAILED') or text not in setup:
        return f'FAIL (setup: {setup}, expected {expect})'
    return 'PASS'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-B', '--build-dir', default='build/qemu-fw')
    ap.add_argument('--no-build', action='store_true')
    ap.add_argument('--defaults', action='append', default=[],
                    help='extra sdkconfig overlay after sdkconfig.d/qemu (repeatable; use its own -B, an existing sdkconfig wins)')
    ap.add_argument('--config', help='littlefs source dir (default: the dry_mock suite)')
    ap.add_argument('--expect', default='ok', help='ok | fail[:TEXT] (with --config)')
    ap.add_argument('--run', type=float, default=30, help='seconds to run after setup() before bootinfo')
    ap.add_argument('--timeout', type=float, default=120, help='seconds to reach setup() done.')
    a = ap.parse_args()
    bdir = os.path.abspath(os.path.join(ROOT, a.build_dir) if not os.path.isabs(a.build_dir) else a.build_dir)
    if 'IDF_PATH' not in os.environ:
        sys.exit('IDF_PATH not set: source ./idf-export.sh first')
    if not a.no_build:
        build(bdir, a.defaults)
    with tempfile.TemporaryDirectory() as tmp:
        dry = os.path.join(ROOT, 'config', 'lab', 'dry_mock')
        cases = [(os.path.abspath(a.config), a.expect)] if a.config else \
            [(dry, 'ok'), (bad_variant(dry, tmp), 'fail:no current channel'),
             (partial_variant(dry, tmp), 'fail:esp32adc1_avg')]
        results = []
        for i, (conf, expect) in enumerate(cases):
            tag = f'{i}-{os.path.basename(conf.rstrip("/"))}'
            print(f'\n--- boot {tag} (expect {expect}) ---', flush=True)
            flash, efuse = images(bdir, conf, tag)
            setup, fail = boot(flash, efuse, a.run, a.timeout, os.path.join(bdir, f'fw_boot-{tag}.log'))
            results.append((tag, expect, check(expect, setup, fail)))
    print()
    for tag, expect, r in results:
        print(f'{r:<6} {tag} (expect {expect})' if r == 'PASS' else f'{tag} (expect {expect}): {r}')
    return 0 if all(r == 'PASS' for *_, r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
