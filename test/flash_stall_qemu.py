"""Run test/main_flash_stall_qemu.cpp under QEMU (esp32s3) and report the core-1 loop gap per flash operation.

Build, caches off during flash ops (QEMU flash needs DIO, set by the fragment):
  MAIN_SRC=../test/main_flash_stall_qemu.cpp idf.py -B build/fstall -DSDKCONFIG=build/fstall/sdkconfig \
      -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;test/sdkconfig.flash_stall_qemu" build
Auto-suspend variant (the fleet setting; also runs the firmware's flash-suspend self-test):
  ... -B build/fstall-sus -DSDKCONFIG=build/fstall-sus/sdkconfig \
      -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;test/sdkconfig.flash_stall_qemu;test/sdkconfig.flash_stall_qemu_sus" build
Run:
  Q=~/dev/pv/esp-qemu-timing/build/qemu-system-xtensa   # timing QEMU (github.com/espressif/qemu + flash timing)
  python3 test/flash_stall_qemu.py build/fstall --qemu $Q --expect timing
  python3 test/flash_stall_qemu.py build/fstall-sus --qemu $Q --expect sus
  python3 test/flash_stall_qemu.py build/fstall --expect stock      # qemu-system-xtensa from PATH (stock)

--expect timing: erase4k stalls core 1 >= 30 ms and the flash call from the IRAM ISR faults.
--expect sus:    caches-off erase4k still stalls >= 30 ms; with auto-suspend every gap < 2 ms, the RT loop
                 reading new rodata lines pays the suspend latency (> 100 us), the self-test passes.
--expect stock:  no stall above 5 ms and no fault (stock QEMU: instant flash, caches never off).
-g/--global passes `-global` options, e.g. -g driver=gd25q32,property=t-se-us,value=60000
"""
import argparse
import os
import re
import shutil
import subprocess
import sys


def run(build, qemu, icount, globals_, timeout, extra=()):
    flash = os.path.join(build, 'qemu_flash.bin')
    efuse = os.path.join(build, 'qemu_efuse.bin')
    subprocess.check_call([sys.executable, '-m', 'esptool', '--chip=esp32s3', 'merge-bin', '--output=qemu_flash.bin',
                           '--pad-to-size=4MB', '@flash_args'], cwd=build, stdout=subprocess.DEVNULL)
    sys.path.insert(0, os.path.join(os.environ['IDF_PATH'], 'tools'))
    from idf_py_actions.qemu_ext import QEMU_TARGETS
    with open(efuse, 'wb') as f:
        f.write(QEMU_TARGETS['esp32s3'].default_efuse)
    cmd = [qemu, '-M', 'esp32s3', '-m', '32M', '-nographic', '-no-reboot',
           '-drive', f'file={flash},if=mtd,format=raw',
           '-drive', f'file={efuse},if=none,format=raw,id=efuse',
           '-global', 'driver=nvram.esp32s3.efuse,property=drive,value=efuse',
           '-global', 'driver=timer.esp32s3.timg,property=wdt_disable,value=true']
    if icount:
        cmd += ['-icount', icount]
    for g in globals_:
        cmd += ['-global', g]
    cmd += extra
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    out = []
    try:
        import threading
        killer = threading.Timer(timeout, p.kill)
        killer.start()
        for line in iter(p.stdout.readline, b''):
            s = line.decode('utf-8', 'replace').rstrip()
            out.append(s)
            print(s, flush=True)
            if 'FSTALL done' in s or 'Rebooting...' in s or 'FSTALL FAIL' in s:
                break
        killer.cancel()
    finally:
        p.kill()
        p.wait()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('build', nargs='?', default='build/fstall')
    ap.add_argument('--qemu', default=os.environ.get('QEMU') or shutil.which('qemu-system-xtensa'))
    ap.add_argument('--icount', default='shift=2,align=off,sleep=off', help="'' for no -icount")
    ap.add_argument('-g', '--global', dest='globals_', action='append', default=[])
    ap.add_argument('--slice-ns', type=int, default=10000,
                    help='timing QEMU only: bound the icount round-robin slice between the cores (0: off)')
    ap.add_argument('-q', '--qemu-arg', dest='extra', action='append', default=[], help='extra QEMU argument')
    ap.add_argument('--expect', choices=['timing', 'sus', 'stock', 'none'], default='none')
    ap.add_argument('--timeout', type=float, default=300)
    a = ap.parse_args()
    if not a.qemu:
        sys.exit('qemu-system-xtensa not found (--qemu or PATH)')
    if a.expect != 'stock':  # options of the timing QEMU
        if a.slice_ns:
            a.globals_.append(f'driver=esp32s3.icache,property=slice-ns,value={a.slice_ns}')
        mhz = re.search(r'^CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=(\d+)', open(os.path.join(a.build, 'sdkconfig')).read(), re.M)
        if mhz:  # CCOUNT at the app's CPU clock, not QEMU's fixed 40 MHz
            a.globals_.append(f'driver=xtensa.esp32s3,property=cpu-mhz,value={mhz[1]}')
    out = run(a.build, a.qemu, a.icount, a.globals_, a.timeout, a.extra)

    res = {}
    for l in out:
        m = re.search(r'FSTALL (\S+) op_us=(\d+) max_gap_us=(\d+) iters=(\d+) isr=(\d+)', l)
        if m:
            res[m[1]] = dict(op_us=int(m[2]), gap_us=int(m[3]), iters=int(m[4]), isr=int(m[5]))
    fault = [l for l in out if re.search(r'\[CACHE\] core|Guru Meditation|panic\'ed', l)]
    survived = any('FSTALL fault-test survived' in l for l in out)
    print('\n--- summary (%s, icount=%s)' % (a.qemu, a.icount or 'off'))
    for k, v in res.items():
        print(f"{k:26s} op {v['op_us'] / 1000:8.2f} ms   max core-1 gap {v['gap_us'] / 1000:8.2f} ms   isr {v['isr']}")
    print('fault-test:', 'FAULTED: ' + ' | '.join(fault[:3]) if fault else ('survived' if survived else 'no result'))
    probe = next((l.split('FSTALL probe ', 1)[1] for l in out if 'FSTALL probe ' in l), '')
    if probe:
        print('self-test:', probe)

    ok = True
    if a.expect == 'timing':
        ok = res.get('erase4k', {}).get('gap_us', 0) >= 30000 and bool(fault) and not survived \
             and res.get('erase4k-iram-isr', {}).get('isr', 0) > 0
    elif a.expect == 'sus':
        sus = {k: v for k, v in res.items() if k.startswith('sus-')}
        ok = res.get('erase4k', {}).get('gap_us', 0) >= 30000 and len(sus) >= 5 \
             and all(v['gap_us'] < 2000 for v in sus.values()) \
             and sus.get('sus-erase4k-rt-drom', {}).get('gap_us', 0) > 100 \
             and 'flash-suspend: supported' in probe and 'auto: pass' in probe and survived
    elif a.expect == 'stock':
        ok = bool(res) and all(v['gap_us'] < 5000 for v in res.values()) and survived and not fault
    if a.expect != 'none':
        print('RESULT', 'PASS' if ok else 'FAIL', a.expect)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
