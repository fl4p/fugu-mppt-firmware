#!/usr/bin/env python3
"""OTA through the MQTT console: `etc/ota.py --via mqtt` with the same flags (see `etc/ota.py --help`).

    etc/ota_mqtt.py --name fry,flat --bin ../fugu-fleet-wt/build/fleet/fugu-firmware.bin -n
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ota import *  # noqa: E402,F401,F403  (helpers some callers import from here)
import ota  # noqa: E402


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if any(a == '--via' or a.startswith('--via=') for a in argv):
        print('ota_mqtt.py always uses --via mqtt; run etc/ota.py for another transport', file=sys.stderr)
        return 2
    return ota.main(['--via', 'mqtt', *argv])


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
