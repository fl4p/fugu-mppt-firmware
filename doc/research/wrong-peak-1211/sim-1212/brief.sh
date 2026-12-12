#!/bin/bash
# brief.sh LOG: compact view of a morning run
grep -E "^== (SUMMARY|SCAN |PLANT)|^==   (scan begin|sweep at|wrong peak)|mppt .*(scan: P|scan: all|Stop sweep|power-doubled)|^== PROBE" "$1" | sed -E 's/ \| (PLANT|GMPP).*//' | cut -c1-220
