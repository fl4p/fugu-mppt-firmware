#!/bin/bash
# mcrun.sh DEV "cmd1" ["cmd2" ...]: dc 0 + each measure-coil command in turn, then mppt.
# A havan-side deadman (mc_deadman.py, nohup) sends mppt if this script does not disarm it in time,
# so a sleeping Mac or a dropped link cannot leave DEV in dc 0. Any exit path sends mppt and checks receipt.
cd /Users/fab/dev/pv/fugu-mppt-firmware
DEV=$1; shift
ARM=/tmp/mc-dm-$DEV
DL=$(( $# * 540 + 180 ))
con() { .venv/bin/python3 etc/fugu_console.py --mqtt --name "$DEV" --take-lock --lock-note "measure-coil run" --stdin; }
hl() { ssh -o ConnectTimeout=10 havan.local "$@"; local r=$?; [ $r -ne 255 ] && return $r; ssh -o ConnectTimeout=10 havan-ts "$@"; }

restore() {
  rc=$?
  trap - EXIT INT TERM HUP
  for i in 1 2 3; do
    N0=$(hl 'wc -l < pv/fugu_console.log')
    printf 'mppt\n' | con > /tmp/mcrun-$DEV-mppt.log 2>&1
    sleep 4
    if hl "tail -n +$N0 pv/fugu_console.log | grep -a ' $DEV: ' | grep -a -q 'OK: mppt'"; then
      hl "rm -f $ARM"; echo "restore: $DEV back on mppt, deadman disarmed"; exit $rc
    fi
    echo "restore: no OK: mppt from $DEV (try $i)"
  done
  echo "restore FAILED: deadman stays armed (fires ${DL}s after start)"; exit 3
}

hl "touch $ARM; nohup python3 pv/fugu-tools/mc_deadman.py $DEV $DL $ARM >> pv/mc-deadman.log 2>&1 < /dev/null &" || { echo "cannot arm deadman"; exit 2; }
echo "deadman armed on havan: $DEV mppt in ${DL}s unless disarmed"
trap restore EXIT INT TERM HUP

for CMD in "$@"; do
  N0=$(hl 'wc -l < pv/fugu_console.log')
  printf '%s\n' hostname "dc 0" "$CMD" | con > /tmp/mcrun-$DEV.log 2>&1 || { echo "console failed:"; tail -5 /tmp/mcrun-$DEV.log; exit 1; }
  t0=$(date +%s); ok=
  echo "== $DEV: $CMD"
  while [ $(( $(date +%s) - t0 )) -lt 480 ]; do
    sleep 10
    hl "tail -n +$N0 pv/fugu_console.log | grep -a ' $DEV: '" > /tmp/mcrun-$DEV-tail.txt || continue
    awk -v s="received serial command: '$CMD'" 'index($0,s){f=1} f' /tmp/mcrun-$DEV-tail.txt |
      grep -a -E "measure-coil|TRIP|shutdown|stall|timeout!|latency high|Vout-OV|aborting|did not|ERR" > /tmp/mcrun-$DEV-mc.txt
    if grep -a -q -E "measure-coil: done|aborting|did not follow|ERR: |stop conversion first|expects" /tmp/mcrun-$DEV-mc.txt; then
      cut -c25-470 /tmp/mcrun-$DEV-mc.txt | grep -v "received serial"; ok=1; break
    fi
  done
  [ -n "$ok" ] || { echo "TIMEOUT"; cut -c25-470 /tmp/mcrun-$DEV-mc.txt; exit 1; }
  grep -a -q -E "measure-coil: done" /tmp/mcrun-$DEV-mc.txt || exit 1
done
exit 0
