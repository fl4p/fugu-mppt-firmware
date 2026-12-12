#!/bin/bash
# reg6.sh OUTDIR BIN SCEN [SIM_P]: tracker told pv_substrings=6
o=$1 b=$2 s=$3 p=$4
export SIM_CONF=tracker.conf:pv_substrings=6
[ -n "$p" ] && export SIM_P=$p
~/bin/offload run --tag sfc-n6 --host pgx93 -- /Users/fab/.cache/sfc/bin/sim-$b $s > $o/$b.$s${p:+-$p}.log 2>&1
echo "$b $s${p:+-$p} $?" >> $o/rc.txt
