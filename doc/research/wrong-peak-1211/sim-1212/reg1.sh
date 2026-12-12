#!/bin/bash
# reg1.sh OUTDIR HOST BIN SCEN
o=$1 h=$2 b=$3 s=$4
~/bin/offload run --tag sfc-reg --host $h -- /Users/fab/.cache/sfc/bin/sim-$b $s > $o/$b.$s.log 2>&1
echo "$b $s $?" >> $o/rc.txt
