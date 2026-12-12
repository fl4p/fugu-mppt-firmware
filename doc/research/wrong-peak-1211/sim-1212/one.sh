#!/bin/bash
# one.sh OUTDIR VARIANT SCEN CASE VBAT TB0 TB1 [NOISE]
out=$1 v=$2 s=$3 c=$4 vb=$5 tb0=$6 tb1=$7 nz=$8
if [ "$s" = a ]; then m="0.0275,0.037,0.20,$tb0,$tb1,73.8,78.5,1.8,0.187,500"; else m="0.0305,0.041,0.228,$tb0,$tb1,73.9,78.5,1.8,0.187,500"; fi
env SIM_V=1 SIM_VBAT=$vb SIM_MORNING=$m ${nz:+SIM_NOISE=$nz} ~/bin/offload run --tag sfc-grid --host pgx93 -- /Users/fab/.cache/sfc/bin/sim-$v wx-morning-shade-$s > $out/$v.$s.$c.log 2>&1
echo "$v $s $c rc=$?" >> $out/rc.txt
