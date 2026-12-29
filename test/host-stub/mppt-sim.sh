#!/bin/bash
# Build the host closed-loop sim (mppt-sim.cpp) and run the given scenarios (default: all).
#   test/host-stub/mppt-sim.sh [scenario ...]
#   test/host-stub/mppt-sim.sh --list    prints the default scenarios (of --quick/--long/--shift), one per line, no build
#   -j N         run N scenarios at a time, longest first by mppt-sim-times.txt (output stays in order)
#   --quick      default scenarios without the long ones (>= LONG_S s in mppt-sim-times.txt); --long: only those
#   --shift "S"  run each scenario once per shift in S (SIM_TSHIFT, s; "30 60 90"), named scenario@shift;
#                default scenarios: the wx ones not in SHIFT_FIXED. A scenario that passes only at some shifts
#                depends on where its events fall on the controller's clock.
#   --affected FILE...  print which scenarios a change to the repo-relative FILEs needs, no build: nothing when the
#                sim neither compiles nor reads any of them, else a "# full N" or "# quick N[ + long M (families)]" line
#                and the names. Unknown dependencies (compiler fails) select all.
#   --write-times  with -j and the default list: rewrite mppt-sim-times.txt with this run's wall times (whole s).
#                Refresh it on vup (CI's x86 + clang) when scenarios are added or get slower:
#                offload hold --tag sim-times -n 14 --host vup.fabi.me -- offload rsh -- \
#                  'cd <synced tree> && test/host-stub/mppt-sim.sh -j $OFFLOAD_SLOTS --write-times'
# parallel-guard: var=J opt=-j default=1 idle=--list,--affected
set -e
# exact event order tied to the boot sweep's clock (dim boot, no-MPP backoff): not shift-invariant by design
SHIFT_FIXED="wx-sweep-learn wx-sweep-learn-off"
J=1 SHIFTS= SET= LIST= AFF= WRITE=
while :; do
    case "$1" in
        -j) J=$2; shift 2 ;;
        --shift) SHIFTS=$2; shift 2 ;;
        --quick|--long) SET=${1#--}; shift ;;
        --list) LIST=1; shift ;;
        --affected) AFF=1; shift; break ;;
        --write-times) WRITE=1; shift ;;
        *) break ;;
    esac
done
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# per checkout: a shared path is rebuilt by other trees mid-run
OUT=${OUT:-/tmp/mppt-sim.$(printf %s "$ROOT" | cksum | cut -d" " -f1)}
DEFAULT="sanity a b c d-cloud d-cloud-ramp d-bus04 d-bus08 d-bus12 d-noise e e-bleed a-p0 b-p0 c-p0 e-p0 d-cloud-p0 d-cloud-ramp-p0 d-bus12-p0 d-noise-p0 
    wx-cloud wx-cloud-n1 wx-cloud-cv wx-cloud-cv-ripple wx-edge-a wx-edge-b wx-edge-ramp wx-shade2 wx-shade3 wx-shade2-move wx-shade3-move wx-shade-walk wx-shade-cloud wx-shade-learn wx-shade-rise 
    wx-dawn wx-dusk wx-low wx-low-slow wx-mid wx-steady-20 wx-steady-60 wx-calfail wx-sweep-fall wx-sweep-rise wx-sweep-fall-n1 wx-sweep-rise-n1 wx-sweep-one wx-sweep-shade wx-sweep-gust wx-sweep-preempt wx-sweep-learn wx-sweep-learn-off wx-sweep-scan wx-sweep-return wx-sweep-return-low wx-scan-low wx-scan-dark wx-hold-shade wx-hold-shade-low wx-morning-shade-a wx-morning-shade-b wx-bms-late wx-bms-none wx-bms-full wx-bms-high wx-ovl-shade-hold wx-ovl-sun wx-ovl-ctl rcal rcal-bus rcal-cloud rcal-ov rcal-low rcal-low-bus rcal-sun rcal-flat idle-wake bat-auto bat-auto-nobat bat-auto-gap bat-auto-swap bat-swap-explicit ov-persist bat-auto-ov bat-auto-ov-vset manual-bf-off-p0 ov-after-idle 
    hs-short hs-short-clamp hs-short-unidir hs-short-bfclosed hs-night hs-night-dsp hs-night-abort hs-night-ov hs-night-ovpend hs-night-ovhold hs-night-ovstall hs-night-ovmid hs-night-ovrace hs-night-race hs-night-race0 hs-cal hs-dawn hs-dawn-nozero hs-volt hs-volt-clamp hs-run hs-run-lsdead hs-run-nodecl hs-unplug hs-glitch 
    bf-rec bf-ok bf-ok-dcm bf-open bf-closed bf-nodecl bf-uni-ok bf-uni-closed bf-uni-open bf-uni-abort bf-uni-offdrop bf-uni-cloud bf-uni-dcm bf-uni-slow bf-uni-soft-ok bf-uni-soft-closed bf-uni-stale bf-uni-soft-vstep bf-nobat-ok bf-nobat-closed bf-nobat-reconnect bf-nobat-packsense bf-nobat-bms bf-nobat-sawbat bf-daily bf-daily-uni bf-daily-flat bf-daily-fail bf-daily-then-closed bf-abort bf-abort-cmd bf-flat-ccm bf-flat-ccm-open bf-flat-ccm-grow bf-flat-ccm-vinfall mc-flat mc-flat-lowf mc-flat-ramp mc-flat-ton mc-flat-f20 mc-flat-iofs-p mc-flat-iofs-n mc-flat-trip-pub mc-flat-trip-ramp mc-flat-trip-stray mc-flat-off mc-flat-revtick mc-flat-ls mc-flat-ls-trip-pub mc-flat-virt mc-flat-ls-revtick mc-flat-trip0 mc-flat-trip-close mc-flat-trip-late mc-flat-ring mc-flat-sync mc-flat-trip-pub-p0 mc-flat-trip-ramp-p0 mc-flat-trip-stray-p0 mc-flat-ls-trip-pub-p0 mc-flat-ls-repin mc-flat-latch-race mc-flat-ls-wrap mc-flat-ls-stale mc-flat-ls-wrap32 
    dcd-stop-flat dcd-stop-fry dcd-slow-flat dcd-slow-fry dcd-ccm-flat dcd-ccm-fry dcd-hv-step-flat dcd-hv-step-fry dcd-hv-train-flat dcd-hv-train-fry sync-off-race 
    cv-hold-pair cv-hold-ripple cv-hold-ripple-solo cv-hold-pair-lag cv-hold-pair-phase0 cv-hold-offset cv-hold-gap cv-hold-gap-plain cv-hold-load cv-hold-reboot cv-hold-reboot-late cv-hold-restore-late cv-hold-restore-race cv-hold-reboot-full cv-hold-mask cv-hold-day cv-hold-regap cv-hold-recloud cv-hold-recloud-early cv-hold-dawn-full cv-hold-dawn-full-idle cv-hold-dawn-full-offset cv-hold-stale-full cv-hold-stale-full-offset cv-hold-stale-bulk cv-hold-stale-drain cv-hold-stale-knee cv-hold-stale-knee-cverr cv-hold-stale-reboot cv-hold-stale-restore cv-hold-stale-dod cv-hold-stale-sag cv-hold-partial-shade cv-hold-partial-shade-cap cv-hold-partial-sun cv-hold-partial-steps cv-hold-partial-windup cv-hold-partial-pair cv-hold-partial-pair-dyn cv-hold-partial-pair-buried psu-boost-dark psu-boost-cold psu-boost-cold-ho psu-boost-cold-ho-short pvemu-buck mc-boost-dark mc-boost-dark-lowf mc-boost-dark-ton mc-boost-dark-f20 mc-boost-open mc-boost-bfopen mc-boost-virt mc-boost-weakpump mc-boost-weakpump-old mc-boost-slowpump fan-hot-ntc"
CXX=${SIM_CXX:-clang++}
CXXF=(-std=gnu++20 -O2 -fexceptions -Wno-format -Wno-deprecated-volatile
    -include "$ROOT/test/host-stub/esp/sim_prelude.h" -I "$ROOT/test/host-stub/esp" -I "$ROOT/src" -DSIM_REPO_ROOT="\"$ROOT\"")
SRCS=("$ROOT/test/host-stub/mppt-sim.cpp" "$ROOT/test/host-stub/esp/sim_stubs.cpp" "$ROOT/test/host-stub/esp/sim_alloc.cpp"
    "$ROOT/src/control/mppt.cpp" "$ROOT/src/conf/conf.cpp" "$ROOT/src/adc/sensor_setup.cpp" "$ROOT/src/sim/vconv.cpp"
    "$ROOT/src/math/float16.cpp" "$ROOT/src/selftest/bflow_test.cpp" "$ROOT/src/selftest/measure_coil.cpp")
# wall time per scenario (s, one run each, 14 at a time on vup); new scenarios count as quick until refreshed
TIMES="$ROOT/test/host-stub/mppt-sim-times.txt" LONG_S=15
LONG=$( [ -f "$TIMES" ] && awk -v t=$LONG_S '$1 >= t {print $2}' "$TIMES" | grep -xF -f <(printf "%s\n" $DEFAULT) || true)
sel() { # default scenarios: quick | long | all
    case $1 in
        quick) printf "%s\n" $DEFAULT | grep -vxF -f <(printf "%s\n" $LONG) || true ;;
        long) printf "%s\n" $DEFAULT | grep -xF -f <(printf "%s\n" $LONG) || true ;;
        *) printf "%s\n" $DEFAULT ;;
    esac
}

if [ -n "$AFF" ]; then
    # family patterns are not file globs
    set -f
    # long scenarios a changed file needs, by family (the short ones always run): src/charge reaches the CV/float holds,
    # the BMS, partial-hold, Vout-cap and overload weather cases; pwm backflow and the self-tests only the quick bf/hs/dcd/mc/rcal ones;
    # everything else the sim compiles or reads (converter, control, adc, math, conf, the sim itself, its data) needs all
    full= fams= hit= deps=
    for f; do
        case $f in
            test/host-stub/mppt-sim.sh|test/host-stub/mppt-sim-times.txt|test/host-stub/mppt-sim.cpp|test/host-stub/esp/sim_*|\
            test/host-stub/noise/*|config/lab/vconv_mock/*) full=$f; break ;;
        esac
    done
    if [ -z "$full" ]; then
        deps=$($CXX "${CXXF[@]}" -MM "${SRCS[@]}" 2>/dev/null) && [ -n "$deps" ] || full="unknown dependencies"
    fi
    if [ -z "$full" ]; then
        deps=$(printf "%s\n" "$deps" | tr ' \\' '\n\n' | grep -v ':$' | sed -E -e "s#^$ROOT/##" -e 's#^\./##' \
            -e ':a' -e 's#(^|/)[^/.][^/]*/\.\./#\1#' -e 'ta')
    fi
    [ -n "$full" ] || for f; do
        printf "%s\n" "$deps" | grep -qxF "$f" || continue
        hit=1
        case $f in
            src/charge/*) fams="$fams cv-hold-* wx-bms-* wx-cloud-cv* wx-hold-* wx-ovl-*" ;;
            src/pwm/backflow.h|src/selftest/*) ;;
            *) full=$f; break ;;
        esac
    done
    [ -n "$full$hit" ] || exit 0
    q=$(sel quick) l=
    [ -n "$full" ] || for s in $(sel long); do
        for p in $fams; do case $s in $p) l="$l $s"; break ;; esac; done
    done
    n() { printf "%s\n" $1 | grep -c .; }
    if [ -n "$full" ] || [ "$(n "$l")" = "$(n "$(sel long)")" ]; then
        echo "# full $(n "$(sel)")${full:+ ($full)}"; sel; exit 0
    fi
    fams=$(printf "%s\n" $fams | sort -u | tr '\n' ' ')
    echo "# quick $(n "$q")${l:+ + long $(n "$l") (${fams% })}"
    printf "%s\n" $q $l
    exit 0
fi
if [ -n "$SHIFTS" ]; then
    DEFAULT=$(printf "%s\n" $DEFAULT | grep '^wx-' | grep -vxF "$(printf "%s\n" $SHIFT_FIXED)")
fi
[ -n "$LIST" ] && { sel "$SET"; exit 0; }
[ -z "$WRITE" ] || { [ $# -eq 0 ] && [ -z "$SET$SHIFTS" ] && [ "$J" -gt 1 ]; } ||
    { echo "--write-times needs -j N and the whole default list" >&2; exit 2; }
mkdir -p "$(dirname "$OUT")"
$CXX "${CXXF[@]}" "${SRCS[@]}" -o "$OUT"
[ $# -eq 0 ] && set -- $(sel "$SET")
jobs=$(for s in "$@"; do if [ -n "$SHIFTS" ]; then for d in $SHIFTS; do echo "$s@$d"; done; else echo "$s"; fi; done)
# every scenario runs; the exit status reports whether any failed
if [ "$J" -le 1 ]; then
    rc=0
    for j in $jobs; do
        echo "######## $j"
        d=${SIM_TSHIFT-}; [ "${j#*@}" = "$j" ] || d=${j#*@}
        SIM_TSHIFT=$d "$OUT" "${j%@*}" || { e=$?; rc=1; echo "######## $j exit $e"; }
    done
    exit $rc
fi
L=$(mktemp -d /tmp/mppt-sim-j.XXXXXX)
trap 'rm -rf "$L"' EXIT
# longest first (unknown ones before all), the shortest fill the slots at the end
order=$(printf "%s\n" $jobs | awk -v tf="$TIMES" 'BEGIN {while ((getline l < tf) > 0) {split(l, a, " "); t[a[2]] = a[1]}}
    {n = $0; sub(/@.*/, "", n); print (n in t ? t[n] : 1e9), $0}' | sort -s -k1,1gr | cut -d" " -f2)
printf "%s\n" $order | OUT=$OUT L=$L D0=${SIM_TSHIFT-} xargs -P "$J" -I{} sh -c '
    j={}; d=$D0; [ "${j#*@}" = "$j" ] || d=${j#*@}; t0=$(date +%s)
    { echo "######## $j"; SIM_TSHIFT=$d "$OUT" "${j%@*}"; e=$?; [ $e = 0 ] || echo "######## $j exit $e"; echo $e > "$L/$j.rc"; } > "$L/$j.log" 2>&1
    echo $(($(date +%s) - t0)) > "$L/$j.t"' || true
rc=0
for j in $jobs; do
    cat "$L/$j.log" 2>/dev/null
    # no rc file: the job itself died
    [ "$(cat "$L/$j.rc" 2>/dev/null)" = 0 ] || { [ -f "$L/$j.rc" ] || echo "######## $j exit 255 (no result)"; rc=1; }
done
[ -z "$WRITE" ] || for j in $jobs; do echo "$(cat "$L/$j.t" 2>/dev/null || echo 0) $j"; done | sort -s -k1,1nr > "$TIMES"
exit $rc
