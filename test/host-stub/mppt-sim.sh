#!/bin/bash
# Build the host closed-loop sim (mppt-sim.cpp) and run the given scenarios (default: all).
#   test/host-stub/mppt-sim.sh [scenario ...]
#   test/host-stub/mppt-sim.sh --list    prints the default scenarios, one per line, without building
#   -j N         run N scenarios at a time (output stays in order)
#   --shift "S"  run each scenario once per shift in S (SIM_TSHIFT, s; "30 60 90"), named scenario@shift;
#                default scenarios: the wx ones not in SHIFT_FIXED. A scenario that passes only at some shifts
#                depends on where its events fall on the controller's clock.
set -e
# exact event order tied to the boot sweep's clock (dim boot, no-MPP backoff): not shift-invariant by design
SHIFT_FIXED="wx-sweep-learn wx-sweep-learn-off"
J=1 SHIFTS=
while :; do
    case "$1" in
        -j) J=$2; shift 2 ;;
        --shift) SHIFTS=$2; shift 2 ;;
        *) break ;;
    esac
done
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# per checkout: a shared path is rebuilt by other trees mid-run
OUT=${OUT:-/tmp/mppt-sim.$(printf %s "$ROOT" | cksum | cut -d" " -f1)}
DEFAULT="sanity a b c d-cloud d-cloud-ramp d-bus04 d-bus08 d-bus12 d-noise e e-bleed a-p0 b-p0 c-p0 e-p0 d-cloud-p0 d-cloud-ramp-p0 d-bus12-p0 d-noise-p0 
    wx-cloud wx-cloud-n1 wx-cloud-cv wx-cloud-cv-ripple wx-edge-a wx-edge-b wx-edge-ramp wx-shade2 wx-shade3 wx-shade2-move wx-shade3-move wx-shade-walk wx-shade-cloud wx-shade-learn wx-shade-rise 
    wx-dawn wx-dusk wx-low wx-low-slow wx-mid wx-steady-20 wx-steady-60 wx-calfail wx-sweep-fall wx-sweep-rise wx-sweep-fall-n1 wx-sweep-rise-n1 wx-sweep-one wx-sweep-shade wx-sweep-gust wx-sweep-preempt wx-sweep-learn wx-sweep-learn-off wx-sweep-scan wx-sweep-return wx-sweep-return-low wx-scan-low wx-hold-shade wx-hold-shade-low wx-morning-shade-a wx-morning-shade-b wx-bms-late wx-bms-none wx-bms-full wx-bms-high wx-ovl-shade-hold wx-ovl-sun wx-ovl-ctl rcal rcal-bus rcal-cloud rcal-ov rcal-low rcal-low-bus rcal-sun rcal-flat idle-wake bat-auto bat-auto-nobat bat-auto-gap bat-auto-swap bat-swap-explicit 
    hs-short hs-short-clamp hs-short-unidir hs-short-bfclosed hs-night hs-night-dsp hs-night-abort hs-night-ov hs-night-ovpend hs-night-ovhold hs-night-race hs-night-race0 hs-cal hs-dawn hs-dawn-nozero hs-volt hs-volt-clamp hs-run hs-run-lsdead hs-run-nodecl hs-unplug hs-glitch 
    bf-rec bf-ok bf-ok-dcm bf-open bf-closed bf-nodecl bf-uni-ok bf-uni-closed bf-uni-open bf-uni-abort bf-uni-offdrop bf-uni-cloud bf-uni-dcm bf-uni-slow bf-uni-soft-ok bf-uni-soft-closed bf-uni-stale bf-uni-soft-vstep bf-nobat-ok bf-nobat-closed bf-nobat-reconnect bf-nobat-packsense bf-nobat-bms bf-nobat-sawbat bf-daily bf-daily-uni bf-daily-flat bf-daily-fail bf-daily-then-closed bf-abort bf-abort-cmd bf-flat-ccm bf-flat-ccm-open bf-flat-ccm-grow bf-flat-ccm-vinfall mc-flat mc-flat-lowf mc-flat-ramp mc-flat-ton mc-flat-f20 mc-flat-iofs-p mc-flat-iofs-n mc-flat-trip-pub mc-flat-trip-ramp mc-flat-trip-stray mc-flat-off mc-flat-revtick mc-flat-ls mc-flat-ls-trip-pub mc-flat-virt mc-flat-ls-revtick mc-flat-trip0 mc-flat-trip-close mc-flat-trip-late mc-flat-ring mc-flat-sync mc-flat-trip-pub-p0 mc-flat-trip-ramp-p0 mc-flat-trip-stray-p0 mc-flat-ls-trip-pub-p0 mc-flat-ls-repin mc-flat-latch-race mc-flat-ls-wrap mc-flat-ls-stale mc-flat-ls-wrap32 
    dcd-stop-flat dcd-stop-fry dcd-slow-flat dcd-slow-fry dcd-ccm-flat dcd-ccm-fry dcd-hv-step-flat dcd-hv-step-fry dcd-hv-train-flat dcd-hv-train-fry sync-off-race 
    cv-hold-pair cv-hold-ripple cv-hold-ripple-solo cv-hold-pair-lag cv-hold-pair-phase0 cv-hold-offset cv-hold-gap cv-hold-gap-plain cv-hold-load cv-hold-reboot cv-hold-reboot-late cv-hold-restore-late cv-hold-restore-race cv-hold-reboot-full cv-hold-mask cv-hold-day cv-hold-regap cv-hold-recloud cv-hold-recloud-early cv-hold-dawn-full cv-hold-dawn-full-idle cv-hold-dawn-full-offset cv-hold-stale-full cv-hold-stale-full-offset cv-hold-stale-bulk cv-hold-stale-drain cv-hold-stale-knee cv-hold-stale-knee-cverr cv-hold-stale-reboot cv-hold-stale-restore cv-hold-stale-dod cv-hold-stale-sag cv-hold-partial-shade cv-hold-partial-sun cv-hold-partial-steps cv-hold-partial-pair cv-hold-partial-pair-dyn cv-hold-partial-pair-buried psu-boost-dark psu-boost-cold psu-boost-cold-ho psu-boost-cold-ho-short pvemu-buck mc-boost-dark mc-boost-dark-lowf mc-boost-dark-ton mc-boost-dark-f20 mc-boost-open mc-boost-bfopen mc-boost-virt mc-boost-weakpump mc-boost-weakpump-old mc-boost-slowpump fan-hot-ntc"
[ "$1" = --list ] && { printf "%s\n" $DEFAULT; exit 0; }
mkdir -p "$(dirname "$OUT")"
clang++ -std=gnu++20 -O2 -fexceptions -Wno-format -Wno-deprecated-volatile \
    -include "$ROOT/test/host-stub/esp/sim_prelude.h" -I "$ROOT/test/host-stub/esp" -I "$ROOT/src" \
    -DSIM_REPO_ROOT="\"$ROOT\"" \
    "$ROOT/test/host-stub/mppt-sim.cpp" "$ROOT/test/host-stub/esp/sim_stubs.cpp" "$ROOT/test/host-stub/esp/sim_alloc.cpp" \
    "$ROOT/src/control/mppt.cpp" "$ROOT/src/conf/conf.cpp" "$ROOT/src/adc/sensor_setup.cpp" "$ROOT/src/sim/vconv.cpp" "$ROOT/src/math/float16.cpp" "$ROOT/src/selftest/bflow_test.cpp" "$ROOT/src/selftest/measure_coil.cpp" -o "$OUT"
if [ $# -eq 0 ] && [ -n "$SHIFTS" ]; then
    set -- $(printf "%s\n" $DEFAULT | grep '^wx-' | grep -vxF "$(printf "%s\n" $SHIFT_FIXED)")
fi
[ $# -eq 0 ] && set -- $DEFAULT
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
printf "%s\n" $jobs | OUT=$OUT L=$L D0=${SIM_TSHIFT-} xargs -P "$J" -I{} sh -c '
    j={}; d=$D0; [ "${j#*@}" = "$j" ] || d=${j#*@}
    { echo "######## $j"; SIM_TSHIFT=$d "$OUT" "${j%@*}"; e=$?; [ $e = 0 ] || echo "######## $j exit $e"; echo $e > "$L/$j.rc"; } > "$L/$j.log" 2>&1' || true
rc=0
for j in $jobs; do
    cat "$L/$j.log" 2>/dev/null
    # no rc file: the job itself died
    [ "$(cat "$L/$j.rc" 2>/dev/null)" = 0 ] || { [ -f "$L/$j.rc" ] || echo "######## $j exit 255 (no result)"; rc=1; }
done
exit $rc
