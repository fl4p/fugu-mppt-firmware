#!/bin/bash
# Build and run the host unit tests in test/host-stub (not mppt-sim, see mppt-sim.sh).
#   test/host-stub/host-tests.sh [-j N] [name ...]    default: all, N = 4
#   test/host-stub/host-tests.sh --list
# Exit status is non-zero if any test failed to build or run; logs go to $OUT (default /tmp/host-tests.<cksum>).
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 2
CXX=${CXX:-clang++}
OUT=${OUT:-/tmp/host-tests.$(printf %s "$ROOT" | cksum | cut -d" " -f1)}
H=test/host-stub
SIM="-include $H/esp/sim_prelude.h -I $H/esp -I src -DSIM_REPO_ROOT=\"$ROOT\" -Wno-format -Wno-deprecated-volatile"
VC=src/sim/vconv.cpp

# name | compile flags | extra sources | run args | primary source (default test/host-stub/<name>.cpp)
TESTS=(
  "adc-stall-test|-std=gnu++20 -I src||"
  "adc-stall-parent|-std=gnu++20 -I src -DADC_STALL_HEADER='<adc-stall-parent.h>' -I $H|||$H/adc-stall-test.cpp"
  "bms-adv-test|-std=gnu++20 -I src -I $H||"
  "bms-jbd-test|-std=gnu++20 -I src||"
  "bms-jk-test|-std=gnu++20 -I src||"
  "bms-daly-test|-std=gnu++20 -I src||"
  "bms-ant-test|-std=gnu++20 -I src||"
  "bms-feed-test|-std=gnu++20 -fexceptions -DCONFIG_FUGU_WITH_BMS_ADV=1 -I $H -I $H/arduino-shim -I src|src/conf/conf.cpp|"
  "bms-cutoff-test|-std=gnu++17 -fexceptions -I $H -I src|$VC|"
  "ha-bms-test|-std=gnu++20 -I src||"
  "ha-find-test|-std=gnu++20 -I src||"
  "ha-find-bad|-std=gnu++20 -I src -DHA_FIND_KNOWN_BAD|||$H/ha-find-test.cpp"
  "calib-stall-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp|"
  "calib-noise-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp|"
  "fs-check-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp|"
  "charger-cap-test|-std=gnu++20 -fexceptions -I $H -I $H/arduino-shim -I src|src/conf/conf.cpp|"
  "charger-term-test|-std=gnu++20 -fexceptions -I $H -I $H/arduino-shim -I src|src/conf/conf.cpp|"
  "coil-fit-test|-std=gnu++20 -O2 -I src|$VC|"
  "con-guard-test|-std=gnu++20 -fexceptions -I $H -I src||"
  "conf-write-test|-std=gnu++20 -fexceptions -I $H -I src||"
  "conv-side-test|-std=gnu++17 -fexceptions -I $H -I src|src/conf/conf.cpp|"
  "converter-test|-std=gnu++20 -fexceptions -DMOCK=1 -I $H -I src|src/conf/conf.cpp|"
  "coulomb-test|-std=gnu++20 -fexceptions -I $H -I src||"
  "daily-energy-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp src/math/float16.cpp|"
  "dawn-test|-std=gnu++17 -fexceptions -I $H -I src|$VC|"
  "dcm-current-test|-std=gnu++20 -O2 -fexceptions -DMOCK=1 -I $H -I src|$VC src/conf/conf.cpp|"
  "despike-test|-std=gnu++17 -I .||"
  "hs-short-test|-std=c++20 -I src||"
  "idle-guard-test|-std=gnu++20 -I src||"
  "integrator-test|-std=gnu++20 -fexceptions -I $H -I src||"
  "izero-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp|"
  "lfp-pack-test|-std=gnu++20 -fexceptions -I $H -I $H/arduino-shim -I src||"
  "mailbox-test|-std=gnu++20 -O2 -I src||"
  "mcpwm-timing-test|-std=gnu++17||"
  "minpulse-test|-std=gnu++20 -O2 -fexceptions -DMOCK=1 -I $H -I src|$VC src/conf/conf.cpp|"
  "mpsc-ring-test|-std=gnu++20 -O1 -pthread||"
  "mqtt-service-test|-std=gnu++20 -fexceptions -pthread -I $H/mqtt-stub -I $H/logshim -I $H -I src|src/conf/conf.cpp|"
  "net-guard-test|-std=gnu++20 -fexceptions -I $H -I src|src/conf/conf.cpp|"
  "noise-fp-test|-std=gnu++20 -O1 -fexceptions $SIM|$H/esp/sim_stubs.cpp src/adc/noise_fp.cpp|"
  "net-bytes-test|-std=gnu++20 -O1 -pthread $SIM|$H/esp/sim_stubs.cpp $H/esp/sim_alloc.cpp $H/net-bytes-other-tu.cpp|"
  "out-impedance-test|-std=gnu++17 -O2 -fexceptions -I $H -I src||"
  "pd-control-test|-std=gnu++20 -fexceptions -I $H -I $H/arduino-shim -I src||"
  "plot-test|-std=gnu++17 -fexceptions -I $H/logshim -I $H -I src||"
  "pv-shade-test|-std=gnu++20 -fexceptions -I $H -I src|$VC|"
  "rect-cal-test|-std=gnu++20 -O2 -fexceptions -DMOCK=1 -I $H -I src|$VC src/conf/conf.cpp|"
  "restart-req-test|-std=gnu++20 -O1 -pthread -I src||"
  "ripple-freq-test|-std=gnu++17 -O2 -I src -I test -I $H/esp||"
  "service-test|-std=gnu++17 -fexceptions -I $H -I src|src/conf/conf.cpp|"
  "ina226-ov-fault-test|-std=gnu++20 -O1 -I $H/ina226 $SIM -I components/INA226_WE/INA226_WE/src|src/conf/conf.cpp $H/esp/sim_stubs.cpp $H/esp/sim_alloc.cpp|"
  "safety-config-test|-std=gnu++20 -O1 -fexceptions $SIM|src/conf/conf.cpp $H/esp/sim_stubs.cpp $H/esp/sim_alloc.cpp|"
  "peak-scan-late-test|-std=gnu++20 -O1 $SIM|$H/esp/sim_stubs.cpp $H/esp/sim_alloc.cpp|"
  "settle-test|-std=gnu++20 -O2 -fexceptions $SIM|$H/esp/sim_stubs.cpp $H/esp/sim_alloc.cpp|"
  "solar-day-test|-std=gnu++17 -I src||"
  "tele-mqtt-test|-std=gnu++20 -fexceptions -DCONFIG_FUGU_WITH_TELE_BINARY -DCONFIG_FUGU_WITH_TELE_MQTT -I $H/mqtt-stub -I $H/logshim -I $H -I src|src/conf/conf.cpp|"
  "tracker-window-test|-std=gnu++20 -O2 -fexceptions -DMOCK=1 -I $H -I src||"
  "vconv-test|-std=gnu++17 -fexceptions -I $H -I src|$VC|"
  "vedirect-test|-std=gnu++20||"
  "vfat-test|-std=gnu++20 -I components/virtual-fat12/include -I src|components/virtual-fat12/src/vfat.cpp|"
  "vfat-core-test|-std=gnu++20 -I components/virtual-fat12/include|components/virtual-fat12/src/vfat.cpp||components/virtual-fat12/test/test_vfat.cpp"
  "wifi-scan-test|-std=gnu++20 -I src||"
  "wire-guard-test|-std=gnu++20 -O2 -fexceptions -I src||"
)

# Known failures, still built and run and reported as XFAIL with the reason. "fail:" must fail (a pass is XPASS
# and fails the run); "may:" depends on the platform's libm and may pass.
known_fail() {
  case $1 in
    adc-stall-parent) echo "fail:known-bad reference, the RT-loop ADC watchdog of 4414cff4 (5 s delay, 15-min restart)" ;;
    ha-find-bad) echo "fail:known-bad reference, ha find values without escaping" ;;
    bms-cutoff-test) echo "fail:open battery at 3 A not detected since fb64bb1a removed the plant's LC ring-up" ;;
  esac
}
# Not listed: scope-test.cpp (endless streaming prototype), conf-hash-test.cpp (helper built by
# test/host_py/test_conf_hash.py) and the tools overshoot-plant, scan-learn-replay,
# vconv-energy-audit, wire-guard-replay, vconv-spice-check (ngspice).

if [ "$1" = --list ]; then
  for t in "${TESTS[@]}"; do echo "${t%%|*}"; done
  exit 0
fi

# --affected [-j N] FILE...: print the tests whose sources or included headers contain a FILE (repo-relative). A
# test whose dependencies cannot be listed counts as affected, a change to this script affects all. A directory FILE
# (a submodule pin) matches the dependencies under it.
if [ "$1" = --affected ]; then
  shift
  J=4; [ "$1" = -j ] && { J=$2; shift 2; }
  all=0; [[ " $* " == *" $H/host-tests.sh "* ]] && all=1
  affected() {
    IFS='|' read -r name flags srcs args primary <<< "$1"; shift
    [ -n "$primary" ] || primary="$H/$name.cpp"
    local deps
    # shellcheck disable=SC2086
    if [ $all = 1 ] || ! deps=$(eval "$CXX $flags -MM $primary $srcs" 2>/dev/null); then echo "$name"; return; fi
    deps=$(printf '%s\n' "$deps" | tr ' \\' '\n\n' | grep -v ':$' | sed -E -e 's#^\./##' -e ':a' -e 's#(^|/)[^/.][^/]*/\.\./#\1#' -e 'ta')
    for f in "$@"; do
      if printf '%s\n' "$deps" | grep -qxF "$f" ||
        { [ -d "$f" ] && printf '%s\n' "$deps" | awk -v p="${f%/}/" 'index($0, p) == 1 { m = 1 } END { exit !m }'; }; then
        echo "$name"; return
      fi
    done
  }
  for t in "${TESTS[@]}"; do
    while [ "$(jobs -rp | wc -l)" -ge "$J" ]; do sleep 0.1; done
    affected "$t" "$@" &
  done
  wait
  exit 0
fi

J=4
[ "$1" = -j ] && { J=$2; shift 2; }
mkdir -p "$OUT"

one() {
  IFS='|' read -r name flags srcs args primary <<< "$1"
  [ -n "$primary" ] || primary="$H/$name.cpp"
  local log="$OUT/$name.log" t0=$SECONDS
  # shellcheck disable=SC2086
  if ! eval "$CXX $flags $primary $srcs -o $OUT/$name" > "$log" 2>&1; then
    echo "BUILD-FAIL $name"; return 1
  fi
  # shellcheck disable=SC2086
  local known; known=$(known_fail "$name")
  if (cd "$ROOT" && "$OUT/$name" $args) >> "$log" 2>&1; then
    [ "${known%%:*}" = fail ] && { echo "XPASS $name: drop it from known_fail"; return 1; }
    echo "PASS $name ($((SECONDS - t0)) s)"
  else
    local e=$?
    [ -n "$known" ] && { echo "XFAIL $name (exit $e): ${known#*:}"; return 0; }
    echo "FAIL $name (exit $e)"; return 1
  fi
}

SEL=("$@")
rc=0
pids=()
for t in "${TESTS[@]}"; do
  n=${t%%|*}
  if [ ${#SEL[@]} -gt 0 ] && [[ " ${SEL[*]} " != *" $n "* ]]; then continue; fi
  while [ "$(jobs -rp | wc -l)" -ge "$J" ]; do sleep 0.2; done
  one "$t" &
  pids+=($!)
done
for p in "${pids[@]}"; do wait "$p" || rc=1; done
[ $rc -ne 0 ] && echo "logs: $OUT"
exit $rc
