#!/bin/bash
# pre-push hook: before a push to main, run on an offload host (pgx93) against the pushed commit
#  - the host tests (test/host-stub) whose sources or headers include a changed file,
#  - the Python tests (test/host_py, etc/test_*.py) when CI would run them,
#  - the wx scenarios of the sim selection (below) at shifted event times (mppt-sim.sh --shift) when control code or the
#    sim changed,
# and on vup.fabi.me (PREPUSH_SIM_HOST; x86 + clang like CI, whose results it matches where pgx93/Mac differ)
#  - the mppt-sim scenarios the change needs (mppt-sim.sh --affected, clang -MM plus the files the sim reads): none when
#    the sim neither builds nor reads a changed file, else the quick ones plus the long ones (mppt-sim-times.txt) of the
#    families the change reaches, all for the sim's own code and data or when the dependencies cannot be listed;
#    PREPUSH_FULL_SIM=1 runs all (CI always does). The PASS line names the selection,
#  - the fleet build and its RT path guard (etc/rt_callgraph.py check, as CI) when CI's firmware build would run;
#    ESP-IDF 6.0.3 at ~/esp/idf6.0.3 there (PREPUSH_IDF), the build tree persists in ~/.cache/prepush-fw.
# Not run: other firmware builds, QEMU tests, docs. The host keeps a bare mirror (~/.cache/prepush-mirror.git) and
# a venv (~/.cache/prepush-venv), both created on first use (pip from get-pip.py where python3 lacks ensurepip).
#   etc/pre-push-tests.sh --install    hook into this clone (all its worktrees)
#   etc/pre-push-tests.sh --check [REV] run the hook's tests for REV (HEAD) against origin/main and record a pass, so
#                                       the push after it is instant (a run can outlast GitHub's push connection)
#   SKIP_PREPUSH_TESTS=1 git push ...  skip once;  PREPUSH_HOST=vup.fabi.me  other offload host
# A push is refused when a test fails or cannot be run (e.g. the host has no clang). Logs stay in /tmp/prepush-<sha8>.
# A pass is recorded per hook version and tree of the tested paths (~/.cache/prepush-pass), so a re-push after a
# rebase over commits outside them, or after GitHub dropped the connection during a long run (keep it with
# GIT_SSH_COMMAND='ssh -o ServerAliveInterval=30'), does not rerun it. Neither does a rebase of the same change over
# commits of main that touch none of its files (another session pushed during the run); CI tests the combination.
[ "$1" = --install ] && {
  h="$(git rev-parse --git-common-dir)/hooks/pre-push"
  printf '%s\n' '#!/bin/bash' \
    's="$(git rev-parse --show-toplevel)/etc/pre-push-tests.sh"' \
    '[ -x "$s" ] || s="$(cd "$(git rev-parse --git-common-dir)/.." && pwd)/etc/pre-push-tests.sh"' \
    'exec "$s" "$@"' > "$h" && chmod +x "$h" && echo "installed $h"
  exit
}
MODE=hook
[ "$1" = --check ] && { MODE=check; REV=${2:-HEAD}; }
[ $MODE = check ] || case "$2" in *fugu-mppt-firmware*) ;; *) cat > /dev/null; exit 0 ;; esac
[ -n "$SKIP_PREPUSH_TESTS" ] && { echo "pre-push tests skipped (SKIP_PREPUSH_TESTS)" >&2; cat > /dev/null; exit 0; }

OFFLOAD=${OFFLOAD:-$HOME/bin/offload}
H=${PREPUSH_HOST:-pgx93}
SH=${PREPUSH_SIM_HOST:-vup.fabi.me}
SHIFTS=${PREPUSH_SHIFTS:-30 60 90}
# image for the host unit tests on $H (CI's ubuntu-latest compiler); empty: the host's own clang
HIMG=${PREPUSH_HOST_IMAGE-prepush-ci:ubuntu24.04-clang}
M=.cache/prepush-mirror.git V=.cache/prepush-venv N=.cache/prepush-node
Z=0000000000000000000000000000000000000000
# a dead link must fail the push, not hang it
SSH="ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4"
export GIT_SSH_COMMAND=$SSH RSYNC_RSH=$SSH
unset GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE
# a killed run (Ctrl-C, session restart) still removes its trees; one killed hard is reaped after 2 h
REAP="find /tmp -maxdepth 1 -name 'prepush-*' -type d -mmin +120 -exec rm -rf {} +"
CUR=
cleanup() {
  [ -n "$CUR" ] || return
  $SSH "$H" "git -C $M worktree remove --force '$CUR/wt'; rm -rf '$CUR'; git -C $M branch -qD ${CUR#/tmp/}" > /dev/null 2>&1
  for p in $simpid $fwpid; do { kill $p; wait $p; } 2>/dev/null; done
  $SSH "$SH" "rm -rf '$CUR'" > /dev/null 2>&1
  git worktree remove --force "$CUR/wt" 2>/dev/null
  CUR=
}
trap 'cleanup; exit 130' INT TERM HUP

PASSD=$HOME/.cache/prepush-pass
VER=$(cksum < "$0" | cut -d" " -f1)${PREPUSH_FULL_SIM:+-fullsim}
# a pass covers the whole tree but agent memory: the docs drift check checks every repo path a page names
# CI's fleet entry and checks, read from the pushed commit's workflow: FDEF defaults, FLAY layout args (may be
# empty), FSLK slack args, FTLS TLS symbol regex
fleet_ci() {
  local wf
  wf=$(git show "${1}:.github/workflows/firmware-build.yml") || return 1
  FDEF=$(printf '%s\n' "$wf" | awk '/- name: fleet$/{f=1;next} f&&/- name:/{exit} f&&/^ *defaults:/{sub(/^ *defaults: */,"");print;exit}')
  FLAY=$(printf '%s\n' "$wf" | awk '/- name: fleet$/{f=1;next} f&&/- name:/{exit} f&&/^ *layout:/{sub(/^ *layout: */,"");print;exit}')
  FSLK=$(printf '%s\n' "$wf" | sed -n 's/.*image_layout\.py build\/ci \(--min-slack [0-9][0-9]*\).*/\1/p' | head -1)
  FTLS=$(printf '%s\n' "$wf" | sed -n "s/.*grep -wE '\([^']*\)' build\/ci\/nm\.txt.*/\1/p" | head -1)
  local d='^[A-Za-z0-9_./;-]+$' a='^[A-Za-z0-9_ .-]+$' t='^[A-Za-z0-9_|]+$'
  [[ $FDEF =~ $d ]] && [[ $FSLK =~ $a ]] && [[ $FTLS =~ $t ]] && { [ -z "$FLAY" ] || [[ $FLAY =~ $a ]]; } ||
    { FDEF= FLAY= FSLK= FTLS=; return 1; }
}
check() { # $1 pushed sha, $2 remote sha
  local sha=$1 base=$2 T rc=0 files host py sel sim shift fw src simpid= fwpid= stage simlbl= simsel= shsel= o
  local key
  key=$(git ls-tree "$sha" | grep -v '	\.claude$' | git hash-object --stdin).$VER || return 1
  [ -e "$PASSD/$key" ] && { echo "pre-push: ${sha:0:8}: its tested paths passed before" >&2; return 0; }
  if [ "$base" = $Z ] || ! git cat-file -e "$base^{commit}" 2>/dev/null; then
    base=$(git merge-base "$sha" origin/main 2>/dev/null) || base=$(git rev-list --max-parents=0 "$sha" | tail -1)
  fi
  files=$(git -c core.quotePath=false diff --no-renames --name-only "$base" "$sha") || return 1
  host=$(printf '%s\n' "$files" | grep -E '^(src/|test/host-stub/|components/virtual-fat12/|components/INA226_WE/)')
  py=$(printf '%s\n' "$files" | grep -E '^(etc/|test/host_py/|config/|src/|test/host-stub/mppt-sim|website/docs/|main/Kconfig\.projbuild$|sdkconfig\.defaults$|\.github/workflows/python-tests\.yml$)')
  # CI's host-tests paths, narrowed below to the scenarios the change reaches (mppt-sim.sh --affected); the shift
  # sweep: code the wx scenarios exercise, and the sim itself
  sim=$(printf '%s\n' "$files" | grep -E '^(src/|test/host-stub/|config/)')
  [ -z "$PREPUSH_FULL_SIM" ] || sim=${sim:-PREPUSH_FULL_SIM}
  shift=$(printf '%s\n' "$files" | grep -E '^(src/(control|charge|converter|adc|math|sim)/|test/host-stub/(mppt-sim|esp/sim_))')
  grep -q -- '--shift' <(git show "$sha:test/host-stub/mppt-sim.sh" 2>/dev/null) || shift=
  # CI's firmware-build paths that reach the fleet image
  fw=$(printf '%s\n' "$files" | grep -E '^(src/|main/|components/|config/|sdkconfig|partitions[^/]*\.csv$|CMakeLists\.txt$|idf_ext\.py$|etc/rt_callgraph\.py$|\.github/workflows/firmware-build\.yml$)')
  [ -n "$(git ls-tree "$sha" etc/rt_callgraph.py)" ] || fw=
  [ -z "$host$py$sim$fw" ] && return 0
  # the same change passed on an older main: rebased over commits that touch none of its files, keep that pass
  # exact diff hash (patch-id ignores whitespace); untouched files keep their pre-images, so a rebase keeps it
  local pid= ob since d
  d=$(mktemp) && git diff --no-renames --full-index "$base" "$sha" -- . ':(exclude).claude' > "$d" && pid=$(git hash-object "$d"); rm -f "$d"
  if [ -n "$pid" ] && ob=$(cat "$PASSD/p-$pid.$VER" 2>/dev/null) && git merge-base --is-ancestor "$ob" "$base" 2>/dev/null &&
    since=$(git -c core.quotePath=false diff --no-renames --name-only "$ob" "$base") &&
    ! printf '%s\n' "$since" | grep -qFx -f <(printf '%s\n' "$files"); then
    echo "pre-push: ${sha:0:8}: the same change passed on ${ob:0:8}; the $(git rev-list --count "$ob..$base") commit(s) of main since touch none of its files, not rerun" >&2
    return 0
  fi

  eval "$REAP"; git worktree prune
  T=$(mktemp -d "/tmp/prepush-${sha:0:8}-XXXX") || return 1
  CUR=$T
  # the submodules' pinned trees come from a local worktree, the commit with its history through the mirror
  git worktree add -q --detach "$T/wt" "$sha" &&
    { [ ! -x "$T/wt/etc/fetch-submodule-pins.sh" ] || (cd "$T/wt" && etc/fetch-submodule-pins.sh "$sha" etc/fugu etc/idf-devtools components) || :; } &&
    { [ -z "$py" ] || git -C "$T/wt" -c protocol.file.allow=always submodule update -q --init etc/fugu etc/idf-devtools; } &&
    { [ -z "$host" ] || [ -z "$(git -C "$T/wt" ls-tree HEAD components/INA226_WE/INA226_WE)" ] ||
      git -C "$T/wt" -c protocol.file.allow=always submodule update -q --init components/INA226_WE/INA226_WE; } &&
    { [ -z "$fw" ] || git -C "$T/wt" -c protocol.file.allow=always submodule update -q --init --recursive components etc/idf-devtools; } ||
    { echo "pre-push: local checkout of ${sha:0:8} failed" >&2; rc=1; }
  # the sim scenarios the change needs: none when the sim neither compiles nor reads a changed file; all when that
  # cannot be told; the shift sweep takes the wx scenarios of that selection
  if [ $rc = 0 ] && [ -n "$sim" ]; then
    o=$T/wt/test/host-stub/mppt-sim.sh
    if [ -n "$PREPUSH_FULL_SIM" ]; then simlbl="full (PREPUSH_FULL_SIM)"
    elif ! grep -q -- '--affected' "$o" 2>/dev/null; then simlbl="full (no mppt-sim.sh --affected)"
    elif ! o=$(IFS=$'\n'; "$o" --affected $sim); then simlbl="full (selection failed)"
    elif [ -z "$o" ]; then sim= shift=
    else
      simlbl=${o%%$'\n'*} simlbl=${simlbl#\# }
      case $simlbl in full*) ;; *) simsel=$(printf '%s\n' "$o" | tail -n +2 | tr '\n' ' ') ;; esac
    fi
    if [ -n "$shift" ] && [ -n "$simsel" ] && o=$("$T/wt/test/host-stub/mppt-sim.sh" --shift 0 --list) && [ -n "$o" ]; then
      shsel=$(printf '%s\n' $simsel | grep -xF -f <(printf '%s\n' "$o") | tr '\n' ' ')
      [ -n "$shsel" ] || shift=
    fi
  fi
  echo "pre-push: tests for ${sha:0:8} on $H${host:+ (host)}${py:+ (python)}${shift:+ (sim shifts${shsel:+ of $(printf '%s\n' $shsel | grep -c .) wx})}${sim:+, $SH (sim${simlbl:+: $simlbl})}${fw:+, $SH (fleet build)}" >&2
  if [ $rc = 0 ]; then
    # older commits have no --affected: all tests
    sel='$(test/host-stub/host-tests.sh --list)'
    # runtime data (test/host-stub/data, scripts) is not in -MM output: all tests too
    grep -q -- '--affected' "$T/wt/test/host-stub/host-tests.sh" &&
      ! printf '%s\n' "$host" | grep -E '^test/host-stub/' | grep -qvE '\.(h|hpp|c|cpp)$' &&
      sel="\$(test/host-stub/host-tests.sh --affected -j \$OFFLOAD_SLOTS $(printf '%s ' $host))"
    cat > "$T/run.sh" <<EOF
cd '$T/wt' || exit 2
rc=0
if [ -n '${py:+1}' ]; then
  # esp-ota-ble host modules at the pinned version, as CI
  v=\$(awk '/^  esp-ota-ble:/{f=1} f&&/version:/{print \$2; exit}' main/idf_component.yml | tr -d "\\"'")
  e=~/.cache/esp-ota-ble
  exec 9> ~/.cache/prepush.lock; flock 9
  { [ -d \$e ] || git clone -q https://github.com/fl4p/esp-ota-ble.git \$e; } &&
    { git -C \$e cat-file -e "\$v^{commit}" 2>/dev/null || git -C \$e fetch -q --tags origin; } &&
    mkdir -p managed_components/esp-ota-ble && git -C \$e archive "\$v" | tar -x -C managed_components/esp-ota-ble ||
    { echo "esp-ota-ble \$v checkout failed"; exit 2; }
  flock -u 9
  (PATH=~/$N/bin:\$PATH MPLBACKEND=Agg ~/$V/bin/python -m pytest -q -p no:cacheprovider test/host_py etc/test_*.py > ../pytest.log 2>&1
   echo \$? > ../pytest.rc) &
fi
if [ -n '${host:+1}' ]; then
  for c in "\${CXX:-clang++}" "\${CC:-clang}"; do
    command -v "\$c" > /dev/null || { echo "host $H has no \$c: host tests cannot run here (not a test failure)"; rc=1; }
  done
fi
# CI's compiler and C++ library (a header a newer libstdc++ includes indirectly builds here and fails there)
run=
if [ -n '${host:+1}' ] && [ \$rc = 0 ] && [ -n '$HIMG' ]; then
  exec 8> ~/.cache/prepush-img.lock; flock 8
  docker image inspect '$HIMG' > /dev/null 2>&1 ||
    printf 'FROM ubuntu:24.04\\nRUN apt-get update -qq && apt-get install -y -qq clang && rm -rf /var/lib/apt/lists/*\\n' |
      docker build -q -t '$HIMG' - > ../image.log 2>&1 ||
    { echo "no image $HIMG on $H (docker: \$(tail -1 ../image.log)): host tests cannot run here (not a test failure)"; rc=1; }
  flock -u 8
  run="docker run --rm -u \$(id -u):\$(id -g) -v $T:$T -w $T/wt -e OUT=../host $HIMG"
fi
if [ -n '${host:+1}' ] && [ \$rc = 0 ]; then
  s=$sel || { echo "test selection failed"; exit 2; }
  echo "selected:" \$s
  j=\$((OFFLOAD_SLOTS > 1 ? OFFLOAD_SLOTS - 1 : 1))
  [ -z "\$s" ] || OUT=../host \$run test/host-stub/host-tests.sh -j \$j \$s || rc=1
  if [ -x test/host-stub/pmini-tests.sh ]; then
    \$run test/host-stub/pmini-tests.sh > ../pmini.log 2>&1 && echo "PASS pmini-tests" || { echo "FAIL pmini-tests"; rc=1; }
  fi
fi
if [ -n '${shift:+1}' ]; then
  test/host-stub/mppt-sim.sh -j \$OFFLOAD_SLOTS --shift '$SHIFTS' $shsel > ../shift.log 2>&1 && echo "PASS sim shifts $SHIFTS${shsel:+ of $(printf '%s\n' $shsel | grep -c .) wx scenarios}" ||
    { grep -E '^######## .* exit' ../shift.log; echo "FAIL sim shifts: these wx scenarios pass or fail depending on where their events fall on the controller's clock (SIM_TSHIFT)"; rc=1; }
fi
wait
if [ -n '${py:+1}' ]; then
  grep -E '^(FAILED|ERROR)' ../pytest.log; tail -1 ../pytest.log
  [ "\$(cat ../pytest.rc 2>/dev/null)" = 0 ] || { echo "Python tests failed or left no result"; rc=1; }
fi
exit \$rc
EOF
    if ! $SSH "$H" "set -e; mkdir -p .cache; exec 9> .cache/prepush.lock; flock 9
        [ -d $M ] || git init -q --bare $M
        # no ensurepip (Debian/Ubuntu without python3-venv): bootstrap pip from get-pip.py
        [ -f $V/.ok ] || { rm -rf $V; { python3 -m venv $V >/dev/null 2>&1 || { rm -rf $V && python3 -m venv --without-pip $V &&
          curl -fsSL https://bootstrap.pypa.io/get-pip.py | $V/bin/python - -q; }; } &&
          $V/bin/python -m pip install -q pytest rich pyserial numpy && $V/bin/python -c 'import pytest' && touch $V/.ok ||
          { echo \"pre-push: cannot set up the Python venv $V on $H\" >&2; exit 3; }; }
        # node for the JS tests CI runs (ubuntu-latest has it)
        [ -x $N/bin/node ] || { d=https://nodejs.org/dist/latest-v22.x; a=\$(uname -m | sed 's/aarch64/arm64/;s/x86_64/x64/')
          f=\$(curl -fsSL \$d/SHASUMS256.txt | grep -o \"node-v[0-9.]*-linux-\$a.tar.xz\" | head -1)
          curl -fsSL \$d/\$f -o .cache/\$f && (cd .cache && curl -fsSL \$d/SHASUMS256.txt | grep \" \$f\\\$\" | sha256sum -c -) &&
          rm -rf $N && mkdir -p $N && tar -xJf .cache/\$f -C $N --strip-components=1; rm -f .cache/\$f; }
        [ -x $N/bin/node ]
        $REAP; git -C $M worktree prune
        for b in \$(git -C $M for-each-ref --format='%(refname:short)' refs/heads/prepush-); do
          [ -d /tmp/\$b ] || git -C $M branch -qD \$b; done
        mkdir -p '$T'" ||
      ! git push -q --no-verify "$H:$M" "+$sha:refs/heads/${T#/tmp/}" ||
      ! $SSH "$H" "git -C $M worktree add -q --detach '$T/wt' $sha" ||
      ! rsync -a "$T/run.sh" "$H:$T/" ||
      { [ -n "$py" ] && ! rsync -a --exclude .git "$T/wt/etc/fugu" "$T/wt/etc/idf-devtools" "$H:$T/wt/etc/"; } ||
      { [ -n "$host" ] && [ -d "$T/wt/components/INA226_WE" ] &&
        ! rsync -a --exclude .git "$T/wt/components/INA226_WE" "$H:$T/wt/components/"; }; then
      echo "pre-push: cannot set up the tree on $H" >&2; rc=1
    else
      if [ -n "$sim$fw" ]; then
        # one copy on $SH for both: the sim reads src, test and config (as offload build-sim), the build all but docs
        if [ -n "$fw" ]; then stage=(--exclude=.git --exclude=/website --exclude=/doc "$T/wt/")
          fleet_ci "$sha"
          cat > "$T/fw.sh" <<EOF
[ -n '$FDEF' ] || { echo "cannot read CI's fleet build and checks from .github/workflows/firmware-build.yml"; exit 2; }
mkdir -p ~/.cache/prepush-fw && exec 9> ~/.cache/prepush-fw.lock && flock 9 && cd ~/.cache/prepush-fw || exit 2
# by checksum, without times: unchanged files keep their mtime and the build stays incremental
rsync -rlc --delete --exclude=/build/ --exclude=/managed_components/ '$T/wt/' tree/ && cd tree || exit 2
# export.sh looks for an env of the default python3 and returns 0 without one: take the installed env
for e in ~/.espressif/python_env/idf6.0_py*_env; do [ -x "\$e/bin/python" ] && export IDF_PYTHON_ENV_PATH=\$e; done
. ${PREPUSH_IDF:-~/esp/idf6.0.3}/export.sh > /dev/null 2>&1
idf.py --version 2>/dev/null | grep -q 'v6\.0\.3' || { echo "no usable ESP-IDF 6.0.3 at ${PREPUSH_IDF:-~/esp/idf6.0.3} on $SH"; exit 2; }
# an existing sdkconfig wins over changed defaults; an ELF of another project name must not be checked
rm -f build/ci/sdkconfig build/ci/*.elf
IDF_TARGET=esp32s3 idf.py -B build/ci -DSDKCONFIG=build/ci/sdkconfig "-DSDKCONFIG_DEFAULTS=$FDEF" \\
  reconfigure build > '$T/fw.log' 2>&1 || { grep -m20 -iE 'error|failed' '$T/fw.log'; echo "fleet build failed"; exit 1; }
# CI's fleet checks
rc=0
python etc/rt_callgraph.py check build/ci/fugu-firmware.elf --baseline main/rt_reach.baseline || { echo "FAIL RT path guard"; rc=1; }
xtensa-esp32s3-elf-nm build/ci/fugu-firmware.elf > build/ci/nm.txt || rc=1
! grep -wE '$FTLS' build/ci/nm.txt || { echo "FAIL fleet image links the mbedTLS client"; rc=1; }
l=0; python etc/idf-devtools/image_layout.py build/ci $FSLK || l=\$?
[ \$l -le 1 ] || { echo "FAIL layout"; rc=1; }
[ -z '$FLAY' ] || python etc/idf-devtools/image_layout.py build/ci $FLAY || { echo "FAIL fleet layout"; rc=1; }
exit \$rc
EOF
        else stage=("$T/wt/src" "$T/wt/test" "$T/wt/config"); fi
        if $SSH "$SH" "mkdir -p '$T/wt'" > "$T/stage.log" 2>&1 &&
          { rsync -a "${stage[@]}" "$SH:$T/wt/" || { sleep 5; rsync -a "${stage[@]}" "$SH:$T/wt/"; }; } >> "$T/stage.log" 2>&1 &&
          { [ -z "$fw" ] || rsync -a "$T/fw.sh" "$SH:$T/"; } >> "$T/stage.log" 2>&1; then
          if [ -n "$sim" ]; then
            "$OFFLOAD" hold --tag "prepush-${sha:0:8}-sim" -n $([ -n "$fw" ] && echo 10 || echo 14) --host "$SH" -- "$OFFLOAD" rsh -- \
              "cd '$T/wt' && test/host-stub/mppt-sim.sh -j \$OFFLOAD_SLOTS $simsel > ../sim.log 2>&1" > "$T/sim-remote.log" 2>&1 &
            simpid=$!
          fi
          if [ -n "$fw" ]; then
            "$OFFLOAD" hold --tag "prepush-${sha:0:8}-fw" -n $([ -n "$sim" ] && echo 4 || echo 14) --host "$SH" -- "$OFFLOAD" rsh -- \
              "bash '$T/fw.sh'" > "$T/fw-remote.log" 2>&1 &
            fwpid=$!
          fi
        else
          tail -5 "$T/stage.log" >&2; echo "pre-push: cannot copy the tree to $SH" >&2; rc=1
        fi
      fi
      if [ -n "$host$py$shift" ]; then
        "$OFFLOAD" hold --tag "prepush-${sha:0:8}" -n $([ -n "$shift" ] && echo 16 || echo 8) --host "$H" -- \
          "$OFFLOAD" rsh -- "bash '$T/run.sh'" > "$T/remote.log" 2>&1 || rc=1
        grep -vE '^(PASS|XFAIL) ' "$T/remote.log" >&2
        [ $rc = 0 ] || rsync -a "$H:$T/host" "$H:$T/pytest.log" "$H:$T/pmini.log" "$H:$T/shift.log" "$T/" 2>/dev/null
      fi
      if [ -n "$simpid" ]; then
        wait $simpid; src=$?; simpid=
        if [ $src = 0 ]; then echo "PASS mppt-sim on $SH: $simlbl" >&2
        else
          rsync -a "$SH:$T/sim.log" "$T/" 2>/dev/null
          { grep -E '^######## .* exit' "$T/sim.log" 2>/dev/null || tail -5 "$T/sim-remote.log"; echo "FAIL mppt-sim on $SH: $simlbl"; } >&2
          rc=1
        fi
      fi
      if [ -n "$fwpid" ]; then
        wait $fwpid; src=$?; fwpid=
        if [ $src = 0 ]; then echo "PASS fleet build + RT path guard on $SH" >&2
        else
          rsync -a "$SH:$T/fw.log" "$T/" 2>/dev/null
          { cat "$T/fw-remote.log"; echo "FAIL fleet build checks on $SH"; } >&2
          rc=1
        fi
      fi
    fi
  fi
  cleanup
  if [ $rc = 0 ]; then rm -rf "$T"; mkdir -p "$PASSD" && touch "$PASSD/$key" && { [ -z "$pid" ] || echo "$base" > "$PASSD/p-$pid.$VER"; }
    find "$PASSD" -type f -mtime +7 -delete 2>/dev/null; else echo "pre-push: ${sha:0:8} failed, logs in $T (skip once: SKIP_PREPUSH_TESTS=1)" >&2; fi
  return $rc
}

if [ $MODE = check ]; then
  git fetch -q origin main || { echo "pre-push --check: fetch failed" >&2; exit 1; }
  sha=$(git rev-parse --verify "$REV^{commit}") || exit 1
  check "$sha" "$(git rev-parse origin/main)"; exit
fi
rc=0
while read -r lref lsha rref rsha; do
  [ "$rref" = refs/heads/main ] && [ "$lsha" != $Z ] || continue
  check "$lsha" "$rsha" || rc=1
done
exit $rc
