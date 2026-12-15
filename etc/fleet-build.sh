#!/usr/bin/env bash
# Build the fry/flat production image (sdkconfig.d/fleet, ESP-IDF 6.0.3) of a commit in a clean, reused
# detached worktree, so no uncommitted edit of the main checkout ships.
#   etc/fleet-build.sh [git-rev]      default HEAD of the main checkout, refused when behind origin/main
# Env: FLEET_WT  worktree (default <main checkout>/../fugu-fleet-wt), build dir build/fleet inside it.
#      FLEET_LOCK_WAIT  seconds to queue for lock.sh lock fleet-wt (default 1800); no lock.sh = unlocked.
# Prints the .bin path, version and sha256; feed it to `etc/ota_mqtt.py --bin <path>`. A copy that the next
# build does not overwrite (bin, elf, <name>.sdkconfig.json sidecar) goes to <main checkout>/build/fleet-keep/<version>-<sha8>/.
# The ELF also goes into the ELF archive (no flash row), so a core of the image decodes however it is flashed;
# a failed store exits 1, and so does an image without CONFIG_BOOTGUARD_ENABLE (esp-bootguard not found).
set -eu
etc=$(cd "$(dirname "$0")" && pwd)
main=$(git -C "$(dirname "$0")" rev-parse --path-format=absolute --git-common-dir)
main=$(dirname "$main")
wt=${FLEET_WT:-$(dirname "$main")/fugu-fleet-wt}
rev=$(git -C "$main" rev-parse --verify "${1:-HEAD}^{commit}")

# HEAD behind origin/main is refused (build origin/main, or name the rev); a named older rev only warns
if [ -z "${FLEET_BUILD_LOCKED:-}" ]; then
    strict=; [ -n "${1:-}" ] || strict=--strict
    python3 "$(dirname "$0")/checkout_fresh.py" rev --repo "$main" $strict "$rev" || exit $?
fi

# one build at a time in the shared worktree: queue on lock fleet-wt (up to FLEET_LOCK_WAIT s)
lk=${LOCK_SH:-$HOME/bin/lock.sh}
if [ -z "${FLEET_BUILD_LOCKED:-}" ] && [ -x "$lk" ]; then
    FLEET_BUILD_LOCKED=1 AGENT_LOCK_OWNER_PID=$$ exec "$lk" run fleet-wt "fleet-build ${rev:0:8}" --timeout "${FLEET_LOCK_WAIT:-1800}" \
        -- "$0" "$rev"
fi

[ -e "$wt/.git" ] || git -C "$main" worktree add -q --detach "$wt" "$rev"
git -C "$wt" checkout -q -f --detach "$rev"
git -C "$wt" clean -q -ffd
# worktrees may clone submodules from the main checkout's module store: fetch a pin it lacks there from upstream
git -C "$main" config --blob "$rev:.gitmodules" --get-regexp '^submodule\..*\.path$' | while read -r key path; do
    name=${key#submodule.}; name=${name%.path}
    gd=$main/.git/modules/$name
    url=$(git -C "$main" config "submodule.$name.url" || true)
    [ -d "$gd" ] && [ -d "$url" ] && [ "$(cd "$url" && pwd -P)" = "$(cd "$gd" && pwd -P)" ] || continue
    sha=$(git -C "$main" rev-parse -q --verify "$rev:$path") || continue
    git --git-dir="$gd" cat-file -e "$sha^{commit}" 2>/dev/null && continue
    git --git-dir="$gd" fetch -q origin "$sha" 2>/dev/null || git --git-dir="$gd" fetch -q origin || true
    git --git-dir="$gd" cat-file -e "$sha^{commit}" 2>/dev/null ||
        echo "fleet-build: $path: pin ${sha:0:8} not fetchable into $gd" >&2
done
git -C "$wt" -c protocol.file.allow=always submodule update -q --init --recursive --force
git -C "$wt" submodule -q foreach --recursive 'git clean -q -ffd'
dirt=$(git -C "$wt" status --porcelain --ignore-submodules=none)
if [ -n "$dirt" ]; then
    echo "fleet-build: $wt is dirty after checkout of ${rev:0:8}:" >&2
    echo "$dirt" >&2
    exit 1
fi

# a cached sdkconfig would override a changed fleet fragment/defaults
rm -f "$wt/build/fleet/sdkconfig" "$wt/build/fleet/sdkconfig.fugu-baseline"
frag=sdkconfig.d/fleet; [ -e "$wt/$frag" ] || frag=sdkconfig.fleet
(
    cd "$wt"
    # keep the python env build/fleet was configured with: another caller's PATH picks another one
    py=$(sed -n 's#^PYTHON:UNINITIALIZED=\(.*\)/bin/python$#\1#p' build/fleet/CMakeCache.txt 2>/dev/null || :)
    case "$py" in */idf6.0_py*) [ -x "$py/bin/python" ] && export IDF_PYTHON_ENV_PATH=$py ;; esac
    . ./idf-export.sh esp32s3 >/dev/null
    idf.py -B build/fleet -DSDKCONFIG=build/fleet/sdkconfig \
        -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;$frag" build
)

# fleet images carry the bootguard app component: without it the fleet bootloader counts every restart
if ! python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); import ota_common as o
p = o.fleet_image_problems(sys.argv[2]); [print(x, file=sys.stderr) for x in p]; sys.exit(bool(p))' \
        "$etc" "$wt/build/fleet/config/sdkconfig.json"; then
    echo "fleet-build: refusing the image of ${rev:0:8} (above); is esp-bootguard where CMakeLists.txt looks?" >&2
    exit 1
fi

bin=$wt/build/fleet/fugu-firmware.bin
ver=$(python3 - "$bin" <<'EOF'
import struct, sys
d = open(sys.argv[1], 'rb').read(0x200)
o = d.find(struct.pack('<I', 0xABCD5432))
print(d[o + 0x10:o + 0x30].split(b'\0')[0].decode() if o >= 0 else '?')
EOF
)
sha=$(shasum -a 256 "$bin" | cut -d' ' -f1)
echo "fleet-build: commit $rev"
echo "bin     $bin"
echo "version $ver"
echo "sha256  $sha"
python3 "$wt/etc/idf-devtools/image_layout.py" "$wt/build/fleet" | sed 's/^/layout  /'
case $ver in *dirty*) echo "fleet-build: version is -dirty, the build modified tracked files:" >&2
    git -C "$wt" status --porcelain --ignore-submodules=none >&2; exit 1 ;; esac
# stable copy (the shared build dir is rebuilt by the next session): bin, elf, config sidecar; newest 12 kept
keep=$main/build/fleet-keep/$ver-${sha:0:8}
mkdir -p "$keep"
cp "$bin" "$keep/fugu-firmware.bin"
cp "$wt/build/fleet/fugu-firmware.elf" "$keep/fugu-firmware.elf"
python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); import ota_common as o; o.write_build_config_sidecar(sys.argv[2], sys.argv[3])' \
    "$wt/etc" "$keep/fugu-firmware.bin" "$wt/build/fleet/config/sdkconfig.json"
touch "$keep"
# the invoking checkout's archiver (current flags); a worktree without submodules uses the built revision's
arch=$etc/idf-devtools/elf_archive.py; [ -f "$arch" ] || arch=$wt/etc/idf-devtools/elf_archive.py
if ! python3 "$arch" store --bin "$keep/fugu-firmware.bin" \
        --elf "$keep/fugu-firmware.elf" --foreground; then
    echo "fleet-build: ERROR the ELF of $ver is not in the ELF archive, a coredump of it will not decode ($keep)" >&2
    exit 1
fi
ls -1dt "$main"/build/fleet-keep/*/ | tail -n +13 | while read -r d; do rm -rf "$d"; done
echo "keep    $keep/fugu-firmware.bin"
