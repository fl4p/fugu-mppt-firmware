#!/bin/bash
# Fetch submodule pins of REV that the main checkout's module store lacks: worktrees clone submodules from it.
# usage: etc/fetch-submodule-pins.sh REV [PATH...]   (PATH limits to those submodules and their nested ones)
# Prints one warning per pin it cannot fetch (the fallback full fetch may move the store's remote-tracking refs).
# Exit 0 unless the repository is unreadable; a REV without .gitmodules has nothing to fetch.
set -u
rev=${1:?usage: fetch-submodule-pins.sh REV [PATH...]}; shift
common=$(git rev-parse --path-format=absolute --git-common-dir) || exit 1
git --git-dir="$common" config -z --blob "$rev:.gitmodules" --get-regexp '^submodule\..*\.path$' 2>/dev/null |
while IFS= read -r -d '' entry; do
    key=${entry%%$'\n'*} path=${entry#*$'\n'}
    if [ $# -gt 0 ]; then
        hit=; for p; do case $path in "$p" | "$p"/*) hit=1 ;; esac; done
        [ -n "$hit" ] || continue
    fi
    name=${key#submodule.}; name=${name%.path}
    gd=$common/modules/$name
    [ -d "$gd" ] || continue
    sha=$(git --git-dir="$common" rev-parse -q --verify "$rev:$path") || continue
    git --git-dir="$gd" cat-file -e "$sha^{commit}" 2>/dev/null && continue
    git --git-dir="$gd" fetch -q origin "$sha" 2>/dev/null || git --git-dir="$gd" fetch -q origin 2>/dev/null || true
    git --git-dir="$gd" cat-file -e "$sha^{commit}" 2>/dev/null ||
        echo "fetch-submodule-pins: $path: pin ${sha:0:8} not fetchable into $gd" >&2
done
exit 0
