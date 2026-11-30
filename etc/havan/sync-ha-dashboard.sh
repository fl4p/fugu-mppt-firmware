#!/bin/bash
# Copy the browser tools (same file list as the docs site, website/scripts/copy-tools.mjs) from a git rev to
# Home Assistant's /local/fugu/ on havan, then check that HA serves each file byte for byte.
#   etc/havan/sync-ha-dashboard.sh [-n] [REV]    REV default origin/main (fetched); -n: compare only
set -euo pipefail
HOST=${HA_SYNC_HOST:-havan-ts}
DIR=${HA_SYNC_DIR:-/var/lib/homeassistant/homeassistant/www/fugu}
URL=${HA_SYNC_URL:-http://localhost/local/fugu}
dry=0
[ "${1:-}" = "-n" ] && { dry=1; shift; }
rev=${1:-origin/main}
cd "$(git rev-parse --show-toplevel)"
[ "$rev" = origin/main ] && git fetch -q origin main

files=$(git show "${rev}:website/scripts/copy-tools.mjs" | sed -n "s/^const files = \[\(.*\)\];.*/\1/p" | tr -d "' " | tr , ' ')
[ -n "$files" ] || { echo "sync-ha-dashboard: no file list in copy-tools.mjs at $rev" >&2; exit 2; }
for f in $files; do
  case $f in *[!A-Za-z0-9._-]*) echo "sync-ha-dashboard: unexpected file name '$f'" >&2; exit 2;; esac
done

tmp=$(mktemp -d) rdir=
trap 'rm -rf "$tmp"; [ -z "$rdir" ] || ssh "$HOST" "rm -rf $rdir"' EXIT
for f in $files; do git show "${rev}:etc/config-tool/${f}" > "$tmp/$f"; done
(cd "$tmp" && shasum -a 256 $files) > "$tmp/want.sha"

served() {  # sha256 of each file as HA serves it ("missing" on an HTTP error)
  ssh "$HOST" "for f in $files; do h=\$(curl -sf '$URL/'\$f | sha256sum | cut -d' ' -f1) && curl -sfo /dev/null '$URL/'\$f || h=missing; echo \"\$h  \$f\"; done"
}

if [ $dry = 0 ]; then
  rdir=$(ssh "$HOST" mktemp -d)
  scp -q $(for f in $files; do echo "$tmp/$f"; done) "$HOST:$rdir/"
  ssh "$HOST" "cd $rdir && sudo -n install -m 644 -o root -g root $files '$DIR/'"
fi

served > "$tmp/have.sha"
rc=0
for f in $files; do
  want=$(grep "  $f\$" "$tmp/want.sha" | cut -d' ' -f1 || true)
  have=$(grep "  $f\$" "$tmp/have.sha" | cut -d' ' -f1 || true)
  if [ "$want" = "$have" ]; then echo "ok        $f"; else echo "DIFFERS   $f (served: ${have:0:12})"; rc=1; fi
done
echo "rev $(git rev-parse --short "$rev"), $( [ $dry = 1 ] && echo 'compare only' || echo installed) on $HOST:$DIR"
exit $rc
