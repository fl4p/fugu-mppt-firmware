#!/bin/bash
# Commit files onto origin/main without touching the shared checkout's index or HEAD, build the docs from
# that commit in a clean worktree, push by sha and wait for the Docs deploy.
#
#   etc/docs-publish.sh -m MSG [-n] [--no-build] [--build-host HOST] [--no-wait] [--force] PATH... [--from SRC=PATH]... [--rm PATH]...
#
# --build-host builds on HOST over ssh instead of here (e.g. pgx93 while the Mac is busy): the commit goes there as a
# one-commit repo (page dates read as now), node_modules are cached per package-lock in HOST's ~/.cache/docs-publish-nm, node from ~/.cache/prepush-node/bin.
#
# PATH is repo-relative; its content comes from the working file, or from SRC with --from. Name a path
# once, as PATH or as a --from target. Use --from when the working file also holds someone else's
# uncommitted edits: copy origin's version, edit it, publish the copy. Refuses content equal to origin,
# and content that lacks changes origin made since this checkout's merge-base with it (a stale base);
# --force overrides that when the content changes the same lines on purpose. --rm deletes PATH (it must exist on
# origin), e.g. a page merged into another. -n builds but does not push.
# A push that loses a race re-commits onto the new origin/main and rebuilds only when that moved the site inputs
# or deleted/renamed a file. The deploy wait polls `gh run list` DOCS_PUBLISH_WAIT_TRIES times (default 60) every DOCS_PUBLISH_WAIT_SLEEP s (20).
set -u
top=$(git rev-parse --show-toplevel) || exit 2

msg="" dry=0 build=1 wait=1 force=0 host=""
paths=() srcs=() rms=()
abs() { case "$1" in /*) echo "$1" ;; *) echo "$PWD/$1" ;; esac; }
norm() { local p=$1; while [ "${p#./}" != "$p" ]; do p=${p#./}; done; echo "$p" | tr -s /; }
while [ $# -gt 0 ]; do
  case "$1" in
    -m) msg="$2"; shift 2 ;;
    -n|--dry-run) dry=1; shift ;;
    --no-build) build=0; shift ;;
    --build-host) host="${2:-}"; case "$host" in ""|-*) echo "--build-host needs a host" >&2; exit 2 ;; esac; shift 2 ;;
    --no-wait) wait=0; shift ;;
    --force) force=1; shift ;;
    --from) paths+=("$(norm "${2#*=}")"); srcs+=("$(abs "${2%%=*}")"); shift 2 ;;
    --rm) rms+=("$(norm "$2")"); shift 2 ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    -*) echo "unknown option $1" >&2; exit 2 ;;
    *) paths+=("$(norm "$1")"); srcs+=("$top/$1"); shift ;;
  esac
done
[ -n "$msg" ] && [ $((${#paths[@]} + ${#rms[@]})) -gt 0 ] || { sed -n '2,17p' "$0"; exit 2; }
dup=$(printf '%s\n' ${paths[@]+"${paths[@]}"} ${rms[@]+"${rms[@]}"} | sort | uniq -d | paste -sd ' ' -)
[ -z "$dup" ] || { echo "path given more than once (as PATH, --from target or --rm): $dup" >&2; exit 2; }
cd "$top" || exit 2

tmp=$(mktemp -d /tmp/docs-publish.XXXX)
trap 'git worktree remove --force "$tmp/wt" >/dev/null 2>&1; rm -rf "$tmp"' EXIT

git fetch -q origin || { echo "fetch failed" >&2; exit 1; }
mb=$(git merge-base HEAD origin/main) || { echo "no merge-base of HEAD and origin/main" >&2; exit 1; }

# per-file checks against origin and the merge-base
bad=0
for p in ${rms[@]+"${rms[@]}"}; do
  [ "$(git cat-file -t "origin/main:${p}" 2>/dev/null)" = blob ] || { echo "$p: --rm needs a file on origin/main" >&2; bad=1; continue; }
  echo "$p: delete"
done
for i in ${paths[@]+"${!paths[@]}"}; do
  p=${paths[$i]} s=${srcs[$i]}
  [ -f "$s" ] || { echo "$p: no such file $s" >&2; bad=1; continue; }
  git show "origin/main:${p}" > "$tmp/o" 2>/dev/null || : > "$tmp/o"
  if cmp -s "$s" "$tmp/o"; then echo "$p: same as origin/main, nothing to publish" >&2; bad=1; continue; fi
  git show "${mb}:${p}" > "$tmp/b" 2>/dev/null || : > "$tmp/b"
  if ! cmp -s "$tmp/b" "$tmp/o"; then
    # 3-way: origin's changes since the merge-base must already be in the content
    git merge-file -p "$s" "$tmp/b" "$tmp/o" > "$tmp/m" 2>/dev/null
    rc=$?
    stale=0
    if [ $rc -gt 127 ]; then
      echo "$p: stale check failed (git merge-file rc=$rc)" >&2; bad=1
    elif [ $rc = 0 ]; then
      cmp -s "$tmp/m" "$s" || { stale=1; why="lacks"; }
    else
      # overlap: origin's changes outside the conflicting hunks must still be in the content
      git merge-file -p --ours "$s" "$tmp/b" "$tmp/o" > "$tmp/m" 2>/dev/null
      if ! cmp -s "$tmp/m" "$s"; then
        stale=1; why="lacks"
      elif [ -s "$tmp/b" ]; then
        # in the conflicting hunks: stale if the content is closer to the base than to origin
        d_o=$(git diff --no-index --numstat "$tmp/o" "$s" | awk '{n += $1 + $2} END {print n + 0}')
        d_b=$(git diff --no-index --numstat "$tmp/b" "$s" | awk '{n += $1 + $2} END {print n + 0}')
        [ "$d_o" -lt "$d_b" ] || { stale=1; why="changes the same lines as"; }
      fi
    fi
    if [ $stale = 1 ]; then
      echo "$p: $why changes origin/main made since this checkout's base (stale base?)." >&2
      echo "  copy origin's version (git show origin/main:$p > /tmp/x), re-apply your edit there and" >&2
      echo "  publish with --from /tmp/x=$p; --force if the overlap is intended" >&2
      [ $force = 1 ] || bad=1
    fi
  fi
  [ "$s" = "$top/$p" ] && ! git diff --quiet HEAD -- "$p" 2>/dev/null && [ -x ~/dev/bin/who-touched ] &&
    ~/dev/bin/who-touched "$p" --since 24h 2>/dev/null | grep -v '^no edits' | sed "s|^|  $p: |" | head -5
  echo "$p: $(git diff --no-index --numstat "$tmp/o" "$s" | awk '{print "+"$1" -"$2}') vs origin/main"
done
[ $bad = 0 ] || exit 1

mode_of() { # executable if it is on origin or the source is, else 100644
  local m
  m=$(git ls-tree origin/main -- "$1" | awk '{print $1}')
  if [ "$m" = 100755 ] || [ -x "$2" ]; then echo 100755; else echo 100644; fi
}

mkcommit() { # $1 = parent
  export GIT_INDEX_FILE="$tmp/index"
  rm -f "$GIT_INDEX_FILE"
  git read-tree "$1" || return 1
  for p in ${rms[@]+"${rms[@]}"}; do
    git update-index --force-remove -- "$p" || return 1
  done
  for i in ${paths[@]+"${!paths[@]}"}; do
    git update-index --add --cacheinfo "$(mode_of "${paths[$i]}" "${srcs[$i]}"),$(git hash-object -w "${srcs[$i]}"),${paths[$i]}" ||
      return 1
  done
  local tree; tree=$(git write-tree) || return 1
  [ "$tree" != "$(git rev-parse "$1^{tree}")" ] || { echo "commit would change nothing" >&2; unset GIT_INDEX_FILE; return 1; }
  git commit-tree "$tree" -p "$1" -m "$msg"
  local rc=$?; unset GIT_INDEX_FILE; return $rc
}

remote_build() { # $1 = commit; build on $host, log to $tmp/build.log
  git archive --format=tar "$1" | ssh -o BatchMode=yes -- "$host" '
    set -e
    d=$(mktemp -d /tmp/docs-publish.XXXX); c="$HOME/.cache/docs-publish-nm"; trap "rm -rf $d $c/*.tmp.$$" EXIT
    tar -x -C "$d"
    git -C "$d" init -q
    git -C "$d" add -A -f
    git -C "$d" -c user.name=b -c user.email=b@b commit -qm b  # last-update dates
    [ -d "$HOME/.cache/prepush-node/bin" ] && export PATH="$HOME/.cache/prepush-node/bin:$PATH"
    cd "$d/website"
    key=$( (node -v; cat package-lock.json package.json) | sha256sum | cut -c1-16)
    nm="$c/$key"
    if [ ! -d "$nm/node_modules" ]; then
      npm ci --no-audit --no-fund
      mkdir -p "$nm.tmp.$$" && cp -a node_modules "$nm.tmp.$$/" && mv -T "$nm.tmp.$$" "$nm" 2>/dev/null || rm -rf "$nm.tmp.$$"
    else
      cp -al "$nm/node_modules" . 2>/dev/null || { rm -rf node_modules; cp -a "$nm/node_modules" .; }
      touch "$nm"
    fi
    ls -dt "$c"/*/ 2>/dev/null | grep -v "\.tmp\." | tail -n +3 | xargs -r rm -rf  # keep the 2 newest keys
    npx docusaurus build --out-dir "$d/site"
  ' > "$tmp/build.log" 2>&1
  local rc=("${PIPESTATUS[@]}")
  [ "${rc[1]}" = 0 ] || return "${rc[1]}"
  return "${rc[0]}"
}

build_site() { # $1 = commit
  [ $build = 1 ] || return 0
  if [ -n "$host" ]; then
    remote_build "$1"
    local rc=$?
    cp "$tmp/build.log" /tmp/docs-publish-build.log
    if [ $rc != 0 ]; then echo "docs build on $host failed (rc=$rc), log: /tmp/docs-publish-build.log" >&2; tail -20 /tmp/docs-publish-build.log >&2; return 1; fi
    grep -i 'warn' /tmp/docs-publish-build.log | grep -v -e ExperimentalWarning -e trace-warnings -e 'npm warn' | head -10
    echo "docs build ok on $host ($(git rev-parse --short "$1"))"
    return 0
  fi
  git worktree add -q --detach "$tmp/wt" "$1" || return 1
  # a copy, not symlinks: symlinked node_modules resolve back into this checkout and build its sources
  cp -c -R website/node_modules "$tmp/wt/website/" 2>/dev/null || cp -R website/node_modules "$tmp/wt/website/" || return 1
  (cd "$tmp/wt/website" && npx docusaurus build --out-dir "$tmp/site" > "$tmp/build.log" 2>&1)
  local rc=$?
  cp "$tmp/build.log" /tmp/docs-publish-build.log
  git worktree remove --force "$tmp/wt"
  rm -rf "$tmp/site"
  if [ $rc != 0 ]; then echo "docs build failed (rc=$rc), log: /tmp/docs-publish-build.log" >&2; tail -20 /tmp/docs-publish-build.log >&2; return 1; fi
  grep -i 'warn' /tmp/docs-publish-build.log | grep -v -e ExperimentalWarning -e trace-warnings | head -10
  echo "docs build ok ($(git rev-parse --short "$1"))"
}

base=$(git rev-parse origin/main)
new=$(mkcommit "$base") || { echo "commit failed" >&2; exit 1; }
git diff --stat "$base" "$new"
build_site "$new" || exit 1

if [ $dry = 1 ]; then
  [ $build = 1 ] && echo "dry run: built $new, not pushed" || echo "dry run: committed $new (not built), not pushed"
  exit 0
fi

# what the site build reads; a retry rebuilds only when origin/main moved these (or deleted/renamed/retyped a file a link may name)
site=(website etc/config-tool/shared-mqtt.js etc/config-tool/mqtt-worker.js etc/config-tool/conf-editor.html etc/config-tool/dashboard.html etc/config-tool/teledec.js
  etc/config-tool/pmini.js etc/config-tool/fugu-link.js etc/config-tool/setup.html .github/workflows/docs.yml)
pushed=0
for try in 1 2 3 4 5; do
  if git push -q origin "$new:refs/heads/main" 2>"$tmp/push.err"; then echo "pushed $new"; pushed=1; break; fi
  sleep $((try * 2))
  if git fetch -q origin; then
    git merge-base --is-ancestor "$new" origin/main && { echo "pushed $new (push reported an error, but it landed)"; pushed=1; break; }
  else
    continue
  fi
  [ $try = 5 ] && break
  over=$(git diff --name-only "$base" origin/main -- ${paths[@]+"${paths[@]}"} ${rms[@]+"${rms[@]}"})
  [ -z "$over" ] || { echo "origin/main changed these files meanwhile, re-check them: $over" >&2; exit 1; }
  old=$base base=$(git rev-parse origin/main)
  new=$(mkcommit "$base") || exit 1
  if [ $build = 1 ] && git diff --quiet "$old" "$base" -- "${site[@]}" &&
     gone=$(git diff --name-only --diff-filter=DRT "$old" "$base") && [ -z "$gone" ]; then
    echo "origin/main moved without site changes: $new not rebuilt"
  else
    build_site "$new" || exit 1
  fi
done
[ $pushed = 1 ] || { echo "push failed:" >&2; cat "$tmp/push.err" >&2; exit 1; }

[ $wait = 1 ] || exit 0
git diff --quiet "$base" "$new" -- "${site[@]}" && { echo "no docs paths changed, no deploy to wait for"; exit 0; }
tries=${DOCS_PUBLISH_WAIT_TRIES:-60} nap=${DOCS_PUBLISH_WAIT_SLEEP:-20}
for i in $(seq 1 "$tries"); do
  git fetch -q origin 2>/dev/null
  # newest run that contains the commit; a cancelled run means a newer one superseded it
  runs=$(gh run list --workflow Docs -L 10 --json headSha,status,conclusion 2>"$tmp/gh.err") || {
    ghfail=$((${ghfail:-0} + 1)); st="gh run list failed ($ghfail x): $(head -c 200 "$tmp/gh.err" | tr "\n" " ")"; sleep "$nap"; continue; }
  st=$(python3 -c '
import json, subprocess, sys
try: runs = [(r["headSha"], r["status"], r["conclusion"]) for r in json.loads(sys.argv[2])]
except Exception: sys.exit(1)
for sha, status, concl in runs:
    if subprocess.run(["git", "merge-base", "--is-ancestor", sys.argv[1], sha], stderr=subprocess.DEVNULL).returncode == 0:
        print(status, concl, sha[:8]); break
' "$new" "$runs") || st="unreadable gh output: $(printf '%s' "$runs" | head -c 200)"
  case "$st" in
    "completed success"*) echo "deployed: $st"; exit 0 ;;
    "completed cancelled"*) ;;
    completed*) echo "deploy failed: $st" >&2; exit 1 ;;
  esac
  sleep "$nap"
done
echo "deploy not confirmed after $((tries * nap)) s: ${st:-no run yet}" >&2; exit 1
