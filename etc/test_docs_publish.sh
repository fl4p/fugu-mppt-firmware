#!/bin/bash
# Hermetic tests for etc/docs-publish.sh in a scratch repo (dry runs, no docs build). DOCS_PUBLISH=<path> tests another copy.
S=${DOCS_PUBLISH:-$(cd "$(dirname "$0")" && pwd)/docs-publish.sh}
fails=0
T=$(mktemp -d /tmp/dpt.XXXX); cd "$T" || exit 1
git init -q --bare -b main origin.git; git init -q -b main w; cd w; git remote add origin ../origin.git
git config user.email t@t; git config user.name t
seq 1 20 > a.txt; cp a.txt b.txt; cp a.txt c.txt; git add .; git commit -qm base; git push -q origin HEAD:main
git clone -q -b main ../origin.git ../o; cd ../o; git config user.email t@t; git config user.name t
sed -i '' 's/^10$/ten/; s/^2$/two/' a.txt; sed -i '' 's/^10$/ten/' b.txt; seq 100 130 > new.txt; git add .; git commit -qm o; git push -q origin HEAD:main
cd ../w; git fetch -q origin
run() { local want=$1; shift; out=$("$S" -m t -n --no-build "$@" 2>&1); rc=$?; 
  if { [ $want = ok ] && [ $rc = 0 ]; } || { [ $want = refuse ] && [ $rc != 0 ]; }; then echo "PASS $want: $*"; else fails=$((fails+1)); echo "FAIL $want (rc=$rc): $*"; echo "$out" | sed 's/^/    /'; fi; }
# T1 stale: lacks origin's change
seq 1 20 | sed 's/^1$/one/' > a.txt; run refuse a.txt
# T2 fresh: origin + edit
git show origin/main:a.txt | sed 's/^1$/one/' > a.txt; run ok a.txt
# T4 (finding 1): conflict on line 2, but reverts origin's line 10
seq 1 20 | sed 's/^2$/TWO/' > a.txt; run refuse a.txt
# T5 stale overlap: same line as origin, rest base, closer to base
seq 1 20 | sed 's/^10$/TEN/' > b.txt; run refuse b.txt
# T5b same, --force
run ok --force b.txt
# T6 (finding 3): file new on origin since merge-base, big rewrite
seq 500 540 > new.txt; run ok new.txt
# T3 relative --from from subdir
git checkout -q -- a.txt b.txt; mkdir -p sub; git show origin/main:b.txt | sed 's/^3$/three/' > sub/x; cd sub; run ok --from x=b.txt; cd ..
# a path both as PATH and as --from target (the working file would be checked and published too)
git show origin/main:b.txt | sed 's/^5$/five/' > b.txt; git show origin/main:b.txt | sed 's/^3$/three/' > /tmp/dpt-x.$$; run refuse b.txt --from /tmp/dpt-x.$$=b.txt; echo "$out" | grep -q 'more than once' || { fails=$((fails+1)); echo "FAIL dup: wrong refusal"; }; rm -f /tmp/dpt-x.$$; git checkout -q -- b.txt
# --rm deletes a file that is on origin; refuses one that is not, or one also given as PATH
out=$("$S" -m t -n --no-build --rm c.txt 2>&1); n=$(echo "$out" | grep -o 'committed [0-9a-f]*' | cut -d' ' -f2)
[ -n "$n" ] && ! git cat-file -e "${n}:c.txt" 2>/dev/null && git cat-file -e "${n}:b.txt" && echo "PASS --rm removes c.txt" || { fails=$((fails+1)); echo "FAIL --rm"; echo "$out"; }
run refuse --rm nosuch.txt
mkdir -p d; seq 1 3 > d/x.txt; git add d; git commit -qm d; git push -q origin HEAD:main; git fetch -q origin
run refuse --rm d; run refuse --rm d/; run refuse --rm ''
git show origin/main:b.txt | sed 's/^5$/five/' > b.txt; run refuse b.txt --rm ./b.txt; git checkout -q -- b.txt
git show origin/main:b.txt | sed 's/^5$/five/' > b.txt; run refuse b.txt --rm b.txt; git checkout -q -- b.txt
git show origin/main:b.txt | sed 's/^5$/five/' > b.txt; out=$("$S" -m t -n --no-build b.txt --rm c.txt 2>&1); n=$(echo "$out" | grep -o 'committed [0-9a-f]*' | cut -d' ' -f2)
[ -n "$n" ] && ! git cat-file -e "${n}:c.txt" 2>/dev/null && git show "${n}:b.txt" | grep -q five && echo "PASS PATH + --rm" || { fails=$((fails+1)); echo "FAIL PATH + --rm"; echo "$out"; }; git checkout -q -- b.txt
# mode
git show origin/main:c.txt | sed 's/^4$/four/' > c.txt; chmod +x c.txt; out=$("$S" -m t -n --no-build c.txt 2>&1); n=$(echo "$out" | grep -o 'committed [0-9a-f]*' | cut -d' ' -f2)
[ "$(git ls-tree "$n" c.txt | cut -c1-6)" = 100755 ] && echo "PASS mode 100755" || { fails=$((fails+1)); echo "FAIL mode"; echo "$out"; }
# push failure must not report success
git remote set-url --push origin /nonexistent; out=$("$S" -m t --no-build --no-wait c.txt 2>&1); rc=$?
[ $rc != 0 ] && echo "$out" | grep -q 'push failed' && echo "PASS push failure -> rc=$rc" || { fails=$((fails+1)); echo "FAIL push failure rc=$rc"; echo "$out"; }
# deploy wait: a failing gh is reported with its error, not as "no run yet" or a JSON traceback
git remote set-url --push origin ../origin.git; mkdir -p website "$T/bin"
printf '#!/bin/sh\necho "HTTP 401: Bad credentials (fake)" >&2; exit 1\n' > "$T/bin/gh"; chmod +x "$T/bin/gh"
git fetch -q origin; echo w > website/w.txt
out=$(PATH="$T/bin:$PATH" DOCS_PUBLISH_WAIT_TRIES=2 DOCS_PUBLISH_WAIT_SLEEP=0 "$S" -m t --no-build website/w.txt 2>&1); rc=$?
[ $rc != 0 ] && echo "$out" | grep -q 'gh run list failed.*HTTP 401' && ! echo "$out" | grep -q Traceback && echo "PASS gh failure reported" ||
  { fails=$((fails+1)); echo "FAIL gh failure rc=$rc"; echo "$out" | sed 's/^/    /'; }
# gh exits 0 with output that is not JSON: no traceback, reported as unreadable
printf '#!/bin/sh\necho "<html>garbage"\n' > "$T/bin/gh"; echo w2 > website/w.txt; git fetch -q origin
out=$(PATH="$T/bin:$PATH" DOCS_PUBLISH_WAIT_TRIES=2 DOCS_PUBLISH_WAIT_SLEEP=0 "$S" -m t --no-build website/w.txt 2>&1); rc=$?
[ $rc != 0 ] && echo "$out" | grep -q 'unreadable gh output: <html>garbage' && ! echo "$out" | grep -q Traceback && echo "PASS gh garbage reported" ||
  { fails=$((fails+1)); echo "FAIL gh garbage rc=$rc"; echo "$out" | sed 's/^/    /'; }
# push race: the first build pushes another commit to origin; a retry rebuilds only when that one touched the site or deleted a file
mkdir -p website/node_modules
race() { # $1 = name, $2 = what the racing commit does, $3 = expected builds
  : > "$T/npx.log"
  cat > "$T/bin/npx" <<EOF
#!/bin/sh
echo b >> "$T/npx.log"
[ \$(wc -l < "$T/npx.log") = 1 ] || exit 0
cd "$T/o" && git pull -q --rebase origin main && $2 && git commit -qm r && git push -q origin HEAD:main
EOF
  chmod +x "$T/bin/npx"; git fetch -q origin; echo "$1$RANDOM" > website/w.txt
  out=$(PATH="$T/bin:$PATH" "$S" -m t --no-wait website/w.txt 2>&1); rc=$?; n=$(wc -l < "$T/npx.log" | tr -d ' ')
  if [ $rc = 0 ] && [ "$n" = "$3" ] && echo "$out" | grep -q '^pushed'; then echo "PASS race $1: $n builds"
  else fails=$((fails+1)); echo "FAIL race $1 rc=$rc builds=$n want $3"; echo "$out" | sed 's/^/    /'; fi; }
race other 'echo x >> a.txt && git add a.txt' 1
echo "$out" | grep -q 'without site changes.*not rebuilt' || { fails=$((fails+1)); echo "FAIL race other: no skip message"; }
race site 'mkdir -p website && echo s >> website/s.txt && git add website/s.txt' 2
race del 'git rm -q b.txt' 2
race mv 'git mv a.txt a2.txt' 2
rm -rf "$T"
exit $fails
