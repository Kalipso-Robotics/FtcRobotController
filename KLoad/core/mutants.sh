#!/usr/bin/env bash
# Breaks the real Java one rule at a time and requires the tests to notice.
# Usage: core/mutants.sh <classpath with junit> <compiled tests>
set -u
command -v timeout >/dev/null || timeout() { perl -e 'alarm shift; exec @ARGV' "$@"; }   # Macs have no timeout
HERE="$(cd "$(dirname "$0")" && pwd)"; JUNIT="$1"; TESTS="$2"; W="$(mktemp -d)"
SRC="$HERE/src/main/java/com/kalipso/kload"
# A variant counts as caught only if it compiled and a test failed. Anything else is "not caught".
run_tests() { timeout 300 java -Dkload.seed=1 -Dkload.lives=150 -cp "$1:$TESTS:$JUNIT" com.kalipso.kload.AllTests > "$2" 2>&1; }
# name | file | exact text | replacement | and maybe a second pair
one() {
  local n="$1" f="$2"; mkdir -p "$W/$n/src" "$W/$n/out"; cp "$SRC"/*.java "$W/$n/src/"
  python3 - "$W/$n/src/$f" "${@:3}" <<'P' || { echo "  MUTANT $n: text not found, update mutants.sh"; echo x > "$W/$n/missed"; return; }
import sys
p,*rest=sys.argv[1:]; s=open(p).read()
for a,b in zip(rest[::2],rest[1::2]):
    if s.count(a)!=1: sys.exit(1)
    s=s.replace(a,b)
open(p,'w').write(s)
P
  javac -Xlint:-options --release 8 -d "$W/$n/out" "$W/$n"/src/*.java > "$W/$n/log" 2>&1 ||
    { echo "  ERROR $n: does not compile, update mutants.sh"; cat "$W/$n/log"; echo x > "$W/$n/missed"; return; }
  run_tests "$W/$n/out" "$W/$n/log"; local code=$?
  # AllTests exits 1 after printing its count when a test failed. A crash or a hang looks different.
  local by; by="$(grep '^FAILED ' "$W/$n/log" | grep -v '^FAILED initializationError' | head -1 | cut -c8- | cut -d: -f1)"
  if [ "$code" = 0 ]; then echo "  MISSED $n"
  elif [ "$code" = 1 ] && grep -q '^COUNT core tests: ' "$W/$n/log" && [ -n "$by" ]; then echo "  caught  $n -> $by"; return
  else echo "  ERROR $n: the tests did not finish (exit $code)"; tail -5 "$W/$n/log"; fi
  echo x > "$W/$n/missed"
}
# If the real code does not pass, every variant would look caught.
mkdir -p "$W/real"
javac -Xlint:-options --release 8 -d "$W/real" "$SRC"/*.java && run_tests "$W/real" "$W/real.log" ||
  { cat "$W/real.log" 2>/dev/null; echo "The tests do not pass on the real code, so no variant was tried"; exit 1; }
rm -rf "$W/real" "$W/real.log"
one no-file-sync   Engine.java 'fs.sync(staged);' '' &
one no-folder-sync Engine.java 'fs.syncDir(BUNDLES);' '' &
one state-in-place Engine.java 'fs.write(STATE_NEW, next.encode());' 'fs.write(STATE, next.encode()); fs.write(STATE_NEW, next.encode());' &
wait
one state-no-sync  Engine.java 'fs.sync(STATE_NEW);' '' &
one no-counting    Engine.java 'if (next.tries >= TRIAL_STARTS) stop(' 'if (false) stop(' &
one replay         Engine.java 'if (b.build <= state.highest) {' 'if (false) {' &
wait
one stale-libs     Engine.java 'if (!b.libs.equals(libs)) {' 'if (false) {' &
one drops-confirmed Engine.java '} else if (!next.good) {' '} else {' &
one no-signature   Bundle.java 'if (signer == null) throw' 'if (false) throw' &
wait
# Two checks each compare the file hashes, so both have to go.
one no-hash        Bundle.java 'if (!Bytes.sha256(raw, at, length).equals(f[0])) throw' 'if (false) throw' \
                               'if (!Arrays.equals(manifest, manifest(build, libs, note, files))) {' 'if (false) {' &
one delete-early   Engine.java 'if (!f.equals(state.current) && !f.equals(state.pending)) {' 'if (!f.equals(state.current)) {' &
one write-when-broken Engine.java 'if (broken != null) return false;' '' &
one installed-app-instead Engine.java $'(why);\n        s.current = State.NONE;' $'(why);\n        s.current = State.BASE;' &
one installed-app-when-damaged Engine.java $'s.current = State.NONE;\n            State saved' 'State saved' &
one old-inbox      Desk.java   'if (!parts[1].equals(engine.app())) throw' 'if (false) throw' &
one confirm-needs-desk Watch.java 'trouble = "deploys are off, because the shared folder failed: " + e.getMessage();' 'return "deploys are off";' &
wait
one no-reason      Engine.java 's.failedWhy = Bytes.oneLine(why);' '' &
one uncounted-trial Engine.java 'if (!next.good) stop(state, "storage failed during its trial. After a restart it may run");' '' &
one waiting-when-broken Engine.java 'if (broken == null) return new String[]{"waiting"' 'if (true) return new String[]{"waiting"' &
one stale-waiting  Desk.java   'if (engine.phase(id)[0].equals("waiting")) retract(id);' '{}' &
wait
one crash-ignored  Engine.java 'if (state.good || !running.equals(state.current)) return false;' 'if (true) return false;' &
one crash-drops-confirmed Engine.java 'if (state.good || !running.equals(state.current)) return false;' '' &
one push-during-opmode Desk.java 'engine.stop(opMode);' '' &
one stop-before-check Desk.java 'if (!parts[1].equals(engine.app())) throw' 'if (opModeActive) engine.stop("x"); if (!parts[1].equals(engine.app())) throw' &
wait
one starts-later   Engine.java 'if (!asked) drop();' '' &
one stuck-starts-later Engine.java 'drop(now == null' 'if (false) drop(now == null' &
one healthy-while-starting Watch.java 'if (!listed || !now.equals(last)) {' 'if (!now.equals(last)) {' &
one read-error-forgets Engine.java $'broken = "storage: " + e.getMessage();\n                    throw new Refused("the robot could not read' 'throw new Refused("the robot could not read' &
one write-error-forgets Engine.java $'broken = "storage: " + e.getMessage();\n                    throw new Refused("the robot could not write' 'throw new Refused("the robot could not write' &
one starts-after-opmode Watch.java 'if (opModeActive) engine.drop();' '' &
one silent-failure Engine.java $'note("running no team code");\n        sayIfHot();' '' &
wait
one silent-hot     Engine.java '                sayIfHot();' '' &
one still-beat     Desk.java   '"\nbeat " + polls / 4' '"\nbeat 0"' &
wait
one restart-loop   Engine.java ' && !state.pending.equals(restartedFor)' '' &
one always-first-start Engine.java 'firstStart = running.equals(promoted);' 'firstStart = true;' &
one hide-pending   Desk.java   '"\npending " + engine.pending()' '"\npending none"' &
one no-ping        Desk.java   'for (String f : shared.list("ping")) shared.delete("ping/" + f);' '' &
wait
TOTAL=0; MISSED=0
for d in "$W"/*/; do TOTAL=$((TOTAL + 1)); [ -f "$d/missed" ] && MISSED=$((MISSED + 1)); done
rm -rf "$W"
echo "COUNT broken Java variants caught: $((TOTAL - MISSED)) of $TOTAL"
[ "$MISSED" = 0 ]
