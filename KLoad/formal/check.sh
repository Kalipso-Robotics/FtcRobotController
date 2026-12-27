#!/usr/bin/env bash
# Checks the model, then breaks it twelve ways and requires TLC to notice each time.
# Usage: formal/check.sh path/to/tla2tools.jar [full]     Without full it only runs small models.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; JAR="$1"
WORK="$(mktemp -d)"; trap 'rm -rf "${WORK:?}"' EXIT
STATUS=0; UPLOADS="${UPLOADS:-4}"   # 3 is about three times faster
SAFE="INVARIANTS OnlyCheckedCodeRuns DiskAlwaysMakesSense BrokenCodeStopsTrying NothingIsAcceptedTwice NothingOlderStandsIn DoneMeansItRan ConfirmedCodeSurvives NewInstallWins
PROPERTIES CodeHoldsStillInOpModes OpModesAreNeverCutShort CounterOnlyGoesUp"

# run <name> <spec> <N> <cuts> <opmodes> <uploads> <full installs> <bug> <properties>
run() {
  local d="$WORK/$1"; mkdir -p "$d"; cp "$HERE/KLoad.tla" "$d/"
  printf 'SPECIFICATION %s\nCONSTANTS N = %s MaxCuts = %s MaxOpModes = %s MaxUploads = %s MaxInstalls = %s TrialStarts = 2 Bug = "%s"\nCHECK_DEADLOCK FALSE\n%s\n' \
    "${@:2:8}" > "$d/KLoad.cfg"
  (cd "$d" && java -Xmx6g -XX:+UseParallelGC -cp "$JAR" tlc2.TLC -workers auto -config KLoad.cfg KLoad.tla > out 2>&1)
  if grep -q "No error has been found" "$d/out"; then RESULT=pass
  elif grep -qE "is violated|properties were violated" "$d/out"; then
    RESULT="caught: $(grep -oE '(Invariant|property) [A-Za-z]+ is violated|Temporal properties were violated' "$d/out" | head -1)"
  else RESULT=error; tail -20 "$d/out"; fi
  STATES="$(grep -oE '[0-9,]+ distinct states found' "$d/out" | tail -1)"
}
good() { run "$@"; echo "MODEL $1: $RESULT, $STATES"; [ "$RESULT" = pass ] || STATUS=1; }

if [ "${2:-}" != full ]; then
  good quick   Spec     2 2 1 3 0 none "$SAFE"
  good installs Spec    2 1 1 3 1 none "$SAFE"
  good settles FairSpec 2 2 1 3 0 none "PROPERTY ItSettles"
  exit $STATUS
fi
good safety  Spec     3 2 1 "$UPLOADS" 0 none "$SAFE"
good installs Spec     2 2 1 3 2 none "$SAFE"
good settles FairSpec 2 2 1 3 1 none "PROPERTY ItSettles"
CAUGHT=0; TOTAL=0
for bug in watched-folder no-check lock-name no-file-sync no-folder-sync state-in-place delete-early no-idle-check no-counting replay runs-installed-app-instead old-inbox; do
  installs=0; [ "$bug" = old-inbox ] && installs=1
  TOTAL=$((TOTAL+1)); run "$bug" Spec 3 2 1 "$UPLOADS" $installs "$bug" "$SAFE"
  case "$RESULT" in caught*) CAUGHT=$((CAUGHT+1)); echo "  broken on purpose, $bug -> $RESULT";; *) echo "  MISSED $bug: $RESULT"; STATUS=1;; esac
done
echo "MODEL broken variants caught: $CAUGHT of $TOTAL"
exit $STATUS
