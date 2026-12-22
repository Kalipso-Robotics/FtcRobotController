#!/usr/bin/env bash
# KLoad: a Sloth deploy that can't brick the robot. Use it in place of deploySloth.
#
# deploySloth pushes over Wi-Fi straight into the folder Sloth watches, and Sloth 0.2.4 renames the
# file to loaded.jar the moment it appears. If the push dies, a cut-off loaded.jar stays behind and the
# app retries it forever at every boot ("No voltage sensor").
# KLoad pushes somewhere Sloth isn't looking, checks the copy, and only then hands it over on the Hub.
#
# Written for Sloth 0.2.4 (file names to_load.jar / loaded.jar / sloth.lock). Recheck if Sloth is upgraded.
set -euo pipefail
cd "$(dirname "$0")"

HUB=192.168.43.1:5555
JAR=TeamCode/build/libs/to_load.jar
STAGED=/data/local/tmp/kload.jar        # outside the watched folder
DIR=/sdcard/FIRST/dairy/sloth

# Android Studio doesn't pass on the terminal's PATH, so find adb and Java ourselves.
SDK=$(sed -n 's/^sdk\.dir=//p' local.properties 2>/dev/null || true)
[ -x "$SDK/platform-tools/adb" ] && PATH="$SDK/platform-tools:$PATH"
STUDIO_JDK="/Applications/Android Studio.app/Contents/jbr/Contents/Home"
[ -z "${JAVA_HOME:-}" ] && [ -d "$STUDIO_JDK" ] && export JAVA_HOME="$STUDIO_JDK"

fail() { echo "KLoad FAILED: $*" >&2; exit 1; }

./gradlew :TeamCode:assembleSloth

adb get-state >/dev/null 2>&1 || adb connect "$HUB"
adb get-state >/dev/null || fail "no robot connected. Nothing was changed."

adb push "$JAR" "$STAGED" || fail "push interrupted. The robot still has its old code; run KLoad again."
want=$(cksum < "$JAR")
got=$(adb shell "cksum < $STAGED" | tr -d '\r')
[ "$want" = "$got" ] || fail "the copy on the robot is damaged. The robot still has its old code; run KLoad again."

# Runs entirely on the Hub, so losing Wi-Fi here does no harm (trap ignores the hang-up).
# - cp, not mv: Sloth only notices files being created. sync = survive a power-off right after.
# - Success means Sloth logged the load after our own marker line. Don't test for the files instead:
#   /sdcard is cached for about 10 s, so they can look present or gone when they aren't. The same cache
#   can hide a deploy made within 10 s of the last one, hence the second try.
# - If Sloth never answers, the app is closed or stuck on a bad loaded.jar. Swap in the good one directly:
#   a stuck app picks it up by itself, a closed app loads it at its next start.
id=deploy-$$-$RANDOM
result=$(adb shell "
  trap '' HUP
  log -t KLoad $id
  loaded() {
    i=0
    while [ \$i -lt 8 ]; do
      logcat -d -s KLoad:V SlothTeamCodeLoader:V | sed '1,/$id/d' | grep -q 'Staged Sloth Load' && return 0
      sleep 0.5; i=\$((i+1))
    done
    return 1
  }
  mkdir -p $DIR
  for wait in 0 8; do
    sleep \$wait
    rm -f $DIR/to_load.jar
    cp $STAGED $DIR/to_load.jar && sync || exit 1
    loaded && echo loaded && exit 0
  done
  rm -f $DIR/to_load.jar
  cp $STAGED $DIR/kload.tmp && sync && mv $DIR/kload.tmp $DIR/loaded.jar && sync || exit 1
  loaded && echo loaded || echo placed
" | tr -d '\r') || fail "could not hand the code to Sloth. Run KLoad again."

case $result in
  loaded) echo "KLoad OK: Sloth loaded the new code (it takes over when the current OpMode ends)." ;;
  placed) echo "KLoad: new code is on the robot but NOT running yet. Restart the Robot Controller app to load it." ;;
  *)      fail "unexpected answer from the robot: '$result'. Run KLoad again." ;;
esac
