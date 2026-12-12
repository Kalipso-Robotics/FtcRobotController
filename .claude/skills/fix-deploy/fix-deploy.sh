#!/usr/bin/env bash
# Unbrick the Control Hub after a broken Sloth deploy.
# Usage: bash fix-deploy.sh [--check] [--force]
#   --check  diagnose only, change nothing
#   --force  clear the Sloth dir even if loaded.jar looks healthy
set -u
HUB=192.168.43.1:5555
PKG=com.qualcomm.ftcrobotcontroller
DIR=/sdcard/FIRST/dairy/sloth
CHECK=0; FORCE=0
for a in "$@"; do case $a in --check) CHECK=1;; --force) FORCE=1;; esac; done

# 1. Connect
if ! adb devices | grep -q "	device$"; then
  echo "No adb device; trying $HUB (laptop must be on the robot Wi-Fi)..."
  adb connect "$HUB" >/dev/null 2>&1; sleep 2
fi
adb devices | grep -q "	device$" || { echo "FAIL: no adb device (offline/unauthorized). Reconnect Wi-Fi or USB, then rerun."; exit 2; }

# 2. Diagnose
echo "== $DIR"; adb shell "ls -la $DIR 2>&1"
SIZE=$(adb shell "[ -f $DIR/loaded.jar ] && stat -c %s $DIR/loaded.jar || echo none" | tr -d '\r')
LOOP=$(adb shell "logcat -d -t 2000 2>/dev/null | grep -c 'Failed to open DexFile.*sloth'" | tr -d '\r')
PID=$(adb shell "pidof $PKG" | tr -d '\r')
echo "loaded.jar size: $SIZE | Sinister DexFile-retry lines (last 2000): $LOOP | RC pid: ${PID:-not running}"

BROKEN=0
[ "$SIZE" = "0" ] && BROKEN=1
[ "${LOOP:-0}" -gt 0 ] && BROKEN=1
if [ $BROKEN -eq 0 ] && [ $FORCE -eq 0 ]; then
  echo "OK: no Sloth brick signature. If the DS still shows 'No voltage sensor', rerun with --force, or check the robot config / hub USB."
  exit 0
fi
[ $BROKEN -eq 1 ] && echo "BRICKED: empty/unloadable loaded.jar; Sinister retries it forever and the event loop never starts."
[ $CHECK -eq 1 ] && { echo "--check: not changing anything."; exit 1; }

# 3. Fix: clear Sloth state, restart the RC app
adb shell "rm -f $DIR/loaded.jar $DIR/to_load.jar $DIR/sloth.lock"
adb logcat -c
adb shell "am force-stop $PKG; monkey -p $PKG -c android.intent.category.LAUNCHER 1 >/dev/null 2>&1"
echo "Restarted RC app; waiting for the event loop..."

# 4. Verify
for i in $(seq 1 20); do
  sleep 1
  if adb shell "logcat -d | grep -q 'Robot Status'"; then
    if adb shell "logcat -d | grep -q 'Failed to open DexFile.*sloth'"; then
      echo "FAIL: Sinister still retrying a Sloth jar after cleanup."; exit 1
    fi
    echo "FIXED: RC event loop is up (pid $(adb shell pidof $PKG | tr -d '\r'))."
    echo "NOTE: the robot now runs the last full APK, not the hot-loaded code. Redeploy (deploySloth or installDebug)."
    GRADLE="$(git rev-parse --show-toplevel 2>/dev/null)/TeamCode/build.gradle"
    if grep -q "removeSlothRemote" "$GRADLE" 2>/dev/null && grep -A2 "removeSlothRemote" "$GRADLE" | grep -q "enabled = false"; then
      echo "NOTE: removeSlothRemote is disabled in TeamCode/build.gradle, so installDebug will NOT clear this. Darren owns that change."
    fi
    exit 0
  fi
done
echo "FAIL: no 'Robot Status' within 20 s. Pull logcat and check for a new crash."; exit 1
