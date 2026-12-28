#!/usr/bin/env bash
# Runs the real kload.gradle: a small FTC app is made in a temporary folder, built, and sent to a
# pretend robot. Needs ANDROID_HOME (with platform 30 and build tools 34.0.0, licences accepted),
# GRADLE_HOME (8.9 or newer 8.x), JDK 17 to 21, and the network the first time.
# Usage: android/gradle-check.sh
set -u
# Gradle and Java on Windows want D:/ paths.
native() { if command -v cygpath >/dev/null; then cygpath -m "$1"; else echo "$1"; fi; }
KLOAD="$(native "$(cd "$(dirname "$0")/.." && pwd)")"
[ -n "${ANDROID_HOME:-}" ] && [ -n "${GRADLE_HOME:-}" ] || { echo "Set ANDROID_HOME and GRADLE_HOME"; exit 1; }
W="$(native "$(mktemp -d)")"; P="$W/project"; T="$P/TeamCode"
PKG=org/firstinspires/ftc/teamcode
mkdir -p "$T/src/main/java/$PKG" "$T/src/main/assets" "$P/Lib/src/main" "$W/tool" "$W/robot"
ROBOT=""
stop() { [ -n "$ROBOT" ] && kill "$ROBOT" 2>/dev/null; (cd "$P" && "$GRADLE_HOME/bin/gradle" --stop >/dev/null 2>&1); }
trap stop EXIT
# Prints the files in a zip whose names match. Git Bash on GitHub's Windows has no unzip.
entry() { python3 -c 'import fnmatch, sys, zipfile
z = zipfile.ZipFile(sys.argv[1]); n = fnmatch.filter(z.namelist(), sys.argv[2])
for x in n: sys.stdout.buffer.write(z.read(x))
sys.exit(not n)' "$1" "$2"; }
die() { echo "FAILED  $1"; [ -f "$W/out" ] && tail -30 "$W/out"; exit 1; }

cat > "$P/settings.gradle" <<'G'
pluginManagement { repositories { google(); mavenCentral(); gradlePluginPortal() } }
dependencyResolutionManagement { repositories { google(); mavenCentral() } }
include ':Lib', ':TeamCode'
G
cat > "$P/build.gradle" <<'G'
plugins {
    id 'com.android.application' version '8.7.0' apply false
    id 'com.android.library' version '8.7.0' apply false
}
G
printf 'android.useAndroidX=true\nandroid.builder.sdkDownload=false\norg.gradle.jvmargs=-Xmx2g\n' > "$P/gradle.properties"
cat > "$P/Lib/build.gradle" <<'G'
apply plugin: 'com.android.library'
android {
    namespace = 'org.example.lib'
    compileSdk = 30
    defaultConfig { minSdk = 24 }
}
G
echo '<manifest />' > "$P/Lib/src/main/AndroidManifest.xml"
cat > "$T/build.gradle" <<G
apply plugin: 'com.android.application'
android {
    namespace = 'org.firstinspires.ftc.teamcode'
    compileSdk = 30
    defaultConfig { applicationId 'com.qualcomm.ftcrobotcontroller'; minSdk = 24; targetSdk = 28 }
    compileOptions { sourceCompatibility JavaVersion.VERSION_1_8; targetCompatibility JavaVersion.VERSION_1_8 }
}
dependencies {
    ['RobotCore', 'RobotServer', 'Hardware', 'FtcCommon'].each { implementation "org.firstinspires.ftc:\$it:11.0.0" }
    implementation project(':Lib')
}
apply from: '$KLOAD/kload.gradle'
G
echo '<manifest><application /></manifest>' > "$T/src/main/AndroidManifest.xml"
drive() {
  cat > "$T/src/main/java/$PKG/Drive.java" <<G
package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp
public class Drive extends OpMode {
    @Override public void init() { telemetry.addData("v", $1); }
    @Override public void loop() { }
}
G
}
drive 1
# The key is made by the tool in a throwaway home, so this laptop's own key is left alone.
javac -Xlint:-options --release 11 -d "$W/tool" "$KLOAD"/core/src/main/java/com/kalipso/kload/*.java \
  "$KLOAD"/cli/src/main/java/com/kalipso/kload/cli/*.java "$KLOAD"/cli/src/test/java/com/kalipso/kload/cli/FakeRobot.java \
  || die "compile the tool"
java -Duser.home="$W/home" -cp "$W/tool" com.kalipso.kload.cli.Main setup --list "$T/src/main/assets/kload.keys" --name check > "$W/out" 2>&1 || die setup

# Every debug build makes a key if there is none, so every call names the throwaway one.
gradle() { (cd "$P" && env -u CI "$GRADLE_HOME/bin/gradle" --console=plain -Pkload.key="$W/home/.kload/signing.key" "$@") > "$W/out" 2>&1; }
libs() { gradle :TeamCode:kloadLibs || die "kloadLibs"; head -1 "$T/build/generated/kload/kload.libs"; }

gradle assembleDebug || die "a normal build"
APK="$(find "$T/build/outputs/apk/debug" -name '*.apk' | head -1)"
entry "$APK" assets/kload.libs > "$W/libs" || die "the APK has no kload.libs"
[ "$(sed -n 2p "$W/libs")" = org.firstinspires.ftc.teamcode ] || die "kload.libs does not name the hot package"
entry "$APK" assets/kload.keys | grep . >/dev/null || die "the APK has no kload.keys"
entry "$APK" 'classes*.dex' | grep -a 'Lcom/kalipso/kload/android/KLoad;' >/dev/null || die "the APK has no KLoad class"
echo "ok  a normal build puts K Load in the app"

L0="$(libs)"; [ "$L0" = "$(head -1 "$W/libs")" ] || die "the fingerprint in the APK is another one"
drive 2
[ "$(libs)" = "$L0" ] || die "an edit to team code changed the fingerprint"
# changes <file> <what it is>: the fingerprint changes with it, and comes back without it.
changes() {
  mkdir -p "$(dirname "$P/$1")"; echo "${3:-hello}" > "$P/$1"
  [ "$(libs)" != "$L0" ] || die "$2 is missing from the fingerprint"
  rm "$P/$1"; [ "$(libs)" = "$L0" ] || die "the fingerprint did not come back after removing $2"
  echo "ok  $2 is in the fingerprint"
}
changes TeamCode/src/main/resources/tune.properties "a Java resource file"
changes TeamCode/src/debug/resources/tune.properties "a debug Java resource file"
changes TeamCode/src/debug/AndroidManifest.xml "a debug manifest" '<manifest><application android:largeHeap="true" xmlns:android="http://schemas.android.com/apk/res/android" /></manifest>'
changes TeamCode/src/debug/jniLibs/arm64-v8a/libx.so "a debug native library"
changes Lib/src/main/resources/lib.properties "a Java resource file in another module"
changes TeamCode/src/main/assets/path.txt "an asset"
changes TeamCode/src/main/res/values/strings.xml "a resource" '<resources><string name="a">b</string></resources>'

echo "$L0" > "$W/libs"
java -cp "$W/tool" com.kalipso.kload.cli.FakeRobot "$W/robot" "$T/src/main/assets/kload.keys" "$W/libs" > "$W/robot.log" 2>&1 &
ROBOT=$!
for _ in $(seq 100); do grep -q ready "$W/robot.log" && break; sleep 0.1; done
ADB="$W/adb"
# Windows can't start a script by its path. check.sh builds a small .exe that runs the .sh next to it.
command -v cygpath >/dev/null && { cp "$LAUNCHER" "$W/adb.exe" || die "no launcher, run check.sh instead"; ADB="$W/adb.sh"; }
printf '#!/bin/sh\nFAKE_ROOT="%s" exec "%s" "$@"\n' "$W/robot/shared" "$KLOAD/cli/src/test/fake-adb.sh" > "$ADB"; chmod +x "$ADB"
send() { gradle "$@" -Pkload.adb="${ADB%.sh}"; }
send kload || die "gradlew kload"
grep -q '^KLOAD: STARTED' "$W/out" || die "gradlew kload did not say it runs"
LOG="$(ls "$P"/kload-logs/*.log | tail -1)"
grep -q 'RESULT exit 0. Running' "$LOG" && grep -q 'GRADLE DONE' "$LOG" || die "the run log is not complete"
echo "ok  gradlew kload sends the code and leaves a log"
send kload -Pkload.confirm=true || die "send unchanged code"
grep -q '^KLOAD: SUCCESS' "$W/out" || die "unchanged code did not run"
LOG="$(ls "$P"/kload-logs/*.log | tail -1)"
grep -q 'changed classes: 0,' "$LOG" || die "unchanged code was dexed again"
echo "ok  an unchanged send reuses the compiled classes and is confirmed"
send kloadStatus && grep -q '^UP TO DATE' "$W/out" || die "kloadStatus does not say up to date"
drive 3; echo 'package org.firstinspires.ftc.teamcode; class Extra { }' > "$T/src/main/java/$PKG/Extra.java"
send kloadStatus || die "kloadStatus after an edit"
grep -q "^  changed  src/main/java/$PKG/Drive.java" "$W/out" && grep -q "^  added    src/main/java/$PKG/Extra.java" "$W/out" && ! grep -q 'UP TO DATE' "$W/out" ||
  die "kloadStatus does not name the files"
grep -q 'com/kalipso' "$W/out" && die "kloadStatus lists K Load's own files"
drive 2; rm "$T/src/main/java/$PKG/Extra.java"
echo "ok  gradlew kloadStatus names the files that are not on the robot"
mkdir -p "$W/robot/RobotLogs"; echo new > "$W/robot/RobotLogs/run.csv"
send kloadFreshLogs && grep -q '^KLOAD: LOGS ARE CURRENT' "$W/out" && grep -q new "$P"/kload-logs/fresh-*/run.csv || die "gradlew kloadFreshLogs"
drive 4
send kloadFreshLogs && die "logs of older code were called current"
grep -q '^KLOAD: DO NOT USE THESE LOGS' "$W/out" && grep -q 'K Load: OLD CODE' "$W/out" || die "kloadFreshLogs does not say that the code is old"
drive 2
echo "ok  gradlew kloadFreshLogs tells logs of this code from logs of older code"
send kloadLog || die "gradlew kloadLog"
echo "ok  gradlew kloadLog"
echo 'package org.firstinspires.ftc.teamcode; class Extra { oops }' > "$T/src/main/java/$PKG/Extra.java"
send kload && die "code that does not compile was sent"
grep -q '^KLOAD: NOT SENT' "$W/out" || die "a compile error does not say that nothing was sent"
rm "$T/src/main/java/$PKG/Extra.java"
echo "ok  a compile error says that nothing was sent"
echo 'x' > "$T/src/main/assets/new.txt"
send kload && die "kload sent code although an asset changed"
grep -q 'wait until the app is up' "$W/out" || die "the refusal does not say what to do"
grep -q '^KLOAD: PUSH FAILED' "$W/out" && grep -q "K Load: Something a hot load can't change" "$W/out" || die "the build error does not give the reason"
grep -q 'assets/new.txt' "$W/out" || die "the refusal does not name the file"
echo "ok  a change that needs a full install is refused"
cp "$T/src/main/assets/kload.keys" "$W/keys"; rm "$T/src/main/assets/kload.keys"
gradle kloadLibs || die "a build without kload.keys"
[ "$(grep -v '^#' "$T/src/main/assets/kload.keys")" = "$(grep -v '^#' "$W/keys")" ] || die "a build did not put this laptop back on the list"
echo "ok  a build adds this laptop to kload.keys by itself"
