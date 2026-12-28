#!/usr/bin/env bash
# Everything about K Load that can be checked without a robot.
#   ./check.sh         about four minutes, plus downloads the first time (180 MB into build/)
#   ./check.sh --mutants  only the broken variants of the Java
#   ./check.sh --full  adds the big model, the broken variants and the Sloth bugs. Allow two hours.
# The kload.gradle part needs ANDROID_HOME and GRADLE_HOME. It is skipped without them, unless --full.
# Needs JDK 11 to 21 (17 to 21 for kload.gradle), curl and python3.
set -u
cd "$(dirname "$0")"
unset JAVA_TOOL_OPTIONS _JAVA_OPTIONS
FULL=""; MUTANTS=""
case "${1:-}" in
  "") ;;
  --full) FULL=full ;;
  --mutants) MUTANTS=1 ;;
  *) echo "Usage: ./check.sh [--full | --mutants]"; exit 2 ;;
esac
# Windows' Java wants ; between paths and D:/ paths. Git Bash has both cygpath and uname.
SEP=:; native() { echo "$1"; }
case "$(uname -s)" in MINGW*|MSYS*) SEP=';'; native() { cygpath -m "$1"; } ;; esac
LIB="$(native "$PWD/build/lib")"; OUT="$(native "$(mktemp -d)")"; mkdir -p "$LIB" "$OUT"/{core,coret,cli,clit,native}
BAD=0
step() { echo; echo "== $1"; }
fail() { echo "FAILED  $1"; BAD=1; }

sha() { if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d' ' -f1; }
# get <name> <sha-256> <url>. A file with the wrong hash is never used.
get() {
  [ -f "$LIB/$1" ] && [ "$(sha "$LIB/$1")" = "$2" ] && return
  curl -fsSL -o "$LIB/$1.part" "$3" && [ "$(sha "$LIB/$1.part")" = "$2" ] && mv "$LIB/$1.part" "$LIB/$1" && return
  echo "Could not get $1 from $3, or its hash is wrong"; exit 1
}
M=https://maven-central.storage-download.googleapis.com/maven2   # Google's official mirror of Maven Central
get junit.jar    8e495b634469d64fb8acfa3495a065cbacc8a0fff55ce1e31007be4c16dc57d3 $M/junit/junit/4.13.2/junit-4.13.2.jar
get hamcrest.jar 66fdef91e9739348df7a096aa384a5685f4e875584cce89386a7a47251c4d8e9 $M/org/hamcrest/hamcrest-core/1.3/hamcrest-core-1.3.jar
JUNIT="$LIB/junit.jar$SEP$LIB/hamcrest.jar"
core_tests() {
  javac -encoding utf-8 -Xlint:all,-options --release 8 -d "$OUT/core" core/src/main/java/com/kalipso/kload/*.java &&
  javac -encoding utf-8 -Xlint:-options --release 8 -cp "$OUT/core$SEP$JUNIT" -d "$OUT/coret" core/src/test/java/com/kalipso/kload/*.java
}
if [ -n "$MUTANTS" ]; then
  core_tests && core/mutants.sh "$JUNIT" "$OUT/coret"
  exit
fi
get tla.jar      936a262061c914694dfd669a543be24573c45d5aa0ff20a8b96b23d01e050e88 https://github.com/tlaplus/tlaplus/releases/download/v1.7.4/tla2tools.jar
get threeten.jar 936663189e6b989d41608a912d0b92ac74ae9d8fb152772f3c64e3af01e3db43 $M/org/threeten/threetenbp/1.3.8/threetenbp-1.3.8.jar
get android.jar  6eb4a8049ff343cace89469441215ee14a1ee90295059729ece51821c078248d $M/org/robolectric/android-all/7.1.0_r7-robolectric-r1/android-all-7.1.0_r7-robolectric-r1.jar
get r8.jar       4733945987ee0a840fafc34080b135259e01678412e07212b23f706334290294 https://storage.googleapis.com/r8-releases/raw/8.5.35/r8lib.jar
get dashboard-core.jar a08bcc14ef1704a41ff61ef1b9c20aa0a700424a602ba3831962b87982bd6773 https://repo.dairy.foundation/releases/com/acmerobotics/slothboard/core/0.2.4+0.5.1/core-0.2.4+0.5.1.jar
while read -r v name hash; do
  get "$name-$v.aar" "$hash" "$M/org/firstinspires/ftc/$name/$v/$name-$v.aar"
  mkdir -p "$LIB/sdk-$v/$name"
  [ -f "$LIB/sdk-$v/$name/classes.jar" ] || (cd "$LIB/sdk-$v/$name" && jar xf "$LIB/$name-$v.aar")
done <<'L'
12.0.0 FtcCommon 9a59782b3c1e25d627134b65314a8f5ed1b97e8cc3a711269e86a0d5fbc7da2a
12.0.0 Hardware aac18059bb25bcd839c2ecd58b1cd3a320a9deec7515ab1182fc0b02b9b19613
12.0.0 RobotCore 9962d23f3c17de03f93ae7509ddab7a92fdccd9acdcf9d7bf9d3de0b5f0ee3eb
12.0.0 RobotServer 3db66b7977c949f134a7c5e1cd62cd2321ee0684ea3db02d5a4f24b13a60ae26
11.0.0 FtcCommon f60d92200b1fc73fe145e8300b5b04a52e1f9d9100f6945aba95ff68681076ff
11.0.0 Hardware 93b26e0b5dd88f2485273a766b17d74516624047eb52c85665bec0598773457e
11.0.0 RobotCore 27561eec9519ef3738299a4fc082f357da750cf8e424eb7e9b1b8f16e1ac1074
11.0.0 RobotServer 1af42a2f6cadac040234024e59c130b3d5e41ac12a259e6c92b258c5708ba149
L
units() { java "$@" 2>&1 | grep -vE '^\s+at |^$|^Time|^JUnit|robot says' | tee "$OUT/log"; grep -q '^OK' "$OUT/log"; }

step "The engine, on a disk that loses power"
core_tests &&
java -Dkload.lives="${LIVES:-300}" -cp "$OUT/core$SEP$OUT/coret$SEP$JUNIT" com.kalipso.kload.AllTests || fail "engine"

step "The laptop side, through a stand-in adb, with the real D8"
if [ "$SEP" = ';' ]; then cc -municode -o "$OUT/launch.exe" cli/src/test/windows/launch.c || fail "no C compiler for the stand-in adb"; fi
javac -encoding utf-8 -Xlint:all,-options --release 11 -cp "$OUT/core" -d "$OUT/cli" cli/src/main/java/com/kalipso/kload/cli/*.java &&
javac -encoding utf-8 -Xlint:-options --release 11 -cp "$OUT/core$SEP$OUT/cli$SEP$JUNIT" -d "$OUT/clit" cli/src/test/java/com/kalipso/kload/cli/*.java &&
units -Dfake.adb="$(native "$PWD/cli/src/test/fake-adb.sh")" -Dlauncher="$OUT/launch.exe" -Dctrl.c="$(native "$PWD/cli/src/test/windows/ctrl_c.py")" -Dd8.jar="$LIB/r8.jar" -Dandroid.jar="$LIB/sdk-12.0.0/RobotServer/assets/java/android.jar" \
  -cp "$OUT/core$SEP$OUT/cli$SEP$OUT/clit$SEP$JUNIT" org.junit.runner.JUnitCore com.kalipso.kload.cli.DeployTest com.kalipso.kload.cli.PackTest com.kalipso.kload.cli.LogTest \
  com.kalipso.kload.cli.ClaimTest com.kalipso.kload.cli.LeakTest com.kalipso.kload.cli.SetupTest com.kalipso.kload.cli.StatusTest com.kalipso.kload.cli.FreshTest || fail "laptop side"

step "The robot side, compiled and run against the real FTC SDK classes"
# The SDK loads its native library as soon as it is touched. An empty one is enough here.
echo 'int kload_empty;' > "$OUT/native/e.c"
(cd "$OUT/native" && cc -shared -o libRobotCore.so e.c && cp libRobotCore.so libRobotCore.dylib && cp libRobotCore.so RobotCore.dll) || fail "no C compiler for the empty library"
# Team code that reads R: the installed app has R, a bundle never does.
R=android/src/rfixture/org/firstinspires/ftc/teamcode
mkdir -p "$OUT/r/classes" && javac -encoding utf-8 -Xlint:-options --release 8 -d "$OUT/r/classes" $R/*.java &&
  (cd "$OUT/r/classes" && jar cf ../R.jar org/firstinspires/ftc/teamcode/R*.class) || fail "the R example"
for v in 11.0.0 12.0.0; do
  echo "SDK $v"; mkdir -p "$OUT/a$v" "$OUT/t$v" "$OUT/k$v"
  L="$OUT/core$SEP$(find "$LIB/sdk-$v" -name classes.jar -o -name 'gson-2*.jar' | tr '\n' "$SEP")$LIB/android.jar$SEP$JUNIT$SEP$LIB/threeten.jar$SEP$LIB/dashboard-core.jar"
  javac -encoding utf-8 -nowarn -Xlint:-options --release 8 -cp "$L" -d "$OUT/a$v" android/src/main/java/com/kalipso/kload/android/*.java 2>&1 | grep -A3 error:
  javac -encoding utf-8 -nowarn -Xlint:-options --release 8 -cp "$OUT/a$v$SEP$L" -d "$OUT/t$v" $(find android/src/test -name '*.java') 2>&1 | grep -A3 error:
  units -Djava.library.path="$OUT/native" -cp "$OUT/t$v$SEP$OUT/a$v$SEP$L" org.junit.runner.JUnitCore \
    com.kalipso.kload.android.OpModeListTest com.kalipso.kload.android.DashboardLinkTest || fail "robot side on SDK $v"
  units -Dclasses="$OUT/r/classes" -Drjar="$OUT/r/R.jar" -cp "$OUT/t$v$SEP$OUT/a$v$SEP$L" org.junit.runner.JUnitCore \
    com.kalipso.kload.android.ResourceClassTest || fail "team resources on SDK $v"
  # KLoad.java itself, with stand-ins for more of Android. They go first, so they need their own run.
  javac -encoding utf-8 -nowarn -Xlint:-options --release 8 -cp "$OUT/t$v$SEP$OUT/a$v$SEP$L" -d "$OUT/k$v" $(find android/src/kloadtest -name '*.java') 2>&1 | grep -A3 error:
  units -Djava.library.path="$OUT/native" -cp "$OUT/k$v$SEP$OUT/t$v$SEP$OUT/a$v$SEP$L" org.junit.runner.JUnitCore \
    com.kalipso.kload.android.KLoadTest com.kalipso.kload.android.IdleTest com.kalipso.kload.android.QuickStartTest || fail "KLoad on SDK $v"
done
# The Control Hub runs Android 7, which lacks these.
NEW='java/nio/file|java/util/Base64|java/time|java/util/stream|java/util/function|CompletableFuture|String\.join|readAllBytes|List\.of'
CLASSES="$(find "$OUT/core" "$OUT/a12.0.0" -name '*.class')"
if ! echo "$CLASSES" | grep -q 'android/KLoad.class'; then fail "nothing to scan"
elif javap -c -p $CLASSES | grep -E "$NEW"; then fail "it uses Java that Android 7 lacks"; else echo "ok  no Java newer than Android 7"; fi

step "kload.gradle, in a real Gradle build of a small FTC app"
if [ -n "${ANDROID_HOME:-}" ] && [ -n "${GRADLE_HOME:-}" ]; then LAUNCHER="$OUT/launch.exe" android/gradle-check.sh || fail "kload.gradle"
elif [ -n "$FULL" ]; then fail "set ANDROID_HOME and GRADLE_HOME for this part"
else echo "SKIPPED. Set ANDROID_HOME and GRADLE_HOME to run it"; fi

step "The model"
formal/check.sh "$LIB/tla.jar" $FULL || fail "model"

if [ -n "$FULL" ]; then
  step "Break the Java on purpose. The tests must notice"
  core/mutants.sh "$JUNIT" "$OUT/coret" || fail "a broken variant passed the tests"
  step "Sloth's bugs, from its own source"
  if [ -n "${GRADLE_HOME:-}" ]; then sloth/repro.sh "$PWD/build" "$GRADLE_HOME" || fail "Sloth"; else fail "set GRADLE_HOME for this part"; fi
fi

echo; [ "$BAD" = 0 ] && echo "ALL PASSED. No robot was involved." || echo "SOMETHING FAILED"
exit "$BAD"
