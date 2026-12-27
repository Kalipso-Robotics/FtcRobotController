#!/usr/bin/env bash
# Downloads Sloth's source and shows its deploy bugs by running it: 0.2.4, which the team uses, and a
# later commit.
# Nothing of Sloth is stored in this repo. Usage: sloth/repro.sh <cache-folder> <gradle-home>
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"; SRC="$1/sloth-src"; G="$2"
W="$(mktemp -d)"   # A fresh folder every time, left for the system to clean up.
COMMIT=5708b10af8c0fe83df1bb06667c4e90195e627a0
RAW="https://raw.githubusercontent.com/Dairy-Foundation/Sloth/$COMMIT"
mkdir -p "$SRC" "$W"/{task,bot,bot024,src024,run,proj/libs,robot}
get() { [ -s "$SRC/$(basename "$1")" ] || curl -fsSL -o "$SRC/$(basename "$1")" "$RAW/$1"; }
T=Load/src/main/kotlin/dev/frozenmilk/sinister/sloth
get $T/DeploySloth.kt; get $T/AutoConnect.kt; get $T/LoadSettings.kt
get src/main/kotlin/dev/frozenmilk/sinister/SlothTeamCodeLoader.kt

KC="$(ls "$G"/lib/{kotlin-compiler-embeddable,kotlin-stdlib,kotlin-script-runtime,kotlin-reflect,kotlinx-coroutines-core-jvm,trove4j,annotations,kotlin-daemon-embeddable}-*.jar | tr '\n' ':')"
STD="$(ls "$G"/lib/kotlin-stdlib-[0-9]*.jar)"
API="$(ls "$G"/lib/gradle-*.jar "$G"/lib/javax.inject*.jar | tr '\n' ':')"
kotlinc() { java -cp "$KC" org.jetbrains.kotlin.cli.jvm.K2JVMCompiler -no-stdlib -no-reflect -nowarn "$@"; }

echo "1. The deploy task waits for a file the robot never makes"
grep -n '"$dir/sloth.lock"' "$SRC/SlothTeamCodeLoader.kt" | sed 's/^/   robot  SlothTeamCodeLoader.kt:/'
grep -n '/lock"' "$SRC/DeploySloth.kt" | sed 's/^/   laptop DeploySloth.kt:/'
kotlinc -cp "$STD:$API" -d "$W/task" "$SRC"/{DeploySloth,AutoConnect,LoadSettings}.kt "$HERE/stubs/ProcessExecutionException.kt"
echo jar > "$W/proj/libs/to_load.jar"
# The robot is busy loading: its real lock file exists the whole time.
touch "$W/robot/sloth.lock"
cat > "$W/proj/adb" <<A
#!/bin/sh
[ "\$1" = devices ] && { printf 'List\nrobot device\n\n\n'; exit 0; }
[ "\$1" = shell ] && exec sh -c "\$2"
[ "\$1" = push ] && exec cp "\$2" "\$3"
A
chmod +x "$W/proj/adb"
echo "rootProject.name='x'" > "$W/proj/settings.gradle"
cat > "$W/proj/build.gradle" <<A
buildscript { dependencies { classpath files('$W/task') } }
def s = objects.newInstance(dev.frozenmilk.sinister.sloth.LoadSettings)
tasks.register('deploySloth', dev.frozenmilk.sinister.sloth.DeploySloth) {
  outputDir.set(file('libs')); bundleBaseName.set('to_load'); adbExecutable.set(file('adb'))
  deployLocation.set('$W/robot'); getSettings().set(s)
}
A
out="$("$G/bin/gradle" --offline --no-daemon -q -p "$W/proj" deploySloth 2>&1)" || { echo "$out"; exit 1; }
if echo "$out" | grep -q "lock file removed" && [ -f "$W/robot/sloth.lock" ]; then
  echo "SLOTH BUG SHOWN  Sloth's own deploySloth task reported success while sloth.lock was still there"
else echo "NOT REPRODUCED"; echo "$out"; exit 1; fi

echo "2. The later version: a cut-off or slow upload"
javac -nowarn -d "$W/bot" $(find "$HERE/stubs/java" -name '*.java')
kotlinc -cp "$STD:$W/bot" -d "$W/bot" "$SRC/SlothTeamCodeLoader.kt" "$HERE"/stubs/kotlin/*.kt "$HERE/Repro.kt"
go() { java -Dfirst.folder="$W/run/$1" -cp "$W/bot:$STD" ReproKt "$2"; }
go a restart; go a restart-again; go b slow

echo "3. Sloth 0.2.4: the failure the team saw on a real robot (kload.sh lines 4 to 6 in its repo)"
J="$SRC/Sloth-0.2.4-sources.jar"
[ -s "$J" ] || curl -fsSL -o "$J" https://repo.dairy.foundation/releases/dev/frozenmilk/sinister/Sloth/0.2.4/Sloth-0.2.4-sources.jar
# Not "sha256sum -c --quiet": the one on a Mac has no --quiet.
[ "$( (sha256sum "$J" || shasum -a 256 "$J") 2>/dev/null | cut -d' ' -f1)" = 470a036989575d866ad41c50e80dce80e84e84908a62dc6fd2ba0cb6b6e43a7e ] || { echo "Wrong hash: $J"; exit 1; }
unzip -qo "$J" 'dev/frozenmilk/sinister/Sloth*' 'dev/frozenmilk/sinister/SinisterImpl.kt' -d "$W/src024"
V="$W/src024/dev/frozenmilk/sinister"
grep -n 'while (true)' "$V/SinisterImpl.kt" | sed 's/^/   retries with no limit  SinisterImpl.kt:/'
grep -n 'jarToLoad.renameTo' "$V/SlothTeamCodeLoader.kt" | sed 's/^/   takes it at CREATE     SlothTeamCodeLoader.kt:/'
# Sloth's real handleDex, cut out of a file that needs the whole app.
{ printf 'package dev.frozenmilk.sinister\nimport dev.frozenmilk.sinister.util.log.Logger\nimport java.io.IOException\nimport java.util.function.Supplier\nprivate const val TAG = "Sinister"\n'
  sed -n '/^fun <T> handleDex/,/^}/p' "$V/SinisterImpl.kt"; } > "$W/src024/HandleDex.kt"
javac -nowarn -d "$W/bot024" $(find "$HERE/stubs/java" -name '*.java')
kotlinc -cp "$STD:$W/bot024" -d "$W/bot024" "$V/SlothTeamCodeLoader.kt" "$W/src024/HandleDex.kt" "$HERE"/v024/*.kt "$HERE"/stubs/kotlin/{Loading,Util,Notify}.kt
old() { java -Dfirst.folder="$W/run/old" -cp "$W/bot024:$STD" ReproKt "$@"; }
old push; old start 1; old start 2
