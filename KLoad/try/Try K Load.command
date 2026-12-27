#!/bin/sh
# Double-click me. Starts K Load's test page with a pretend robot and opens it in the browser.
cd "$(dirname "$0")" || exit 1
. ./java.sh
echo "Getting K Load ready"
rm -rf build/load build/ftc; mkdir -p build/load build/ftc
find load/ftc -name '*.java' > build/ftc.txt
find ../core/src/main ../cli/src/main load/src -name '*.java' > build/load.txt
"$J/javac" --release 8 -nowarn -Xlint:none -encoding UTF-8 -d build/ftc @build/ftc.txt && "$J/javac" --release 11 -nowarn -Xlint:none -cp build/ftc -d build/load @build/load.txt || { [ -t 0 ] && read -r _; exit 1; }
exec "$J/java" -cp build/load:build/ftc com.kalipso.kload.cli.LoadLab load/web "$HOME/.kload/test-page" 8004 "$@"
