# Sets JAVA_HOME to a Java 11 or newer that can compile. Android Studio brings one.
ok() { [ -x "$1/bin/javac" ] && v=$("$1/bin/javac" -version 2>&1 | sed -n 's/^javac \([0-9]*\).*/\1/p') && [ "${v:-0}" -ge 11 ]; }
find_java() {
  for h in "$JAVA_HOME" "/Applications/Android Studio.app/Contents/jbr/Contents/Home" "$HOME/Applications/Android Studio.app/Contents/jbr/Contents/Home" \
    "$(/usr/libexec/java_home 2>/dev/null)" "$HOME/android-studio/jbr" /opt/android-studio/jbr /snap/android-studio/current/jbr \
    "$(j=$(command -v javac) && j=$(readlink -f "$j" 2>/dev/null) && dirname "$(dirname "$j")")"; do
    [ -n "$h" ] && ok "$h" && { JAVA_HOME=$h; return; }
  done
  echo "No Java that can compile was found. Install Android Studio, then open this again."; [ -t 0 ] && { echo "Press Enter to close."; read -r _; }; exit 1
}
find_java; J="$JAVA_HOME/bin"
