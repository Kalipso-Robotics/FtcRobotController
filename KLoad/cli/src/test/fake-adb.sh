#!/bin/sh
# Stands in for adb. FAKE_ROOT is the robot's shared folder. FAKE_MODE picks how the link misbehaves.
# FAKE_LOSE="n how" breaks the link at the n-th adb call. FAKE_CALLS is a file that counts them.
#   before: from that call on nothing gets through
#   after:  that call runs on the robot, but its reply and everything later is lost
#   once:   that call runs, only its reply is lost
if [ -n "$FAKE_LOSE" ]; then
  echo x >> "$FAKE_CALLS"
  n=$(wc -l < "$FAKE_CALLS"); at=${FAKE_LOSE% *}; how=${FAKE_LOSE#* }
  gone() { echo "error: device offline"; exit 1; }
  [ "$n" -gt "$at" ] && [ "$how" != once ] && gone
  if [ "$n" -eq "$at" ]; then
    [ "$how" = before ] && gone
    (FAKE_LOSE= "$0" "$@") >/dev/null 2>&1
    gone
  fi
fi
[ "$1" = devices ] && {
  echo "List of devices attached"
  case "$FAKE_MODE" in
    nobody) ;;
    offline) printf 'robot1\toffline\n' ;;
    two) printf 'robot1\tdevice\nphone\tdevice\n' ;;
    *) printf 'robot1\tdevice\n' ;;
  esac
  exit 0
}
[ "$1" = -s ] && shift 2
here() { printf '%s' "$1" | sed "s#/sdcard/FIRST/kload#$FAKE_ROOT#g;s#/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs#$FAKE_ROOT/../RobotLogs#g"; }
case "$1" in
  push)
    to="$(here "$3")"
    case "$FAKE_MODE" in
      cut) head -c 100 "$2" > "$to"; echo "adb: error: failed to copy: connection reset"; exit 1 ;;
      cut-quietly) head -c 100 "$2" > "$to" ;;
      flip)
        # The byte written must differ from the one there, which is X about once in 256 bundles.
        c=X; [ "$(dd if="$2" bs=1 skip=200 count=1 2>/dev/null)" = X ] && c=Y
        cp "$2" "$to"; printf %s "$c" | dd of="$to" bs=1 seek=200 conv=notrunc 2>/dev/null ;;
      hang) exec sleep 60 ;;
      *) cp "$2" "$to" ;;
    esac
    echo "1 file pushed" ;;
  pull) cp "$(here "$2")" "$3" ;;
  version) echo "Android Debug Bridge version 1.0.41"; echo "Installed as $0" ;;
  shell)
    # FAKE_MODE=taken: the robot picks the upload up as soon as it is handed over, then says nothing.
    if [ "$FAKE_MODE" = taken ]; then case "$2" in "mv "*) sh -c "$(here "$2")"; rm -f "$FAKE_ROOT"/inbox/*; exit 0 ;; esac; fi
    # logcat is a file next to the shared folder, or nothing.
    case "$2" in logcat*) cat "$FAKE_ROOT/../logcat" 2>/dev/null; exit 0 ;; esac
    case "$2" in "pidof com.qualcomm.ftcrobotcontroller")
      # The file pids next to the shared folder has the answers in order. The last one stays.
      p="$FAKE_ROOT/../pids"; [ -f "$p" ] || { echo 4321; exit 0; }
      head -1 "$p"; [ "$(wc -l < "$p")" -gt 1 ] && { tail -n +2 "$p" > "$p.new"; mv "$p.new" "$p"; }
      exit 0 ;; esac
    out="$(sh -c "$(here "$2")" 2>&1)"; code=$?
    [ "$FAKE_MODE" = crlf ] && { printf '%s\n' "$out" | sed 's/$/\r/'; exit $code; }
    [ -n "$out" ] && printf '%s\n' "$out"
    exit $code ;;
esac
