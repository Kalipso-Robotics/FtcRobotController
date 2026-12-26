#!/usr/bin/env bash
# Keeps Kalipso's copy of the Cubelib path follower identical to the library, except for the package prefix.
#   ./follower-sync.sh check         print every difference; exit 1 if any
#   ./follower-sync.sh to-cubelib    Kalipso -> library (normal: Kalipso tests first)
#   ./follower-sync.sh from-cubelib  library -> Kalipso
# The library checkout is $CUBELIB_DIR, or ../FtcRobotController next to this repo.
set -euo pipefail
export LC_ALL=C
cd "$(dirname "$0")"
KAL=$PWD
LIB=${CUBELIB_DIR:-$KAL/../FtcRobotController}

# ---- The mapping (the only place it is written down) ----
LIB_PKG=io.github.kleongf.cubelib
KAL_PKG=org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit
LIB_MAIN=Cubelib/src/main/java/io/github/kleongf/cubelib
LIB_TEST=Cubelib/src/test/java/io/github/kleongf/cubelib
KAL_MAIN=TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/pursuit
KAL_TEST=TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/pursuit
# Shared folders and files, relative to the main / test roots. Everything else in either repo is not shared.
MAIN_ITEMS="path drive localization math/MathUtil.java math/Matrix.java time/Clock.java"
TEST_ITEMS="path drive localization time/FakeClock.java"
# The same list as a pattern for imports: path|drive|localization|math\.MathUtil|...
SHARED_NAMES=$(for item in $MAIN_ITEMS $TEST_ITEMS; do item=${item%.java}; echo "${item//\//\\.}"; done | paste -sd '|' -)

die() { echo "follower-sync: $*" >&2; exit 1; }

usage() {
  cat <<EOF
usage: ./follower-sync.sh check | to-cubelib | from-cubelib
  check         show every difference between Kalipso's copy and the library (exit 1 if any)
  to-cubelib    copy Kalipso -> library. The normal direction: Kalipso tests first.
  from-cubelib  copy library -> Kalipso
Both copies overwrite the target, so work committed only there is replaced and files that are not
at the source are deleted. They refuse if the target's shared paths have uncommitted or untracked
changes, list what they changed, and end by running check.
Library checkout: \$CUBELIB_DIR, or ../FtcRobotController (now: $LIB)
EOF
  exit 2
}

esc() { printf '%s' "$1" | sed 's/\./\\./g'; }
K2L="s/$(esc "$KAL_PKG")/$LIB_PKG/g"
L2K="s/$(esc "$LIB_PKG")/$KAL_PKG/g"

# stage <src-repo> <main-root> <test-root> <dest> <sed-or-"">: copy the shared files into dest/{main,test}/..., swapping the prefix.
stage() {
  local repo=$1 mroot=$2 troot=$3 dest=$4 fwd=$5 rev kind root items item f
  [ "$fwd" = "$K2L" ] && rev=$L2K || rev=$K2L
  for kind in main test; do
    if [ $kind = main ]; then root=$mroot items=$MAIN_ITEMS; else root=$troot items=$TEST_ITEMS; fi
    for item in $items; do
      [ -e "$repo/$root/$item" ] || die "$repo has no $root/$item. Is it on a branch with the follower? Nothing was changed."
      find "$repo/$root/$item" -type f ! -name .DS_Store | while IFS= read -r f; do
        local rel=${f#"$repo/$root/"}
        mkdir -p "$dest/$kind/$(dirname "$rel")"
        if [ -z "$fwd" ]; then cp "$f" "$dest/$kind/$rel"; else
          sed "$fwd" "$f" > "$dest/$kind/$rel"
          sed "$rev" "$dest/$kind/$rel" | cmp -s - "$f" || die "prefix swap would not round-trip: $f"
        fi
      done
      [ -e "$dest/$kind/$item" ] || die "$repo/$root/$item has no files to copy. Nothing was changed."
    done
  done
}

# Writes both sides in library form to $1/kal and $1/lib.
stage_both() {
  mkdir -p "$1/kal" "$1/lib"
  stage "$KAL" "$KAL_MAIN" "$KAL_TEST" "$1/kal" "$K2L"
  stage "$LIB" "$LIB_MAIN" "$LIB_TEST" "$1/lib" ""
}

# Shared Kalipso files may only name other shared Kalipso code.
forbidden() {
  local f hits=0 bad
  while IFS= read -r f; do
    bad=$(grep -on 'org\.firstinspires\.ftc\.teamcode[A-Za-z0-9_.]*' "$f" \
      | grep -Ev ":$(esc "$KAL_PKG")\.(($SHARED_NAMES)(\.|\$)|[a-z]+\$)" || true)
    [ -z "$bad" ] || { echo "$f: names other Kalipso code:" >&2; echo "$bad" | sed 's/^/    line /' >&2; hits=1; }
  done < <(
    for item in $MAIN_ITEMS; do [ -e "$KAL_MAIN/$item" ] && find "$KAL_MAIN/$item" -type f; done
    for item in $TEST_ITEMS; do [ -e "$KAL_TEST/$item" ] && find "$KAL_TEST/$item" -type f; done
  )
  return $hits
}

need_lib() {
  [ -d "$LIB" ] || die "no Cubelib checkout at $LIB. Clone it there or set CUBELIB_DIR."
  [ -d "$LIB/$LIB_MAIN" ] || die "$LIB has no $LIB_MAIN. Is it the Cubelib repo, on a branch with the follower?"
  LIB=$(cd "$LIB" && pwd)
}

do_check() {
  need_lib
  local tmp rc=0; tmp=$(mktemp -d)
  stage_both "$tmp"
  (cd "$tmp" && diff -ruN lib kal) && echo "check: identical (kal = Kalipso with prefix swapped, lib = library)" || rc=1
  rm -rf "$tmp"
  [ $rc = 0 ] || echo "check: DIFFERENT. '-' is the library, '+' is Kalipso." >&2
  forbidden || rc=1
  return $rc
}

# copy <src-repo> <src-main> <src-test> <src-sed> <dst-repo> <dst-main> <dst-test>
copy() {
  local item kind root items dirty
  tmp=$(mktemp -d) dst=$5 paths=() copying=""
  for item in $MAIN_ITEMS; do paths+=("$6/$item"); done
  for item in $TEST_ITEMS; do paths+=("$7/$item"); done
  trap cleanup EXIT

  git -C "$dst" rev-parse --git-dir >/dev/null 2>&1 || die "$dst is not a git repo, so a copy could not be undone."
  dirty=$(git -C "$dst" status --porcelain --ignored --untracked-files=all -- "${paths[@]}" ':(exclude,glob)**/.DS_Store')
  [ -z "$dirty" ] || { echo "$dirty" >&2; die "$dst has uncommitted, untracked or ignored files in the shared paths (above). Commit or stash them first. Nothing was changed."; }

  # git status does not show edits to files marked skip-worktree (S) or assume-unchanged (lower case).
  dirty=$(git -C "$dst" ls-files -v -- "${paths[@]}" | grep '^[Sa-z]' || true)
  [ -z "$dirty" ] || { echo "$dirty" >&2; die "git ignores edits to these files in $dst (above). Undo that with git update-index --no-skip-worktree --no-assume-unchanged. Nothing was changed."; }

  stage "$1" "$2" "$3" "$tmp" "$4"
  copying=yes
  for kind in main test; do
    if [ $kind = main ]; then root=$6 items=$MAIN_ITEMS; else root=$7 items=$TEST_ITEMS; fi
    for item in $items; do
      rm -rf "${dst:?}/$root/$item"
      if [ -e "$tmp/$kind/$item" ]; then
        mkdir -p "$dst/$root/$(dirname "$item")"
        cp -R "$tmp/$kind/$item" "$dst/$root/$item"
      fi
    done
  done
  copying=""
  echo "Changed in $dst (nothing below means it was already the same):"
  git -C "$dst" status --short --ignored --untracked-files=all -- "${paths[@]}"
  do_check
}

# The shared paths matched the last commit before the copy began, so an unfinished copy can go back to it.
cleanup() {
  local path
  rm -rf "$tmp"
  [ -n "$copying" ] || return 0
  for path in "${paths[@]}"; do
    git -C "$dst" checkout -q HEAD -- "$path" 2>/dev/null || true
    git -C "$dst" clean -fdq -- "$path"
  done
  if [ -z "$(git -C "$dst" status --porcelain -- "${paths[@]}")" ]; then
    echo "follower-sync: the copy did not finish. The shared files in $dst are back to its last commit." >&2
  else
    echo "follower-sync: the copy did not finish, and $dst could not be put back. Run there: git checkout HEAD -- ${paths[*]}" >&2
  fi
}

[ $# -eq 1 ] || usage
case "$1" in
  check) do_check ;;
  to-cubelib)
    need_lib
    forbidden || die "a shared Kalipso file names other Kalipso code. Nothing was changed."
    copy "$KAL" "$KAL_MAIN" "$KAL_TEST" "$K2L" "$LIB" "$LIB_MAIN" "$LIB_TEST" ;;
  from-cubelib)
    need_lib
    copy "$LIB" "$LIB_MAIN" "$LIB_TEST" "$L2K" "$KAL" "$KAL_MAIN" "$KAL_TEST" ;;
  *) usage ;;
esac
