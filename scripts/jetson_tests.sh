#!/bin/bash
# The ARM64 tests of the package preset on a real Jetson, when one can be reached and nobody needs it. Used by
# scripts/ci_local.sh --jetson, and only then, after `cross_check.sh package --build-only`; cross_check.sh runs them
# emulated otherwise. The owner allowed it on 2026-12-24 for whenever the Jetson is free, for this test run only.
# Not while somebody collects data there: between two recordings, with mscal closed, this script would find it free.
#
#   scripts/jetson_tests.sh [--bundle <folder>]     MSCAL_CI_JETSON=<user>@<host> (scripts/dev.local.sh; key login)
#
# Copies the test programs, the ctest files and the sources they were built from to ~/mscal-ci there, runs
# scripts/ci_tests.sh natively, brings the results back and removes the folder. scripts/jetson_side.py does the part
# on the Jetson: it looks first, and every 3 s during the run, whether mscal or mscal-gui runs there, aio_record
# or somebody else records or a recording file is being written, and stops the CI's own processes then. Drivers that only run do
# not count. No sudo, nothing installed, no window, no device, no ROS topic, no hardware policy file, nothing written
# outside ~/mscal-ci. What remains: a recording that starts between
# two looks shares the machine with the tests for up to about 3 s and the time to stop them.
# Not run there: Ros2.TheListenerReceivesFromARunningDriver (opens topics) and the dataset tests (no datasets there).
#
#   --bundle   a folder already prepared (src/ with build/package in it) instead of the build volume: to test this script
#
# Results in build/cross/jetson/: summary.txt, test.log, tests.xml, timing.xml, programs.sha256.
# Exit status: 0 passed; 1 a test failed there, was skipped without being allowed to, or used another mscal; 3 it could not be used, summary.txt says why (then test emulated).
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUNDLE=""
if [ "${1:-}" = --bundle ] && [ $# = 2 ]; then
  BUNDLE="$(cd "$2" && pwd)" || exit 2
elif [ $# != 0 ]; then
  echo "usage: scripts/jetson_tests.sh [--bundle <folder>]" >&2
  exit 2
fi
OUT="$ROOT/build/cross/jetson"
mkdir -p "$OUT" || exit 2
rm -f "${OUT:?}"/{summary.txt,test.log,tests.xml,timing.xml,programs.sha256,status.json,expected.txt}
WORK="$(mktemp -d)" || exit 2
HOST="${MSCAL_CI_JETSON:-}"
FOLDER=mscal-ci  # below the home there; jetson_side.py refuses any other place
OPTIONS=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3
         -o ControlMaster=auto -o "ControlPath=$WORK/ssh" -o ControlPersist=60)
send() { timeout "${T:-30}" ssh "${OPTIONS[@]}" "$HOST" "$1"; }  # with this command's input
there() { send "$1" < /dev/null; }
side() { T="${T:-60}" send "python3 -I - $1 $FOLDER" < "$ROOT/scripts/jetson_side.py"; }
last() { tail -n 1 "$WORK/$1" 2> /dev/null; }
prepared=0
finish() {
  if [ "$prepared" = 1 ]; then
    side clean > "$WORK/clean" 2>&1 || echo "the CI's folder on the Jetson was not removed: $(last clean)" | tee -a "$OUT/summary.txt"
    prepared=0
  fi
  [ -z "$HOST" ] || ssh "${OPTIONS[@]}" -O exit "$HOST" > /dev/null 2>&1
  rm -rf "${WORK:?}"
}
trap finish EXIT
trap 'exit 130' INT TERM
not_used() {
  echo "Jetson not used: $1" | tee "$OUT/summary.txt"
  exit 3
}

[ -n "$HOST" ] || not_used "MSCAL_CI_JETSON is not set"
T=15 there true 2> "$WORK/err" || not_used "no connection ($(last err))"
why="$(side guard 2> "$WORK/err")" || not_used "${why:-the check failed: $(last err)}"

# A test that uses a path as it was compiled in would only fail there: said here instead (tests/unit/tree_path.hpp).
TREE="${BUNDLE:+$BUNDLE/src}"
fixed="$(grep -HnE 'MSCAL_(FIXTURES_DIR|SOURCE_DIR|CLI|FOREIGN_WORKSPACE)\b' "${TREE:-$ROOT/build/cross/src}"/tests/unit/*.[ch]pp 2> /dev/null |
  grep -vE 'tree_path|:[0-9]+: *//' | head -n 1 | sed 's|.*/tests/|tests/|; s|: .*||')"
[ -z "$fixed" ] || not_used "a test uses a compiled-in path without tree_path(): $fixed"

if [ -z "$BUNDLE" ]; then
  BUNDLE="$WORK/bundle"
  mkdir -p "$BUNDLE/src/build/package"
  VOLUME="mscal-cross-build-$(printf %s "$ROOT" | cksum | cut -d" " -f1)"  # as cross_check.sh
  rsync -a --exclude=/build "$ROOT/build/cross/src/" "$BUNDLE/src/" &&
    docker run --rm -v "$VOLUME:/src/build:ro" mscal-cross-arm64 bash -c 'cd /src/build/package && {
      find bin -type f; find . -name CTestTestfile.cmake; find tests -name "*_include*.cmake"; } | tar -cf - -T -' |
    tar -x -C "$BUNDLE/src/build/package" || not_used "the build could not be read for copying"
fi
(cd "$BUNDLE/src/build/package/bin" && sha256sum $(ls | grep -xE "mscal|mscal-gui|mscal-bench-recording")) > "$OUT/programs.sha256" &&
  (cd "$BUNDLE/src" && find . -type f -print0 | sort -z | xargs -0 sha256sum) > "$WORK/all.sha256" ||
  not_used "the build has no programs"

why="$(side prepare 2> "$WORK/err")" || not_used "${why:-its folder could not be made: $(last err)}"
prepared=1
t0=$SECONDS
# tar, not rsync: it is on every Ubuntu, and nothing may be installed there.
tar -c -C "$BUNDLE" src -C "$ROOT/scripts" jetson_side.py -C "$WORK" all.sha256 | T=600 send "tar -x -C $FOLDER" 2> "$WORK/err" ||
  not_used "copying failed ($(last err))"
T=120 there "cd $FOLDER/src && sha256sum -c --quiet ../all.sha256" > "$WORK/err" 2>&1 || not_used "the copy differs from the build ($(last err))"
copy_s=$((SECONDS - t0))
there "cd $FOLDER && touch heartbeat && export MSCAL_CI_JOBS=${MSCAL_CI_JETSON_JOBS:-6} MSCAL_CI_TIMING_JOBS=${MSCAL_CI_TIMING_JOBS:-2} \
  MSCAL_CI_SILENT_S=${MSCAL_CI_SILENT_S:-90} && { setsid nohup python3 -I jetson_side.py run \"\$PWD\" > side.log 2>&1 < /dev/null & }" \
  2> "$WORK/err" || not_used "the tests could not be started ($(last err))"

# Every 5 s: a sign of life for the other side, and its state. No answer for 60 s: given up (the other side stops itself).
# Whether it is alive is asked before the state is read: a run that ends in between has then written its result.
answer="touch -c $FOLDER/heartbeat; if pgrep -f '[j]etson_side.py run' > /dev/null; then a=alive; else a=gone; fi; \
  if [ -e $FOLDER/out/status.json ]; then cat $FOLDER/out/status.json; else echo '{\"state\": \"starting\"}'; fi; echo; echo \$a"
state="" lost=$SECONDS
while :; do
  sleep "${MSCAL_CI_POLL_S:-5}"
  if T=20 there "$answer" > "$WORK/answer" 2> "$WORK/err"; then
    lost=$SECONDS
    head -n 1 "$WORK/answer" > "$OUT/status.json"
    state="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["state"])' "$OUT/status.json" 2> /dev/null)"
    case "$state" in
      running | starting | "") [ "$(last answer)" = alive ] || not_used "the run there ended without a result" ;;
      *) break ;;
    esac
  elif [ $((SECONDS - lost)) -ge "${MSCAL_CI_LOST_S:-60}" ]; then
    not_used "the connection was lost during the run ($(last err))"
  fi
done
field() {
  python3 -c 'import json,sys; v=json.load(open(sys.argv[1])).get(sys.argv[2], ""); print(" ".join(v) if isinstance(v, list) else v)' "$OUT/status.json" "$1"
}
[ "$state" = "done" ] || not_used "$state at $(field when) after $(field seconds) s: $(field reason)"
T=120 there "tar -c -C $FOLDER/out ." 2> "$WORK/err" | tar -x -C "$OUT" --no-same-owner || not_used "the results could not be fetched ($(last err))"
T=120 send "cd $FOLDER/src/build/package/bin && sha256sum -c --quiet -" < "$OUT/programs.sha256" > /dev/null 2>&1 ||
  not_used "the programs there changed during the run"
# Results missing and no test failed: the tests were killed (memory?), which says nothing about the build.
if ! { [ -s "$OUT/tests.xml" ] && [ -s "$OUT/timing.xml" ]; } && ! grep -qE '\*\*\*(Failed|Timeout|Exception|Not Run)' "$OUT/test.log"; then
  not_used "the tests there ended without all results, none had failed"
fi
rc=0
{
  echo "on the Jetson (real device, native ARM64): $(field seconds) s with its checks, copying ${copy_s} s"
  python3 "$ROOT/scripts/ci_report.py" "$OUT" --without datasets,rosbags --expected "$OUT/expected.txt" || rc=1
  echo "  not run there: Ros2.TheListenerReceivesFromARunningDriver (opens ROS topics; runs on x86)"
  [ "$(field exit)" = 0 ] || { echo "  ctest ended with an error"; rc=1; }
  [ -z "$(field foreign)" ] || { echo "  programs other than the tested build ran: $(field foreign)"; rc=1; }
} > "$OUT/summary.txt"
cat "$OUT/summary.txt"
exit $rc
