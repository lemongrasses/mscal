#!/bin/bash
# The tests of one built preset, for the CI scripts (ci_local.sh, cross_check.sh), in two passes: first all but the
# label "timing", with many jobs; then the tests that depend on real time (tests/CMakeLists.txt), with few jobs
# and nothing heavy beside them. The second pass runs also when the first one failed.
#
#   scripts/ci_tests.sh <preset> <results folder> [ctest arguments for both passes]
#
#   MSCAL_CI_JOBS [8]  MSCAL_CI_TIMING_JOBS [2]
#
# Writes tests.xml and timing.xml (JUnit) for scripts/ci_report.py. Exit status: 0 when both passes passed.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ $# -ge 2 ] || { echo "usage: scripts/ci_tests.sh <preset> <results folder> [ctest arguments]" >&2; exit 2; }
PRESET="$1"
mkdir -p "$2" && OUT="$(cd "$2" && pwd)" || exit 2
shift 2
cd "$ROOT" || exit 2
rm -f "$OUT/tests.xml" "$OUT/timing.xml"
# This machine's hardware policy is not read: the file named here never exists, so the gate is closed for every test.
export MSCAL_HARDWARE_POLICY="$OUT/no-hardware-policy/hardware.json"
[ ! -e "$MSCAL_HARDWARE_POLICY" ] || { echo "ci_tests: $MSCAL_HARDWARE_POLICY exists; it must not" >&2; exit 2; }
rc=0
echo "== $PRESET: all but the timing tests, ${MSCAL_CI_JOBS:-8} jobs"
bash scripts/dev.sh test "$PRESET" -LE '^timing$' -j "${MSCAL_CI_JOBS:-8}" --output-junit "$OUT/tests.xml" "$@" || rc=1
echo "== $PRESET: the timing tests, ${MSCAL_CI_TIMING_JOBS:-2} jobs"
bash scripts/dev.sh test "$PRESET" -L '^timing$' -j "${MSCAL_CI_TIMING_JOBS:-2}" --output-junit "$OUT/timing.xml" "$@" || rc=1
# e2e_bench_recording looks for a policy file under its own HOME; with the variable above it would be written here.
[ ! -e "$MSCAL_HARDWARE_POLICY" ] || { echo "ci_tests: a test wrote a hardware policy file: $MSCAL_HARDWARE_POLICY"; rc=1; }
exit $rc
