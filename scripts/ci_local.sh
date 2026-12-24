#!/bin/bash
# Everything a push needs, on this PC, with one summary (owner, 2026-11-04: test locally, no GitHub runner minutes;
# 2026-12-22: fewer repeated runs). .github/workflows/ci.yml is started by hand only and still has the older jobs.
#
#   scripts/ci_local.sh [--no-package] [--quick] [--no-arm64] [--native-arm64] [--jetson] [--no-ros2] [--no-datasets] [--act]
#
#   x86_64, on the working tree, with this PC's toolchain (scripts/dev.sh, scripts/dev.local.sh):
#     headless (-Werror, no ROS 2)          all tests
#     dev-ros2 (GUI, ROS 2 listener)        all tests; the listener against a fake driver must have run
#     dev (GUI, no ROS 2)                   only the test of what the page says in such a build
#   ARM64 / Jetson-like (scripts/cross_check.sh: cross-compiled, tested in the emulated Jetson-like image; --jetson: below):
#     headless (-Werror)                    compiled only, tests too
#     package (what the package ships)      all tests that need no dataset, ROS 2 or rosbags
#     the Debian package from that same build, installed and smoke-tested (scripts/package_check.sh)
#
#   The package is made from the commit, so with a modified tracked file the script stops at once:
#   --no-package       tests only, ARM64 on the working tree too (while developing)
#   --quick            ARM64 without the tests over a minute
#   --no-arm64         x86_64 only (no package)
#   --native-arm64     ARM64 tests natively compiled under QEMU instead (scripts/docker_check.sh, HEAD, very slow): for milestones
#   --jetson           this one run may use the real Jetson that MSCAL_CI_JETSON names (scripts/dev.local.sh) for the ARM64
#                      tests, if it is free (scripts/jetson_tests.sh), else emulated; the summary says where. Never without
#                      this option, whatever is set. The owner allowed it on 2026-12-24 for whenever the Jetson is
#                      free: not while somebody collects data there, also between two recordings
#   --no-ros2          a PC without ROS 2: the dev preset gets all tests, dev-ros2 is left out
#   --no-datasets      a PC without the datasets (MSCAL_DATASETS): their tests may be skipped
#   --act              also build-test's x86 entries from ci.yml with act (nektos/act), if installed
#
# Tests run in two passes (scripts/ci_tests.sh). A test skipped that tests/expected_skips.txt does not allow fails its job.
# Summary: build/ci-local/summary.txt. Exit status: 0 when every job passed. Limits: see ci_tests.sh and cross_check.sh.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 2
ARM64=1 NATIVE=0 PACKAGE=1 JETSON=0 ROS2=1 DATASETS=1 ACT=0
QUICK=()
for a in "$@"; do
  case "$a" in
    --no-arm64) ARM64=0 PACKAGE=0 ;;
    --native-arm64) NATIVE=1 ;;
    --no-package) PACKAGE=0 ;;
    --jetson) JETSON=1 ;;
    --no-ros2) ROS2=0 ;;
    --no-datasets) DATASETS=0 ;;
    --quick) QUICK=(--quick) ;;
    --act) ACT=1 ;;
    *) sed -n '5s/^# *//p' "$0" >&2; exit 2 ;;
  esac
done
if [ "$JETSON" = 1 ]; then
  if [ "$ARM64" = 0 ] || [ "$NATIVE" = 1 ] || [ ${#QUICK[@]} != 0 ]; then
    echo "ci_local: --jetson runs all ARM64 tests: not together with --no-arm64, --native-arm64 or --quick" >&2
    exit 2
  fi
  MSCAL_CI_JETSON="${MSCAL_CI_JETSON:-$(. scripts/dev.local.sh 2> /dev/null; echo "${MSCAL_CI_JETSON:-}")}"
  [ -n "$MSCAL_CI_JETSON" ] || { echo "ci_local: --jetson, but MSCAL_CI_JETSON names no Jetson (scripts/dev.local.sh)" >&2; exit 2; }
  export MSCAL_CI_JETSON
else
  unset MSCAL_CI_JETSON
fi
modified="$(git status --porcelain --untracked-files=no | wc -l)"
untracked="$(git ls-files --others --exclude-standard | wc -l)"
if [ "$PACKAGE" = 1 ] && [ "$modified" != 0 ]; then
  echo "ci_local: $modified tracked file(s) modified: no package from an uncommitted state. Commit first, or --no-package:" >&2
  git status --short --untracked-files=no >&2
  exit 2
fi
OUT="$ROOT/build/ci-local"
mkdir -p "$OUT"
SUMMARY="$OUT/summary.txt"
export MSCAL_HARDWARE_POLICY="$OUT/no-hardware-policy/hardware.json"  # never exists: the gate is closed, as in ci_tests.sh
commit="$(git rev-parse HEAD)"
{
  echo "local CI $(date -Iseconds)${*:+  options: $*}"
  echo "commit ${commit:0:7}; $modified tracked file(s) modified, $untracked untracked"
} | tee "$SUMMARY"
failed=0
begin=$SECONDS

job() {  # name, log file, command...; the lines after "== report" in the log go into the summary
  local name="$1" log="$2" t0=$SECONDS state=passed
  shift 2
  echo "== $name (log: $log)"
  "$@" > "$log" 2>&1 || { state=FAILED; failed=1; }
  {
    printf '%-34s %-7s %5ds\n' "$name" "$state" $((SECONDS - t0))
    sed -n '/^== report$/,$p' "$log" | sed '1d; s/^/    /'
    grep '^a download broke' "$log" | sort -u | sed 's/^/    /'  # scripts/cmake_configure.sh
  } | tee -a "$SUMMARY"
  [ "$state" = passed ]
}
not_run() { failed=1; printf '%-34s NOT RUN (%s)\n' "$1" "$2" | tee -a "$SUMMARY"; }

x86_build() { bash scripts/dev.sh configure "$1" && bash scripts/dev.sh build "$1"; }
x86_tests() {  # preset, arguments of ci_report.py
  local preset="$1" rc=0
  shift
  bash scripts/ci_tests.sh "$preset" "$OUT/$preset" || rc=1
  echo "== report"
  python3 scripts/ci_report.py "$OUT/$preset" "$@" || rc=1
  return $rc
}
x86() {  # preset, arguments of ci_report.py
  if job "x86_64 $1: build" "$OUT/$1_build.log" x86_build "$1"; then
    job "x86_64 $1: tests" "$OUT/$1_tests.log" x86_tests "$@"
  else
    not_run "x86_64 $1: tests" "the build failed"
  fi
}
no_ros2_page() {  # what the simple page says in a GUI build without the listener: no other job builds that
  rm -f "$OUT/no_ros2_page.xml"
  x86_build dev && bash scripts/dev.sh test dev -R '^GuiSimple\.TheClosedGateIsExplainedAndNotOpened$' --output-junit "$OUT/no_ros2_page.xml" &&
    grep -q 'status="run"' "$OUT/no_ros2_page.xml"
}
in_docker() {  # command; docker via `sg docker` until the user is in the docker group of the login session
  if docker info > /dev/null 2>&1; then bash -c "$1"; else sg docker -c "$1"; fi
}
arm64() {  # preset, arguments of cross_check.sh
  local rc=0 said
  said="$(in_docker "bash '$ROOT/scripts/cross_check.sh' $*" 2>&1)" || rc=1
  printf '%s\n' "$said"
  echo "== report"
  if [[ " $* " == *" --build-only "* ]]; then printf '%s\n' "$said" | grep -E '^(cross build|build:)'; else cat "$ROOT/build/cross/$1/summary.txt"; fi
  return $rc
}
TESTED="$ROOT/build/cross/package"  # where the results of the ARM64 tests are
arm64_package() {  # arguments of cross_check.sh: emulated; with --jetson on the Jetson if it is there and free
  local rc=0
  if [ "$JETSON" = 1 ]; then
    in_docker "bash '$ROOT/scripts/cross_check.sh' package --build-only $*" || { echo "== report"; echo "the build failed"; return 1; }
    in_docker "bash '$ROOT/scripts/jetson_tests.sh'" || rc=$?
    if [ "$rc" = 0 ] || [ "$rc" = 1 ]; then
      TESTED="$ROOT/build/cross/jetson"
      echo "== report"
      cat "$TESTED/summary.txt"
      return "$rc"
    fi
    rc=0
    arm64 package "$@" || rc=1
    cat "$ROOT/build/cross/jetson/summary.txt"
    return $rc
  fi
  arm64 package "${QUICK[@]}" "$@"
}
arm64_native() {  # preset
  local rc=0
  in_docker "bash '$ROOT/scripts/docker_check.sh' '$1'" || rc=1
  echo "== report"
  cat "$ROOT/build/docker-jetson/jetson_check.txt"
  return $rc
}
package() {
  local rc=0
  in_docker "bash '$ROOT/scripts/package_check.sh'" || rc=1
  echo "== report"
  cat "$ROOT/build/package-arm64/summary.txt"
  if [ "$NATIVE" = 1 ]; then
    echo "the tests ran on a native build, not on the packaged programs"
  elif cmp "$TESTED/programs.sha256" "$ROOT/build/package-arm64/programs.sha256"; then
    echo "the packaged programs are the tested ones (sha256 before packing)"
  else
    echo "the packaged programs are NOT the tested ones"
    rc=1
  fi
  return $rc
}

without=()
if [ "$DATASETS" = 0 ]; then
  without+=(datasets)
elif [ -z "$(. scripts/dev.local.sh 2> /dev/null; echo "${MSCAL_DATASETS:-}")" ]; then
  echo "MSCAL_DATASETS is not set: the dataset tests will be skipped and their jobs FAIL (--no-datasets allows it)" | tee -a "$SUMMARY"
fi
[ "$ROS2" = 0 ] && without+=(ros2)
report=()
[ ${#without[@]} -gt 0 ] && report=(--without "$(IFS=,; echo "${without[*]}")")

x86 headless "${report[@]}"
if [ "$ROS2" = 1 ]; then
  x86 dev-ros2 "${report[@]}" --must-pass Ros2.TheListenerReceivesFromARunningDriver
  job "x86_64 dev: page without ROS 2" "$OUT/dev.log" no_ros2_page
else
  x86 dev "${report[@]}"
fi
if [ "$ARM64" = 1 ] && [ "$NATIVE" = 1 ]; then
  job "arm64 headless (native, emulated)" "$OUT/arm64_headless.log" arm64_native headless
  job "arm64 package (native, emulated)" "$OUT/arm64_package.log" arm64_native package
elif [ "$ARM64" = 1 ]; then
  source=()
  [ "$PACKAGE" = 1 ] || source=(--worktree)  # with the package: the commit, so that one build serves both
  job "arm64 headless: compile only" "$OUT/arm64_headless.log" arm64 headless --build-only "${source[@]}"
  job "arm64 package preset: tests" "$OUT/arm64_package.log" arm64_package "${source[@]}"
fi
[ "$PACKAGE" = 1 ] && job "arm64 Debian package" "$OUT/package.log" package
if [ "$ACT" = 1 ]; then
  if command -v act > /dev/null 2>&1; then
    for preset in headless dev; do
      job "act build-test x86 $preset" "$OUT/act_$preset.log" \
        sg docker -c "cd '$ROOT' && act push -j build-test --matrix runner:ubuntu-22.04 --matrix preset:$preset \
          -P ubuntu-22.04=catthehacker/ubuntu:act-22.04 --artifact-server-path '$OUT/act-artifacts'"
    done
  else
    echo "act: skipped (not installed)" | tee -a "$SUMMARY"
  fi
fi
if [ "$(git rev-parse HEAD)" != "$commit" ] || [ "$(git status --porcelain --untracked-files=no | wc -l)" != "$modified" ]; then
  echo "the working tree changed while the jobs ran: this summary belongs to no single state" | tee -a "$SUMMARY"
  failed=1
fi
{
  echo "total $((SECONDS - begin)) s"
  if [ "$failed" = 1 ]; then echo "result: FAILED"
  elif [ "$PACKAGE" = 1 ] && [ ${#QUICK[@]} = 0 ] && [ ${#without[@]} = 0 ]; then echo "result: passed, everything a push needs"
  else echo "result: passed, but not everything a push needs (options)"; fi
} >> "$SUMMARY"
echo
cat "$SUMMARY"
exit $failed
