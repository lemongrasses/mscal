#!/bin/bash
# Local CI: the jobs of .github/workflows/ci.yml on this PC, without GitHub runner minutes (owner,
# 2026-11-04: test locally; the development environment is the same).
#
#   scripts/ci_local.sh [--quick] [--no-arm64] [--native-arm64] [--act]
#
#   x86_64 (ci.yml build-test, ubuntu-22.04 entries): scripts/dev.sh build + test for the headless (-Werror)
#     and dev (Qt GUI) presets, on the working tree, with this PC's toolchain (scripts/dev.local.sh). Dataset
#     tests run when MSCAL_DATASETS is set (CI skips them: no datasets there).
#   ARM64 / Jetson (ci.yml jetson-like): scripts/cross_check.sh headless and dev on the working tree:
#     cross-compiled against the Jetson-like image's libraries (NVIDIA's OpenCV 4.8.0), tests run in that
#     image (emulated ARM64). Incremental (one changed file: seconds to build); full tests ~8 / ~11 min,
#     --quick leaves out the tests over a minute (~1.5 min). --native-arm64 instead compiles natively under
#     QEMU on the committed HEAD (scripts/docker_check.sh, ~25 / ~50 min): for milestones. --no-arm64 skips.
#     Not covered locally: build-test's ubuntu-22.04-arm entry with Ubuntu's OpenCV 4.5.4 (the Jetson job
#     covers ARM64 with the device's OpenCV).
#   --act: additionally run build-test's x86 entries from ci.yml itself with act (nektos/act), if installed.
#
# Summary: build/ci-local/summary.txt (one line per job, the commit, whether the working tree was dirty).
# Exit status: 0 when every job passed.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARM64=1
NATIVE=0
QUICK=()
ACT=0
for a in "$@"; do
  case "$a" in
    --no-arm64) ARM64=0 ;;
    --native-arm64) NATIVE=1 ;;
    --quick) QUICK=(--quick) ;;
    --act) ACT=1 ;;
    *) echo "usage: scripts/ci_local.sh [--quick] [--no-arm64] [--native-arm64] [--act]" >&2; exit 2 ;;
  esac
done
OUT="$ROOT/build/ci-local"
mkdir -p "$OUT"
SUMMARY="$OUT/summary.txt"
rev="$(git -C "$ROOT" rev-parse --short HEAD)"
dirty="$(git -C "$ROOT" status --porcelain | wc -l)"
{
  echo "local CI $(date -Iseconds)"
  echo "commit $rev; $dirty uncommitted file(s) (tested: the working tree; with --native-arm64 the ARM64 jobs test the committed HEAD)"
} > "$SUMMARY"
failed=0

job() {  # name, log file, command...
  local name="$1" log="$2"
  shift 2
  local t0=$SECONDS
  echo "== $name (log: $log)"
  if "$@" > "$log" 2>&1; then
    printf '%-28s passed  %5ds  %s\n' "$name" $((SECONDS - t0)) "$(grep -E 'tests passed' "$log" | tail -1)" | tee -a "$SUMMARY"
  else
    printf '%-28s FAILED  %5ds  %s\n' "$name" $((SECONDS - t0)) "$(grep -E 'tests passed|tests failed|error' "$log" | tail -1)" | tee -a "$SUMMARY"
    failed=1
  fi
}

x86() {  # preset
  bash "$ROOT/scripts/dev.sh" build "$1" && bash "$ROOT/scripts/dev.sh" test "$1" --output-on-failure
}
in_docker() {  # command; docker via `sg docker` until the user is in the docker group of the login session
  if docker info > /dev/null 2>&1; then bash -c "$1"; else sg docker -c "$1"; fi
}
arm64() {  # preset
  if [ "$NATIVE" = 1 ]; then
    in_docker "bash '$ROOT/scripts/docker_check.sh' '$1'" && cat "$ROOT/build/docker-jetson/jetson_check.txt"
  else
    in_docker "bash '$ROOT/scripts/cross_check.sh' '$1' --worktree ${QUICK[*]}"
  fi
}

job "x86_64 headless (-Werror)" "$OUT/x86_headless.log" x86 headless
job "x86_64 dev (GUI)" "$OUT/x86_dev.log" x86 dev
if [ "$ARM64" = 1 ]; then
  how="$([ "$NATIVE" = 1 ] && echo native || echo cross)${QUICK[*]:+ quick}"
  job "arm64 jetson-like headless ($how)" "$OUT/arm64_headless.log" arm64 headless
  job "arm64 jetson-like dev ($how)" "$OUT/arm64_dev.log" arm64 dev
fi
if [ "$ACT" = 1 ]; then
  if command -v act > /dev/null 2>&1; then
    for preset in headless dev; do
      job "act build-test x86 $preset" "$OUT/act_$preset.log" \
        sg docker -c "cd '$ROOT' && act push -j build-test --matrix runner:ubuntu-22.04 --matrix preset:$preset \
          -P ubuntu-22.04=catthehacker/ubuntu:act-22.04 --artifact-server-path '$OUT/act-artifacts'"
    done
  else
    echo "act                          skipped (not installed)" | tee -a "$SUMMARY"
  fi
fi
echo
cat "$SUMMARY"
exit $failed
