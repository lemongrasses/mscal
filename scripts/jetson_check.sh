#!/bin/bash
# Build-and-test check on the target (Jetson Orin, ARM64). Builds and runs the test suite only:
# it does not open, configure or record from any camera, IMU or other device.
#
#   scripts/jetson_check.sh [preset]      preset: headless (default) or dev (needs Qt 5 / 6)
#
# Writes build/<preset>/jetson_check.txt (environment + test summary) for the report, and copies it and
# the test log to $MSCAL_CHECK_OUT when set (scripts/docker_check.sh). MSCAL_GIT_REV names the commit
# when the tree has no git metadata; MSCAL_TEST_TIMEOUT_S limits each test (default 1800 s).
# The first configure fetches pinned dependencies (nlohmann_json, CLI11, apriltag, GoogleTest)
# unless they are installed system-wide, so it needs network access once.
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PRESET="${1:-headless}"
OUT="$ROOT/build/$PRESET/jetson_check.txt"
mkdir -p "$ROOT/build/$PRESET"
{
  echo "date: $(date -Iseconds)"
  if [ -n "${MSCAL_GIT_REV:-}" ]; then
    echo "git: $MSCAL_GIT_REV"
  elif head=$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null); then
    echo "git: $head $(git -C "$ROOT" status --porcelain | wc -l) dirty file(s)"
  else
    echo "git: unknown (no repository metadata, e.g. a container mount of a worktree)"
  fi
  echo "machine: $(uname -m) $(uname -r)"
  [ -f /etc/nv_tegra_release ] && echo "l4t: $(head -1 /etc/nv_tegra_release)"
  echo "os: $(. /etc/os-release; echo "$PRETTY_NAME")"
  echo "compiler: $(c++ --version | head -1)"
  echo "cmake: $(cmake --version | head -1)"
  echo "opencv: $(pkg-config --modversion opencv4 2>/dev/null || echo unknown)"
  echo "cpus: $(nproc), memory: $(free -h | awk '/Mem:/ {print $2}')"
} | tee "$OUT"

set -o pipefail
publish() { [ -n "${MSCAL_CHECK_OUT:-}" ] && cp "$OUT" "$ROOT/build/$PRESET"/jetson_*.log "$MSCAL_CHECK_OUT/" 2>/dev/null; true; }
trap publish EXIT
trap 'echo "check: stopped (signal)" >> "$OUT"; exit 143' TERM INT
start=$(date +%s)
if ! bash "$ROOT/scripts/dev.sh" build "$PRESET" > "$ROOT/build/$PRESET/jetson_build.log" 2>&1; then
  tail -20 "$ROOT/build/$PRESET/jetson_build.log"
  echo "build: FAILED (see build/$PRESET/jetson_build.log)" | tee -a "$OUT"
  exit 1
fi
echo "build: ok ($(( $(date +%s) - start )) s)" | tee -a "$OUT"

bash "$ROOT/scripts/dev.sh" test "$PRESET" --output-on-failure --timeout "${MSCAL_TEST_TIMEOUT_S:-1800}" \
  > "$ROOT/build/$PRESET/jetson_test.log" 2>&1
rc=$?
grep -E "tests passed|Total Test time|\*\*\*" "$ROOT/build/$PRESET/jetson_test.log" | tee -a "$OUT"
echo "test exit code: $rc" | tee -a "$OUT"
exit $rc
