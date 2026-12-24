#!/bin/bash
# ARM64 / Jetson-like check with a cross-compiled build (faster than scripts/docker_check.sh, which compiles
# under QEMU): compile on this x86_64 PC with GCC 11 for aarch64 against the Jetson-like image's /usr
# (docker/cross-arm64), then run the tests in the Jetson-like image itself (emulated ARM64, NVIDIA's OpenCV
# 4.8.0), on the same build tree. Builds and tests only; no device access.
#
#   scripts/cross_check.sh [headless|dev|package] [--quick] [--worktree] [--build-only]
#
#   package     what the ARM64 package ships (Release, GUI, ROS 2 listener), with tests; scripts/package_check.sh
#               packs the programs of this build
#   --build-only  compile (tests too), run nothing; the results of an earlier test run are kept
#   --quick     leave out the tests that take over a minute emulated (LiDAR end-to-end, Ceres comparison,
#               pose-diversity sweep, ...; ~11 of the 674 s are left in, the regex below)
#   --worktree  build the working tree (tracked + untracked, not ignored) instead of the committed HEAD
#
# Incremental: the source snapshot (build/cross/src) is updated with rsync --checksum, so unchanged files
# keep their times and ninja rebuilds only what changed; the build trees (Docker volume
# mscal-cross-build-<number>, one per worktree) and a compiler cache (volume mscal-cross-ccache, shared) are
# kept between runs. What is not covered compared with
# docker_check.sh: the Jetson's native compiler run (same GCC 11, same flags, same libraries; run
# docker_check.sh at milestones). Not the device: no Tegra kernel, GPU, sensors, real timing or ARM memory
# ordering under load.
#
# Results in build/cross/<preset>/: summary.txt, build.log, test.log, tests.xml and timing.xml (scripts/ci_tests.sh),
# programs.sha256 (the programs that were tested). Limits as docker_check.sh, jobs as ci_tests.sh:
#   MSCAL_CHECK_TIMEOUT_S [10800]  MSCAL_TEST_TIMEOUT_S [1800]  MSCAL_DOCKER_CPUS [16]  MSCAL_DOCKER_MEMORY [32g]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PRESET=headless
QUICK=0
WORKTREE=0
BUILD_ONLY=0
for a in "$@"; do
  case "$a" in
    headless | dev | package) PRESET="$a" ;;
    --quick) QUICK=1 ;;
    --worktree) WORKTREE=1 ;;
    --build-only) BUILD_ONLY=1 ;;
    *) echo "usage: scripts/cross_check.sh [headless|dev|package] [--quick] [--worktree] [--build-only]" >&2; exit 2 ;;
  esac
done
# Tests over 60 s in the emulated run of 2026-11-04 (build/docker-jetson/jetson_test.log).
QUICK_EXCLUDE='PoseDiversitySweep|LidarImuE2E\.|LidarCameraE2E\.|CameraImuRefine\.SyntheticComparison|LidarImu\.(TimeShift|Odometry)|GuiFlow\.LidarCamera|Gui\.LidarImuTask|EngineTest\.InputsAreBound|EvidenceTest\.LidarImu|GuiSimple\.LidarImuIsACandidate'
CHECK_TIMEOUT="${MSCAL_CHECK_TIMEOUT_S:-10800}"
TEST_TIMEOUT="${MSCAL_TEST_TIMEOUT_S:-1800}"
OUT="$ROOT/build/cross/$PRESET"
# One source folder for every preset and for package_check.sh: ninja compares file times, so a build tree must always
# see the same folder.
SRC="$ROOT/build/cross/src"
NAME="mscal-cross-$$"
# One build volume per worktree: ninja compares file times only, so two worktrees on different branches sharing
# one volume link each other's objects (2026-12-17).
VOLUME="mscal-cross-build-$(printf %s "$ROOT" | cksum | cut -d" " -f1)"
mkdir -p "$OUT"
rm -f "$OUT/build.log"
[ "$BUILD_ONLY" = 1 ] || rm -f "${OUT:?}"/{summary.txt,test.log,tests.xml,timing.xml,programs.sha256}

# Source snapshot, updated in place (unchanged files keep their mtime; no -t so changed files get "now").
rev="$(git -C "$ROOT" rev-parse --short HEAD)"
dirty="$(git -C "$ROOT" status --porcelain | wc -l)"
stage="$(mktemp -d)"
trap 'rm -rf "$stage"' EXIT
if [ "$WORKTREE" = 1 ]; then
  what="working tree at $rev ($dirty uncommitted file(s) included)"
  git -C "$ROOT" ls-files -z --cached --others --exclude-standard | rsync -0 -lr --files-from=- "$ROOT/" "$stage/"
else
  what="$rev (snapshot of HEAD; $dirty uncommitted file(s) not included)"
  git -C "$ROOT" archive HEAD | tar -x -C "$stage"
fi
mkdir -p "$SRC" "$stage/build"
rsync -lr --checksum --delete "$stage/" "$SRC/"
# The snapshot has no .git: the programs are told which commit they are (apps/build_info).
commit="$rev"
commit_time="$(TZ=UTC0 git -C "$ROOT" show -s --format=%cd --date=format-local:%Y%m%d.%H%M "$rev")"
[ "$WORKTREE" = 0 ] || [ -z "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ] || commit="$rev, modified"

docker build -q --platform linux/arm64 -t mscal-jetson-like "$ROOT/docker/jetson-like" > /dev/null
docker build -q -t mscal-cross-arm64 "$ROOT/docker/cross-arm64" > /dev/null

cleanup() { docker rm -f "$NAME-build" "$NAME-test" > /dev/null 2>&1 || true; rm -rf "$stage"; }
trap cleanup EXIT
trap 'exit 130' INT TERM
limits=(--init --cpus "${MSCAL_DOCKER_CPUS:-16}" --memory "${MSCAL_DOCKER_MEMORY:-32g}" --pids-limit "${MSCAL_DOCKER_PIDS:-4096}")
mounts=(-v "$SRC:/src:ro" -v "$VOLUME:/src/build")

options=("-DMSCAL_BUILD_COMMIT='$commit'" "-DMSCAL_BUILD_COMMIT_TIME=$commit_time")
# NVIDIA's libopencv is not found by dpkg-shlibdeps (cmake/Packaging.cmake).
[ "$PRESET" = package ] && options+=("-DMSCAL_DEB_EXTRA_DEPENDS='libopencv (>= 4.8.0)'")

t0=$SECONDS
build_rc=0
docker run --rm --name "$NAME-build" "${limits[@]}" "${mounts[@]}" -v mscal-cross-ccache:/ccache -e CCACHE_DIR=/ccache \
  mscal-cross-arm64 timeout -k 60 "$CHECK_TIMEOUT" bash -c "
    set -e
    ccache -z > /dev/null
    bash /src/scripts/cmake_configure.sh --preset $PRESET ${options[*]} -DCMAKE_TOOLCHAIN_FILE=/src/cmake/toolchains/aarch64-jetson.cmake \
      -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
    cmake --build /src/build/$PRESET
    ccache -s | grep -E 'Hits|Misses|hit rate' || true" > "$OUT/build.log" 2>&1 || build_rc=$?
build_s=$((SECONDS - t0))
grep '^a download broke' "$OUT/build.log" || true  # for ci_local.sh's summary
if [ "$BUILD_ONLY" = 1 ]; then
  echo "cross build ($PRESET, tests compiled, not run): $what"
  echo "build: $([ "$build_rc" = 0 ] && echo ok || echo "FAILED (exit $build_rc)") (${build_s} s, $(grep -E 'Hits|hit rate' "$OUT/build.log" | head -1 | tr -s ' '))"
  [ "$build_rc" = 0 ] || tail -20 "$OUT/build.log"
  exit "$build_rc"
fi

test_rc=0
test_s=0
if [ "$build_rc" = 0 ]; then
  exclude=()
  [ "$QUICK" = 1 ] && exclude=(-E "$QUICK_EXCLUDE")
  t1=$SECONDS
  docker run --rm --name "$NAME-test" --platform linux/arm64 "${limits[@]}" "${mounts[@]}" -v "$OUT:/out" \
    -e MSCAL_CI_JOBS="${MSCAL_CI_JOBS:-8}" -e MSCAL_CI_TIMING_JOBS="${MSCAL_CI_TIMING_JOBS:-2}" -e QT_QPA_PLATFORM=offscreen \
    -w /src mscal-jetson-like timeout -k 60 "$CHECK_TIMEOUT" bash -c '
      set -e
      trap "chmod -f a+rw /out/*.xml /out/programs.sha256 || true" EXIT
      # As ci.yml jetson-like: linked against NVIDIA OpenCV 4.8 from the image.
      ldd "build/$0/bin/mscal" | grep -E "libopencv_core\.so\.408 => (/usr)?/lib/"
      (cd "build/$0/bin" && sha256sum $(ls | grep -xE "mscal|mscal-gui|mscal-bench-recording")) > /out/programs.sha256
      bash scripts/ci_tests.sh "$0" /out --timeout "$1" "${@:2}"' "$PRESET" "$TEST_TIMEOUT" "${exclude[@]}" > "$OUT/test.log" 2>&1 || test_rc=$?
  test_s=$((SECONDS - t1))
fi
{
  echo "cross check ($PRESET$([ "$QUICK" = 1 ] && echo ', quick')): $what"
  echo "build: $([ "$build_rc" = 0 ] && echo ok || echo "FAILED (exit $build_rc)") (${build_s} s, cross-compiled, $(grep -E 'Hits|hit rate' "$OUT/build.log" | head -1 | tr -s ' '))"
  if [ "$build_rc" = 0 ]; then
    echo "tests: ${test_s} s, emulated ARM64, exit $test_rc"
    # The image has no datasets, no ROS 2 and no rosbags.
    python3 "$ROOT/scripts/ci_report.py" "$OUT" --without datasets,ros2,rosbags || test_rc=1
  fi
} > "$OUT/summary.txt"
cat "$OUT/summary.txt"
[ "$build_rc" = 0 ] && [ "$test_rc" = 0 ]
