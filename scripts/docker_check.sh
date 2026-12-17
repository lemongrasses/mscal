#!/bin/bash
# Runs scripts/jetson_check.sh in the Jetson-like ARM64 image (docker/jetson-like/Dockerfile) on a
# development PC. Needs Docker and, on x86, QEMU user emulation (qemu-user-static, binfmt-support).
# Builds and tests only; no device access.
#
#   scripts/docker_check.sh [preset]      preset: headless (default) or dev
#
# What is tested is a snapshot of the committed HEAD (git archive), not the working tree: the
# summary names the exact commit, and edits made while the check runs cannot leak into it.
# Build trees live in the Docker volume "mscal-jetson-build-<number>" (one per worktree, kept between runs). Results go to
# build/docker-jetson/ (jetson_check.txt, jetson_test.log from the container; container.log and wrapper.txt
# from this script, which cannot append to the container's root-owned files).
#
# Bounded (2026-10-28: a run whose tests had passed stayed "Up" for four days after its wrapper was
# killed, and never wrote its summary): the container runs detached under a name, with an init
# process (--init), CPU / memory / process limits and a hard time limit of its own (so it ends even
# if this script is killed); this script waits with a timeout and always removes the container.
# Limits (environment, defaults in brackets):
#   MSCAL_CHECK_TIMEOUT_S  whole check inside the container [10800]
#   MSCAL_TEST_TIMEOUT_S   one test (ctest --timeout) [1800; emulated LiDAR end-to-end tests take ~7 min]
#   MSCAL_DOCKER_CPUS [16]  MSCAL_DOCKER_MEMORY [32g]  MSCAL_DOCKER_PIDS [4096]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PRESET="${1:-headless}"
IMAGE=mscal-jetson-like
OUT="$ROOT/build/docker-jetson"
SNAP="$OUT/src"
CHECK_TIMEOUT="${MSCAL_CHECK_TIMEOUT_S:-10800}"
TEST_TIMEOUT="${MSCAL_TEST_TIMEOUT_S:-1800}"
NAME="mscal-arm64-check-$$"
# One build volume per worktree, as scripts/cross_check.sh: two checks may run at the same time.
VOLUME="mscal-jetson-build-$(printf %s "$ROOT" | cksum | cut -d" " -f1)"

mkdir -p "$OUT"
rm -f "$OUT/jetson_check.txt" "$OUT/jetson_test.log" "$OUT/jetson_build.log" "$OUT/container.log" "$OUT/wrapper.txt"
# Snapshot of HEAD (tracked files only; scripts/dev.local.sh and other local files are not in it).
rev="$(git -C "$ROOT" rev-parse --short HEAD)"
dirty="$(git -C "$ROOT" status --porcelain | wc -l)"
rm -rf "$SNAP"
mkdir -p "$SNAP"
# -m: files get the extraction time, so ninja rebuilds everything (no stale objects from an earlier run).
git -C "$ROOT" archive HEAD | tar -x -m -C "$SNAP"
mkdir -p "$SNAP/build"  # mount point of the build volume inside the read-only snapshot

docker build --platform linux/arm64 -t "$IMAGE" "$ROOT/docker/jetson-like"

cleanup() { docker rm -f "$NAME" > /dev/null 2>&1 || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM

docker run -d --name "$NAME" --platform linux/arm64 --init \
  --cpus "${MSCAL_DOCKER_CPUS:-16}" --memory "${MSCAL_DOCKER_MEMORY:-32g}" --pids-limit "${MSCAL_DOCKER_PIDS:-4096}" \
  -e MSCAL_GIT_REV="$rev (snapshot of HEAD; $dirty uncommitted file(s) in the worktree not included)" \
  -e MSCAL_CHECK_OUT=/out -e MSCAL_TEST_TIMEOUT_S="$TEST_TIMEOUT" \
  -v "$SNAP:/src:ro" -v "$VOLUME:/src/build" -v "$OUT:/out" \
  "$IMAGE" timeout -k 60 "$CHECK_TIMEOUT" bash scripts/jetson_check.sh "$PRESET" > /dev/null

# The container's own limit ends it; this one only guards against a container that does not stop.
if rc="$(timeout $((CHECK_TIMEOUT + 300)) docker wait "$NAME")"; then
  :
else
  echo "container did not finish within $((CHECK_TIMEOUT + 300)) s; stopping it" >&2
  docker stop -t 30 "$NAME" > /dev/null 2>&1 || true
  rc=124
fi
docker logs "$NAME" > "$OUT/container.log" 2>&1 || true
{
  echo "commit: $rev"
  [ "$rc" = 124 ] && echo "check: TIMEOUT after ${CHECK_TIMEOUT} s"
  echo "container exit code: $rc"
} | tee "$OUT/wrapper.txt"
exit "$rc"
