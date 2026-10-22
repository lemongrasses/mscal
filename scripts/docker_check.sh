#!/bin/bash
# Runs scripts/jetson_check.sh in the Jetson-like ARM64 image (docker/jetson-like/Dockerfile) on a
# development PC. Needs Docker and, on x86, QEMU user emulation (qemu-user-static, binfmt-support).
# Builds and tests only; no device access.
#
#   scripts/docker_check.sh [preset]      preset: headless (default) or dev
#
# The source is mounted read-only; build trees live in the Docker volume "mscal-jetson-build"
# (kept between runs). The summary is copied to build/docker-jetson/.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PRESET="${1:-headless}"
IMAGE=mscal-jetson-like
OUT="$ROOT/build/docker-jetson"
mkdir -p "$OUT"
docker build --platform linux/arm64 -t "$IMAGE" "$ROOT/docker/jetson-like"
# The machine-local scripts/dev.local.sh (host Qt prefix, dataset paths) is masked, as in CI.
local_sh=()
[ -f "$ROOT/scripts/dev.local.sh" ] && local_sh=(-v /dev/null:/src/scripts/dev.local.sh:ro)
docker run --rm --platform linux/arm64 \
  -v "$ROOT:/src:ro" "${local_sh[@]}" -v mscal-jetson-build:/src/build -v "$OUT:/out" \
  "$IMAGE" bash -c "scripts/jetson_check.sh $PRESET; rc=\$?; cp build/$PRESET/jetson_check.txt build/$PRESET/jetson_test.log /out/ 2>/dev/null; exit \$rc"
