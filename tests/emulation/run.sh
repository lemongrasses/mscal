#!/bin/bash
# Runs pylon_emulated (the pylon adapter with the SDK's own emulated camera) where nothing real can be reached: a container without
# network, devices, privileges or a writable disk. Never run the program in another way; it refuses where it sees a network or USB.
#
#   tests/emulation/run.sh <pylon_emulated> [docker image and options...]
#
# Without more it runs in this PC's own Ubuntu, mounted read-only. For another machine's program give the options and the image,
# e.g.  tests/emulation/run.sh <program> --platform linux/arm64 -v <its pylon>:/opt/pylon:ro mscal-jetson-like
set -euo pipefail
[ $# -ge 1 ] && [ -x "$1" ] || { sed -n '2,9p' "$0" >&2; exit 2; }
program="$(realpath "$1")"
shift
[ $# -gt 0 ] || set -- -v /usr:/usr:ro -v /etc/alternatives:/etc/alternatives:ro -v /opt/pylon:/opt/pylon:ro ubuntu:22.04
exec docker run --rm --network none ${MSCAL_DOCKER_CPUSET:+--cpuset-cpus "$MSCAL_DOCKER_CPUSET"} --cap-drop ALL --security-opt no-new-privileges --read-only --tmpfs /tmp:size=4g \
  --user "$(id -u):$(id -g)" -e HOME=/tmp --memory 8g -v "$program:/pylon_emulated:ro" "$@" /pylon_emulated
