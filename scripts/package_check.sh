#!/bin/bash
# ARM64 Debian package for the Jetson (docs/deployment.md), built and installed without the device:
#   1. cross-compile the package preset (Release, GUI and ROS 2 listener on) with scripts/cross_check.sh: the same
#      build tree in which `cross_check.sh package` runs the tests, so the package holds the programs that were
#      tested. The tests are compiled in it, not packaged (only the component "runtime" is);
#   2. package it with CPack inside the Jetson-like ARM64 image (emulated), so dpkg-shlibdeps names that
#      image's packages (NVIDIA's OpenCV 4.8.0);
#   3. install the package in a fresh Jetson-like container without network (the dependencies must already be
#      there, as on the Jetson) and smoke-test it: version and commit of every program, hardware gates closed (no
#      device is enumerated or opened), a simulated recording checked and imported, an external parameter file imported, the GUI's
#      libraries resolved, the converters' --help.
# Never touches a device; the package contains no hardware policy and no native adapter (MSCAL_WITH_PYLON
# off); the ROS 2 listener (MSCAL_WITH_ROS2) is in it, behind the closed gate.
#
#   scripts/package_check.sh            snapshot of the committed HEAD
#   scripts/package_check.sh --worktree the working tree (tracked + untracked, not ignored)
#
# Results in build/package-arm64/: mscal_<version>_arm64.deb, summary.txt, build.log, package.log, smoke.log,
# programs.sha256 (the programs packed, to compare with those of the test run).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKTREE=0
for a in "$@"; do
  case "$a" in
    --worktree) WORKTREE=1 ;;
    *) echo "usage: scripts/package_check.sh [--worktree]" >&2; exit 2 ;;
  esac
done
OUT="$ROOT/build/package-arm64"
SRC="$ROOT/build/cross/src"
NAME="mscal-package-$$"
# The build volume of this worktree, as scripts/cross_check.sh.
VOLUME="mscal-cross-build-$(printf %s "$ROOT" | cksum | cut -d" " -f1)"
TIMEOUT="${MSCAL_CHECK_TIMEOUT_S:-10800}"
mkdir -p "$OUT"
rm -f "$OUT"/*.deb "$OUT/summary.txt" "$OUT/build.log" "$OUT/package.log" "$OUT/smoke.log" "$OUT/programs.sha256"

cleanup() { docker rm -f "$NAME-pack" "$NAME-smoke" > /dev/null 2>&1 || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
limits=(--init --cpus "${MSCAL_DOCKER_CPUS:-16}" --memory "${MSCAL_DOCKER_MEMORY:-32g}" --pids-limit "${MSCAL_DOCKER_PIDS:-4096}")
mounts=(-v "$SRC:/src:ro" -v "$VOLUME:/src/build")

# What every installed program must call itself: the commit packed here (apps/build_info).
says="($(git -C "$ROOT" rev-parse --short HEAD)"
if [ "$WORKTREE" = 1 ] && [ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]; then says+=", modified)"; else says+=")"; fi
# And the package, after the project's version (cmake/PackageVersion.cmake).
names="+$(TZ=UTC0 git -C "$ROOT" show -s --format=%cd --date=format-local:%Y%m%d.%H%M HEAD).$(sed 's/[()]//g; s/, /./' <<< "$says")"

t0=$SECONDS
step=build
source=()
[ "$WORKTREE" = 1 ] && source=(--worktree)
bash "$ROOT/scripts/cross_check.sh" package --build-only "${source[@]}" > "$OUT/build.log" 2>&1 && step=package
build_s=$((SECONDS - t0))
what="$(sed -n 's/^cross build ([^)]*): //p' "$OUT/build.log")"

if [ "$step" = package ]; then
  docker run --rm --name "$NAME-pack" --platform linux/arm64 "${limits[@]}" "${mounts[@]}" -v "$OUT:/out" \
    mscal-jetson-like timeout -k 60 "$TIMEOUT" bash -c '
      set -e
      # CPack reads ELF files with `file` (not in the build image; packaging step only).
      command -v file > /dev/null || { apt-get update -qq && apt-get install -y -qq --no-install-recommends file > /dev/null; }
      cd /src/build/package
      (cd bin && sha256sum $(ls | grep -xE "mscal|mscal-gui|mscal-bench-recording")) > /out/programs.sha256
      cpack -G DEB -B /tmp/pkg
      cp /tmp/pkg/*.deb /out/
      chmod a+rw /out/*.deb /out/programs.sha256' > "$OUT/package.log" 2>&1 && step=smoke
fi

smoke_rc=1
if [ "$step" = smoke ]; then
  deb="$(basename "$(ls "$OUT"/*.deb)")"
  docker run --rm --name "$NAME-smoke" --platform linux/arm64 "${limits[@]}" --network none -v "$OUT:/pkg:ro" \
    -e QT_QPA_PLATFORM=offscreen mscal-jetson-like timeout -k 60 1800 bash -c '
      set -ex
      apt-get install -y --no-install-recommends "/pkg/$0"
      dpkg -s mscal | grep -E "^(Version|Architecture|Depends):"
      dpkg -s mscal | grep -E "^Depends:.*libopencv \(>= 4\.8\.0\)"
      dpkg -L mscal | grep -c . 
      version="$(dpkg-query -W -f "\${Version}" mscal)"
      test "$version" = "${version%%+*}$2"
      for p in mscal mscal-gui mscal-bench-recording; do
        test "$(env -u QT_QPA_PLATFORM $p --version)" = "$p ${version%%+*} $1"
      done
      export HOME=/tmp/home && mkdir -p $HOME
      mscal devices | tee /tmp/devices.txt
      test ! -e $HOME/.config/mscal/hardware.json
      mscal record --mock --duration 2 --out /tmp/rec --min-free-mb 1
      mscal record check /tmp/rec
      mscal init /tmp/ws && export MSCAL_WORKSPACE=/tmp/ws
      mscal sensor add cam --role camera && mscal sensor add imu --role imu
      mscal dataset import /tmp/rec --reader euroc_asl --bind cam0=cam --bind imu0=imu
      mscal dataset timing latest
      # The live source is there and refused: nothing is listened to without the policy file.
      test -x /usr/share/mscal/ros2/mscal_ros2_stream.py
      ! mscal collect camera --ros2 --target "{\"type\":\"checkerboard\",\"rows\":8,\"cols\":9,\"square_size_m\":0.06}" > /tmp/collect.txt 2>&1
      cat /tmp/collect.txt && grep -q "device.gate.hardware" /tmp/collect.txt && test ! -e $HOME/.config/mscal
      mscal-gui /tmp/ws --screenshot /tmp/shot && test -s /tmp/shot_simple.png
      printf "RadTan 458.654 457.296 367.215 248.375 -0.28340811 0.07395907 0.00019359 1.76187114e-05\n752 480\ncrop\n640 480\n" > /tmp/camera.txt
      mscal params import /tmp/camera.txt --kind camera_intrinsics --sensor cam --source-type prior_system --description smoke
      ! ldd /usr/bin/mscal /usr/bin/mscal-gui /usr/bin/mscal-bench-recording | grep "not found"
      ldd /usr/bin/mscal | grep -E "libopencv_core\.so\.408 => (/usr)?/lib/"
      python3 /usr/share/mscal/convert/rosbag2_camera_imu.py --help | head -3
      python3 /usr/share/mscal/convert/rosbag_params.py --help | head -3
      # Function only: this machine is emulated, so the figures mean nothing (docs/release-candidate.md, B4).
      mscal-bench-recording --out /tmp/bench --json /tmp/bench.json --sizes 320x240 --frames 3 --disk-mib 8 --minutes 0.05 \
        --min-free-mb 1 --note "emulated, function only" || test $? = 3
      test -s /tmp/bench.json && test ! -e /tmp/bench && test ! -e $HOME/.config/mscal
      apt-get remove -y mscal
      test ! -e /usr/bin/mscal && test ! -e /usr/bin/mscal-bench-recording
      echo "smoke: OK"' "$deb" "$says" "$names" > "$OUT/smoke.log" 2>&1 && smoke_rc=0
fi
{
  echo "package check (ARM64): $what"
  echo "build: $([ "$step" != build ] && echo ok || echo FAILED) (${build_s} s, cross-compiled preset package)"
  [ "$step" != build ] && echo "package: $([ "$step" = smoke ] && echo "ok: $(ls "$OUT"/*.deb | xargs -n1 basename) ($(du -h "$OUT"/*.deb | cut -f1))" || echo FAILED)"
  [ "$step" = smoke ] && echo "install + smoke (Jetson-like image, emulated ARM64, no network): $([ "$smoke_rc" = 0 ] && echo ok || echo FAILED)"
  [ "$step" = smoke ] && grep -E '^(Depends):' "$OUT/smoke.log" | head -1
} | tee "$OUT/summary.txt"
[ "$smoke_rc" = 0 ]
