#!/bin/bash
# Developer entry point: configure, build, test, and run mscal with the right environment.
#
#   scripts/dev.sh configure [preset]   # default preset: dev
#   scripts/dev.sh build [preset]
#   scripts/dev.sh test [preset] [ctest args...]
#   scripts/dev.sh run <program> [args...]   # program: mscal | mscal-gui
#   scripts/dev.sh env                  # print the environment used
#
# Machine-specific settings (e.g. a user-local Qt prefix) go in scripts/dev.local.sh
# (gitignored), for example:
#   export MSCAL_QT_PREFIX=/opt/qt5/usr
#   export MSCAL_DATASETS=/data/mscal_datasets
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$ROOT/scripts/dev.local.sh" ] && . "$ROOT/scripts/dev.local.sh"

if [ -n "${MSCAL_QT_PREFIX:-}" ]; then
  export CMAKE_PREFIX_PATH="${MSCAL_QT_PREFIX}${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  qt_lib="$MSCAL_QT_PREFIX/lib/$(gcc -dumpmachine)"
  [ -d "$qt_lib" ] || qt_lib="$MSCAL_QT_PREFIX/lib"
  export LD_LIBRARY_PATH="$qt_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  [ -d "$qt_lib/qt5/plugins" ] && export QT_PLUGIN_PATH="$qt_lib/qt5/plugins"
fi
# Without a display (SSH, CI) Qt programs run offscreen; with one, `run mscal-gui` opens a window.
# (The GUI test sets offscreen itself, see tests/unit/CMakeLists.txt.)
if [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"; fi

cmd="${1:-build}"
shift || true
preset="dev"
case "$cmd" in
  configure|build|test) if [ $# -gt 0 ] && [[ "$1" != -* ]]; then preset="$1"; shift; fi ;;
esac

case "$cmd" in
  configure) bash "$ROOT/scripts/cmake_configure.sh" --preset "$preset" "$@" ;;
  build)
    [ -f "$ROOT/build/$preset/CMakeCache.txt" ] || bash "$ROOT/scripts/cmake_configure.sh" --preset "$preset"
    cmake --build --preset "$preset" "$@" ;;
  test) ctest --preset "$preset" "$@" ;;
  run)
    prog="$1"; shift
    exec "$ROOT/build/${MSCAL_PRESET:-dev}/bin/$prog" "$@" ;;
  env) env | grep -E '^(MSCAL_|CMAKE_PREFIX_PATH|LD_LIBRARY_PATH|QT_)' | sort ;;
  *) echo "unknown command: $cmd" >&2; exit 2 ;;
esac
