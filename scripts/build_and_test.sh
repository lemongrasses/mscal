#!/usr/bin/env bash
# scripts/build_and_test.sh — configure, build, and test mscal.
#
# Usage:
#   bash scripts/build_and_test.sh [PRESET] [-- EXTRA_CMAKE_ARGS...]
#
#   PRESET  CMake configure/build/test preset name.  If omitted, the script
#           auto-selects:
#             - "headless-ci"  if VCPKG_ROOT is set and vcpkg binary exists.
#             - "system-deps"  otherwise (degraded sanity check; warns loudly).
#
#   Extra cmake -D args can be passed after "--", e.g.:
#     bash scripts/build_and_test.sh headless-ci -- -DMSCAL_ENABLE_ASAN=ON
#
# The script is idempotent: re-running it reconfigures and rebuilds only
# what changed.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# ── argument parsing ───────────────────────────────────────────────────────────
PRESET=""
EXTRA_ARGS=()
PASSTHROUGH=0

for _arg in "$@"; do
  if [[ "$_arg" == "--" ]]; then
    PASSTHROUGH=1
    continue
  fi
  if [[ $PASSTHROUGH -eq 1 ]]; then
    EXTRA_ARGS+=("$_arg")
  else
    if [[ -z "$PRESET" ]]; then
      PRESET="$_arg"
    else
      echo "ERROR: unexpected argument '$_arg'." >&2
      echo "Usage: $0 [PRESET] [-- EXTRA_CMAKE_ARGS...]" >&2
      exit 2
    fi
  fi
done

# ── helpers ────────────────────────────────────────────────────────────────────
_banner() { echo ""; echo "═══ $* ═══"; }
_info()   { echo "    $*"; }
_warn()   { echo "WARNING: $*" >&2; }
_error()  { echo "ERROR: $*" >&2; }

pkg_installed() {
  dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'
}

# ── vcpkg availability check ──────────────────────────────────────────────────
_vcpkg_ready() {
  [[ -n "${VCPKG_ROOT:-}" ]] && [[ -x "${VCPKG_ROOT}/vcpkg" ]]
}

# ── CMake version gate ────────────────────────────────────────────────────────
# CMakePresets.json uses schema version 4, which requires cmake >= 3.23.
# Ubuntu 22.04 apt ships cmake 3.22.1 — that version will fail immediately
# when cmake tries to parse the presets file.  Catch this early.
_banner "cmake version check"
if ! command -v cmake &>/dev/null; then
  _error "cmake not found. Install cmake >= 3.23 from https://apt.kitware.com/"
  exit 1
fi
_CMAKE_VER=$(cmake --version | head -1 | awk '{print $3}')
if dpkg --compare-versions "${_CMAKE_VER}" lt "3.23.0" 2>/dev/null; then
  _error "cmake ${_CMAKE_VER} is too old."
  _error "CMakePresets.json uses schema version 4, which requires cmake >= 3.23."
  _error "Ubuntu 22.04 apt ships cmake 3.22.1 — that version is insufficient."
  _error "Install cmake >= 3.23 from Kitware APT: https://apt.kitware.com/"
  exit 1
fi
_info "cmake ${_CMAKE_VER} (>= 3.23 required) — OK"

# ── preset auto-selection ──────────────────────────────────────────────────────
_banner "Preset selection"

DEGRADED=0

if [[ -z "$PRESET" ]]; then
  if _vcpkg_ready; then
    PRESET="headless-ci"
    _info "VCPKG_ROOT=${VCPKG_ROOT}"
    _info "Auto-selected preset: headless-ci"
    _info "(GUI OFF, AprilGrid ON, Release, -Werror)"
  else
    PRESET="system-deps"
    DEGRADED=1
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo " DEGRADED SANITY CHECK — vcpkg not available"
    echo ""
    echo " VCPKG_ROOT is not set or vcpkg binary is missing."
    echo " Falling back to the 'system-deps' preset, which:"
    echo "   - Uses system find_package() only (MSCAL_USE_SYSTEM_DEPS=ON)"
    echo "   - Disables GUI (MSCAL_WITH_GUI=OFF)"
    echo "   - Disables AprilGrid (MSCAL_WITH_APRILGRID=OFF)"
    echo "   - Builds mscal_core + unit tests + boundary check only"
    echo ""
    echo " This is NOT a full project build.  For a complete build:"
    echo "   1. Run: bash scripts/bootstrap_ubuntu22.sh"
    echo "   2. export VCPKG_ROOT=\$HOME/vcpkg"
    echo "   3. Re-run: bash scripts/build_and_test.sh"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
  fi
else
  _info "Using requested preset: ${PRESET}"
  # Warn if a vcpkg-mode preset is requested without VCPKG_ROOT.
  case "$PRESET" in
    headless-ci|desktop-dev|no-aprilgrid)
      if ! _vcpkg_ready; then
        _warn "Preset '${PRESET}' requires vcpkg (MSCAL_USE_SYSTEM_DEPS=OFF)."
        _warn "VCPKG_ROOT is not set or vcpkg binary is missing."
        _warn "CMake will attempt find_package() against system paths."
        _warn "This may fail or pick up unexpected versions."
        _warn "Run bootstrap_ubuntu22.sh to set up vcpkg first."
      fi
      ;;
    system-deps)
      DEGRADED=1
      echo ""
      echo "NOTE: 'system-deps' preset selected explicitly."
      echo "      This is a DEGRADED sanity check (no GUI, no AprilGrid, no vcpkg)."
      ;;
  esac
fi

BUILD_DIR="${REPO_ROOT}/build/${PRESET}"

# ── CLI11 / MSCAL_BUILD_APPS check (system-deps mode only) ───────────────────
# For vcpkg-mode presets, CLI11 is managed by vcpkg — no system-level check needed.
APPS_OVERRIDE=()
if [[ "$PRESET" == "system-deps" ]]; then
  _banner "Dependency check (system-deps)"
  _info "Checking for required system libraries..."

  # Eigen3
  if ! pkg_installed libeigen3-dev; then
    _error "libeigen3-dev is not installed."
    _error "mscal_core requires Eigen3.  Run:"
    _error "  sudo apt-get install libeigen3-dev"
    exit 1
  fi
  _info "libeigen3-dev: OK"

  # yaml-cpp
  if ! pkg_installed libyaml-cpp-dev; then
    _error "libyaml-cpp-dev is not installed."
    _error "mscal_core requires yaml-cpp.  Run:"
    _error "  sudo apt-get install libyaml-cpp-dev"
    exit 1
  fi
  _info "libyaml-cpp-dev: OK"

  # CLI11 — needed for mscal-cli (MSCAL_BUILD_APPS=ON)
  if pkg_installed libcli11-dev; then
    _info "libcli11-dev: OK  (mscal-cli will be built)"
  else
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo " DEGRADED BUILD — libcli11-dev not installed"
    echo ""
    echo " libcli11-dev is required to build mscal-cli (apps/mscal_cli)."
    echo " Setting MSCAL_BUILD_APPS=OFF for this run."
    echo ""
    echo " Consequence: mscal-cli will NOT be built and the"
    echo " 'mscal_cli_version' smoke test will be skipped."
    echo " The core library and all unit tests will still build and run."
    echo ""
    echo " To build the full project: sudo apt-get install libcli11-dev"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    APPS_OVERRIDE=("-DMSCAL_BUILD_APPS=OFF")
  fi
fi

# ── Configure ─────────────────────────────────────────────────────────────────
_banner "Configure  [cmake --preset ${PRESET}]"
_info "Build directory: ${BUILD_DIR}"
_info "Extra cmake args: ${EXTRA_ARGS[*]:-<none>}  ${APPS_OVERRIDE[*]:-}"

cd "${REPO_ROOT}"

cmake --preset "${PRESET}" \
  "${APPS_OVERRIDE[@]}" \
  "${EXTRA_ARGS[@]}"

# ── Build ─────────────────────────────────────────────────────────────────────
_banner "Build  [cmake --build --preset ${PRESET}]"

cmake --build --preset "${PRESET}"

# ── Test ──────────────────────────────────────────────────────────────────────
_banner "Test  [ctest --preset ${PRESET}]"

# ctest --preset reads CMakePresets.json from the current directory.
ctest --preset "${PRESET}"

# ── Summary ───────────────────────────────────────────────────────────────────
_banner "Done"

if [[ $DEGRADED -eq 1 ]]; then
  echo ""
  echo "  Build type   : DEGRADED SANITY CHECK (system-deps preset)"
  echo "  Preset       : ${PRESET}"
  echo "  Build dir    : ${BUILD_DIR}"
  echo ""
  echo "  This run verified: mscal_core, unit tests, boundary check."
  echo "  It did NOT verify: GUI, AprilGrid backend, vcpkg dependency"
  echo "  resolution, or the headless-ci -Werror build."
  echo ""
  echo "  For a full build, set up vcpkg and re-run:"
  echo "    bash scripts/bootstrap_ubuntu22.sh"
  echo "    export VCPKG_ROOT=\$HOME/vcpkg"
  echo "    bash scripts/build_and_test.sh headless-ci"
else
  echo ""
  echo "  Preset    : ${PRESET}"
  echo "  Build dir : ${BUILD_DIR}"
  echo "  Status    : all steps passed."
fi
