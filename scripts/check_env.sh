#!/usr/bin/env bash
# scripts/check_env.sh — verify that the Ubuntu 22.04 / WSL2 mscal dev
# environment meets all build prerequisites for the system-deps baseline.
#
# Exits 0 if no hard failures are found; exits 1 if any required tool or
# library is missing.  Warnings do not cause a non-zero exit by themselves.
#
# Usage:
#   bash scripts/check_env.sh
#
# See docs/developer_environment.md for setup and troubleshooting.

set -euo pipefail

PASS=0
FAIL=0
WARN=0

_ok()   { echo "[OK]   $*";   PASS=$((PASS + 1)); }
_fail() { echo "[FAIL] $*" >&2; FAIL=$((FAIL + 1)); }
_warn() { echo "[WARN] $*";   WARN=$((WARN + 1)); }
_info() { echo "[INFO] $*"; }

# ── helpers ────────────────────────────────────────────────────────────────────

# version_ge <installed> <required>
# Returns 0 (true) if installed >= required, comparing up to 3 numeric parts.
version_ge() {
  local inst="$1" req="$2"
  IFS='.' read -ra _iv <<< "$inst"
  IFS='.' read -ra _rv <<< "$req"
  local i
  for i in 0 1 2; do
    local a="${_iv[$i]:-0}"
    local b="${_rv[$i]:-0}"
    a="${a%%[^0-9]*}"
    b="${b%%[^0-9]*}"
    if   [[ "$a" -gt "$b" ]]; then return 0
    elif [[ "$a" -lt "$b" ]]; then return 1
    fi
  done
  return 0
}

pkg_installed() {
  dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'
}

CMAKE_REMEDIATION=(
  "Do not downgrade CMakePresets.json to work around an old CMake."
  "Upgrade CMake to >= 3.23 instead — preferably via Kitware APT on Ubuntu 22.04/24.04."
  "Run: bash scripts/bootstrap_ubuntu22.sh"
  "Or see: docs/developer_environment.md"
)

print_cmake_remediation() {
  local line
  for line in "${CMAKE_REMEDIATION[@]}"; do
    _info "  ${line}"
  done
}

echo ""
echo "mscal environment check — $(date '+%Y-%m-%d %H:%M:%S')"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

# ── 1. Ubuntu version ──────────────────────────────────────────────────────────
echo ""
echo "── Platform ──────────────────────────────────────────────────────────────"

if [[ -f /etc/lsb-release ]]; then
  # shellcheck source=/dev/null
  source /etc/lsb-release
  if [[ "${DISTRIB_ID:-}" == "Ubuntu" && "${DISTRIB_RELEASE:-}" == "22.04" ]]; then
    _ok "Ubuntu ${DISTRIB_RELEASE} (Jammy Jellyfish)"
  elif [[ "${DISTRIB_ID:-}" == "Ubuntu" && "${DISTRIB_RELEASE:-}" == "24.04" ]]; then
    _ok "Ubuntu ${DISTRIB_RELEASE} (Noble Numbat)"
  else
    _warn "OS: ${DISTRIB_ID:-unknown} ${DISTRIB_RELEASE:-unknown} (expected Ubuntu 22.04 or 24.04)"
  fi
else
  _warn "/etc/lsb-release not found; cannot verify Ubuntu version."
fi

if grep -qi 'microsoft' /proc/version 2>/dev/null; then
  _info "Running inside WSL2."
fi

# ── 2. CMake ───────────────────────────────────────────────────────────────────
echo ""
echo "── Build tools ───────────────────────────────────────────────────────────"

REQUIRED_CMAKE="3.23.0"
if command -v cmake &>/dev/null; then
  CMAKE_VER=$(cmake --version | head -1 | awk '{print $3}')
  if version_ge "$CMAKE_VER" "$REQUIRED_CMAKE"; then
    _ok "cmake ${CMAKE_VER} (>= ${REQUIRED_CMAKE} required)"
  else
    _fail "cmake ${CMAKE_VER} is too old; mscal requires >= ${REQUIRED_CMAKE}."
    _info "  Ubuntu apt often ships cmake 3.22.1, which is insufficient."
    _info "  CMakePresets.json uses schema version 4 (requires cmake >= 3.23)."
    print_cmake_remediation
  fi
else
  _fail "cmake not found."
  _info "  Install cmake >= 3.23 from Kitware APT (see docs/developer_environment.md)."
  print_cmake_remediation
fi

# ── 3. Ninja ───────────────────────────────────────────────────────────────────
if command -v ninja &>/dev/null; then
  NINJA_VER=$(ninja --version 2>/dev/null || echo "unknown")
  _ok "ninja ${NINJA_VER}"
else
  _fail "ninja not found. Install: sudo apt-get install ninja-build"
fi

# ── 4. pkg-config (required for system-deps baseline) ─────────────────────────
if command -v pkg-config &>/dev/null; then
  _ok "pkg-config $(pkg-config --version)"
else
  _fail "pkg-config not found. Required for system-deps baseline."
  _info "  Install: sudo apt-get install pkg-config"
fi

# ── 5. C++ compiler (GCC >= 11 or Clang >= 13 for C++20) ─────────────────────
if command -v g++ &>/dev/null; then
  GCC_VER=$(g++ --version | head -1 | grep -oP '\d+\.\d+\.\d+' | head -1)
  GCC_MAJOR="${GCC_VER%%.*}"
  if [[ "$GCC_MAJOR" -ge 11 ]]; then
    _ok "g++ ${GCC_VER} (C++20 capable)"
  else
    _fail "g++ ${GCC_VER} is too old for C++20; need GCC >= 11."
  fi
elif command -v clang++ &>/dev/null; then
  CLANG_VER=$(clang++ --version | head -1 | grep -oP '\d+\.\d+\.\d+' | head -1)
  CLANG_MAJOR="${CLANG_VER%%.*}"
  if [[ "$CLANG_MAJOR" -ge 13 ]]; then
    _ok "clang++ ${CLANG_VER} (C++20 capable)"
  else
    _fail "clang++ ${CLANG_VER} too old; need Clang >= 13 for C++20."
  fi
else
  _fail "No C++ compiler found (g++ or clang++). Install: sudo apt-get install build-essential"
fi

# ── 6. Python 3 ────────────────────────────────────────────────────────────────
if command -v python3 &>/dev/null; then
  PY_VER=$(python3 --version 2>&1 | awk '{print $2}')
  _ok "python3 ${PY_VER}"
else
  _fail "python3 not found. Required for scripts/check_core_includes.py (ctest)."
fi

# ── 7. Git and curl ────────────────────────────────────────────────────────────
if command -v git &>/dev/null; then
  _ok "git $(git --version | awk '{print $3}')"
else
  _fail "git not found. Install: sudo apt-get install git"
fi

if command -v curl &>/dev/null; then
  _ok "curl $(curl --version | head -1 | awk '{print $2}')"
else
  _warn "curl not found. Required to bootstrap vcpkg. Install: sudo apt-get install curl"
fi

# ── 8. vcpkg (optional for desktop-dev; warn only) ────────────────────────────
echo ""
echo "── vcpkg (optional — desktop-dev / headless-ci) ──────────────────────────"

if [[ -z "${VCPKG_ROOT:-}" ]]; then
  _warn "VCPKG_ROOT is not set."
  _info "  vcpkg-mode presets (headless-ci, no-aprilgrid, desktop-dev) will not"
  _info "  work without VCPKG_ROOT. The project baseline uses system-deps."
  _info "  To install vcpkg: bash scripts/bootstrap_ubuntu22.sh --skip-apt"
  _info "  Then: export VCPKG_ROOT=\$HOME/vcpkg"
elif [[ ! -d "${VCPKG_ROOT}" ]]; then
  _fail "VCPKG_ROOT=${VCPKG_ROOT} does not exist."
elif [[ ! -x "${VCPKG_ROOT}/vcpkg" ]]; then
  _fail "VCPKG_ROOT=${VCPKG_ROOT} exists but vcpkg binary not found."
  _info "  Run: \${VCPKG_ROOT}/bootstrap-vcpkg.sh -disableMetrics"
else
  VCPKG_VER=$("${VCPKG_ROOT}/vcpkg" version 2>/dev/null | head -1 || echo "unknown")
  _ok "vcpkg at ${VCPKG_ROOT}: ${VCPKG_VER}"
fi

# ── 9. system-deps baseline libraries ─────────────────────────────────────────
echo ""
echo "── system-deps baseline libraries ────────────────────────────────────────"
_info "Project validation baseline: bash scripts/build_and_test.sh system-deps"

# Eigen3 — package and header path
if pkg_installed libeigen3-dev; then
  if [[ -f /usr/include/eigen3/Eigen/Core ]]; then
    _ok "libeigen3-dev (Eigen headers at /usr/include/eigen3/Eigen/Core)"
  else
    _fail "libeigen3-dev installed but /usr/include/eigen3/Eigen/Core not found."
  fi
else
  _fail "libeigen3-dev not installed. Required for mscal_core."
  _info "  Install: sudo apt-get install libeigen3-dev"
fi

# yaml-cpp — package and pkg-config when available
if pkg_installed libyaml-cpp-dev; then
  if command -v pkg-config &>/dev/null && pkg-config --exists yaml-cpp 2>/dev/null; then
    _ok "libyaml-cpp-dev (yaml-cpp $(pkg-config --modversion yaml-cpp))"
  else
    _ok "libyaml-cpp-dev (yaml-cpp package installed)"
  fi
else
  _fail "libyaml-cpp-dev not installed. Required for mscal_core YAML I/O."
  _info "  Install: sudo apt-get install libyaml-cpp-dev"
fi

# OpenCV — required by opencv_intrinsics / opencv_detectors backends
if pkg_installed libopencv-dev; then
  if command -v pkg-config &>/dev/null && pkg-config --exists opencv4 2>/dev/null; then
    _ok "libopencv-dev (opencv4 $(pkg-config --modversion opencv4))"
  elif command -v pkg-config &>/dev/null && pkg-config --exists opencv 2>/dev/null; then
    _ok "libopencv-dev (opencv $(pkg-config --modversion opencv))"
  else
    _ok "libopencv-dev (OpenCV package installed)"
  fi
else
  _fail "libopencv-dev not installed. Required for camera calibration backends."
  _info "  Install: sudo apt-get install libopencv-dev"
fi

# CLI11 (needed for mscal-cli, i.e. MSCAL_BUILD_APPS=ON)
if pkg_installed libcli11-dev; then
  _ok "libcli11-dev (CLI11 — needed for mscal-cli)"
else
  _warn "libcli11-dev not installed."
  _info "  mscal-cli (MSCAL_BUILD_APPS) cannot be built without CLI11."
  _info "  build_and_test.sh will set MSCAL_BUILD_APPS=OFF and warn you."
  _info "  Install: sudo apt-get install libcli11-dev"
fi

# ── 10. Extended optional libraries ───────────────────────────────────────────
echo ""
echo "── Extended / optional libraries (GUI / future milestones) ─────────────"

_check_optional() {
  local pkg="$1" desc="$2"
  if pkg_installed "$pkg"; then
    _ok "${pkg} (${desc})"
  else
    _info "${pkg} not installed (${desc}) — not required for system-deps baseline."
  fi
}

_check_optional libfmt-dev       "fmt — future spdlog / logging milestone"
_check_optional libspdlog-dev    "spdlog — future logging milestone"
_check_optional libgtest-dev     "GoogleTest — future M3+ test suite migration"
_check_optional libglfw3-dev     "GLFW — required for desktop-dev (GUI) preset"
_check_optional libgl-dev        "OpenGL headers — required for desktop-dev (GUI) preset"
_check_optional libapriltag-dev  "AprilTag system lib — future system-deps AprilGrid support"

# ── Summary ────────────────────────────────────────────────────────────────────
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
printf "Results: %d OK  |  %d WARN  |  %d FAIL\n" "$PASS" "$WARN" "$FAIL"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

if [[ $FAIL -gt 0 ]]; then
  echo ""
  echo "Environment is NOT ready for the system-deps baseline."
  echo "Fix the FAIL items above, then re-run:"
  echo "  bash scripts/check_env.sh"
  echo "  bash scripts/build_and_test.sh system-deps"
  echo ""
  echo "Setup guide: docs/developer_environment.md"
  exit 1
elif [[ $WARN -gt 0 ]]; then
  echo ""
  echo "Environment is PARTIALLY ready (see warnings above)."
  echo "system-deps baseline may run; resolve warnings for full CLI/GUI builds."
  echo "  bash scripts/build_and_test.sh system-deps"
  exit 0
else
  echo ""
  echo "Environment is ready for mscal development (system-deps baseline)."
  echo "  bash scripts/build_and_test.sh system-deps"
  exit 0
fi
