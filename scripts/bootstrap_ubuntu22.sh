#!/usr/bin/env bash
# scripts/bootstrap_ubuntu22.sh — prepare Ubuntu 22.04 / WSL2 for mscal development.
#
# Idempotent: safe to run multiple times.
# Does NOT modify ~/.bashrc or any shell profile; prints instructions instead.
#
# Usage:
#   bash scripts/bootstrap_ubuntu22.sh [--skip-apt] [--skip-vcpkg]
#
#   --skip-apt    Skip the apt package installation step.
#   --skip-vcpkg  Skip the vcpkg clone/bootstrap step.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

SKIP_APT=0
SKIP_VCPKG=0

# version_ge <installed> <required> — returns 0 if installed >= required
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

# install_kitware_cmake_if_needed — upgrade cmake via Kitware APT main repo when < 3.23
install_kitware_cmake_if_needed() {
  local required="3.23.0"
  if command -v cmake &>/dev/null; then
    local current
    current=$(cmake --version | head -1 | awk '{print $3}')
    if version_ge "$current" "$required"; then
      echo "    cmake ${current} already meets >= ${required} requirement."
      return 0
    fi
    echo "    cmake ${current} is too old; installing >= ${required} from Kitware APT."
  else
    echo "    cmake not found; installing >= ${required} from Kitware APT."
  fi

  local codename="${DISTRIB_CODENAME:-}"
  if [[ -z "$codename" && -f /etc/os-release ]]; then
  # shellcheck source=/dev/null
    codename=$(. /etc/os-release && echo "${VERSION_CODENAME:-}")
  fi
  case "$codename" in
    jammy|noble) ;;
    *)
      echo "WARNING: Ubuntu codename '${codename:-unknown}' not recognized."
      echo "         Using 'jammy' Kitware repository. Adjust manually if needed."
      codename=jammy
      ;;
  esac

  echo "==> Configuring Kitware APT repository (${codename} main)..."
  if [[ ! -f /usr/share/keyrings/kitware-archive-keyring.gpg ]]; then
    wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null \
      | gpg --dearmor \
      | sudo tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null
  else
    echo "    Kitware keyring already present; skipping key install."
  fi

  local kitware_list=/etc/apt/sources.list.d/kitware.list
  local desired_line="deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ ${codename} main"
  if [[ -f "$kitware_list" ]] && grep -qF "$desired_line" "$kitware_list" 2>/dev/null; then
    echo "    Kitware APT source already configured."
  else
    echo "$desired_line" | sudo tee "$kitware_list" >/dev/null
  fi

  echo "==> Installing cmake from Kitware APT..."
  sudo apt-get update -qq
  sudo apt-get install -y --no-install-recommends cmake

  if command -v cmake &>/dev/null; then
    local after
    after=$(cmake --version | head -1 | awk '{print $3}')
    if version_ge "$after" "$required"; then
      echo "    cmake ${after} installed successfully."
    else
      echo "ERROR: cmake ${after} still below ${required} after Kitware install." >&2
      echo "Do not downgrade CMakePresets.json. Fix CMake manually." >&2
      echo "See docs/developer_environment.md" >&2
      exit 1
    fi
  else
    echo "ERROR: cmake still not found after Kitware install." >&2
    exit 1
  fi
}

for _arg in "$@"; do
  case "$_arg" in
    --skip-apt)   SKIP_APT=1   ;;
    --skip-vcpkg) SKIP_VCPKG=1 ;;
    *) echo "ERROR: unknown argument: $_arg" >&2
       echo "Usage: $0 [--skip-apt] [--skip-vcpkg]" >&2
       exit 2 ;;
  esac
done

# ── 1. Platform check ──────────────────────────────────────────────────────────
echo ""
echo "==> Checking platform..."

if [[ ! -f /etc/lsb-release ]]; then
  echo "ERROR: /etc/lsb-release not found. This script targets Ubuntu 22.04." >&2
  exit 1
fi

# shellcheck source=/dev/null
source /etc/lsb-release

if [[ "${DISTRIB_ID:-}" != "Ubuntu" ]]; then
  echo "WARNING: DISTRIB_ID=${DISTRIB_ID:-<unset>}; expected Ubuntu."
  echo "         Package names may differ. Proceeding cautiously."
fi

if [[ "${DISTRIB_RELEASE:-}" != "22.04" ]]; then
  echo "WARNING: DISTRIB_RELEASE=${DISTRIB_RELEASE:-<unset>}; expected 22.04."
  echo "         Package availability and versions may differ."
fi

echo "    Platform: ${DISTRIB_ID:-unknown} ${DISTRIB_RELEASE:-unknown}"

# ── 2. apt packages ────────────────────────────────────────────────────────────
if [[ $SKIP_APT -eq 1 ]]; then
  echo ""
  echo "==> Skipping apt step (--skip-apt)."
else
  echo ""
  echo "==> Updating apt package lists..."
  sudo apt-get update -qq

  # ── Group A: Essential build tools ──────────────────────────────────────────
  # Required by both vcpkg-mode and system-deps builds.
  GROUP_A=(
    build-essential
    cmake
    ninja-build
    git
    curl
    zip
    unzip
    tar
    pkg-config
    python3
  )

  # ── Group B: vcpkg prerequisites ────────────────────────────────────────────
  # vcpkg bootstraps its own downloader binary; these headers are used when
  # vcpkg compiles packages that link against the system OpenSSL/curl.
  # The autotools group is required by autoconf-based vcpkg ports (e.g.
  # libxcrypt, a dependency of dbus pulled in by nativefiledialog-extended
  # for the M6j6 native file dialogs).
  GROUP_B=(
    libssl-dev
    libcurl4-openssl-dev
    autoconf
    autoconf-archive
    automake
    libtool
  )

  # ── Group C: Core system dev libs (minimum for system-deps sanity check) ────
  # These are the only libs that current placeholder code actually requires at
  # link time.  Run "cmake --preset system-deps" without vcpkg using just these.
  GROUP_C=(
    libeigen3-dev
    libyaml-cpp-dev
    libcli11-dev
  )

  # ── Group D: Extended system dev libs (for future milestones) ───────────────
  # Not linked by any placeholder target today; installed for future milestones
  # and so vcpkg can optionally prefer the system copies.
  GROUP_D=(
    libfmt-dev
    libspdlog-dev
    libopencv-dev
    libgtest-dev
    libgmock-dev
  )

  # ── Group E: GUI / OpenGL dev libs ──────────────────────────────────────────
  # Required by the desktop-dev preset (MSCAL_WITH_GUI=ON).  Not needed for
  # headless-ci or system-deps.  On WSL2 these are served by WSLg (Win 11+).
  GROUP_E=(
    libglfw3-dev
    libgl-dev
  )

  # ── Group F: AprilTag system lib (Ubuntu universe) ──────────────────────────
  # headless-ci uses the vcpkg apriltag port; this system package is an
  # alternative for the system-deps preset in a future milestone when
  # backends/apriltag_detector gains its real find_package(apriltag) call.
  GROUP_F=(
    libapriltag-dev
  )

  ALL_PKGS=(
    "${GROUP_A[@]}"
    "${GROUP_B[@]}"
    "${GROUP_C[@]}"
    "${GROUP_D[@]}"
    "${GROUP_E[@]}"
    "${GROUP_F[@]}"
  )

  echo ""
  echo "==> Checking package availability in apt cache..."
  UNAVAILABLE=()
  AVAILABLE=()
  for _pkg in "${ALL_PKGS[@]}"; do
    if apt-cache show "$_pkg" &>/dev/null; then
      AVAILABLE+=("$_pkg")
    else
      UNAVAILABLE+=("$_pkg")
    fi
  done

  if [[ ${#UNAVAILABLE[@]} -gt 0 ]]; then
    echo ""
    echo "WARNING: The following packages were not found in the apt cache:"
    for _pkg in "${UNAVAILABLE[@]}"; do
      echo "    NOT FOUND: $_pkg"
    done
    echo ""
    echo "    If any of the above are needed, ensure the 'universe' repository"
    echo "    is enabled and run 'sudo apt-get update':"
    echo "      sudo add-apt-repository universe"
    echo "      sudo apt-get update"
    echo "    Then re-run this script."
    echo ""
  fi

  if [[ ${#AVAILABLE[@]} -eq 0 ]]; then
    echo "ERROR: No packages are available to install. Check your apt sources." >&2
    exit 1
  fi

  echo ""
  echo "==> Installing ${#AVAILABLE[@]} available package(s) (skipping ${#UNAVAILABLE[@]} unavailable)..."
  sudo apt-get install -y --no-install-recommends "${AVAILABLE[@]}"
  echo "==> apt install complete."

  # ── CMake >= 3.23 (Kitware APT) ─────────────────────────────────────────────
  # Ubuntu apt ships cmake 3.22.1.  CMakePresets.json uses schema version 4,
  # which requires cmake >= 3.23.  Do not downgrade CMakePresets.json — upgrade
  # CMake instead.
  echo ""
  echo "==> Ensuring cmake >= 3.23 (Kitware APT if needed)..."
  install_kitware_cmake_if_needed
fi

# ── 3. vcpkg setup ─────────────────────────────────────────────────────────────
if [[ $SKIP_VCPKG -eq 1 ]]; then
  echo ""
  echo "==> Skipping vcpkg step (--skip-vcpkg)."
else
  echo ""
  echo "==> Checking vcpkg..."

  if [[ -n "${VCPKG_ROOT:-}" ]] && [[ -x "${VCPKG_ROOT}/vcpkg" ]]; then
    echo "    vcpkg already bootstrapped at VCPKG_ROOT=${VCPKG_ROOT}. Nothing to do."
  else
    # Determine the install location.
    if [[ -n "${VCPKG_ROOT:-}" ]]; then
      VCPKG_INSTALL_DIR="${VCPKG_ROOT}"
      echo "    VCPKG_ROOT=${VCPKG_INSTALL_DIR} is set but vcpkg binary not found."
      echo "    Will clone/bootstrap into that directory."
    else
      VCPKG_INSTALL_DIR="${HOME}/vcpkg"
      echo "    VCPKG_ROOT not set. Will use default: ${VCPKG_INSTALL_DIR}"
    fi

    # Clone only if the directory does not already contain a git repo.
    if [[ -d "${VCPKG_INSTALL_DIR}/.git" ]]; then
      echo "    vcpkg repo already cloned at ${VCPKG_INSTALL_DIR}. Skipping clone."
    else
      echo "    Cloning microsoft/vcpkg into ${VCPKG_INSTALL_DIR}..."
      git clone https://github.com/microsoft/vcpkg.git "${VCPKG_INSTALL_DIR}"
    fi

    echo "    Bootstrapping vcpkg..."
    "${VCPKG_INSTALL_DIR}/bootstrap-vcpkg.sh" -disableMetrics
    echo "    vcpkg bootstrapped successfully."

    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo " ACTION REQUIRED — set VCPKG_ROOT in your shell:"
    echo ""
    echo "   export VCPKG_ROOT=${VCPKG_INSTALL_DIR}"
    echo ""
    echo " To make this permanent, add the above line to your ~/.bashrc (or"
    echo " equivalent profile file). This script does not do that automatically."
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
  fi
fi

# ── 4. Repository location reminder ───────────────────────────────────────────
echo ""
echo "==> Bootstrap complete."
echo ""
if command -v cmake &>/dev/null; then
  echo "    cmake version: $(cmake --version | head -1)"
else
  echo "    cmake: not found (run with apt enabled or install manually)"
fi
echo ""
echo "    Repository root : ${REPO_ROOT}"
echo ""
echo "    Next steps:"
echo "      1. Export VCPKG_ROOT if prompted above."
echo "      2. bash scripts/check_env.sh        # verify system-deps baseline"
echo "      3. bash scripts/build_and_test.sh system-deps"
echo ""
echo "    Environment guide: docs/developer_environment.md"
