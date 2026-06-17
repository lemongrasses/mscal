# Developer environment baseline

mscal development uses a **system-deps baseline** so all machines can run the same
validation:

```bash
bash scripts/check_env.sh
bash scripts/build_and_test.sh system-deps
```

Do **not** downgrade `CMakePresets.json` to work around an old local CMake.
Do not downgrade CMakePresets.json — upgrade CMake instead.
If preset configuration fails, upgrade CMake instead.

---

## 1. Supported developer OS

| OS | Status |
|----|--------|
| Ubuntu 22.04 (Jammy) | **Primary** — use `scripts/bootstrap_ubuntu22.sh` |
| WSL2 Ubuntu 22.04 | **Primary** — same bootstrap script |
| Ubuntu 24.04 (Noble) | **Acceptable** — bootstrap uses Noble Kitware repo when detected |

Other Linux distributions may work but are not the documented baseline.

---

## 2. Required baseline

| Requirement | Minimum | Notes |
|-------------|---------|-------|
| CMake | **>= 3.23** | `CMakePresets.json` uses schema version 4 |
| Ninja | any recent | `ninja-build` package |
| C++ compiler | GCC >= 11 or Clang >= 13 | `build-essential` |
| pkg-config | any recent | required for dependency discovery |
| Eigen | `libeigen3-dev` | headers at `/usr/include/eigen3/Eigen/Core` |
| yaml-cpp | `libyaml-cpp-dev` | YAML I/O in `mscal_core` |
| OpenCV | `libopencv-dev` | camera calibration backends |
| Python 3 | 3.10+ typical | E2E doc/script tests |
| Git | any recent | version control |

**Recommended (full CLI):** `libcli11-dev` — without it, `build_and_test.sh system-deps`
sets `MSCAL_BUILD_APPS=OFF` and skips `mscal-cli` smoke tests.

**Optional (GUI / vcpkg presets):**

- `VCPKG_ROOT` + vcpkg bootstrap for `desktop-dev`, `headless-ci`, `no-aprilgrid`
- `libglfw3-dev`, `libgl-dev` for native GUI (`desktop-dev`)

---

## 3. Project baseline validation

Every development wave should verify the environment before claiming validation:

```bash
bash scripts/check_env.sh
bash scripts/build_and_test.sh system-deps
```

`system-deps` is the **project baseline** for non-GUI, CI-like validation.
`desktop-dev` is useful for GUI work but does not replace the system-deps baseline.

---

## 4. CMakePresets rule

`CMakePresets.json` uses **version 4**, which requires **CMake >= 3.23**.

| Do | Don't |
|----|-------|
| Upgrade CMake via Kitware APT | Downgrade `CMakePresets.json` to version 3 |
| Run `bash scripts/bootstrap_ubuntu22.sh` | Patch presets to satisfy cmake 3.22.1 |
| Re-run `check_env.sh` after upgrade | Use stale `build/` trees configured with old CMake |

Ubuntu 22.04 apt ships **cmake 3.22.1**, which is **insufficient**.

---

## 5. Ubuntu 22.04 setup

### Automated (recommended)

```bash
bash scripts/bootstrap_ubuntu22.sh
```

This script:

- installs build tools and system libraries (`libeigen3-dev`, `libyaml-cpp-dev`,
  `libopencv-dev`, …)
- upgrades CMake to >= 3.23 via **Kitware APT main** when the distro CMake is too old
- bootstraps vcpkg (optional for desktop-dev; prints `export VCPKG_ROOT=…`)
- prints final `cmake --version`

Flags:

- `--skip-apt` — skip package installation (vcpkg only)
- `--skip-vcpkg` — skip vcpkg clone/bootstrap

### Manual Kitware CMake (Jammy)

```bash
wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null \
  | gpg --dearmor \
  | sudo tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null
echo 'deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ jammy main' \
  | sudo tee /etc/apt/sources.list.d/kitware.list
sudo apt-get update
sudo apt-get install cmake
cmake --version   # must report >= 3.23
```

On Ubuntu 24.04 (Noble), replace `jammy` with `noble` in the repository line.

### Core system libraries

```bash
sudo apt-get install -y \
  build-essential ninja-build pkg-config \
  libeigen3-dev libyaml-cpp-dev libopencv-dev libcli11-dev
```

---

## 6. GUI / desktop-dev note

`desktop-dev` enables the native GUI (`MSCAL_WITH_GUI=ON`) and AprilGrid via vcpkg.
It requires `VCPKG_ROOT` and GUI libraries (`libglfw3-dev`, `libgl-dev`).

For wave validation reporting:

- **Baseline:** `bash scripts/build_and_test.sh system-deps`
- **GUI work:** `bash scripts/build_and_test.sh desktop-dev` (supplement, not substitute)

---

## 7. Troubleshooting

### cmake 3.22.1 / preset parse failure

**Symptom:** `cmake 3.22.1 is too old` or `CMakePresets.json uses schema version 4`.

**Fix:** Upgrade CMake — do not change `CMakePresets.json` version.

```bash
bash scripts/bootstrap_ubuntu22.sh --skip-vcpkg
# or follow manual Kitware APT steps above
bash scripts/check_env.sh
```

### Missing Eigen / yaml-cpp / OpenCV

**Symptom:** `check_env.sh` reports `[FAIL] libeigen3-dev` or similar.

**Fix:**

```bash
sudo apt-get install libeigen3-dev libyaml-cpp-dev libopencv-dev
bash scripts/check_env.sh
```

### Stale build directory

**Symptom:** configure succeeds on one preset but tests fail mysteriously after environment upgrade.

**Fix:** remove the stale tree and reconfigure:

```bash
rm -rf build/system-deps
bash scripts/build_and_test.sh system-deps
```

### Wrong repository path

**Symptom:** scripts or tests cannot find the repo root.

**Fix:** confirm you are in the mscal repository:

```bash
git rev-parse --show-toplevel
pwd
```

Common paths: `~/lemongrass/mscal`, `/home/point-3050/lemongrass/mscal`.

### VCPKG_ROOT warning

**Symptom:** `check_env.sh` warns that `VCPKG_ROOT` is not set.

**Impact:** vcpkg presets (`desktop-dev`, `headless-ci`) will not work. **system-deps
baseline is unaffected.**

**Fix (only if you need vcpkg presets):**

```bash
bash scripts/bootstrap_ubuntu22.sh --skip-apt
export VCPKG_ROOT=$HOME/vcpkg
```

---

## 8. Related documentation

- [`README.md`](../README.md) — build presets overview
- [`AGENTS.md`](../AGENTS.md) — agent wave validation policy
- [`camera_calibration_phase1_consolidation.md`](manual_validation/camera_calibration_phase1_consolidation.md) — Phase 1 pipeline signoff
- [`camera_calibration_phase1_release_note.md`](manual_validation/camera_calibration_phase1_release_note.md) — Phase 1 release note and merge readiness
