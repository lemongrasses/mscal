# ADR-0001: Phase 1 architecture and build foundation

- Status: Accepted
- Date: 2026-05-20
- Wave: 0a (scaffold)

## Context

`mscal` is a new product (Multi-Sensor Calibration Workbench), not a Kalibr
rewrite. The Kalibr fork at `/home/point001/lemongrass/kalibr` is reference
material only. Phase 1 must deliver a single-sensor calibration workbench
(IMU noise + camera intrinsics) with both CLI and GUI, and the design must
preserve room for Phase 2+ (pairwise extrinsics, full rig, advanced solvers)
without locking the core API to any backend.

This ADR records the foundational decisions taken at Wave 0a so that all
subsequent waves (0b, M2, M3, M4, M5a, M5b, M6+) inherit them.

The supporting plan lives at
`/home/point001/.cursor/plans/mscal_phase1_architecture_plan_442d28db.plan.md`
(local) and is not committed to this repo; this ADR is the durable record.

## Decisions

### D1. C++20, CMake >= 3.22, vcpkg manifest mode by default

`mscal` builds with C++20. The top-level `CMakeLists.txt` requires CMake
3.22. The default dependency acquisition path is vcpkg manifest mode
(`vcpkg.json` + `vcpkg-configuration.json` baseline pin), mirroring the
pattern used by the Kalibr fork. C++20 is chosen for `std::span`,
`std::expected` (eventual), concepts, `<ranges>` and improved `constexpr`.

### D2. `MSCAL_USE_SYSTEM_DEPS=OFF` is the documented advanced override

`MSCAL_USE_SYSTEM_DEPS` is OFF by default. When set ON it bypasses the
vcpkg toolchain entirely and the build relies on `find_package`. This
exists for distro packagers and reproducibility experiments and is NOT
exercised by CI in Phase 1. A `system-deps` preset is provided.

### D3. AprilGrid is a clean isolated BSD-2 backend

AprilGrid detection in Phase 1 uses the AprilRobotics/apriltag library
(BSD-2) consumed via vcpkg (`aprilgrid` manifest feature) with a planned
submodule fallback under `third_party/apriltag` to be wired in M5a.

- The dependency target is named `mscal::apriltag_dep` and is PRIVATE to
  `backends/apriltag_detector/`. It must never become a transitive PUBLIC
  dep of `mscal_core` or of any other backend.
- No AprilTag types (`apriltag.h`, `image_u8_t`, etc.) appear in any
  public header of `mscal_core` or anywhere outside the apriltag backend's
  `.cpp` translation units.
- The Kalibr ETH apriltag2 implementation
  (`libs/ethz_apriltag2_static/`) is explicitly EXCLUDED from the Phase 1
  native code path. It may, in Phase 4, be wrapped behind an optional
  `backends/kalibr_bridge/` as a *cross-check* backend only.

### D4. Capability gating with no silent fallback

The capability flags exposed by `cmake/Capabilities.cmake` are:

- `MSCAL_WITH_GUI`            — build the ImGui workbench.
- `MSCAL_WITH_APRILGRID`      — build the AprilRobotics-based AprilGrid backend.
- `MSCAL_WITH_CERES`          — enable optional Ceres-based backends (Phase 2+).
- `MSCAL_WITH_KALIBR_BRIDGE`  — enable the optional Kalibr bridge (Phase 4).
- `MSCAL_USE_SYSTEM_DEPS`     — bypass vcpkg.

All flags are written to a generated header `mscal/capabilities.hpp`. The
hard product rule is: **if a capability is OFF and a request asks for it,
the pipeline must fail loudly** (e.g. `aprilgrid_detector_unavailable`)
with a remediation message that names the build flag. Silent fallback to
a different backend or target type is forbidden.

### D5. GUI is per-preset, not global

The `desktop-dev` preset has `MSCAL_WITH_GUI=ON`. The `headless-ci` and
`no-aprilgrid` presets have `MSCAL_WITH_GUI=OFF`. CI never needs a
display, GLFW or OpenGL. The `apps/mscal_gui` target is only added when
the flag is ON; its source file is also entirely guarded so it never
attempts to include `<imgui.h>` or `<GLFW/glfw3.h>` from a non-GUI build.

### D6. Explicit detector registration, not static plugin self-registration

`TargetDetectorFactory` registrations happen via explicit functions named
`register_opencv_detectors(factory)` and `register_apriltag_detectors(factory)`,
exposed in the backends' public headers. The CLI and GUI wire them at
startup, with the AprilGrid line wrapped in `#if MSCAL_WITH_APRILGRID`.
This avoids global-constructor ordering bugs, keeps tests trivial, and
makes the link graph obvious to readers and the boundary check.

Static plugin self-registration (e.g. for runtime-loaded shared
libraries) is **deferred** to a later phase if it ever becomes useful.

### D7. Image transport is `ImageView` / `ImageBuffer`, not `cv::Mat` or paths

`ITargetDetector::detect()` takes `const ImageView&`, where `ImageView` is
a transport-neutral struct in `mscal/sensors/image_buffer.hpp` carrying
`width`, `height`, `stride_bytes`, `PixelFormat`, and a borrowed
`std::uint8_t*` data pointer. `ImageBuffer` is the owning equivalent.
Adapters and backends are free to use `cv::Mat`, `image_u8_t`, etc.
internally, but those types never appear in any public header.

This is the single mechanism that lets the GUI, CLI, and backends all
share image data without coupling to OpenCV in the public API.

### D8. Public-header boundary is enforced mechanically

`scripts/check_core_includes.py` statically scans every header under
`core/include/mscal/` for `#include`s of banned roots: OpenCV, Ceres,
yaml-cpp, AprilTag, Kalibr, ASLAM, Sophus, ROS, PCL, ImGui, ImPlot, GLFW.
It is wired as the `core_include_boundary` ctest test and runs in every
CI matrix entry. Any violation fails the build.

### D9. AprilGrid is promoted ahead of ArUco/ChArUco in the milestone order

The original milestone order had ArUco/ChArUco before AprilGrid. Because
current validation data and product requirements depend on AprilGrid, the
order is now:

- M3: target scaffold + checkerboard (OpenCV)
- M4: camera intrinsics E2E with checkerboard
- M5a: `backends/apriltag_detector` + AprilGrid unit + capability-off test
- M5b: AprilGrid fixture E2E
- M6: ArUco + ChArUco detectors (OpenCV)
- M7+: diagnostics, GUI, etc.

### D10. License intent is Apache-2.0 / MIT, finalized before external release

`mscal` commits to a permissive license in the Apache-2.0 / MIT family
from day one. Apache-2.0 is preferred for its patent grant; MIT is the
acceptable fallback. The `LICENSE` file in the repo is a provisional
placeholder until the final selection is made, and ships with the rule
that no GPL/AGPL/other copyleft code may enter the public link path of
`mscal_core` or any always-on backend.

### D11. Git workflow: branch first, commit on green, report explicitly

Every wave and milestone starts on a dedicated `wave/...` or `phase/...`
branch created from `main`. Tests are run locally before any commit.
Commit messages use the conventional types documented in
`docs/14_version_control_policy.md` (`build`, `core`, `cli`, `gui`,
`test`, `docs`, `chore`, etc.). When reporting wave completion, the agent
states: branch, commit hashes, files changed, tests run, build status,
known failures, next recommended branch.

## Consequences

- Phase 1 has a single, well-understood build entry: `cmake --preset ...`.
  Distro packaging is a documented escape hatch but not a daily path.
- `mscal_core` stays small and permissive-license-friendly. The boundary
  check makes drift into restricted licenses or detector internals
  impossible to merge accidentally.
- AprilGrid is reachable from Phase 1B without dragging any GPL code in.
  Kalibr's AprilGrid implementation is only ever a future cross-check.
- The CI matrix proves both the on and off paths of `MSCAL_WITH_APRILGRID`
  on every push. The GUI path is exercised locally, not in CI.
- Explicit registration makes the detector factory trivial to test in
  isolation, which is important for unit tests of capability rejection.

## Status of Wave 0a

Wave 0a delivers:

- Top-level `CMakeLists.txt`, `CMakePresets.json` (`desktop-dev`,
  `headless-ci`, `no-aprilgrid`, `system-deps`), `vcpkg.json`,
  `vcpkg-configuration.json` with a baseline pin.
- `cmake/CompileOptions.cmake`, `cmake/Capabilities.cmake`,
  `cmake/Modules/FindApriltag.cmake` stub.
- Empty placeholder libraries for every leaf of the Section-1 directory
  tree (`adapters`, `targets`, `backends`, `gui`).
- `apps/mscal_cli` CLI11 skeleton returning `not_implemented` (exit 5).
- `apps/mscal_gui` GLFW + ImGui hello-window guarded by `MSCAL_WITH_GUI`.
- `scripts/check_core_includes.py` boundary check wired as a ctest test.
- `.github/workflows/ci.yml` matrix of `headless-ci` and `no-aprilgrid`.
- `LICENSE` placeholder (Apache-2.0 / MIT intent).
- This ADR.

Wave 0b will land the canonical core types, the YAML schemas, and the
`yaml_io` round-trip layer.
