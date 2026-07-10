# mscal — Multi-Sensor Calibration Workbench

`mscal` is a new product: a visual, extensible, validate-first calibration
workbench for IMUs, cameras, and (later) LiDARs. It is **not** a Kalibr
rewrite. The Kalibr fork at `/home/point001/lemongrass/kalibr` is a
read-only reference for algorithm patterns, testdata, and historical
prototypes only.

Phase 1 ships a single-sensor calibration workbench:

- IMU Allan-variance / noise calibration
- Camera intrinsics (checkerboard, AprilGrid, ArUco, ChArUco)
- ImGui / GLFW / OpenGL GUI workbench
- CLI: `mscal-cli inspect-dataset | imu-calibrate | camera-calibrate`

See [`docs/05_roadmap.md`](docs/05_roadmap.md) for later phases.

## Repository layout

```text
core/        canonical types, schemas, pipelines (no third-party in public API)
adapters/    file/dataset adapters
  common/    format-neutral IMU adapter abstraction (registry, interface,
             diagnostics builder); see docs/adr/0003_dataset_adapter_layer.md
  imu_csv/   first concrete IMU adapter (CSV)
  image_filesystem/  image-dir adapter (later milestone)
targets/     target geometry models (checkerboard, aprilgrid, aruco, charuco)
backends/    pluggable solvers and detectors (capability-gated)
calibration/ production calibration orchestration (e.g. IMU Allan workflow)
apps/
  mscal_cli/ command-line entry point
  mscal_gui/ native ImGui workbench — long-term GUI (`mscal-gui`; MSCAL_WITH_GUI=ON)
  mscal_viewer/ lightweight static web artifact viewer (M5a–M5e; not the main app)
gui/         workbench shell, widgets, view models, renderers (GUI builds only)
tests/       unit, integration, e2e
examples/    minimal fixtures and example requests
schema/      canonical YAML schemas (versioned)
cmake/       toolchain helpers, Capabilities.cmake, FindApriltag.cmake
scripts/     boundary-check and developer scripts
docs/        product and architecture documentation
```

## Building

`mscal` uses CMake + vcpkg manifest mode by default. The presets are:

- `desktop-dev` — local development. GUI ON, AprilGrid ON, Debug build.
- `headless-ci` — CI. GUI OFF, AprilGrid ON, Release, `-Werror`.
- `no-aprilgrid` — capability-off proof. GUI OFF, AprilGrid OFF.
- `system-deps` — advanced override that bypasses vcpkg and uses
  `find_package` only. **Project validation baseline** for development waves.

Developer environment baseline (CMake >= 3.23, Eigen, yaml-cpp, OpenCV):
[`docs/developer_environment.md`](docs/developer_environment.md).
Run `bash scripts/check_env.sh` before validation. Do not downgrade
`CMakePresets.json` to satisfy old local CMake.

Set `VCPKG_ROOT` to your vcpkg checkout, then:

```bash
export VCPKG_ROOT=/path/to/vcpkg

cmake --preset headless-ci
cmake --build --preset headless-ci
ctest --preset headless-ci
```

For native GUI development (requires display + OpenGL):

```bash
cmake --preset desktop-dev
cmake --build --preset desktop-dev
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

M5f adds the workbench shell (menu, sessions panel, welcome summary, status bar).
M5g adds **read-only** loading of `camera-calibrate` and `imu-calibrate` artifact
directories. M5h adds a **native camera artifact result panel** (intrinsics, distortion, quality,
reprojection metrics, top views, full reprojection view table with sort/filter).
M5i adds a **native IMU Allan/noise panel** (result
summary, noise coefficients, quality, diagnostics, Allan CSV tables, curve preview).
M5j adds an **Allan deviation log-log plot** (ImPlot, one ADEV column at a time).
All are read-only; they do not run calibration. M5l adds load UX polish: sample
buttons, session recent paths (max 5, not persisted), and clearer load errors
(no native folder picker — type path or use samples/recents). M5m documents a
**camera overlay** design (`docs/native_gui_camera_overlay_design.md`); M5n loads
`target_observations.yaml`; M5o previews images; M5p draws detected corners; M5q syncs
a selected reprojection view to the matching observation frame; M5r adds one-click
sync+load and overlay consistency checks; M5s designs the residual overlay path
(per-corner residuals are not in current artifacts yet — see
`docs/native_gui_residual_overlay_design.md`). M5t adds the optional residual artifact
schema and YAML writer (`mscal.camera_reprojection_residuals.v1`); M5u emits
`reprojection_residuals.yaml` from `camera-calibrate`; M5v loads it in the native GUI;
M5w draws residual vectors on the image preview (observed → projected, visual-only colors).
M5z adds corner-level **`residual_metrics`** and checks to `quality.yaml` when residuals
are generated (complements compact reprojection gates; does not change solver math).
M5aa auto-loads `reprojection_residuals.yaml` when opening a camera-calibrate bundle in
the native GUI (manual residual load still supported). M5ac adds **`calibration_report.md`** from `camera-calibrate` (human-readable signoff
summary; YAML stays authoritative). M5ad auto-loads and displays that report in the native
GUI (plain-text preview, not a full markdown renderer). M5ab adds an in-memory **overlay
session** summary and a **Load sample overlay session** demo button (no workflow execution).
M5ae documents the **`.mscal-session.yaml`** format (`mscal.gui_session.v1`); M5af adds
session **load**; M5ag adds session **save** for `camera_calibration_review` (path text,
relative path preference; no command execution). See
[`docs/native_gui_session_file_design.md`](docs/native_gui_session_file_design.md).
M5ah documents Phase 1 camera + native GUI MVP signoff:
[`docs/manual_validation/camera_phase1_gui_signoff.md`](docs/manual_validation/camera_phase1_gui_signoff.md)
(frozen real-data reference:
[`camera_checkerboard_smoke_002_reference_freeze.md`](docs/manual_validation/runs/camera_checkerboard_smoke_002_reference_freeze.md)).
Native GUI target observation review after M6 pipeline updates (M6d1):
[`docs/manual_validation/runs/m6d1_native_gui_target_observation_review.md`](docs/manual_validation/runs/m6d1_native_gui_target_observation_review.md).
EuRoC MAV calibration bundle compatibility:
[`docs/manual_validation/euroc_calibration_dataset_review.md`](docs/manual_validation/euroc_calibration_dataset_review.md).
EuRoC adapter design (M5aj), `euroc_camera` (M5ak), `euroc_imu` (M5al):
[`docs/euroc_dataset_adapter_design.md`](docs/euroc_dataset_adapter_design.md).
Real-data smoke (M5am):
[`docs/manual_validation/runs/euroc_m5am_real_dataset_smoke.md`](docs/manual_validation/runs/euroc_m5am_real_dataset_smoke.md).
EuRoC `timestamp_ns` int64 fix (M5an):
[`docs/manual_validation/runs/euroc_m5an_int64_timestamp_fix.md`](docs/manual_validation/runs/euroc_m5an_int64_timestamp_fix.md).
EuRoC checkerboard calibration review (M5ao):
[`docs/manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md`](docs/manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md).
EuRoC checkerboard `--target-config` smoke (M6b2):
[`docs/manual_validation/runs/euroc_m6b2_checkerboard_target_config_smoke.md`](docs/manual_validation/runs/euroc_m6b2_checkerboard_target_config_smoke.md).
Target-config Phase 1 signoff (M6b3):
[`docs/manual_validation/target_config_phase1_signoff.md`](docs/manual_validation/target_config_phase1_signoff.md).
EuRoC camera-config real smoke (M6e2):
[`docs/manual_validation/runs/euroc_m6e2_camera_config_smoke.md`](docs/manual_validation/runs/euroc_m6e2_camera_config_smoke.md).
Camera calibration Phase 1 consolidation (M6f1):
[`docs/manual_validation/camera_calibration_phase1_consolidation.md`](docs/manual_validation/camera_calibration_phase1_consolidation.md).
**Camera calibration Phase 1 release note (M6f2):**
[`docs/manual_validation/camera_calibration_phase1_release_note.md`](docs/manual_validation/camera_calibration_phase1_release_note.md).
**Native GUI EuRoC demo baseline (M6g1):**
[`docs/manual_validation/runs/m6g1_native_gui_euroc_demo_baseline.md`](docs/manual_validation/runs/m6g1_native_gui_euroc_demo_baseline.md).
**Native GUI demo polish + headless smoke (M6g2):**
[`docs/manual_validation/runs/m6g2_native_gui_demo_polish.md`](docs/manual_validation/runs/m6g2_native_gui_demo_polish.md).
**Native GUI report preview child window crash fix (M6g4):**
[`docs/manual_validation/runs/m6g4_fix_gui_report_preview_child_crash.md`](docs/manual_validation/runs/m6g4_fix_gui_report_preview_child_crash.md).
**Native GUI calibration workflow architecture (M6h0):**
[`docs/native_gui_calibration_workflow_design.md`](docs/native_gui_calibration_workflow_design.md).
**Native GUI session shell — top-level mode navigation (M6h1):**
[`docs/manual_validation/runs/m6h1_native_gui_session_shell.md`](docs/manual_validation/runs/m6h1_native_gui_session_shell.md).
**Native GUI camera data source selector and image preview (M6h2):**
[`docs/manual_validation/runs/m6h2_camera_data_source_image_preview.md`](docs/manual_validation/runs/m6h2_camera_data_source_image_preview.md).
**Native GUI camera target observation preview and overlay (M6h3):**
[`docs/manual_validation/runs/m6h3_camera_target_observation_preview.md`](docs/manual_validation/runs/m6h3_camera_target_observation_preview.md).
**Native GUI camera coverage guidance prototype (M6h4):**
[`docs/manual_validation/runs/m6h4_camera_coverage_guidance.md`](docs/manual_validation/runs/m6h4_camera_coverage_guidance.md).
**Native GUI camera detector execution hook (M6h4a):**
[`docs/manual_validation/runs/m6h4a_gui_detector_execution_hook.md`](docs/manual_validation/runs/m6h4a_gui_detector_execution_hook.md).
**Native GUI camera config picker workflow (M6h4b):**
[`docs/manual_validation/runs/m6h4b_gui_camera_config_picker.md`](docs/manual_validation/runs/m6h4b_gui_camera_config_picker.md).
**Native GUI camera calibration run integration (M6h5):**
[`docs/manual_validation/runs/m6h5_gui_camera_calibration_run.md`](docs/manual_validation/runs/m6h5_gui_camera_calibration_run.md).
**Native GUI end-to-end camera workflow demo pass (M6h6):**
[`docs/manual_validation/runs/m6h6_camera_workflow_demo_pass.md`](docs/manual_validation/runs/m6h6_camera_workflow_demo_pass.md).
**IMU artifact contract audit (M6i1):**
[`docs/imu_artifact_contract.md`](docs/imu_artifact_contract.md),
[`docs/manual_validation/runs/m6i1_imu_artifact_contract_audit.md`](docs/manual_validation/runs/m6i1_imu_artifact_contract_audit.md).
**Native GUI IMU raw six-axis preview (M6i2):**
[`docs/manual_validation/runs/m6i2_imu_raw_six_axis_preview.md`](docs/manual_validation/runs/m6i2_imu_raw_six_axis_preview.md).
**Native GUI IMU Allan curve review (M6i3):**
[`docs/manual_validation/runs/m6i3_imu_allan_curve_gui.md`](docs/manual_validation/runs/m6i3_imu_allan_curve_gui.md).
**Native GUI IMU calibration execution hook (M6i4):**
[`docs/manual_validation/runs/m6i4_imu_calibration_execution_hook.md`](docs/manual_validation/runs/m6i4_imu_calibration_execution_hook.md).
**IMU artifact bundle normalization (M6i5):**
[`docs/manual_validation/runs/m6i5_imu_artifact_bundle_normalization.md`](docs/manual_validation/runs/m6i5_imu_artifact_bundle_normalization.md).
**Unified Camera + IMU workflow demo pass (M6j1):**
[`docs/manual_validation/runs/m6j1_unified_camera_imu_demo_pass.md`](docs/manual_validation/runs/m6j1_unified_camera_imu_demo_pass.md).
**Phase 1 Camera + IMU GUI demo guide (M6j2):**
[`docs/demo/phase1_camera_imu_gui_operator_guide.md`](docs/demo/phase1_camera_imu_gui_operator_guide.md),
[`docs/demo/phase1_camera_imu_gui_demo_checklist.md`](docs/demo/phase1_camera_imu_gui_demo_checklist.md).
**Native GUI mockup-driven layout redesign (M6j5):**
[`docs/manual_validation/runs/m6j5_mockup_gui_layout_redesign.md`](docs/manual_validation/runs/m6j5_mockup_gui_layout_redesign.md).
**Native path picker and path safety UX (M6j6):** native open/save/folder
dialogs (NFD-Extended via vcpkg) with editable path fields, Browse… /
Use Default actions, shared `~` expansion + normalization
(`mscal/io/path_utils.hpp`) so typed paths like `~/out` resolve under HOME
instead of creating a literal `./~` directory:
[`docs/manual_validation/runs/m6j6_native_path_picker_ux.md`](docs/manual_validation/runs/m6j6_native_path_picker_ux.md).
Target observation view selection (M5aq):
[`docs/target_observation_view_selection_design.md`](docs/target_observation_view_selection_design.md),
CLI `select-target-observations`; EuRoC smoke
[`docs/manual_validation/runs/euroc_m5aq_selector_cli_smoke.md`](docs/manual_validation/runs/euroc_m5aq_selector_cli_smoke.md).
AprilGrid detector design (M5ar) and apriltag backend (M5at):
[`docs/aprilgrid_detector_design.md`](docs/aprilgrid_detector_design.md).
EuRoC AprilGrid real-data smoke (M5au), corner-ordering fix (M5av), and formal
calibration review (M5aw):
[`docs/manual_validation/runs/euroc_m5au_aprilgrid_real_smoke.md`](docs/manual_validation/runs/euroc_m5au_aprilgrid_real_smoke.md),
[`docs/manual_validation/runs/euroc_m5av_aprilgrid_corner_ordering_fix.md`](docs/manual_validation/runs/euroc_m5av_aprilgrid_corner_ordering_fix.md),
[`docs/manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md`](docs/manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md).
With the M5av fix, real EuRoC AprilGrid intrinsic calibration passes on all
evaluated streams (RMS ≈ 0.75 px).
Use `inspect-dataset --images <seq>/mav0/cam0 --image-format euroc_camera` and
`inspect-dataset --imu <seq>/mav0/imu0 --imu-format euroc_imu`.
The JS viewer remains useful for quick inspection.
CI keeps
`MSCAL_WITH_GUI=OFF` in `headless-ci`.
Use `desktop-dev` to build and run `mscal-gui` locally.

### Artifact viewer (M5a–M5e, read-only web)

Lightweight browser viewer — **not** the long-term GUI. Coexists with `mscal-gui`.

Inspect existing `camera-calibrate` and `imu-calibrate` CLI outputs in a browser.
Camera: reprojection view table (M5c). IMU: result, quality, diagnostics, Allan tables + log-log curve plot (M5e).
Does **not** run calibration.

```bash
python3 tools/serve_mscal_viewer.py
# open http://127.0.0.1:8765/apps/mscal_viewer/
# samples: examples/artifacts/camera_checkerboard_synthetic  (full six-file bundle)
#           examples/artifacts/camera_aprilgrid_synthetic    (full six-file bundle)
#           examples/artifacts/camera_calibrate_minimal      (legacy, no quality_summary)
#           examples/artifacts/imu_calibrate_minimal
```

Directory loading: `/api/load-artifact-bundle` (auto-detect) or `/api/load-camera-calibrate-bundle`.
Allowlisted roots include `examples/artifacts/`, `/tmp/mscal_camera_smoke/`, `/tmp/mscal_imu_smoke/`.

See [`docs/gui_artifact_viewer.md`](docs/gui_artifact_viewer.md).

To prove the AprilGrid capability gating works:

```bash
cmake --preset no-aprilgrid
cmake --build --preset no-aprilgrid
ctest --preset no-aprilgrid
```

## Capability flags

All flags live in [`cmake/Capabilities.cmake`](cmake/Capabilities.cmake) and
are surfaced into C++ code via the generated header
`mscal/capabilities.hpp`.

- `MSCAL_WITH_GUI`           — build the ImGui workbench.
- `MSCAL_WITH_APRILGRID`     — build the AprilRobotics-based AprilGrid detector.
- `MSCAL_WITH_CERES`         — enable Ceres-based optional backends (Phase 2+).
- `MSCAL_WITH_KALIBR_BRIDGE` — enable the optional Kalibr bridge backend (Phase 4).
- `MSCAL_USE_SYSTEM_DEPS`    — bypass vcpkg and use `find_package` only.
- `MSCAL_BUILD_APPS`         — build `mscal-cli` (and `mscal-gui` when GUI=ON).
  Default `ON`. Turn off for partial sanity builds that lack CLI11 / ImGui.

Capability-off requests must fail loudly (e.g. `aprilgrid_detector_unavailable`).
Silent fallback is forbidden.

## Canonical schemas

All YAML formats `mscal_core` reads or writes have a canonical example
under [`schema/`](schema/). The `schema:` field in every output document
points at one of these files, e.g. `mscal.calibration_request.v1`. Bumping
the suffix is the only allowed way to break a schema; an ADR is required.

## IMU Allan variance (MATLAB-compatible)

Phase 1 M2a wires `mscal::backend::allan_variance` — a MATLAB-compatible
overlapping Allan-deviation backend plus N / K / B noise-coefficient
fits. The algorithm tracks `references/matlab/imu_allan/AllanVar.m` and
`ErrorModel.m` line-for-line; see
[`docs/imu_allan_algorithm.md`](docs/imu_allan_algorithm.md) for the
algorithmic contract.

Production calibration (M2b):

```bash
mscal-cli imu-calibrate \
  --imu data.csv \
  --imu-format auto \
  --sensor-id imu0 \
  --run-id my-run \
  --profile relaxed \
  --out out/
```

Writes exactly these six files under `--out`:

| File | Role |
|------|------|
| `result.yaml` | `mscal.imu_noise.v1` noise coefficients + Allan metadata |
| `quality.yaml` | `mscal.quality_report.v1` passed/passed_with_warnings/failed + metrics |
| `diagnostics.yaml` | `mscal.diagnostics.v1` dataset integrity (M1b) |
| `allan_curve.csv` | Full Allan deviation curves (NaN tail rows preserved) |
| `allan_noise_summary.csv` | Per-axis N/K/B table + conversions |
| `artifacts.yaml` | `mscal.artifacts.v1` index of the five artifacts above |

Input gyro must be **rad/s**, accel **m/s²** (canonical SI; adapters convert
at load time). Quality profiles:

- **`default`** — production gates (minimum duration/sample count, fits required).
- **`relaxed`** — short fixtures and CI; still rejects duplicate or non-monotonic timestamps.

**Exit codes** for `imu-calibrate`:

| Code | Meaning |
|------|---------|
| 0 | Success (quality passed or passed with warnings) |
| 1 | User error (bad args, unsupported `--imu-format`) |
| 2 | Dataset / parse / Allan input error (e.g. duplicate timestamps) |
| 3 | Quality gate failed (artifacts are still written) |

**Known limitations:** no resampling; uniform sampling via mean-dt `t0`; no
outlier removal; MATLAB local-slope N/K/B fits; long static recordings
recommended for real calibration. In MATLAB-compatible mode the largest
cluster size may yield **NaN** ADEV in `allan_curve.csv` — this is expected.
Check `*_ok` flags in `result.yaml` before using coefficients when a fit fails.

Debug command (curve dump only, no `result.yaml` / quality gate):

```bash
mscal-cli imu-allan-debug --imu data.csv --sensor-id imu0 --out out/
```

Produces `allan_curve.csv`, `allan_noise_summary.yaml`,
`diagnostics.yaml`, and `artifacts.yaml`.

MATLAB golden parity fixtures live under `tests/fixtures/imu_allan/`
(input + golden curve generated by `AllanVar.m`). CTest runs
`e2e_imu_allan_matlab_parity` against them when both CSVs are present.

## Dataset adapter layer

IMU and camera datasets enter `mscal` through small adapter layers in
`adapters/common`. CSV is the first concrete IMU adapter. The camera
`image_folder` adapter (`adapters/camera_image_folder`) indexes image path
references only (no pixel decode). The CLI can inspect image directories via
`inspect-dataset --images` — see
[`docs/camera_adapter_layer.md`](docs/camera_adapter_layer.md).

Future IMU formats (rosbag1, rosbag2, custom delimited text, binary packet
logs, vendor-specific IMU logs, Kalibr-style exports) and additional camera
formats (video, rosbag, timestamp sidecars) plug in as libraries under
`adapters/` without changing `mscal_core` public headers, the calibration
solver APIs, the diagnostics consumers, or the GUI logic.

The CLI exposes the abstraction as `--imu-format auto|csv`:

```bash
mscal-cli inspect-dataset --imu data.csv --sensor-id imu0 --out out/
mscal-cli inspect-dataset --imu data.csv --imu-format auto --sensor-id imu0 --out out/
mscal-cli inspect-dataset --imu data.csv --imu-format csv  --sensor-id imu0 --out out/

# Camera image directory (image_folder; no pixel decode)
mscal-cli inspect-dataset --images frames/ --image-format image_folder \
  --sensor-id cam0 --out out/
mscal-cli inspect-dataset --images frames/ --image-format auto --sensor-id cam0 --out out/

# Optional sidecar timestamps (filename,t); infers sidecar_csv if --timestamp-file
# is set without --timestamp-source
mscal-cli inspect-dataset --images frames/ --timestamp-source sidecar_csv \
  --timestamp-file timestamps.csv --sensor-id cam0 --out out/
```

IMU unsupported formats fail with a clear message listing the supported
options (`auto`, `csv` today). Camera image inspect supports `auto` and
`image_folder` only. Provide `--imu` or `--images`, not both. Outputs are
`diagnostics.yaml` and `artifacts.yaml` only (no target detection or calibration).

See [`docs/adr/0003_dataset_adapter_layer.md`](docs/adr/0003_dataset_adapter_layer.md)
for the layering decisions.

Target detection (checkerboard, AprilGrid, ArUco, ChArUco) uses a separate
backend registry in `backends/target_detection` — see
[`docs/target_detection_layer.md`](docs/target_detection_layer.md). The OpenCV
checkerboard backend (`opencv_checkerboard`) is available via the debug CLI:

```bash
mscal-cli detect-targets-debug --images frames/ \
  --target checkerboard --checkerboard-rows 7 --checkerboard-cols 10 \
  --square-size 0.04 --sensor-id cam0 \
  [--checkerboard-profile default|robust] --out out/
```

The AprilRobotics AprilGrid backend (`apriltag_aprilgrid`, `tag36h11`) is
available when built with `MSCAL_WITH_APRILGRID=ON` (default for `headless-ci`):

```bash
mscal-cli detect-targets-debug --images frames/ --image-format image_folder \
  --target aprilgrid --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 --detector apriltag_aprilgrid \
  --sensor-id cam0 --out out/
```

A Kalibr-style target YAML can replace the manual geometry flags via
`--target-config` (M5ax AprilGrid; M5ay Checkerboard):

```bash
# AprilGrid — e.g. EuRoC april_6x6.yaml:
mscal-cli detect-targets-debug \
  --images cam_april/mav0/cam0 --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config cam_april/april_6x6.yaml --out out/

# Checkerboard — using the committed 7x10 fixture:
mscal-cli detect-targets-debug \
  --images frames/ --sensor-id cam0 \
  --target-config tests/fixtures/target_configs/checkerboard_7x10.yaml \
  --out out/
```

`--target-config` infers the target type from `target_type:` in the YAML and
supplies all geometry; it is mutually exclusive with manual geometry flags. If
`--target` is given, it must match the config's `target_type`. Supported
`target_type` values and accepted field aliases:

| Type | Field aliases |
|------|---------------|
| `aprilgrid` | `tagRows/tagCols/tagSize/tagSpacing`; optional `tagFamily` (default `tag36h11`) |
| `checkerboard` | `targetRows/targetCols` (or `target_rows/target_cols`); `squareSizeMeters`/`squareSize`/`square_size` or `rowSpacingMeters`+`colSpacingMeters` (must be equal) |

**Limitation:** non-square checkerboard patterns are rejected (`CheckerboardConfig`
stores a single `square_size_m`; unequal row/column spacing → `TargetConfigInvalid`).

`inspect-dataset --target-config <yaml>` (M5bb) parses and prints the target
geometry summary to stdout (exit 0 on success, exit 2 on I/O or parse error,
exit 1 on invalid/unsupported type). It does not run detection; use
`detect-targets-debug --target-config` for that.

When `MSCAL_WITH_APRILGRID=OFF`, `--target aprilgrid` fails loudly (exit 4,
*rebuild with MSCAL_WITH_APRILGRID=ON*). Inner-corner rows/cols match OpenCV
`patternSize = (cols, rows)`. Outputs are `target_detection_summary.yaml`,
`target_observations.yaml` (`target_type: aprilgrid` for the AprilGrid path),
and `artifacts.yaml` (no calibration or intrinsics).

Camera intrinsics calibration uses a solver registry in
`calibration/camera_intrinsics` — see
[`docs/camera_intrinsics_layer.md`](docs/camera_intrinsics_layer.md). The OpenCV
`opencv_pinhole` backend (`backends/opencv_intrinsics`) implements
`cv::calibrateCamera` on in-memory observations. `target_observations.yaml`
(M3i export) can be read via `calibration/camera_intrinsics` (image size passed
explicitly). Solver results can be written to `result.yaml`
(`mscal.camera_intrinsics.v1`).

```bash
mscal-cli camera-calibrate --observations target_observations.yaml \
  --image-width 640 --image-height 480 --sensor-id cam0 --out out/

# EuRoC/Kalibr sensor.yaml alternative (M6e1) — reads resolution: [w, h]:
mscal-cli camera-calibrate --observations target_observations.yaml \
  --camera-config mav0/cam0/sensor.yaml --sensor-id cam0 --out out/
```

`camera-calibrate` reads **`target_observations.yaml` only** — it does not load
image folders or run target detection. Image dimensions can be supplied via
`--image-width`/`--image-height` (explicit) or `--camera-config` (reads
`resolution: [width, height]` from a EuRoC/Kalibr `sensor.yaml`); one source is
required. If both are provided they must match. Phase 1 reads only `resolution`
from the config; intrinsics, distortion, and extrinsics are not used as solver
priors. Writes `result.yaml`, `quality.yaml` (`--profile default|relaxed`),
`reprojection_report.yaml` (diagnostic; pinhole/radtan, solvePnP per view),
`reprojection_residuals.yaml` (per-corner residuals; projected − observed),
`calibration_report.md` (human-readable summary for review/signoff; derived from
the YAML artifacts, which remain authoritative), and `artifacts.yaml`. Creates
`--out` if needed; overwrites the six production filenames; unrelated files in
`--out` are left untouched and not indexed.

Quality status: `passed` | `passed_with_warnings` | `failed`. Exit **0** when
quality passes or warns; **1** argument/user errors; **2** observations
read/parse or `--camera-config` read/parse error; **3** validation, solver,
quality failed, or reprojection / residual report failure (partial outputs may
remain).

**Manual real-data smoke test** (checkerboard images on disk, two-step pipeline):
[`docs/manual_validation/camera_checkerboard_smoke.md`](docs/manual_validation/camera_checkerboard_smoke.md)
and manifest template
[`examples/camera_checkerboard_dataset.yaml`](examples/camera_checkerboard_dataset.yaml).
Optional helper: `python3 tools/run_camera_checkerboard_smoke.py --manifest <yaml>`.

**Planned next:** detection-quality / coverage filtering, GUI AprilGrid review,
fisheye, ArUco / ChArUco.

## Public-header boundary

`mscal_core` is permissive-license friendly and must not pull in
OpenCV, Ceres, AprilTag, ImGui, GLFW, ROS, PCL, Kalibr, ASLAM, or
Sophus headers in its public API. The script
[`scripts/check_core_includes.py`](scripts/check_core_includes.py) is
wired as a `ctest` test and fails the build on any violation.

## License

See [`LICENSE`](LICENSE). License is **provisional** during Phase 1; the
project commits to a permissive Apache-2.0 / MIT family choice and will
finalize before any external release.

## Documentation

Start with [`docs/01_product_charter.md`](docs/01_product_charter.md), then
follow the numbered docs through [`docs/13_initial_repo_layout.md`](docs/13_initial_repo_layout.md).
Architecture decisions are recorded under [`docs/adr/`](docs/adr/).
