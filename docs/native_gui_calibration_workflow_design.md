# Native GUI calibration workflow design

## 1. Purpose

The native GUI (`mscal-gui`) has reached a solid Phase 1 artifact review baseline
(M6d1–M6g4). The next phase expands it from an artifact review workbench into a
**calibration workflow workbench** — guiding the user from raw data selection through
calibration execution to result export.

The current Phase 1 artifact review capability (load `artifacts.yaml`, inspect result,
quality summary, gate results, residuals, calibration report) remains useful and is
preserved as the **Artifact Review** mode. New workflow modes are added alongside it.

The guiding principle from `docs/09_gui_direction.md`:

> GUI 不是 solver。GUI 是 dataset inspector, calibration runner, report viewer,
> visualization workbench, interactive quality diagnosis tool.

This document records the agreed direction and proposed implementation waves.

Operator demo guide for the completed Phase 1 GUI workflow (M6j2):
[`demo/phase1_camera_imu_gui_operator_guide.md`](demo/phase1_camera_imu_gui_operator_guide.md),
[`demo/phase1_camera_imu_gui_demo_checklist.md`](demo/phase1_camera_imu_gui_demo_checklist.md).

---

## 2. Top-level GUI modes

Five top-level modes are proposed:

| # | Mode | Status |
|---|------|--------|
| 1 | **Home / Session** | **implemented** (M6h1 — navigation sidebar + landing panel) |
| 2 | **Camera Calibration** | **data source + preview implemented** (M6h2) — detection/calibration M6h3–M6h5 |
| 3 | **IMU Calibration** | **M6i2–M6i4 done** — raw preview, Allan review, imu-calibrate execution hook |
| 4 | **Artifact Review** | **exists** (current GUI, M5f–M6g4; accessible via mode nav) |
| 5 | **Reports / Export** | **Done** (M6j1) — unified Camera + IMU summary panel, manifest + Markdown export |

Mode 4 (Artifact Review) corresponds to the current GUI. It is the entry point when
loading an existing artifact bundle or reviewing results from a previous CLI run.

Modes 1–3 and 5 are new; they guide the user through data selection, backend execution,
and result export.

---

## 3. Calibration session model

A `CalibrationSession` structure represents a single calibration job from data
source through artifact output. The type skeleton was introduced in M6h1; file
persistence is not yet implemented.

Proposed fields:

```text
CalibrationSession
  session_id           string
  session_root         path
  calibration_type     camera_intrinsics | imu_allan | camera_imu | stereo
  sensor_id            string
  data_source          DataSourceConfig
  target_config        path | inline YAML
  camera_config        path (sensor.yaml)
  imu_config           path
  output_dir           path
  current_stage        enum (DataSource | Setup | Preview | Detection | ... | Done)
  artifact_bundle_path path (output, filled after calibration run)
  warnings             []string
  errors               []string
```

The session model owns the full lifecycle. GUI panels read from the session model via
view models; they do not own calibration state themselves.

Sessions may be saved and resumed (extending the existing `mscal.gui_session.v1` format
or replacing it with a richer schema).

---

## 4. Camera calibration workflow

### Stages

**Stage 1 — Data Source**

User selects:
- `image_folder` — plain directory of images (JPEG/PNG)
- `euroc_camera` — EuRoC MAV dataset format (timestamped frames in `data/` subdirectory)
- planned, not implemented: live camera capture — architecture defined in
  [`architecture/live_source_architecture.md`](architecture/live_source_architecture.md)
  (M8a); records into the managed session workspace and feeds this same
  workflow through the existing `image_folder` adapter

Outputs: `DataSourceConfig` with resolved image list and format.

**Stage 2 — Sensor / Target Setup**

User provides:
- sensor ID (string label for the camera)
- target-config YAML (`april_6x6.yaml`, `checkerboard_7x6.yaml`, etc.)
- camera-config `sensor.yaml` (for image resolution; EuRoC or custom)
- target preview: show expected target pattern and grid size

Maps to existing CLI inputs for `detect-targets-debug` and `camera-calibrate`.

**Stage 3 — Image Preview**

- frame browser (thumbnail strip or single-frame viewer)
- timestamp display (from EuRoC or file metadata)
- image metadata (resolution, count, format)
- dataset diagnostics: gap detection, duplicate timestamps, frame rate estimate

Backend: `inspect-dataset --images` already produces a diagnostics YAML.

**Stage 4 — Target Detection**

- run `detect-targets-debug` backend
- show detected checkerboard corners / AprilGrid tags overlaid on each image
- show failed frames (detection count = 0)
- show detection rate (e.g., 378 / 1450 frames)
- show per-tag / per-corner counts

Backend: `detect-targets-debug` → `target_observations.yaml`.
Output feeds Stage 6 (View Selection) directly.

**Stage 5 — Coverage Guidance**

Before committing to view selection:
- image-space coverage heatmap: which image regions have detected corners
- board pose diversity: estimated tilt/rotation variety
- distance/scale diversity: close vs. far frames
- edge/corner-of-image coverage: boards touching all four sides
- warnings for insufficient views or poor coverage
- suggestion: "need more views tilted >30° to improve tangential distortion fit"

This stage is advisory. The user proceeds to selection after reviewing hints.

**Stage 6 — View Selection**

- run `select-target-observations` with chosen strategy and `--max-views N`
- show selected view count vs. total
- show rejected view list
- allow user to override strategy or max-views and re-run

Backend: `select-target-observations` → filtered `target_observations.yaml`.

**Stage 7 — Calibration Run**

- run `camera-calibrate` with solver config
- progress indicator / log stream
- show output artifact bundle path
- handle exit 0 (passed), exit 0 with warnings (passed_with_warnings), exit 3 (failed)

Backend: `camera-calibrate` → six-file artifact bundle.

**Stage 8 — Result Review**

Same as current Artifact Review mode, auto-loaded from the calibration output:
- intrinsics (fx, fy, cx, cy)
- distortion coefficients
- residuals (reprojection_residuals.yaml)
- quality_summary and gate_results
- calibration_report.md preview
- artifact bundle export / copy

---

## 5. IMU calibration workflow

### Stages

**Stage 1 — Data Source**

User selects:
- CSV file (default IMU parser format)
- future: vendor-specific formats (EuRoC ASL, VectorNav, etc.)
- planned, not implemented: live IMU capture — architecture defined in
  [`architecture/live_source_architecture.md`](architecture/live_source_architecture.md)
  (M8a); records a canonical CSV into the managed session workspace and feeds
  this same workflow through the existing CSV adapter
- sensor ID

Backend: `inspect-dataset --imu` parses and validates the IMU CSV.

**Stage 2 — IMU Raw Data Preview**

Display six-axis time series:
- gyro x / y / z (rad/s or deg/s depending on unit assumption)
- accel x / y / z (m/s² or g)
- sample rate estimate
- total duration
- gap / duplicate-timestamp detection
- unit assumption confirmation (user must confirm before calibration)

Backend: `inspect-dataset --imu` outputs `diagnostics.yaml` with sample count, rate,
duration, and monotonicity checks.

**Stage 3 — Allan Analysis**

- run `imu-calibrate` (wraps `imu-allan-debug` internally)
- Allan deviation curves for gyro x/y/z and accel x/y/z on log-log axes
- fitting region markers (white-noise region, random-walk region, bias instability)
- cluster time / tau axis

Backend: `imu-calibrate` → CSV Allan curves + noise summary YAML.
`imu-allan-debug` is the debug-mode equivalent (useful for standalone analysis).

**Stage 4 — Noise Parameter Review**

Tabular display:
- gyro noise density (rad/s/√Hz or deg/s/√Hz)
- accel noise density (m/s²/√Hz or g/√Hz)
- gyro angular random walk (rad/√s or deg/√s)
- accel velocity random walk (m/s/√s)
- gyro bias instability
- accel bias instability
- units column (confirm expected unit vs. actual)

**Stage 5 — IMU Quality / Export**

- quality gate results (pass / warning / fail per parameter)
- report preview
- artifact bundle export

---

## 6. Artifact bundle role

**Artifact bundles are the output and review format, not the primary workflow entry point.**

They serve as:

- **persisted calibration outputs**: written by `camera-calibrate` and `imu-calibrate`
- **review packages**: loaded into GUI Artifact Review mode or `mscal_viewer`
- **regression-test fixtures**: `examples/artifacts/` committed examples
- **demo inputs**: EuRoC bundles generated for demonstration
- **exchange format**: sharable with colleagues for report review

The camera six-file artifact bundle (`result.yaml`, `quality.yaml`,
`reprojection_report.yaml`, `reprojection_residuals.yaml`, `calibration_report.md`,
`artifacts.yaml`) already exists and is stable.

An IMU artifact bundle schema should be defined before building the IMU GUI review
(M6i1). Do not assume the IMU review GUI can be built directly from `imu-calibrate`
outputs without first auditing and stabilizing what those outputs contain.

---

## 7. Existing backend capabilities

### Camera pipeline (all implemented, Phase 1)

- `inspect-dataset --images` → dataset diagnostics YAML
- `detect-targets-debug` → `target_observations.yaml` (checkerboard + AprilGrid)
- `select-target-observations` → filtered observations
- `camera-calibrate` → six-file artifact bundle
- Target-config YAML parser (checkerboard / AprilGrid)
- camera-config `sensor.yaml` image resolution parser (EuRoC and custom)
- Native GUI: artifact bundle review (M6d1–M6g4)

### IMU pipeline (implemented, Phase 1)

- `inspect-dataset --imu` → IMU diagnostics YAML (sample count, rate, gap check)
- `imu-allan-debug` → Allan curves CSV and noise summary (debug/analysis mode)
- `imu-calibrate` → full Allan variance calibration with quality gates
- Allan variance algorithm (`backend::allan_variance`) — MATLAB-parity verified
- IMU parser registry (CSV; extensible to vendor formats)
- `mscal_viewer` (JS): Allan curve display, noise parameter table

### What does NOT yet exist

- GUI panels for data source selection, image preview, target detection control
- GUI panels for IMU raw time series or Allan curve plots
- GUI for coverage guidance or pose diversity
- GUI for live progress / log streaming from CLI subprocesses
- Portable IMU artifact bundle schema (needs M6i1 audit)

---

## 8. Missing GUI view models

Proposed models for future implementation. **Not implemented in M6h0.**

```text
CalibrationSession          — owns full session lifecycle
DataSourceConfig            — image folder / EuRoC / IMU CSV path + format
CameraWorkflowState         — current stage, paths, config, error state
CameraDatasetPreview        — frame list, timestamps, metadata, diagnostics
TargetDetectionPreview      — detection count, per-frame status, observations path
CoverageSummary             — heatmap data, diversity hint strings, warning flags
CalibrationRunState         — subprocess handle, stdout/stderr log, exit code
ImuWorkflowState            — current stage, paths, unit assumptions
ImuRawDataPreview           — six-axis arrays, sample rate, duration, gaps
AllanCurveViewModel         — tau[], adev[], fit curves, fitting region markers
NoiseParameterSummary       — per-axis noise params, units, pass/warn/fail
ArtifactReviewState         — currently loaded bundle, camera or IMU
```

---

## 9. Plotting and visualization requirements

### Camera

- image display (OpenGL texture, already partially implemented)
- detected-point overlay (crosses / circles on detected corners/tags)
- residual vector overlay (already implemented, M6d1)
- coverage heatmap (2D grid of detected regions — new)
- board pose diversity summary (tilt angle histogram — new)

### IMU

- six-axis raw time series (line plot: time vs. gyro_x, gyro_y, gyro_z, accel_x/y/z)
- Allan deviation log-log curves (log-log line plot per axis)
- fitting-region markers (vertical span overlay on Allan plot)
- noise parameter table with units

**Plotting library**: ImPlot is already included in the `desktop-dev` vcpkg manifest
(`implot:x64-linux@1.0`). ImPlot supports line plots, log-log axes, and scatter plots
via its ImGui-native API. No additional plotting library is needed. OpenGL textures
handle image display.

---

## 10. Proposed implementation waves

| Wave | Title | Scope |
|------|-------|-------|
| **M6h1** | Native GUI session shell | **Done** — top-level mode navigation, `CalibrationSession`/`CalibrationWorkflowMode` types, placeholder panels, `workbench_set_mode()` |
| **M6h2** | Camera data source selector + image preview | **Done** — image_folder/euroc_camera scan, dataset diagnostics, frame slider, inline image preview |
| **M6h3** | Camera target observation preview | **Done** — load target_observations.yaml, basename association, checkerboard/AprilGrid corner overlay, per-frame detection status, summary counts |
| **M6h4** | Camera coverage guidance prototype | **Done** — 3×3 image-space coverage grid, detected-frame ratio, per-cell coverage counts, guidance messages, coverage grid overlay |
| **M6h4a** | GUI detector execution hook | **Done** — synchronous detect-targets-debug execution from GUI, command preview, stdout/stderr capture, auto-load generated observations |
| **M6h4b** | GUI camera config picker | **Done** — Sensor/Target Config section, sensor.yaml inference, target-config candidate search, shared state for detector + future calibration run |
| **M6h5** | Camera calibration run integration | **Done** — synchronous select-target-observations + camera-calibrate from GUI; command previews, stdout/stderr capture, auto-load artifacts into Artifact Review |
| **M6h6** | End-to-end camera workflow demo pass | **Done** — output directory auto-creation, live step guidance, E2E demo-pass test |
| **M6i1** | IMU artifact contract audit | **Done** — audit `imu-calibrate` outputs, define IMU artifact bundle contract, docs/tests only |
| **M6i2** | IMU raw six-axis preview | **Done** — load IMU CSV, plot gyro/accel x/y/z time series with ImPlot, dataset diagnostics panel |
| **M6i3** | IMU Allan curve review panel | **Done** — load `allan_curve.csv`, log-log ImPlot gyro/accel, noise summary table (CSV+YAML) |
| **M6i4** | IMU calibration execution hook | **Done** — run `imu-calibrate` from GUI, capture stdout/stderr, auto-load artifact bundle |
| **M6i5** | IMU artifact bundle writer | **Done** — `calibration_report.md`, `allan_noise_summary.yaml`, `calibration_type: imu_allan` in artifacts.yaml |
| **M6j1** | Unified calibration dashboard | **Done** — Reports / Export panel, Camera + IMU artifact summary side by side, unified manifest + Markdown export |

Waves M6h1–M6h5 form the camera workflow track.
Waves M6i1–M6i3 form the IMU workflow track; M6i1 is a prerequisite.
M6j1 ties both tracks together.

---

## 11. Risks and constraints

- **Scope creep**: GUI scope can grow too large. Each wave must be bounded and shippable.
- **Live streams deferred**: real-time camera/IMU streaming requires threading and is not
  in Phase 1 or early Phase 2 scope. All implemented data sources are file-based. The
  live-source architecture (record-then-calibrate, bounded waves M8b–M8h) is defined in
  [`architecture/live_source_architecture.md`](architecture/live_source_architecture.md);
  no live backend is implemented yet.
- **Long-running subprocesses**: `detect-targets-debug` on 2000 frames and
  `camera-calibrate` on 100 views take 1–10 minutes. GUI must not block the render thread.
  Async subprocess execution with progress callbacks must be designed before M6h5.
- **Plotting library**: ImPlot is already available in `desktop-dev`. Do not introduce
  additional plotting dependencies.
- **Artifact schema stability**: camera artifact schemas are frozen (six-file set). IMU
  schema must be audited (M6i1) before building the IMU GUI review.
- **CLI parity**: GUI-launched calibrations must produce identical artifacts to CLI runs.
  The GUI should call the same backend functions (or run the same CLI binary) rather than
  reimplementing solver logic.
- **No real datasets committed**: EuRoC images, IMU CSVs, and large generated outputs
  must never be committed to the repository.

---

## 12. Immediate recommendation

**M6h1 is done.** The session shell is implemented — top-level navigation sidebar,
`CalibrationSession`/`CalibrationWorkflowMode` types, placeholder panels for Camera
Calibration, IMU Calibration, and Reports/Export, and `--open-artifacts` now sets the
ArtifactReview mode automatically.

**M6h2 is done.** Camera Calibration mode now has a real data source selector
(`image_folder` / `euroc_camera`), dataset diagnostics panel, frame slider, and
inline image preview (OpenGL texture). Binary smoke with committed fixtures passes.

**M6h3 is done.** Camera Calibration mode now supports loading a
`target_observations.yaml` file alongside the dataset. Observations are associated
by filename basename. Detected corners / AprilGrid tags are drawn over the selected
image preview. Per-frame detection status and summary counts are shown.

**M6h4 is done.** Coverage Guidance panel shows a 3×3 image-space grid of detected
corner coverage, detected-frame ratio, and per-region guidance messages. A "Show
coverage grid" overlay draws the dividing lines on the image preview. This is a
GUI guidance tool, not a calibration quality gate.

**M6h4a is done.** The Camera Calibration mode now has a Target Detection panel
that constructs and runs `detect-targets-debug` from the loaded data source. On
success, the generated `target_observations.yaml` is auto-loaded into the
Target Observations panel and Coverage Guidance updates automatically.

**M6h4b is done.** A Sensor / Target Config section infers `sensor.yaml` from
loaded EuRoC camera sources and discovers nearby target-config YAML candidates.
The detector execution panel reads `target_config_path` from the shared
`CameraWorkflowConfigState`, eliminating the duplicate input field.

**M6h5 is done.** The Camera Calibration mode now has a Calibration Run section
that runs `select-target-observations` then `camera-calibrate` from the GUI.
Command lines, exit codes, and stdout/stderr are shown. On success or quality-gate
failure (exit 3) with `artifacts.yaml` present, the result can be auto-loaded
into Existing Artifact Review mode. The workflow is now usable end-to-end:
data source → sensor/target config → detect → coverage → calibration run → artifact review.

**M6h6 is done.** Output directories are now auto-created before running
detector, selection, and calibration commands. A live step-by-step guidance
section shows the current completion state for each workflow step. The full
end-to-end Camera Calibration workflow (dataset load → detection → coverage →
selection + calibration → artifact review) is now usable without pre-creating
any directories.

**M6i1 is done.** The IMU artifact contract is defined. The current
`imu-calibrate` output (`result.yaml`, `quality.yaml`, `diagnostics.yaml`,
`allan_curve.csv`) is sufficient for M6i2 and M6i3. The primary gap is a
missing `calibration_report.md` — addressed in M6i5.

**M6i2 is done.** The IMU Calibration mode now loads IMU CSV data and shows
gyro x/y/z and accel x/y/z time series in ImPlot, plus a dataset diagnostics
summary (row count, duration, sample rate, gap count, etc.).

**M6i3 is done.** The IMU Calibration mode now shows Allan deviation curves
(log-log ImPlot, gyro x/y/z + accel x/y/z) and a noise summary table
(noise density / random walk / bias instability, CSV and YAML format support).

**Next: M6i4 — IMU calibration execution hook** — run `imu-calibrate` from
the GUI, capture stdout/stderr, auto-load the generated artifact bundle.
