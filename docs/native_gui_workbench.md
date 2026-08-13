# Native GUI workbench (mscal-gui)

Phase 1 camera review MVP signoff:
[`manual_validation/camera_phase1_gui_signoff.md`](manual_validation/camera_phase1_gui_signoff.md).
Post-M6 target observation / artifact review (M6d1):
[`manual_validation/runs/m6d1_native_gui_target_observation_review.md`](manual_validation/runs/m6d1_native_gui_target_observation_review.md).
M6d2 AprilGrid overlay polish:
[`manual_validation/runs/m6d2_native_gui_aprilgrid_overlay_polish.md`](manual_validation/runs/m6d2_native_gui_aprilgrid_overlay_polish.md).
M6d3 Quality Summary widgets:
[`manual_validation/runs/m6d3_native_gui_quality_summary_widgets.md`](manual_validation/runs/m6d3_native_gui_quality_summary_widgets.md).
Phase 1 pipeline consolidation (M6f1):
[`manual_validation/camera_calibration_phase1_consolidation.md`](manual_validation/camera_calibration_phase1_consolidation.md).
Phase 1 release note (M6f2):
[`manual_validation/camera_calibration_phase1_release_note.md`](manual_validation/camera_calibration_phase1_release_note.md).
Phase 1 Camera + IMU GUI demo guide (M6j2):
[`demo/phase1_camera_imu_gui_operator_guide.md`](demo/phase1_camera_imu_gui_operator_guide.md),
[`demo/phase1_camera_imu_gui_demo_checklist.md`](demo/phase1_camera_imu_gui_demo_checklist.md).
M6g1 EuRoC demo baseline:
[`manual_validation/runs/m6g1_native_gui_euroc_demo_baseline.md`](manual_validation/runs/m6g1_native_gui_euroc_demo_baseline.md).
M6g2 demo polish and headless smoke:
[`manual_validation/runs/m6g2_native_gui_demo_polish.md`](manual_validation/runs/m6g2_native_gui_demo_polish.md).
M6g4 fix report preview BeginChild/EndChild crash:
[`manual_validation/runs/m6g4_fix_gui_report_preview_child_crash.md`](manual_validation/runs/m6g4_fix_gui_report_preview_child_crash.md).
M6h0 calibration workflow architecture:
[`native_gui_calibration_workflow_design.md`](native_gui_calibration_workflow_design.md).
M6h1 session shell (top-level navigation, mode dispatch, placeholder panels):
[`manual_validation/runs/m6h1_native_gui_session_shell.md`](manual_validation/runs/m6h1_native_gui_session_shell.md).
M6h2 camera data source selector and image preview:
[`manual_validation/runs/m6h2_camera_data_source_image_preview.md`](manual_validation/runs/m6h2_camera_data_source_image_preview.md).
M6h3 camera target observation preview and overlay:
[`manual_validation/runs/m6h3_camera_target_observation_preview.md`](manual_validation/runs/m6h3_camera_target_observation_preview.md).
M6h4 camera coverage guidance prototype:
[`manual_validation/runs/m6h4_camera_coverage_guidance.md`](manual_validation/runs/m6h4_camera_coverage_guidance.md).
M6h4a GUI detector execution hook (run detect-targets-debug from GUI):
[`manual_validation/runs/m6h4a_gui_detector_execution_hook.md`](manual_validation/runs/m6h4a_gui_detector_execution_hook.md).
M6h4b GUI camera config picker (target-config / sensor.yaml inference and shared state):
[`manual_validation/runs/m6h4b_gui_camera_config_picker.md`](manual_validation/runs/m6h4b_gui_camera_config_picker.md).
M6h5 GUI camera calibration run integration (select-target-observations + camera-calibrate + auto-load artifacts):
[`manual_validation/runs/m6h5_gui_camera_calibration_run.md`](manual_validation/runs/m6h5_gui_camera_calibration_run.md).
M6h6 end-to-end camera workflow demo pass (output dir auto-create, step guidance):
[`manual_validation/runs/m6h6_camera_workflow_demo_pass.md`](manual_validation/runs/m6h6_camera_workflow_demo_pass.md).
M6i1 IMU artifact contract audit (imu-calibrate output audit, IMU GUI bundle contract):
[`manual_validation/runs/m6i1_imu_artifact_contract_audit.md`](manual_validation/runs/m6i1_imu_artifact_contract_audit.md).
IMU artifact contract design:
[`imu_artifact_contract.md`](imu_artifact_contract.md).
M6i2 IMU raw six-axis preview (CSV load, gyro/accel ImPlot, dataset diagnostics):
[`manual_validation/runs/m6i2_imu_raw_six_axis_preview.md`](manual_validation/runs/m6i2_imu_raw_six_axis_preview.md).
M6i3 IMU Allan curve GUI (load Allan artifacts, log-log ImPlot, noise summary table):
[`manual_validation/runs/m6i3_imu_allan_curve_gui.md`](manual_validation/runs/m6i3_imu_allan_curve_gui.md).
M6i4 IMU calibration execution hook (run imu-calibrate from GUI, capture stdout/stderr, auto-load Allan artifacts):
[`manual_validation/runs/m6i4_imu_calibration_execution_hook.md`](manual_validation/runs/m6i4_imu_calibration_execution_hook.md).
M6i5 IMU artifact bundle normalization (calibration_type, allan_noise_summary.yaml, calibration_report.md):
[`manual_validation/runs/m6i5_imu_artifact_bundle_normalization.md`](manual_validation/runs/m6i5_imu_artifact_bundle_normalization.md).
M6j1 unified Camera + IMU workflow demo pass (Reports / Export panel, manifest + Markdown export):
[`manual_validation/runs/m6j1_unified_camera_imu_demo_pass.md`](manual_validation/runs/m6j1_unified_camera_imu_demo_pass.md).
M6j3 fixed-layout GUI shell (tab navigation, no docking/floating workflow windows, IniFilename=nullptr):
[`manual_validation/runs/m6j3_fixed_layout_gui_shell.md`](manual_validation/runs/m6j3_fixed_layout_gui_shell.md).
M6j4 fix fixed-layout tab switching flicker (pending_mode, one-shot SetSelected, stable tab selection):
[`manual_validation/runs/m6j4_fix_tab_switch_flicker.md`](manual_validation/runs/m6j4_fix_tab_switch_flicker.md).
M6j5 mockup-driven GUI layout redesign (left sidebar navigation, card-style pages, workflow steppers):
[`manual_validation/runs/m6j5_mockup_gui_layout_redesign.md`](manual_validation/runs/m6j5_mockup_gui_layout_redesign.md).
Session format:
[`native_gui_session_file_design.md`](native_gui_session_file_design.md).

## Role in the project

The **native C++ workbench** (`apps/mscal_gui`, libraries under `gui/`) is the
**long-term** mscal application: dataset inspection, calibration workflows,
artifact review, plots, and image overlays.

The **static web viewer** (`apps/mscal_viewer/`) is a **lightweight companion**
for quick read-only inspection of committed or local artifact bundles. It offers
richer tables and Allan curve views today; the native GUI is catching up as the
official workbench.

| Application | Technology | Purpose |
|-------------|------------|---------|
| `mscal-gui` | C++20, ImGui, GLFW, OpenGL3 | Long-term workbench |
| `mscal_viewer` | HTML/CSS/JS + optional Python serve script | Fast artifact report viewer |

They **coexist**. The native GUI does not replace the JS viewer in this phase.

## Architecture

```text
apps/mscal_gui/          executable (mscal-gui)
gui/
  workbench/           shell, artifact loader, camera/IMU panels (M5f–M5i)
  imgui_app/           GLFW / ImGui lifecycle (future)
  panels/              IMU, camera, report panels (future)
  view_models/         read models from artifacts (future)
  widgets/             reusable controls
  renderers/           textures, plots, overlays

mscal_core/            no GUI dependencies
calibration/           solvers; no GUI
apps/mscal_cli/        batch calibration
```

GUI-side models and loaders live under `gui/workbench/`. They use **yaml-cpp**
privately and do not add GUI headers to `mscal_core`.

## M5g: Read-only artifact loading

Load an existing CLI output **directory** (text path + **Load** button, or
**File → Open Artifact Directory...**).

### Loading UX (M5l)

M5l does **not** add a native folder-picker dependency (none is configured in the
vcpkg `gui` feature). Use instead:

- **Load camera sample** / **Load IMU sample** — one-click committed examples
- **Recent artifact directories** — up to 5 paths from the current session (memory only)
- **Use selected recent** / **Load selected recent**
- **Browse...** — disabled with tooltip explaining the fallback
- Typed path + **Load** (unchanged)

Failed loads show **all errors and warnings**, resolved path, missing required
files, and hints for expected camera/IMU bundle contents. Read-only; does not run
calibration.

### Supported bundles

| Type | Detection | Required files |
|------|-----------|----------------|
| **camera-calibrate** | `reprojection_report.yaml` present | `artifacts.yaml`, `result.yaml`, `quality.yaml`, `reprojection_report.yaml` |
| **imu-calibrate** | `allan_curve.csv` + `allan_noise_summary.csv` | above + `diagnostics.yaml`, CSVs |

Fallback: `artifacts.yaml` `named` keys (`reprojection_report` / `allan_curve`).

### Summary displayed (read-only)

**Camera (M5h):** dedicated **camera artifact result panel** when a
`camera-calibrate` bundle is loaded:

1. **Camera calibration result** — status (color-coded), sensor_id, solver, model,
   image size, view/observation counts, RMS
2. **Intrinsics** — fx, fy, cx, cy, distortion coefficients
3. **Quality summary** — status, profile, warnings, rejection reasons, checks table
4. **Reprojection metrics** — RMSE, mean, median, max, worst-view stats, outlier view counts
5. **Quality diagnostics (M7a)** — aggregates from optional `quality_summary.yaml`
   (calibrated view count, total observations, overall/median/p95/max per-view RMS),
   `median_mad_z3` outlier-candidate count/threshold (informational only; no views
   are removed), and a worst-views-by-per-view-RMS table. Older bundles without
   `quality_summary.yaml` show a clear "Quality diagnostics unavailable" state.
6. **Top reprojection views** — top 5 by `max_error_px` (frame path, errors, pose_ok)
7. **Calibration report (M5ad)** — plain-text preview of `calibration_report.md`
   (headings list + scrollable body; not a formatted markdown renderer)
8. **Reprojection view table (M5k)** — full sortable/filterable table of all `views[]`
   (frame path contains, `max_error_px` / `rmse_px` thresholds, `pose_ok=false` filter;
   default sort worst `max_error_px` first; visual row highlighting is diagnostic-only)

Parsed from `result.yaml`, `quality.yaml`, and `reprojection_report.yaml`
(including `views[]`; no per-point residuals). Optional M7a artifacts
`quality_summary.yaml` and `view_quality.csv` are indexed as `quality_summary` /
`view_quality` in `artifacts.yaml` when present.

Missing optional fields show **n/a**. Missing required files produce clear errors.
**Does not** run `camera-calibrate` or `imu-calibrate`.

**IMU (M5i):** dedicated **IMU Allan/noise artifact panel** when an
`imu-calibrate` bundle is loaded:

1. **IMU calibration result** — status (color-coded), sensor_id, schema, run_id,
   sample/duration/rate, Allan metadata
2. **Noise coefficients** — gyro/accel axes (N/K/B, converted values, fit OK flags)
3. **IMU quality summary** — status, profile, warnings, rejections, metrics, checks
4. **Dataset diagnostics** — sample stats, timestamp monotonicity, duplicate/non-monotonic counts
5. **Allan noise summary** — full `allan_noise_summary.csv` table
6. **Allan curve preview** — row/column stats, finite/NaN ADEV counts, tau min/max, first 10 rows
7. **Allan deviation plot (M5j)** — log-log ImPlot of one ADEV column vs `tau_s` from
   `allan_curve.csv` (dropdown to select column; NaN/non-positive rows skipped)

Parsed from `result.yaml`, `quality.yaml`, `diagnostics.yaml`, and both Allan CSVs.
Plot helpers live in `gui/workbench/allan_plot.cpp`; ImPlot context is created in
`apps/mscal_gui/main.cpp`.

The native GUI is catching up incrementally. The JS viewer (`apps/mscal_viewer/`) still
offers richer multi-axis overlays, sorting/filtering, and interactive charts.

### Example paths

```text
examples/artifacts/camera_checkerboard_synthetic   # full six-file bundle (M6d4)
examples/artifacts/camera_aprilgrid_synthetic      # full six-file bundle (M6d4)
examples/artifacts/camera_calibrate_minimal        # legacy synthetic bundle (no quality_summary)
examples/artifacts/imu_calibrate_minimal
/tmp/mscal_camera_smoke/<run>/calibration
```

Paths are resolved from the current working directory when relative.

The `camera_checkerboard_synthetic` and `camera_aprilgrid_synthetic` bundles are generated
from committed synthetic fixtures (`tests/fixtures/target_observations/`) and contain the
full Phase 1 six-file solver-run set: `result.yaml`, `quality.yaml`,
`reprojection_report.yaml`, `reprojection_residuals.yaml`, `calibration_report.md`,
`artifacts.yaml`. They include `quality_summary` and `gate_results` fields for the quality
summary widgets. The `camera_calibrate_minimal` bundle is a legacy handcrafted sample used
for backward-compatibility testing of the GUI loader (no `quality_summary` field).

## M5f: Workbench shell

- Window title: **mscal Workbench**
- Menu bar: File, View, Help
- Left panel: Sessions / Artifacts (path + file list)
- Main panel: Welcome / Artifact Summary
- Status bar

## M5h: Camera artifact result panel

Read-only inspection layout in `gui/workbench/camera_panel.cpp`. Table sort/filter
helpers in `gui/workbench/camera_view_table.cpp`.

## M5i: IMU Allan artifact panel

Read-only inspection layout in `gui/workbench/imu_panel.cpp`. Shared status colors in
`gui/workbench/ui_util.cpp`: `passed` (green), `passed_with_warnings` (yellow),
`failed` (red), unknown (neutral).

## M5j: Allan deviation plot

ImPlot log-log line plot in the IMU panel (`Allan deviation plot` section). One ADEV
column at a time; finite points only (`tau > 0`, `adev > 0`).

## M5m: Camera image overlay (design)

See [`native_gui_camera_overlay_design.md`](native_gui_camera_overlay_design.md).

## M5n: Target observations loader

The camera panel **Image overlay** section can load **`target_observations.yaml`**
(`mscal.target_observations.v1`) for read-only inspection:

- Summary: schema, sensor, detector, frame/corner counts
- **Observation frames** table + **corner preview** (first 10 corners)
- **Association preview** vs loaded `reprojection_report.yaml` (basename match)

Sample: `examples/artifacts/camera_target_observations_minimal/target_observations.yaml`.

This file is **not** part of the default `camera-calibrate` artifact bundle; provide
the path from `detect-targets-debug` separately. No corner drawing, no detection
execution from the GUI.

## M5o: Camera image preview

The **Image overlay** section can load a selected frame image for preview:

- **Image directory path** + **Set image directory** / **Load sample overlay images**
- **Load selected image** (after choosing a row in the observation frames table)
- Path resolution (see overlay design doc): `image_dir / frame_path`, then basename
  fallback, then existing absolute `frame_path`
- Decode via **OpenCV `cv::imread`** (private to `mscal_gui_workbench`; not in
  `mscal_core`)
- Display as **OpenGL RGBA texture** + `ImGui::Image` (aspect preserved, max height 320px)

Sample images: `examples/artifacts/camera_overlay_minimal/images/` (`frame_a.png`,
`frame_b_worst.png`, `frame_c_elevated.png`) — aligned with the M5n observations
sample basenames.

No zoom/pan or async loading in M5o.

## M5p: Detected corner overlay

After loading an image, the GUI draws **detected 2D corners** from the selected
observation frame (`image_x` / `image_y` in `target_observations.yaml`) on top of
the preview using `ImDrawList` markers (`gui/workbench/camera_overlay_draw.cpp`).

Controls (session-only): **Show detected corners**, **Show corner IDs**, **Marker
radius** (1–10 px). Summary shows drawn / skipped / out-of-bounds corner counts.

This is **detected-corner overlay only** — no reprojection residuals, no projected
model points, no detection or calibration execution from the GUI.

## M5q: Reprojection view ↔ overlay sync

Select a row in **Reprojection views**, then click **Use selected view for overlay** in
the Image overlay section. The GUI associates the view with a `target_observations`
frame (`gui/workbench/camera_overlay_association.cpp`) and selects that observation
row for corner preview / image load.

Matching policy (first unique match wins):

1. Normalized `frame_path` (exact), then basename
2. Among duplicate basenames, exact normalized path disambiguation (else warning)
3. `frame_index` fallback
4. `timestamp_ns` fallback

Image is **not** auto-loaded by default; use **Load selected image** after sync, or
**Use selected view and load image** for one-click sync+load. Status line reports
results via `workbench_set_status`.

## M5r: Overlay workflow polish

- **Use selected view and load image** — association + observation selection +
  image texture load in one action (when image directory is set).
- **Overlay consistency** — diagnostic table for reprojection / observation /
  loaded image path alignment (basename match yes/no/n/a, workflow state).
- Concise mismatch notes (reprojection vs observation, observation vs image, etc.).
- Overlay legend text (cyan corner markers, optional IDs, skipped corners).

Still **detected-corner overlay only** — no residual vectors or projected points.

## M5s–M5v: Residual overlay

`camera-calibrate` emits optional **`reprojection_residuals.yaml`**
(`mscal.camera_reprojection_residuals.v1`). Older camera sample bundles without this
file still load.

**M5v:** load residual artifact (manual path or **M5aa auto-load** from bundle);
global metrics + per-corner table for the selected reprojection view.

**M5aa:** when a camera-calibrate bundle directory is loaded, the workbench discovers
`reprojection_residuals.yaml` via `artifacts.yaml` `named.reprojection_residuals` or,
if unindexed, `directory/reprojection_residuals.yaml`. Residuals load automatically
when present; status shows auto-loaded, not found, load failed, or manually loaded.
Manual **Load residual artifact** still overrides. Four-file bundles without residuals
remain supported. The GUI does not compute residuals — it only reads backend YAML.

**M5w:** **Residual vector overlay** on the image preview (`Show residual overlay` in
Image overlay). Draws observed circles, optional projected crosses, and lines
**observed → projected** (convention: projected − observed). Threshold colors are
visual-only (warning / severe inputs). Works alongside cyan detected-corner overlay.

Sample: `examples/artifacts/camera_residuals_minimal/reprojection_residuals.yaml`
(basenames align with `camera_calibrate_minimal` views `frame_a.png`,
`frame_b_worst.png`, `frame_c_elevated.png`).

Real-data reference: `camera-calibrate` on
[`camera_checkerboard_smoke_002`](../manual_validation/runs/camera_checkerboard_smoke_002_m5x_residuals.md)
produces a ~2.4 MB `reprojection_residuals.yaml` (7488 corners) suitable for manual GUI
load and residual vector overlay (M5x validation; runtime overlay not automated here).

Design background: [`native_gui_residual_overlay_design.md`](native_gui_residual_overlay_design.md).
Loaders: `camera_residual_artifact_loader.cpp`, `camera_residual_association.cpp`,
`artifact_residual_discovery.cpp`.

## M5ab: Overlay session UX

The **Image overlay** section includes an **Overlay session** summary
(`camera_overlay_session_status.cpp`) that lists bundle, observations, image
directory, residual artifact, selected views, loaded image, and **current readiness**
(`not ready` → `ready for residual overlay`). A concise **Next:** line suggests the
next manual step. **Load sample overlay session** sets demo paths
(`camera_calibrate_minimal`, `camera_target_observations_minimal`,
`camera_overlay_minimal/images`, `camera_residuals_minimal`), selects `frame_a`, and
syncs observation frame — it does **not** auto-load the image (use **Use selected view
and load image**). Session state is **in-memory only** (no project file). The GUI does
not run `camera-calibrate` or `detect-targets-debug`.

## M5ad: Calibration report panel

`camera-calibrate` emits optional **`calibration_report.md`** (human-readable summary;
YAML artifacts remain authoritative). Older camera bundles without this file still load.

When a camera-calibrate directory is loaded, the workbench discovers the report via
`artifacts.yaml` `named.calibration_report` or, if unindexed,
`directory/calibration_report.md`. The report auto-loads when present; status shows
auto-loaded, not found in bundle, load failed, or manually loaded. Indexed-but-missing
reports add a **warning** only (bundle load still succeeds). Manual **Load calibration
report** and **Load sample report** remain available.

The **Calibration report** section shows path, byte/line counts, extracted `#` headings,
and a **scrollable text preview** (line breaks preserved; no external markdown library).

Sample: `examples/artifacts/camera_report_minimal/calibration_report.md`.

Loaders: `camera_calibration_report_loader.cpp`, `camera_calibration_report_discovery.cpp`.

## M5ae–M5af: Session file design and load

Workbench state is **in-memory** across restarts, but a session file can **reload** paths
and overlay preferences for the current GUI process.

Design doc: [`native_gui_session_file_design.md`](native_gui_session_file_design.md)

- Proposed schema: **`mscal.gui_session.v1`**
- Extension: **`.mscal-session.yaml`**
- Stores **paths and overlay preferences** only (no embedded artifacts, images, or commands)
- Example: `examples/sessions/camera_review_minimal.mscal-session.yaml`
- Model: `gui/workbench/session_file_model.hpp`
- Loader: `gui/workbench/session_file_loader.cpp` (`load_gui_session_file`)
- Apply: `apply_camera_calibration_review_session` in `camera_panel.cpp`

**M5af load:** Sessions panel **Session file path**, **Load session**, **Load sample
session**, or File → **Open Session...** (path text; no native file dialog). Parses
`camera_calibration_review` only.

**M5ag save:** **Save session path**, optional **Session name**, **Prefer relative paths**,
**Save session**, or File → **Save Session...**. Requires a loaded camera-calibrate bundle.
Writes references only (paths + overlay prefs + selected view); round-trips via loader.
Default save path is typed in the UI (`/tmp/...`); user may change it.

Loads artifact bundle first, then optional observations/image dir/residual/report paths,
overlay toggles, and selected reprojection view (image **not** auto-loaded — use
**Use selected view and load image**). Relative paths resolve from the session file
directory. Missing optional paths → warnings. **No CLI commands** are run from session
files.

## M6d2: AprilGrid overlay corner labels

When **Show corner IDs** is enabled in the Image overlay section and the loaded
`target_observations.yaml` has `target_type: aprilgrid`, the GUI shows
**tag-aware labels** instead of bare numeric global IDs.

Label format: `t<tag_id> r<tag_row>c<tag_col> <TL|TR|BR|BL>`

Examples:
- global id 0 → `t0 r0c0 TL` (tag 0, row 0, col 0, top-left corner)
- global id 3 → `t0 r0c0 BL`
- global id 35 on a 3×3 grid → `t8 r2c2 BL`

Derivation (mirrors AprilGrid convention from M5as/M5av):
- `tag_id = corner_id / 4`
- `corner_k = corner_id % 4` (0=TL, 1=TR, 2=BR, 3=BL)
- `tag_row = tag_id / tag_cols`, `tag_col = tag_id % tag_cols`

The config (`aprilgrid_tag_rows`, `aprilgrid_tag_cols`) is parsed from the
`target_config:` block in the YAML and stored in `AprilGridLabelConfig`
(`camera_overlay_model.hpp`). Label formatting is in `aprilgrid_corner_label`
(`camera_overlay_draw.cpp`). If the config is absent or the id is out of range,
the fallback numeric label is used — no crash.

**Checkerboard** overlay is unchanged: IDs are formatted as plain integers.

**Residual overlay** renders visual circles/vectors only (no text labels);
tag-aware labeling does not apply there.

Validation: label logic is covered by `e2e_native_gui_aprilgrid_overlay_label`.
Compiled GUI tests require `MSCAL_WITH_GUI=ON` (desktop-dev preset).

## M6d3: Quality Summary widgets

The **Quality summary** section in the camera artifact panel now shows structured
fields from the `quality_summary` and `gate_results` blocks in `quality.yaml`
(added in M6a2), in addition to the existing status badge, checks table, and
markdown report preview.

**Quality Summary table** (from `quality_summary:`):

| Field | Source key |
|-------|-----------|
| decision | `decision_summary` |
| view_count | `view_count` |
| correspondence_count | `correspondence_count` |
| rms_reprojection_error_px | `rms_reprojection_error_px` |
| max_reprojection_error_px | `max_reprojection_error_px` (optional) |
| mean_reprojection_error_px | `mean_reprojection_error_px` (optional) |
| median_reprojection_error_px | `median_reprojection_error_px` (optional) |
| severe_residual_count | `severe_residual_count` |
| severe_residual_fraction | `severe_residual_fraction` (optional) |

**Quality Gate Decisions table** (from `gate_results:` sequence):

Columns: `gate`, `decision` (color-coded pass/warning/fail), `value`,
`warn threshold`, `fail threshold`, `reason`.

Decision colors: pass (green), warning (yellow), fail (red) — visual only;
`draw_status_badge` / `gate_decision_color` in `camera_panel.cpp`.

**Backward compatibility:** Old bundles without `quality_summary` or
`gate_results` (e.g., `examples/artifacts/camera_calibrate_minimal`) continue
to load; missing blocks are silently skipped. No required field changes.

Parser: `parse_quality_summary` / `parse_gate_results` in
`artifact_bundle_loader.cpp`. Model: `CameraQualitySummary`,
`CameraQualityGateResult` in `artifact_bundle_model.hpp`.

Validation: source and doc checks by `e2e_native_gui_quality_summary_widgets`.
Compiled GUI tests require `MSCAL_WITH_GUI=ON` (desktop-dev preset).

## Native file dialogs and path safety (M6j6)

Every workflow path field is a shared **path picker row**
(`draw_path_picker_row` in `ui_util.hpp`): an editable text input, a
**Browse…** button that opens a native file/folder dialog, an optional
**Use Default** button, and a textual validation line (`File found`,
`Folder found`, `Will be created`, `Missing`, `Wrong file type`,
`Permission error`, `Ready`). Manual typing/pasting always keeps working.

Dialogs come from **NFD-Extended** (vcpkg port `nativefiledialog-extended`,
D-Bus portal backend; wrapper in `native_file_dialog.{hpp,cpp}`:
`choose_open_file`, `choose_save_file`, `choose_folder`). Cancelling a dialog
preserves the previous value. The CMake capability
`MSCAL_WITH_NATIVE_FILE_DIALOGS` (default ON with the GUI) can be turned OFF:
the GUI then builds without the dependency and Browse… renders disabled with
a tooltip.

Path safety: typed paths run through `mscal::io::expand_user_path` /
`normalize_user_path` (`core/include/mscal/io/path_utils.hpp`). A leading
`~` or `~/…` expands to `$HOME` (no shell expansion; `folder/~name` is left
alone), relative paths are resolved deliberately, and every GUI output
directory is normalized before `create_directories()` — so entering `~/out`
can never create a literal `./~` directory in the working tree again.
Default output paths live under `/tmp/mscal/<session-name>/…`.

Headless smoke arguments never open dialogs (all `--smoke-*` paths exit
before the render loop). Validation: `unit_path_utils`,
`e2e_native_gui_path_picker_ux`; wave notes in
[`manual_validation/runs/m6j6_native_path_picker_ux.md`](manual_validation/runs/m6j6_native_path_picker_ux.md).

## M8e: Guided live capture (Camera + IMU, fakes only)

The Camera Calibration and IMU Calibration Guided pages each gained a third
(resp. second) source-type option — **Live Camera (fake)** / **Live IMU
(fake)** — backed by the M8b deterministic fake sources and the M8c/M8d
recording sessions. This wave wires **fakes only**; there is still no real
Camera or IMU hardware backend. Full detail (lifecycle, counters, handoff,
partial/failed handling, session persistence, headless/Xvfb validation) is
in the M8e implementation status of
[`architecture/live_source_architecture.md`](architecture/live_source_architecture.md)
and the validation record at
[`manual_validation/runs/m8e_guided_gui_live_capture_integration.md`](manual_validation/runs/m8e_guided_gui_live_capture_integration.md).

Summary:

- **Capability-gated, honestly labeled.** The option is visible whenever the
  build links the fake backends (`mscal::capability::kLiveCameraFakes` /
  `kLiveImuFakes`, on whenever `MSCAL_WITH_GUI` is); otherwise it shows the
  existing disabled-with-tooltip pattern (`draw_action_button`, same as
  `native_file_dialog`). The panel text always says "fake/test source" — it
  never claims to operate real hardware.
- **Non-blocking render loop.** `camera_live_capture.cpp` /
  `imu_live_capture.cpp` own a `FakeLive{Camera,Imu}Source` +
  `{Camera,Imu}RecordingSession` behind Configure/Open/Start Recording/Stop
  Recording/Reset. Every per-frame call is a cheap synchronized read
  (`state()`, `stats()`, `preview_slot().take()`); `stop_and_finalize()` is
  the one bounded, user-initiated drain+join, not a per-frame call.
- **Three deterministic fake profiles** (never wall-clock-dependent):
  normal (clean finalize), disconnect (backend Error mid-capture → partial),
  overflow (recording queue overflow before the writer attaches, showing
  recording loss independent of preview).
- **Automatic handoff on Finalized (complete)** only: Camera re-scans the
  recording's `images/` + `timestamps.csv` through the existing image-folder
  adapter (an added optional sidecar-timestamp overload of the existing
  scan function; default args preserve prior behavior exactly) and flips
  back to the `image_folder` source type; IMU preloads the recording's
  `imu.csv` through the existing CSV path and flips back to `csv`. Neither
  auto-runs Detect/Calibrate. Partial/failed recordings show their status
  and are never handed off or overwritten.
- **Session persistence** gained two additive optional fields per sensor
  (`live_camera_fake_profile` / `live_imu_fake_profile`) plus the existing
  `data_source_type` now also accepting `"live_camera"`/`"live_imu"`; only
  configuration is persisted — the live controller always reloads torn
  down (no thread, no open handle), matching the architecture's rule that
  Capturing state is never serialized.
- **Headless + Xvfb validation**: `--smoke-exit-after-live-camera-record` /
  `--smoke-exit-after-live-imu-record` run a full fake capture in-process
  (no subprocess, no display); `--guided-camera-source-type` /
  `--guided-imu-source-type` + `--live-capture-autorun` drive a
  deterministic capture-to-Finalized-handoff sequence before the first
  frame renders, for reproducible Xvfb screenshots.

## M8f: OpenCV live Camera backend (first real backend)

The Camera Calibration Guided page's source-type combo gained a fourth
option, **OpenCV Live Camera** — the first real live Camera backend
(`cv::VideoCapture`), sibling to (not a replacement for) M8e's **Live
Camera (fake)**. It is a generic smoke-test backend, not the final
Basler/PTP backend. Full detail is in the M8f implementation status of
[`architecture/live_source_architecture.md`](architecture/live_source_architecture.md)
and the validation record at
[`manual_validation/runs/m8f_opencv_camera_backend.md`](manual_validation/runs/m8f_opencv_camera_backend.md).

Summary:

- **Capability-gated, honestly labeled.** Visible only when the build
  links the backend (`mscal::capability::kLiveCameraOpenCv`, gated by a
  new `MSCAL_WITH_OPENCV_CAMERA_BACKEND` CMake option, default on, and
  independent of `MSCAL_WITH_GUI`); otherwise the existing
  disabled-with-tooltip pattern. Panel text is explicit about
  capability limits: host timestamps only, no PTP, no hardware trigger,
  no exposure/gain control, no device discovery.
- **Device selector**: a decimal camera index (e.g. `0`) or a video
  file/image-sequence path, entered as free text.
- **Same lifecycle and recording pipeline as the fake.**
  `gui/workbench/camera_opencv_live_capture.{hpp,cpp}` is a sibling of the
  M8e fake panel (unchanged), reusing the identical
  Configure/Open/Start Recording/Stop Recording/Reset controls,
  `CameraRecordingSession`, and image-folder handoff.
- **Session persistence** gained one additive field,
  `opencv_live_camera_device` (default `"0"`), following the
  `live_camera_fake_profile` pattern exactly.
- **Headless + Xvfb validation**: `--smoke-exit-after-opencv-camera-record`
  runs a full real-backend capture in-process against a device/path (no
  display); `--guided-camera-source-type live_camera_opencv` +
  `--live-capture-autorun` (with `--opencv-camera-device`) drives the same
  deterministic capture-to-Finalized-handoff sequence the fake uses.

## M8h: Basler pylon live Camera backend (production backend)

The Camera Calibration Guided page's source-type combo gained a fifth
option, **Basler/pylon Live Camera** — the industrial single-Camera backend
on the proprietary Basler pylon SDK (`CInstantCamera`), sibling to (not a
replacement for) the M8e fake and the M8f OpenCV backend. This is the
PTP-capable industrial backend the architecture reserved, distinct from the
generic OpenCV smoke-test backend. Full detail is in the M8h implementation
status of
[`architecture/live_source_architecture.md`](architecture/live_source_architecture.md)
and the validation record at
[`manual_validation/runs/m8h_basler_pylon_camera_backend.md`](manual_validation/runs/m8h_basler_pylon_camera_backend.md).

Summary:

- **Optional, capability-gated.** Visible only when the build links the
  backend (`mscal::capability::kLiveCameraBaslerPylon`, gated by
  `MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND`, **default off** — pylon is a
  proprietary, system-installed SDK discovered via
  `cmake/Modules/FindPylonSdk.cmake`, auto-disabled with a warning when
  absent). Otherwise the existing disabled-with-tooltip pattern; the repo
  still builds without pylon.
- **Device selector**: blank (first device), a decimal index, a serial
  number, or `camemu://N` for the pylon camera emulator (the hardware-free
  test path).
- **Panel status**: model, serial, connection state, image size/format,
  exposure, gain, configured/observed FPS, timestamp source, PTP status
  (only if the device genuinely reports it), and frame/drop counters.
  Device timestamps are preserved only when the camera provides them, with
  no tick-frequency normalization or PTP-accuracy claim in this build.
- **Same lifecycle and recording pipeline** as the other panels
  (`gui/workbench/camera_basler_pylon_live_capture.{hpp,cpp}`, a sibling of
  the M8f OpenCV panel): identical Configure/Open/Start Recording/Stop
  Recording/Reset controls, `CameraRecordingSession`, and image-folder
  handoff.
- **Session persistence** gained one additive field,
  `basler_live_camera_device` (default `"0"`).
- **Headless + Xvfb validation** (against the pylon emulator):
  `--smoke-exit-after-basler-camera-record --basler-camera-device
  camemu://0`; `--guided-camera-source-type live_camera_basler_pylon` +
  `--live-capture-autorun`.

## Future native features
- Session file load/save (M5af+)
- Workflow runner from GUI (explicit user action only)
- Multi-sensor sessions
- **Real live backends now exist for both sensors.** Camera: OpenCV
  `cv::VideoCapture` (M8f, generic smoke-test) and Basler pylon (M8h,
  production/PTP-capable). IMU: POSIX serial/UART speaking the canonical CSV
  grammar (M8g). The M8b deterministic fakes remain available for tests. The
  remaining live-source work is hardware-validation and release prep (M8i,
  once physical devices are available). See the M8e-M8h sections above and
  [`architecture/live_source_architecture.md`](architecture/live_source_architecture.md).

See [`09_gui_direction.md`](09_gui_direction.md).

## Build

GUI is **optional** and **off in CI** (`headless-ci` preset).

```bash
export VCPKG_ROOT=/path/to/vcpkg

cmake --preset desktop-dev
cmake --build --preset desktop-dev -j$(nproc)

./build/desktop-dev/apps/mscal_gui/mscal-gui
```

Requires: display, OpenGL, vcpkg feature `gui` (GLFW, ImGui with docking + backends).

CMake option: **`MSCAL_WITH_GUI`** (OFF in `headless-ci`). When OFF, `mscal_gui` is not built.

## Testing

CI (headless):

- `e2e_native_gui_skeleton` — sources, docs, loader symbols
- `core_include_boundary` — no GUI in `mscal_core` public headers
- 35 tests with GUI OFF (no `unit_artifact_bundle_loader`)

With **`desktop-dev`** (`MSCAL_WITH_GUI=ON`):

- `unit_artifact_bundle_loader` loads committed sample bundles (no window)
- `unit_allan_plot` validates Allan plot series extraction (no window)
- `unit_artifact_load_ux` validates session recent-path dedup/cap (no window)
- `unit_camera_live_capture` / `unit_imu_live_capture` (M8e) drive the
  Live-capture controllers through all three deterministic fake profiles
  (no window, no ImGui)
- `e2e_native_gui_live_capture_integration` (M8e) — headless live-capture
  smoke for both sensors and all three profiles, plus an Xvfb
  `--live-capture-autorun` pass per sensor and a 640px narrow-layout pass
- `unit_opencv_live_camera_source` (M8f, no GUI/ImGui) — the OpenCV
  backend's lifecycle, invalid-source handling, frame/timestamp
  validation, preview/recording independence, and the keystone
  image-folder replay, all against a deterministic image-sequence (no
  physical camera required)
- `unit_camera_opencv_live_capture` (M8f) — the GUI panel controller
  driven through the same deterministic image-sequence (no window, no
  ImGui)
- `e2e_native_gui_opencv_camera_backend` (M8f) — headless smoke (valid and
  invalid device) plus Xvfb `--live-capture-autorun` passes (1280x800 and
  640px narrow layout) for the OpenCV backend

## Related docs

- [`gui_artifact_viewer.md`](gui_artifact_viewer.md) — static JS viewer
- [`09_gui_direction.md`](09_gui_direction.md) — ImGui / panel roadmap
