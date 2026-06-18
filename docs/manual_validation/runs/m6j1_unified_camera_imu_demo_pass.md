# M6j1 — Unified Camera + IMU Workflow Demo Pass

## 1. Branch / commit

Branch: `wave/phase1-m6j1-unified-camera-imu-demo-pass`
Based on: `wave/phase1-m6i5-imu-artifact-bundle-normalization` (e5e01dc)

## 2. Scope

M6j1 adds a unified Camera + IMU demo/review layer to the native GUI workbench.
It replaces the Reports / Export placeholder panel with a real panel that reads
from the current camera and IMU calibration run states, summarizes artifact
bundles side by side, and exports a lightweight manifest + Markdown package.

New types:

- `UnifiedArtifactSummary` — single sensor artifact metadata snapshot
- `UnifiedWorkflowSummaryState` — combined camera + IMU state + export paths
- `UnifiedExportSmokeResult` — headless smoke result

New files:

- `gui/workbench/unified_workflow_summary.hpp`
- `gui/workbench/unified_workflow_summary.cpp`
- `tests/e2e/e2e_native_gui_unified_camera_imu_demo.py`
- `docs/manual_validation/runs/m6j1_unified_camera_imu_demo_pass.md`

## 3. Current Camera workflow closed loop

The full camera calibration loop completed in M6h6:

- M6h1: session shell
- M6h2: camera data source + image preview
- M6h3: target_observations overlay
- M6h4: coverage guidance
- M6h4a: detector execution hook
- M6h4b: target-config / camera-config picker
- M6h5: selection + camera calibration run
- M6h6: end-to-end camera workflow demo pass

Camera artifacts produced by M6h5:
`result.yaml`, `quality.yaml`, `reprojection_report.yaml`,
`reprojection_residuals.yaml`, `calibration_report.md`, `artifacts.yaml`

The M6j1 panel reads the generated `artifacts.yaml` path from
`get_calibration_run_state()->generated_artifacts_path` and parses
`calibration_type`, `sensor_id`, and `calibration_report` path from it.

## 4. Current IMU workflow closed loop

The full IMU calibration loop completed in M6i4/M6i5:

- M6i1: IMU artifact contract audit
- M6i2: raw six-axis preview
- M6i3: Allan curve GUI
- M6i4: imu-calibrate execution hook
- M6i5: IMU artifact bundle normalization

IMU artifacts produced by M6i4/M6i5 `imu-calibrate`:
`result.yaml`, `quality.yaml`, `diagnostics.yaml`, `allan_curve.csv`,
`allan_noise_summary.csv`, `allan_noise_summary.yaml`,
`calibration_report.md`, `artifacts.yaml`

`artifacts.yaml` now includes `calibration_type: imu_allan` and `sensor_id`.

The M6j1 panel reads the generated artifact directory from
`get_imu_calibration_execution_state()->generated_artifact_dir`.

## 5. Reports / Export panel behavior

The "Reports / Export" mode (sidebar item) now shows a real panel with three
sections:

### Workflow Overview

- Camera Calibration status line — color-coded (green if artifacts available,
  gray if not started)
- IMU Calibration status line — same pattern

### Artifact Summary

- Camera Artifacts (collapsible, open by default):
  - table: status, calibration_type, sensor_id, artifact path, report path
- IMU Artifacts (collapsible, open by default):
  - same table layout

If a component is not available, a gray "not started" message is shown.

### Export Summary Package

- Output directory input field
- "Generate Summary Package" button (disabled if no artifacts available or
  no directory entered)
- On click: creates directory, writes two files
- Status/error display below button
- Generated file paths shown as bullet list

## 6. Manifest / summary export behavior

Two files are written to the chosen output directory:

### `unified_calibration_manifest.yaml`

Schema: `mscal.unified_calibration_summary.v1`

Sections: `camera:` and `imu:` with fields:
- `artifact_path`
- `calibration_type`
- `sensor_id`
- `report_path`
- `status`

Notes section lists missing components, if any.

### `unified_calibration_summary.md`

Title: `# Unified Camera + IMU Calibration Summary`

Sections:
- Camera Calibration — status, paths, calibration type, sensor ID
- IMU Calibration — same
- Generated Files — paths to manifest and markdown
- Known Limitations — stereo/extrinsics/session/pipeline/streaming/old-bundle notes

No large artifact files are copied. All paths are references to existing
on-disk files.

## 7. Smoke / manual validation

### Headless smoke (automated)

Smoke args added to `mscal-gui`:

```
--unified-camera-artifacts <artifacts.yaml path>
--unified-imu-artifacts <artifact dir or artifacts.yaml>
--unified-export-dir <output dir>
--smoke-exit-after-unified-export
```

E2E test `e2e_native_gui_unified_camera_imu_demo.py`:

1. Checks source needles in hpp/cpp/main.cpp and wave doc.
2. Runs `imu-calibrate` on committed fixture to `/tmp`.
3. Runs unified export smoke using committed camera example artifacts
   and generated IMU artifact dir.
4. Asserts `unified_calibration_manifest.yaml` and
   `unified_calibration_summary.md` exist.
5. Asserts manifest contains `camera`, `imu`, `calibration_type`.
6. Asserts markdown contains `Unified Camera + IMU Calibration Summary`.

### Manual visual validation

No display available in this environment. Manual validation not performed.

To validate manually:

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Go to Camera Calibration, load dataset, run calibration.
2. Go to IMU Calibration, load IMU data, run imu-calibrate.
3. Go to Reports / Export.
4. Confirm Camera and IMU summaries appear.
5. Enter `/tmp/mscal_m6j1_unified_manual` as output directory.
6. Click Generate Summary Package.
7. Inspect generated files.

## 8. Known limitations

- No stereo calibration (Phase 2)
- No camera-IMU extrinsic calibration (Phase 2)
- No unified session persistence (planned for future wave)
- No one-click full pipeline (future work)
- Camera calibration and imu-calibrate execution are synchronous (blocking GUI)
- No live camera or IMU streaming
- Old artifact bundles lacking `calibration_type` are shown as `unknown`
  (no migration; graceful degradation)
- Camera artifacts.yaml from pre-M6i5 runs may not have `sensor_id`
- The panel reads only the most recently generated run state per sensor type;
  it cannot aggregate multiple calibration runs from a session
