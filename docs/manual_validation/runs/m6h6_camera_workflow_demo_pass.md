# M6h6 — end-to-end camera workflow demo pass

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h6-camera-workflow-demo-pass` |
| Base | `wave/phase1-m6h5-gui-camera-calibration-run` |
| Status | **Done** — demo pass committed |

Related:
[M6h5 calibration run](m6h5_gui_camera_calibration_run.md),
[M6h4b config picker](m6h4b_gui_camera_config_picker.md),
[M6h4a detector execution hook](m6h4a_gui_detector_execution_hook.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Polish and validate the full Camera Calibration GUI workflow for demo readiness.
Three targeted changes were made:

1. **Output directory auto-creation** — all three commands
   (`detect-targets-debug`, `select-target-observations`, `camera-calibrate`)
   now call `std::filesystem::create_directories` on their output directory
   before running. A non-crashing error is shown if creation fails.

2. **Step-by-step workflow guidance** — the "Next Steps (placeholders)" section
   in `camera_data_source_panel.cpp` is replaced with a live
   "Camera Calibration Workflow" section that shows the current completion
   state (amber = pending, green = done) for each step:
   - Step 1: Load a camera data source
   - Step 2: Select sensor.yaml + target-config
   - Step 3: Run target detection or load target_observations.yaml
   - Step 4: Run Selection + Calibration

3. **E2E test** — `e2e_native_gui_camera_workflow_demo_pass.py` verifies
   source/doc content and runs the calibration smoke with non-existent output
   directories, confirming auto-create behaviour.

---

## 2. End-to-end GUI workflow

The intended Camera Calibration workflow is now end-to-end usable from the GUI:

1. Launch `mscal-gui`.
2. Open **Camera Calibration** mode from the sidebar.
3. Load a camera data source (`image_folder` or `euroc_camera`).
4. In **Sensor / Target Config**, select or confirm `sensor.yaml` and
   `target-config YAML`.
5. In **Target Detection**, set an output directory (need not exist first)
   and click **Run Detection**.  Auto-creates output dir; auto-loads the
   generated `target_observations.yaml`.
6. Inspect corner overlay in the image preview.
7. Inspect coverage guidance (3×3 image-space grid).
8. In **Calibration Run**, confirm observations and camera-config are
   auto-populated.  Set selection and calibration output directories (need
   not exist first).
9. Click **Run Selection + Calibration**.
   - `select-target-observations` runs first (exit 0 required).
   - `camera-calibrate` runs next (exit 0 or exit 3 + `artifacts.yaml`).
   - On success, `workbench_load_artifact_directory` + `workbench_set_mode`
     auto-load the generated `artifacts.yaml` into **Artifact Review**.
10. Review intrinsics, quality gate results, residuals, and calibration
    report in Artifact Review mode.

Both detection and calibration operations are **blocking** — the GUI thread
freezes while the CLI subprocess runs.  No progress bar or cancel button.

---

## 3. Output directory auto-creation

Before M6h6, the user had to ensure all output directories existed before
clicking any run button.  Missing directories caused silent CLI failure.

After M6h6, `std::filesystem::create_directories` is called in:

- `do_run_detection()` in `camera_detector_execution.cpp`
- `do_run_calibration()` in `camera_calibration_run.cpp` (selection and
  calibration dirs)
- `smoke_run_calibration()` in `camera_calibration_run.cpp` (headless path)

If creation fails (permission denied, invalid path), a non-crashing error
message is stored in `ex.error_message` / `run.error_message` and shown in
the panel.

---

## 4. Workflow step guidance

The `draw_next_steps_section()` in `camera_data_source_panel.cpp` was
replaced with a live `draw_next_steps_section()` that reads:

- `panel_state().preview.loaded` — whether the data source is loaded
- `get_camera_workflow_config()` — whether sensor.yaml + target-config are set
- `get_loaded_observations_path()` — whether target observations are loaded
- `get_calibration_run_state()->status` — whether calibration succeeded

Each step is shown in amber (pending) or green (done).

---

## 5. Manual validation environment

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Manual GUI validation was not performed.

All validation below is headless smoke.

---

## 6. Smoke commands and results

### New: auto-create smoke (M6h6)

```bash
# Directories new_subdir/selected and new_subdir/calib are NOT created first.
TMPDIR=$(mktemp -d)
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --calibration-input-observations \
    tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --calibration-camera-config \
    tests/fixtures/camera_configs/sensor_640x480.yaml \
  --selection-output-dir "$TMPDIR/new_subdir/selected" \
  --calibration-output-dir "$TMPDIR/new_subdir/calib" \
  --smoke-exit-after-calibration-run
```

Result: `smoke-exit-after-calibration-run: ok (sel_exit=0 cal_exit=0 artifacts=found)` — PASS

### Regression smokes

```
--smoke-exit → smoke-exit: ok                                          PASS
--open-artifacts → smoke-exit-after-load: ok                           PASS
--camera-data-source euroc → smoke-exit-after-camera-load: ok          PASS
--target-observations → smoke-exit-after-target-load: ok               PASS
--target-observations → smoke-exit-after-coverage: ok                  PASS
--camera-data-source euroc → smoke-exit-after-config-load: ok          PASS
--smoke-exit-after-calibration-run → ok (sel_exit=0 cal_exit=0)        PASS
```

---

## 7. Real dataset validation

No real EuRoC dataset was used in automated tests.
A real dataset is available at:

```
/home/point-3050/lemongrass/datasets/mscal/calibration_datasets/cam_checkerboard/
```

Manual real-dataset validation was not performed on this host.

---

## 8. Files changed

| File | Change |
|------|--------|
| `gui/workbench/camera_detector_execution.cpp` | auto-create output dir before running `detect-targets-debug` |
| `gui/workbench/camera_calibration_run.cpp` | auto-create selection + calibration dirs in `do_run_calibration()` and `smoke_run_calibration()` |
| `gui/workbench/camera_data_source_panel.cpp` | replace placeholder Next Steps with live Camera Calibration Workflow step status |
| `tests/e2e/e2e_native_gui_camera_workflow_demo_pass.py` | new E2E test |
| `tests/CMakeLists.txt` | register `e2e_native_gui_camera_workflow_demo_pass` |
| `docs/manual_validation/runs/m6h6_camera_workflow_demo_pass.md` | this document |
| `docs/native_gui_workbench.md` | add M6h6 link |
| `docs/native_gui_calibration_workflow_design.md` | mark M6h6 Done, update Next section |
| `README.md` | add M6h6 link |

---

## 9. Key fields referenced in test needles

| Field | Type | Source |
|-------|------|--------|
| `generated_artifacts_path` | `string` in `CameraCalibrationRunState` | `camera_calibration_run.hpp` |
| `selected_observations_path` | `string` in `CameraCalibrationRunState` | `camera_calibration_run.hpp` |
| `auto_load_artifacts` | `bool` | auto-load into Artifact Review on success |

The `generated_artifacts_path` is set to `<calibration_output_dir>/artifacts.yaml`
after a successful calibration run and auto-loaded if `auto_load_artifacts = true`.

---

## 10. Known limitations

- **Detection and calibration are blocking**: clicking Run freezes the GUI
  until the subprocess finishes (seconds to minutes depending on data size).
  Async execution is deferred.
- **No progress bar or cancel button**: the user must wait.
- **No "Run All" button**: detection → selection → calibration cannot be
  launched in a single click.
- **No session persistence**: all input paths and run results are
  in-memory only; they are lost when the window closes.
- **No IMU calibration**: `imu-calibrate` is not wired to the GUI.
- **No live camera streaming**: all data sources are file-based.
- **No automatic sensor_id**: `--sensor-id` is omitted when no data source
  provides a sensor ID (e.g., pure smoke scenario).

---

## 11. Next wave

| Wave | Goal |
|------|------|
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
