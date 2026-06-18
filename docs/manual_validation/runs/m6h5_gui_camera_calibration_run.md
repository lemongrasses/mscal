# M6h5 — GUI camera calibration run integration

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h5-gui-camera-calibration-run` |
| Base | `wave/phase1-m6h4b-gui-camera-config-picker` (`a8feb13`) |
| Status | **Done** — calibration run committed |

Related:
[M6h4b config picker](m6h4b_gui_camera_config_picker.md),
[M6h4a detector execution hook](m6h4a_gui_detector_execution_hook.md),
[M6h4 coverage guidance](m6h4_camera_coverage_guidance.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add a **Calibration Run** section to the Camera Calibration workflow that:

1. Runs `select-target-observations` on the loaded target observations
2. Runs `camera-calibrate` using the selected observations and camera-config
3. Captures command lines, exit codes, stdout, and stderr
4. Auto-loads the generated `artifacts.yaml` into Existing Artifact Review on
   success (or quality-gate failure with artifacts present)

The Camera Calibration workflow is now usable end-to-end from dataset load
through artifact review without leaving the GUI.

---

## 2. New types

| Type | File |
|------|------|
| `CameraCalibrationRunStatus` | `gui/workbench/camera_calibration_run.hpp` |
| `CameraCalibrationRunState` | `gui/workbench/camera_calibration_run.hpp` |
| `CalibrationRunSmokeResult` | `gui/workbench/camera_calibration_run.hpp` |

### `CameraCalibrationRunState` fields

| Field | Type | Default |
|-------|------|---------|
| `input_observations_path` | `string` | — |
| `max_views` | `int` | `100` |
| `selection_strategy` | `string` | `"uniform_by_observation_order"` |
| `selection_output_dir` | `string` | — |
| `selected_observations_path` | `string` | set after selection |
| `calibration_output_dir` | `string` | — |
| `generated_artifacts_path` | `string` | set after calibration |
| `solver` | `string` | `"opencv_pinhole"` |
| `camera_model` | `string` | `"pinhole"` |
| `profile` | `string` | `"default"` |
| `auto_load_artifacts` | `bool` | `true` |
| `status` | `CameraCalibrationRunStatus` | `Idle` |
| `selection_exit_code` | `int` | `-1` |
| `calibration_exit_code` | `int` | `-1` |
| `selection_command_line` | `string` | set after run |
| `calibration_command_line` | `string` | set after run |
| `selection_stdout_text` | `string` | captured stdout+stderr |
| `calibration_stdout_text` | `string` | captured stdout+stderr |
| `status_message` | `string` | success message |
| `error_message` | `string` | failure message |

---

## 3. Shared CLI utils extraction

`find_mscal_cli_binary()`, `shell_quote()`, and `run_command_capture()` were
in the anonymous namespace of `camera_detector_execution.cpp` (M6h4a).
They are now in `gui/workbench/camera_cli_utils.hpp` and `camera_cli_utils.cpp`
and imported by both `camera_detector_execution.cpp` and
`camera_calibration_run.cpp`.

---

## 4. UI fields (Calibration Run section)

The section appears after Coverage Guidance in the Camera Calibration panel:

- Input observations path (auto-populated from loaded observations, editable)
- Camera-config sensor.yaml (shown from Sensor / Target Config shared state)
- Selection output directory (text input)
- Calibration output directory (text input)
- Max views (int input, default 100)
- Auto-load generated artifacts checkbox (default on)
- Collapsible command preview (select-target-observations + camera-calibrate)
- `Run Selection + Calibration` button
- Status text (success in green, failure in red)
- Exit codes (selection + calibration)
- Collapsible stdout/stderr output blocks
- On success: generated artifacts path; "Open Generated Artifacts" button if
  auto-load is disabled

---

## 5. select-target-observations command

```bash
<mscal-cli> select-target-observations \
  --observations '<input_target_observations.yaml>' \
  --out '<selection_output_dir>' \
  --strategy 'uniform_by_observation_order' \
  --max-views 100
```

All path arguments are single-quoted for shell safety.

---

## 6. camera-calibrate command

```bash
<mscal-cli> camera-calibrate \
  --observations '<selection_output_dir>/target_observations.yaml' \
  --camera-config '<camera_config_path>' \
  [--sensor-id '<sensor_id>'] \
  --solver 'opencv_pinhole' \
  --camera-model 'pinhole' \
  --profile 'default' \
  --out '<calibration_output_dir>'
```

`--sensor-id` is omitted when no camera data source is loaded (sensor_id empty).

---

## 7. Output directory behavior

The selection output directory receives:
- `target_observations.yaml` — filtered subset of input observations

The calibration output directory receives the standard six-file artifact bundle:
- `result.yaml`
- `quality.yaml`
- `reprojection_report.yaml`
- `reprojection_residuals.yaml`
- `calibration_report.md`
- `artifacts.yaml`

The GUI does not create the directories automatically — the user must ensure
they exist or the CLI will fail.

---

## 8. Auto-load artifacts behavior

When `auto_load_artifacts = true`:
- On calibration success (exit 0) or quality-gate failure (exit 3) with
  `artifacts.yaml` present in the output dir:
  - `workbench_load_artifact_directory()` loads the bundle
  - `workbench_set_mode(ArtifactReview)` switches to Existing Artifact Review

When `auto_load_artifacts = false`:
- The generated artifacts path is shown in the section
- An "Open Generated Artifacts" button is available for manual switching

---

## 9. Handling exit 0 vs exit 3

| Exit code | Meaning | GUI behavior |
|-----------|---------|--------------|
| 0 | Success | status = Succeeded; auto-load if enabled |
| 3 | Quality-gate failure | if `artifacts.yaml` exists: status = Succeeded (with message "quality-gate failure"); auto-load if enabled |
| 3 | Quality-gate failure + no artifacts.yaml | status = Failed; show logs |
| 1, 2, 4, 5 | Other errors | status = Failed; show exit code and logs |

---

## 10. Smoke commands

```bash
# Calibration run smoke using committed synthetic checkerboard fixture
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --calibration-input-observations \
    tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --calibration-camera-config \
    tests/fixtures/camera_configs/sensor_640x480.yaml \
  --selection-output-dir /tmp/mscal_gui_calib_smoke/selected \
  --calibration-output-dir /tmp/mscal_gui_calib_smoke/calib \
  --smoke-exit-after-calibration-run
# Expected: smoke-exit-after-calibration-run: ok (sel_exit=0 cal_exit=0 artifacts=found)
```

The fixture `tests/fixtures/camera_configs/sensor_640x480.yaml` is a tiny
committed file containing only `resolution: [640, 480]` to supply image
dimensions without real EuRoC data.

---

## 11. Headless smoke results

```
--smoke-exit → smoke-exit: ok                                         PASS
--open-artifacts → smoke-exit-after-load: ok                          PASS
--camera-data-source euroc → smoke-exit-after-camera-load: ok         PASS
--target-observations → smoke-exit-after-target-load: ok              PASS
--target-observations → smoke-exit-after-coverage: ok                 PASS
--camera-data-source euroc → smoke-exit-after-config-load: ok         PASS
--smoke-exit-after-calibration-run → ok (sel_exit=0 cal_exit=0 artifacts=found)  PASS
```

---

## 12. Manual GUI validation steps

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Navigate to **Camera Calibration**.
2. Set data source type to **EuRoC Camera**, path to:
   `/home/point-3050/lemongrass/datasets/mscal/calibration_datasets/cam_checkerboard/mav0/cam0`
3. Click **Scan / Load Dataset**.
4. Verify sensor.yaml is auto-selected in **Sensor / Target Config**.
5. Select `checkerboard_7x6.yaml` (or similar) as target config.
6. Run target detection (M6h4a) into a `/tmp` output directory.
7. Scroll to **Target Observations** — verify observations are auto-loaded.
8. Scroll to **Calibration Run**.
9. Verify input observations path is auto-populated.
10. Verify camera-config shows the inferred sensor.yaml.
11. Enter selection output dir: `/tmp/mscal_gui_calibration_run/m6h5/selected`
12. Enter calibration output dir: `/tmp/mscal_gui_calibration_run/m6h5/calib`
13. Click **Run Selection + Calibration**.
14. Confirm:
    - selection runs and exits 0
    - calibration runs and exits 0
    - status shows green success message
    - GUI switches to Existing Artifact Review (if auto-load enabled)
    - quality / report / residual panels show results

If no display is available: document manual visual validation not performed.

---

## 13. Manual visual validation note

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates:
- select-target-observations + camera-calibrate round-trip with synthetic fixture.
- All prior smokes unchanged.

Full interactive testing (Calibration Run section display, auto-load mode switch,
stdout/stderr collapsible panels) requires a desktop session.

---

## 14. Known limitations

- **Calibration is blocking**: the `Run Selection + Calibration` button blocks the
  GUI thread while both CLI commands run. No progress bar or cancel button.
- **No async job manager**: detection and calibration share the same synchronous
  prototype approach. Async execution is deferred.
- **No explicit image-width/height UI**: image dimensions are required from
  `camera-config` (sensor.yaml). Manual width/height override is not implemented.
- **No detector-to-calibration preset button**: no single "run everything" button
  that chains detection → selection → calibration in one click.
- **No session persistence**: run parameters are in-memory only; they are lost
  when the window closes.
- **No IMU calibration**: IMU calibration is not wired.
- **Output directories not auto-created**: the user must ensure directories exist.

---

## 15. Next waves

| Wave | Goal |
|------|------|
| M6h6 | End-to-end camera workflow demo pass — full interactive validation on real EuRoC data |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
