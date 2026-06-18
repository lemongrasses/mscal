# M6h4a — GUI detector execution hook

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h4a-gui-detector-execution-hook` |
| Base | `wave/phase1-m6h4-camera-coverage-guidance` (`8b4b983`) |
| Status | **Done** — detector execution panel committed |

Related:
[M6h4 coverage guidance](m6h4_camera_coverage_guidance.md),
[M6h3 target observation preview](m6h3_camera_target_observation_preview.md),
[M6h2 camera data source](m6h2_camera_data_source_image_preview.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add a **Target Detection** panel to the Camera Calibration workflow, allowing
the user to run `detect-targets-debug` from the GUI for the currently loaded
camera dataset. Detection outputs a `target_observations.yaml` that is
automatically loaded into the M6h3 target observation preview and M6h4 coverage
guidance panels on success.

This is a **blocking prototype** — the GUI freezes while detection runs. Async
progress display is deferred to a future wave.

---

## 2. New types

| Type | Fields |
|------|--------|
| `CameraDetectorRunStatus` | `Idle`, `Ready`, `Running`, `Succeeded`, `Failed` |
| `CameraDetectorExecutionState` | `detector`, `target_config_path`, `output_dir`, `checkerboard_profile`, `auto_load_observations`, `status`, `exit_code`, `command_line`, `stdout_text`, `stderr_text`, `status_message`, `error_message`, `generated_observations_path` |

---

## 3. Command construction

The panel constructs and runs:

```bash
'<mscal-cli>' detect-targets-debug \
  --images '<images_path>' \
  --image-format '<image_format>' \
  --sensor-id '<sensor_id>' \
  --target-config '<target_config_path>' \
  --checkerboard-profile '<profile>' \
  --out '<output_dir>'
```

- All path arguments are wrapped in single quotes with internal single-quote
  escaping (`'\''`) to prevent shell injection.
- The CLI binary is located relative to the running GUI executable
  (`../mscal_cli/mscal-cli` in the build tree) with fallback to `mscal-cli` on
  PATH.
- The images path, image format, and sensor ID come from the currently loaded
  camera data source (M6h2).
- The user supplies: `target_config_path`, `output_dir`, and optionally
  `checkerboard_profile` (default: `robust`).

---

## 4. UI fields added

In the **Camera Calibration** panel, a new **Target Detection** section appears
after the Data Source section and before the Target Observations section:

- Target config path (text input)
- Output directory (text input)
- Detector (display-only: `opencv_checkerboard` in M6h4a)
- Checkerboard profile (text input, default `robust`)
- Auto-load generated `target_observations.yaml` checkbox
- **Run Target Detection** button
- Command preview (shown after first run)
- Status / exit code (color-coded: green=success, red=failed)
- Output path (on success)
- Collapsible stdout+stderr block

---

## 5. Output directory behavior

- The user enters any writable directory path.
- `detect-targets-debug` creates the directory if needed (via existing CLI
  behavior).
- On success, `generated_observations_path` is set to
  `<output_dir>/target_observations.yaml`.
- The output path is shown in the UI.

---

## 6. Auto-load behavior

When **Auto-load generated target_observations.yaml** is checked (default: on):

1. After a successful run (exit code 0), the panel calls
   `trigger_load_camera_target_observations(generated_observations_path)`.
2. This fills the Target Observations panel path input and triggers a load.
3. The existing M6h3 corner/tag overlay and M6h4 coverage guidance panel
   update automatically from the newly loaded observations.

---

## 7. Pre-flight validation

Before running, the panel checks:

- Camera dataset loaded → error if not
- Target config path non-empty → error if missing
- Output directory non-empty → error if missing

Errors are shown in the UI without crashing. The CLI is never invoked if
validation fails.

---

## 8. Binary smoke results

No new smoke arguments were added for M6h4a. Detector execution requires an
actual detectable image dataset, which is not available in committed fixtures.

Existing smokes all pass unchanged:

```
--smoke-exit: ok                                              PASS
--open-artifacts --smoke-exit-after-load: ok                  PASS
--camera-data-source image_folder --smoke-exit-after-camera-load: ok  PASS
--target-observations checkerboard --smoke-exit-after-target-load: ok PASS
--target-observations checkerboard --smoke-exit-after-coverage (no dims): ok  PASS
--target-observations checkerboard 640x480 --smoke-exit-after-coverage: ok    PASS
--target-observations aprilgrid 640x480 --smoke-exit-after-coverage: ok       PASS
```

---

## 9. Manual GUI validation steps

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Navigate to **Camera Calibration**.
2. Load a camera data source (EuRoC or image folder).
3. Scroll to **Target Detection**.
4. Enter path to a `target-config` YAML (e.g., `checkerboard_7x6.yaml`).
5. Enter an output directory (e.g., `/tmp/mscal_gui_detection_output`).
6. Verify the **Run Target Detection** button is visible and enabled.
7. Click **Run Target Detection**.
8. Verify the command preview appears.
9. Wait for detection to complete (GUI blocks during run).
10. Verify exit code shown as success (green) or failure (red).
11. On success: verify output path shown, `target_observations.yaml` generated.
12. Verify auto-load updated the Target Observations panel.
13. Verify corner/tag overlay appears in Image Preview.
14. Verify Coverage Guidance updates.
15. Confirm no crash.

### With local EuRoC data (manual only, do not commit paths)

```bash
DATASET_ROOT=/home/point-3050/lemongrass/datasets/mscal/calibration_datasets

./build/desktop-dev/apps/mscal_gui/mscal-gui
```

- Camera data source: `$DATASET_ROOT/cam_checkerboard/mav0/cam0` (EuRoC Camera)
- Target config: `tests/fixtures/target_configs/checkerboard_7x10.yaml`
  (or `$DATASET_ROOT/cam_checkerboard/checkerboard_7x6.yaml`)
- Output dir: `/tmp/mscal_gui_detector_execution/m6h4a/checkerboard`

Expected: detection runs, exit code 0, observations loaded, overlay and
coverage panels update.

---

## 10. Manual visual validation note

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates source/docs presence and all prior smokes.
Full interactive testing (command preview, blocking run, auto-load, overlay
update) requires a desktop session.

---

## 11. Known limitations

- **Blocking/synchronous**: the GUI render loop freezes while `detect-targets-debug`
  runs. For large datasets (1000+ frames), this can take several minutes. Async
  execution with progress display is deferred.
- **No cancel**: there is no way to cancel a running detection from the GUI.
- **No progress bar**: no frame-by-frame progress is shown during detection.
- **No target-config editor**: the user must supply an existing target-config
  YAML file; no in-GUI editor is provided.
- **No target-config YAML generation**: generating a target-config from GUI
  inputs is deferred.
- **AprilGrid backend**: available only if built with `MSCAL_WITH_APRILGRID=ON`.
  If unavailable, `detect-targets-debug` exits with code 4 and the GUI shows
  the failure status.
- **No camera-calibrate integration**: only `detect-targets-debug` is wired.
- **Path must be writable**: the output directory must already exist or be
  creatable by `detect-targets-debug`.
- **Real-data detection can be slow**: processing 1450+ EuRoC frames with
  checkerboard detection takes ~2–5 minutes on typical hardware.

---

## 12. Next waves

| Wave | Goal |
|------|------|
| M6h5 | Calibration run integration — call `camera-calibrate` from GUI, show progress |
| M6h4b | Target-config / camera-config picker polish (deferred) |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
