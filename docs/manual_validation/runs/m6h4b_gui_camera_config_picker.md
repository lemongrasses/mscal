# M6h4b — GUI camera config picker polish

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h4b-gui-camera-config-picker` |
| Base | `wave/phase1-m6h4a-gui-detector-execution-hook` (`8ede6ce`) |
| Status | **Done** — config picker committed |

Related:
[M6h4a detector execution hook](m6h4a_gui_detector_execution_hook.md),
[M6h4 coverage guidance](m6h4_camera_coverage_guidance.md),
[M6h3 target observation preview](m6h3_camera_target_observation_preview.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add a **Sensor / Target Config** section to the Camera Calibration workflow that:

- Infers `sensor.yaml` (camera config) from the loaded data source path
- Discovers nearby `target-config` YAML candidate files
- Exposes selected `target_config_path` and `camera_config_path` in shared GUI state
- Integrates the M6h4a detector execution panel to read target-config from the
  shared state (removes the duplicate target-config text input from the detector
  section)

This prepares the workflow for M6h5 calibration run integration, where
`camera-calibrate` will need both `target-config` and `camera-config` paths.

---

## 2. New type

| Type | Fields |
|------|--------|
| `CameraWorkflowConfigState` | `target_config_path`, `camera_config_path`, `target_config_exists`, `camera_config_exists`, `target_config_status`, `camera_config_status`, `candidate_target_configs`, `candidate_camera_configs` |
| `ConfigCandidateSmokeResult` | `ok`, `sensor_yaml_found`, `target_config_count`, `camera_config_auto_selected`, `status`, `error` |

---

## 3. Config candidate inference rules

When a dataset scan completes (or when **Refresh candidates** is clicked), the
panel searches up to 4 ancestor directories of the data source path for YAML
files, with the following rules:

- `sensor.yaml` files are treated as camera-config candidates, not
  target-config candidates.
- All other `.yaml` files are target-config candidates.
- Candidates are sorted deterministically: keyword-bearing names first (files
  whose name contains `april`, `grid`, `checker`, `chess`, `target`), then
  alphabetically.

---

## 4. EuRoC sensor.yaml inference

For an EuRoC camera source at:
```
<DATASET_ROOT>/cam_checkerboard/mav0/cam0
```

- `sensor.yaml` is found at `<root>/sensor.yaml` (i.e., the cam0 directory).
- The camera config is **auto-selected** when the source type is EuRoC Camera.
- If the `sensor.yaml` contains a `resolution: [W, H]` field, the resolution
  is parsed and shown in the UI (e.g., `752 × 480 px`).

For an image_folder source:
- `sensor.yaml` is listed as a camera config candidate if found in the root dir.
- Auto-selection is not performed (only for EuRoC Camera).

---

## 5. Target-config candidate behavior

- Candidates are shown in a listbox.
- Click a candidate to select it, then click **Use selected target config**.
- If exactly one keyword-matching candidate exists in the search tree, it is
  auto-selected.
- The selected path is editable via the text input (for manual entry or
  path correction).
- File existence is checked and shown as green `exists` or orange
  `file not found`.

---

## 6. Camera-config candidate behavior

- Camera config candidates (sensor.yaml files found in the search path) are
  shown in a listbox.
- Click a candidate to select it, then click **Use selected camera config**.
- Alternatively, click **Use inferred sensor.yaml** to use the first candidate.
- For EuRoC sources, the first candidate is auto-selected.
- Resolution is parsed from `sensor.yaml` and shown in the UI.
- The camera-config path is used by the future `camera-calibrate` run (M6h5).

---

## 7. Detector integration

The M6h4a Target Detection section now reads `target_config_path` from the
shared `CameraWorkflowConfigState` instead of its own separate input field.

- If no target-config is selected: the detector section shows
  "Select a target-config YAML in Sensor / Target Config first."
- If a target-config is selected: the path is shown above the Run button and
  used in the command line.
- The `output_dir` and `checkerboard_profile` inputs remain in the detector
  section.

---

## 8. UI layout

In the Camera Calibration panel:

1. Data Source (M6h2)
2. Dataset Summary (M6h2)
3. Image Preview (M6h2)
4. Next Steps (placeholder)
5. **Sensor / Target Config** (M6h4b) ← new
6. Target Detection (M6h4a)
7. Target Observations (M6h3)
8. Coverage Guidance (M6h4)

---

## 9. Smoke commands

```bash
# EuRoC fixture: sensor.yaml found, target configs = 0 in fixture dir tree
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --camera-data-source tests/fixtures/euroc/euroc_camera_minimal/mav0/cam0 \
  --camera-data-source-format euroc_camera \
  --smoke-exit-after-config-load
# Expected: smoke-exit-after-config-load: ok (sensor_yaml=found target_configs=0)
```

---

## 10. Headless smoke results

```
--smoke-exit: ok                                              PASS
--open-artifacts --smoke-exit-after-load: ok                  PASS
--camera-data-source image_folder --smoke-exit-after-camera-load: ok  PASS
--target-observations checkerboard --smoke-exit-after-target-load: ok PASS
--target-observations checkerboard --smoke-exit-after-coverage: ok     PASS
--camera-data-source euroc_camera --smoke-exit-after-config-load: ok  PASS
  (sensor_yaml=found target_configs=0)
```

---

## 11. Manual GUI validation steps

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Navigate to **Camera Calibration**.
2. Set source type to **EuRoC Camera**, path to:
   `/home/point-3050/lemongrass/datasets/mscal/calibration_datasets/cam_checkerboard/mav0/cam0`
3. Click **Scan / Load Dataset**.
4. Scroll to **Sensor / Target Config**.
5. Verify `sensor.yaml` path is auto-filled in the camera-config input.
6. Verify resolution is shown (e.g., `752 × 480 px`).
7. Verify target-config candidates list shows `checkerboard_7x6.yaml` or similar.
8. Select the target config candidate and click **Use selected target config**.
9. Scroll to **Target Detection**.
10. Verify the selected target config path is shown (not a blank or warning).
11. Verify the command preview uses the selected target config.
12. Enter an output directory under `/tmp`.
13. Click **Run Target Detection**.
14. Verify detection runs and observations auto-load.
15. Confirm no crash.

If no display is available: document manual visual validation not performed.

---

## 12. Manual visual validation note

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates:
- Config candidate inference with EuRoC fixture (sensor.yaml found).
- All prior smokes unchanged.

Full interactive testing (candidate list, selection, auto-select, resolution
display, detector integration) requires a desktop session.

---

## 13. Known limitations

- **No target-config editor**: no in-GUI YAML editor or generator.
- **No target-config YAML generation**: the user must supply an existing file.
- **No deep YAML parsing**: target-config type/grid-size are not parsed; only
  file existence is verified.
- **Candidate search is filesystem-based**: searches up to 4 ancestor
  directories; does not recursively traverse sibling directories. Target configs
  in non-adjacent directories must be entered manually.
- **No file dialog**: no native folder/file picker; all paths are text inputs.
- **Detection is blocking**: the M6h4a detection still blocks the GUI (synchronous/blocking prototype).
- **No calibration run yet**: camera-calibrate is not wired. Camera config path
  is selected and validated but not yet used in any command.
- **No cancel/progress**: no progress bar for detection.

---

## 14. Next waves

| Wave | Goal |
|------|------|
| M6h5 | Camera calibration run integration — call `camera-calibrate` from GUI using selected configs |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
