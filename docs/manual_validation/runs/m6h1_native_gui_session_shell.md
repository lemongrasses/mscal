# M6h1 — Native GUI session shell

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h1-native-gui-session-shell` |
| Base | `wave/phase1-m6h0-native-gui-calibration-workflow-architecture` (`958de34`) |
| Status | **Done** — session shell committed |

Related: [M6h0 architecture](../../../docs/native_gui_calibration_workflow_design.md),
[native GUI workbench](../../native_gui_workbench.md),
[M6g4 crash fix](m6g4_fix_gui_report_preview_child_crash.md).

---

## 1. Goal

Add a top-level navigation shell to the native GUI workbench that shifts the UX
from "open artifact bundle first" to "choose a calibration workflow first."
Existing artifact review remains fully accessible and unchanged.

---

## 2. Session shell modes

| Mode | Status |
|------|--------|
| Home / Session | Implemented — landing page with quick-select buttons |
| Camera Calibration | Placeholder — shows 8 stages, points to M6h2–M6h5 |
| IMU Calibration | Placeholder — shows 5 stages, points to M6i1–M6i3 |
| Existing Artifact Review | Implemented — full artifact review panel unchanged |
| Reports / Export | Placeholder — explains artifact contract, points to M6j1 |

Default mode on launch: **Home / Session**.

---

## 3. New types (`calibration_session.hpp`)

| Type | Kind |
|------|------|
| `CalibrationWorkflowMode` | enum class (Home, CameraCalibration, ImuCalibration, ArtifactReview, ReportsExport) |
| `CalibrationType` | enum class (None, CameraIntrinsics, ImuAllan, CameraImu, Stereo) |
| `WorkflowStageStatus` | enum class (NotStarted, Ready, InProgress, Complete, Blocked) |
| `CalibrationSession` | struct (session_name, calibration_type, active_mode, sensor_id, session_root, output_dir, artifact_bundle_paths, warnings) |

No file persistence in M6h1. The `CalibrationSession` struct is in-memory only.

---

## 4. Files changed

| File | Change |
|------|--------|
| `gui/workbench/calibration_session.hpp` | New — enum and struct types |
| `gui/workbench/workbench_shell.hpp` | Added `workbench_set_mode()` public API |
| `gui/workbench/workbench_shell.cpp` | Added `active_mode` to state, nav sidebar, 4 placeholder panels, mode dispatch in `render_frame()` |
| `apps/mscal_gui/main.cpp` | Consolidated `--open-artifacts` handling; sets ArtifactReview mode |
| `tests/e2e/e2e_native_gui_session_shell.py` | New — header/shell/doc needle + binary smoke checks |
| `tests/CMakeLists.txt` | Registered `e2e_native_gui_session_shell` |
| `docs/native_gui_workbench.md` | Added M6h1 section |
| `docs/native_gui_calibration_workflow_design.md` | Added M6h1 status |
| `README.md` | Added M6h1 cross-link |
| `docs/manual_validation/runs/m6h1_native_gui_session_shell.md` | This file |

---

## 5. How `--open-artifacts` maps to Existing Artifact Review

Previously, `--open-artifacts` only loaded the bundle for `--smoke-render-frames`
and had no effect on interactive launches.

In M6h1, when `--open-artifacts <path>` is given without a headless smoke flag:
1. `workbench_load_artifact_directory()` loads the artifact bundle.
2. `workbench_set_mode(ArtifactReview)` sets the active mode.
3. The render loop starts with Existing Artifact Review selected.

The `--smoke-exit-after-load` path is unchanged (exits before GLFW init).

---

## 6. Manual launch commands

```bash
# Default: starts at Home / Session
./build/desktop-dev/apps/mscal_gui/mscal-gui

# Open artifact and start at Existing Artifact Review
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic/artifacts.yaml
```

Interactive display requires X11 or Xvfb.

---

## 7. Smoke results

```
--smoke-exit:
  smoke-exit: ok                          PASS

--open-artifacts checkerboard --smoke-exit-after-load:
  smoke-exit-after-load: ok (type=camera-calibrate ...)   PASS

--open-artifacts aprilgrid --smoke-exit-after-load:
  smoke-exit-after-load: ok (type=camera-calibrate ...)   PASS
```

`--smoke-render-frames` requires Xvfb (not installed on this host); skips gracefully
in CI.

---

## 8. Validation

```
ctest --test-dir build/system-deps --output-on-failure -R gui    → 63/63 passed
bash scripts/build_and_test.sh system-deps                       → all passed
```

---

## 9. Known limitations

- Camera Calibration and IMU Calibration panels are placeholders; no backend
  execution is wired.
- No file persistence for `CalibrationSession`; in-memory only.
- Navigation sidebar is a floating ImGui window; no dock layout yet.
- Interactive visual validation requires X11 or Xvfb (not available on this SSH host).

---

## 10. Next waves

| Wave | Goal |
|------|------|
| M6h2 | Camera data source selector — image folder / EuRoC path input, basic image preview |
| M6h3 | Target detection preview — run detect-targets-debug, show detection overlay |
| M6h4 | Coverage guidance — show coverage grid, enable view selection |
| M6h5 | Calibration run integration — call camera-calibrate, show progress |
| M6i1 | IMU artifact contract audit — define GUI-side IMU bundle schema |
| M6i2 | IMU raw six-axis preview |
| M6i3 | Allan curve GUI — implot-based deviation curves |
| M6j1 | Unified dashboard and reports/export panel |
