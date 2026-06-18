# M6j2 — Presentation / demo script and operator guide

## 1. Branch / commit

Branch: `wave/phase1-m6j2-presentation-demo-guide`
Based on: `wave/phase1-m6j1-unified-camera-imu-demo-pass` (729600d)

## 2. Scope

Documentation-only wave. Adds an operator-facing demo guide and a concise demo
checklist for the completed Phase 1 Camera + IMU native GUI workflow (M6h–M6j1),
plus an E2E docs-presence test. No production code, schema, or calibration behavior
is changed.

## 3. Files added

- `docs/demo/phase1_camera_imu_gui_operator_guide.md`
- `docs/demo/phase1_camera_imu_gui_demo_checklist.md`
- `docs/manual_validation/runs/m6j2_presentation_demo_guide.md` (this file)
- `tests/e2e/e2e_phase1_camera_imu_demo_guide.py`

Files updated (cross-links / test registration):

- `README.md`
- `docs/native_gui_workbench.md`
- `docs/native_gui_calibration_workflow_design.md`
- `tests/CMakeLists.txt`

## 4. Demo guide summary

The operator guide covers:

1. Purpose — Camera intrinsics, IMU Allan, unified Reports / Export.
2. Build and launch (`check_env.sh`, `build_and_test.sh system-deps`,
   `cmake --build build/desktop-dev`, launch `mscal-gui`), plus display requirement.
3. Camera workflow demo — 11 GUI steps, local-only example dataset paths, committed
   synthetic fixtures.
4. IMU workflow demo — 8 GUI steps using `tests/fixtures/imu_allan/matlab_reference_input.csv`.
5. Reports / Export demo — generate `unified_calibration_manifest.yaml` and
   `unified_calibration_summary.md`.
6. Headless validation commands — `--smoke-exit`, IMU load/calibrate smokes, unified
   export smoke using `examples/artifacts/camera_checkerboard_synthetic/artifacts.yaml`.
7. Presentation script — 3–5 minute speaking outline.
8. Known limitations — blocking execution, no cancel/progress, no pipeline, no session
   persistence, no live streaming, no stereo, no camera-IMU extrinsics, local datasets.
9. Troubleshooting — display/GLFW, no observations, quality exit 3, IMU load, missing
   summary section, permission errors.
10. Do-not-claim list.

## 5. Checklist summary

The checklist provides pre-demo validation, Camera/IMU/Reports steps, a fallback
headless demo, and a do-not-claim list (no stereo, no camera-IMU extrinsics, no live
streaming, not asynchronous, not all datasets committed).

## 6. Validation commands

```bash
bash scripts/check_env.sh
ctest --test-dir build/system-deps --output-on-failure -R phase1_camera_imu_demo_guide
ctest --test-dir build/system-deps --output-on-failure -R native_gui_unified_camera_imu_demo
ctest --test-dir build/system-deps --output-on-failure -R native_gui_imu_calibration_execution
ctest --test-dir build/system-deps --output-on-failure -R native_gui_camera_calibration_run
ctest --test-dir build/system-deps --output-on-failure -R native_gui
bash scripts/build_and_test.sh system-deps
```

## 7. Known limitations

- Documentation only; no new GUI capability is added.
- Interactive visual validation requires an OpenGL-capable display; headless smokes
  validate the non-visual paths.
- Real EuRoC dataset paths are local examples and are not committed.

## 8. Suggested next wave

M7a1 — stereo / multi-camera calibration design.
