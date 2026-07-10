# Phase 1 Camera + IMU GUI demo checklist

A concise checklist for running the Phase 1 GUI demo. Full detail is in the
[operator guide](phase1_camera_imu_gui_operator_guide.md).

---

## Pre-demo validation

- [ ] `bash scripts/check_env.sh` reports no FAIL.
- [ ] `bash scripts/build_and_test.sh system-deps` passes.
- [ ] `cmake --build build/desktop-dev` succeeds.
- [ ] `./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit` prints `smoke-exit: ok`.
- [ ] Display available (native / WSLg / VNC / X11 with OpenGL), or fall back to headless.
- [ ] GUI launches with the fixed left sidebar and Home dashboard cards (M6j5 layout).

## Path entry (M6j6)

- [ ] Path rows show an editable field, **Browse…**, and (for outputs)
      **Use Default** with a status line below.
- [ ] **Browse…** opens a native dialog; **Cancel** keeps the previous value.
- [ ] Typing `~/mscal_test` resolves under `$HOME` (never a repo-local `./~`).
- [ ] **Use Default** fills `/tmp/mscal/<session>/…` without creating it.

## Camera demo steps

- [ ] Open **Camera Calibration** from the left sidebar.
- [ ] Load camera data source (Browse… folder chooser or typed path);
      image preview renders.
- [ ] Confirm sensor.yaml + target-config selected.
- [ ] Run target detection; `target_observations.yaml` auto-loads.
- [ ] Corner overlay appears; coverage guidance shown.
- [ ] Run Selection + Calibration; `artifacts.yaml` auto-loads.
- [ ] Review result / quality / residuals / calibration report.

## IMU demo steps

- [ ] Open **IMU Calibration** from the left sidebar.
- [ ] Load `tests/fixtures/imu_allan/matlab_reference_input.csv`.
- [ ] Raw gyro/accel six-axis preview renders.
- [ ] Set output directory; run IMU calibration.
- [ ] Allan artifacts auto-load.
- [ ] Gyro/accel Allan deviation curves render.
- [ ] Noise summary table shown.

## Reports / Export steps

- [ ] Open **Reports / Export** from the left sidebar.
- [ ] Camera artifact summary present.
- [ ] IMU artifact summary present.
- [ ] Set export directory; click **Generate Summary Package**.
- [ ] `unified_calibration_manifest.yaml` written.
- [ ] `unified_calibration_summary.md` written.

## Fallback headless demo (no display)

- [ ] `--smoke-exit` → `smoke-exit: ok`.
- [ ] `--imu-data-source … --smoke-exit-after-imu-load` → ok.
- [ ] `--imu-calibrate-input … --smoke-exit-after-imu-calibrate` → ok.
- [ ] `--unified-camera-artifacts examples/artifacts/camera_checkerboard_synthetic/artifacts.yaml --unified-imu-artifacts <dir> --unified-export-dir <dir> --smoke-exit-after-unified-export` → ok.

## Do-not-claim list

- [ ] Do not claim stereo calibration is implemented.
- [ ] Do not claim camera-IMU extrinsic calibration is implemented.
- [ ] Do not claim live streaming is implemented.
- [ ] Do not claim execution is asynchronous.
- [ ] Do not claim all real datasets are committed.
