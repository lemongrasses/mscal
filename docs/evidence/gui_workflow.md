# GUI workflow: tests and coverage (2026-10-23)

What the GUI workflow round (Workflow page, states, data suitability, result viewers) is tested with,
by kind of evidence. "Synthetic" = rendered or simulated data with a known answer, run on every commit.
"Dataset run" = real recordings under `MSCAL_DATASETS` (not in the repository). "Visual check" = a
person looked at screenshots of the real GUI.

## States: one label everywhere

The engine produces every state label (`engine::plan_workflow`, `describe_slot`, `describe_run`). The
Workflow page, Status tab, History run list, result viewer, `mscal status`, `mscal workflow` and exports
(`"state"` in `calibration.json`) render it; none builds its own text.

| State | When |
|---|---|
| Not started — create a task / run the task | suitable data, no task / never run |
| Needs data / Needs suitable data | no recording / recordings that cannot be used, each with the reason |
| Waiting for step N | a required upstream result is not adopted (or not valid) |
| Running | |
| Run failed | failed or not converged |
| Run cancelled / Run aborted | cancelled by the user / interrupted (found unsealed when the project was opened) |
| Not validated | succeeded, no acceptance validation under the current acceptance settings |
| Validation failed / Validation inconclusive | |
| Validated — ready to adopt | |
| Adopted / Adopted — accuracy not formally accepted | the second for kinds with a caution (LiDAR–camera, LiDAR–IMU: KI-2/3/4) |
| Outdated — upstream result changed / data changed or missing / acceptance settings changed / an earlier step is not valid | |

Data suitability uses hard facts only: an empty stream, or a measured quantity below the threshold of an
existing check (IMU noise `duration_s`, intrinsics `min_views`), taken from the task's acceptance settings
when a task exists. A length that cannot be told is not held against a recording.

## Automated tests

| Test | Evidence | What it shows |
|---|---|---|
| `test_workflow` (10) | synthetic | steps from sensors and declared inputs; order; empty streams and short recordings unsuitable with the reason; a task that lowers the duration threshold; cancelled/aborted not "failed"; failed step: ways forward, older passed run pointed out, "not now" moves the next step and survives reopening; outdated: upstream re-adopted (adopted and validated-not-adopted downstream, adopt blocked), upstream itself invalid, original re-adopted, external intrinsics input not waiting |
| `test_consistency` | synthetic + real CLI binary | plan, `mscal status` (with the LiDAR caution line), `mscal workflow --json` and CLI exports agree for adopted, adopted-with-caution and outdated results |
| `test_evidence` (4) | synthetic | result viewer content per kind; sealed run directory unchanged; failed checks with value, limit and advice; runs without artifacts still open |
| `test_gui` (7 automated, 3 manual: guide, screenshots) | synthetic | Workflow page Next button through one calibration; adopted LiDAR result shows the caution on the Workflow page, header and Status tab; existing page tests |
| `test_gui_flow` (8) | synthetic, real widgets | **empty workspace → add sensor → import (dialog) → create (prefilled) → run → validate → result viewer → adopt (dialog) → History → export → reopen → recording changed: "Check data" shows "Outdated — data changed or missing"**; wrong target (run failed, explained with the intrinsics checklist), formally stricter acceptance (validation failed, failed check with limit and advice shown, adopt dialog blocked), repeated runs; cancel (LiDAR–IMU) and an interrupted run (aborted after reopening); real synthetic LiDAR–camera run adopted with the caution, then outdated after recalibrating the intrinsics (Next button leads through the recalibration); external parameters through the import dialog (format `auto`, sensor slots follow the kind) used as the intrinsics input of a LiDAR–camera run; formally stricter acceptance on an adopted result ("Outdated — acceptance settings changed", Next "Run again"); IMU recording review (moving segment found, task over the segment at rest); camera–IMU recording review (Calibrate disabled until the weakest direction meets the check, task keeps the bound intrinsics input) |
| `test_imu_capture`, `test_camera_imu_capture` (2 + 2) | synthetic; dataset runs (gated on `MSCAL_DATASETS`) | IMU noise: longest segment at rest, task threshold used, TUM-VI imu-static2 long enough; camera–IMU: z-only rotation named as the weak direction and not enough, all axes enough, EuRoC `imu_april` enough |
| `e2e_cli_synthetic` | synthetic, CLI | `mscal workflow --json` state at every step of the CLI flow |
| `test_gui_datasets` (4, `MSCAL_GUI_DATASET_FLOWS=1`) | dataset runs, real widgets | see below |

### Dataset GUI flows

Run with `MSCAL_GUI_DATASET_FLOWS=1 MSCAL_DATASETS=… build/dev/bin/test_gui_datasets` (not on every
commit). Each flow is led by the Workflow page's Next button. Builds: EuRoC, KITTI and Hilti passed on the
build of commit 096f86a without its import-dialog change (they import through the engine, which that change
does not touch); TUM-VI, which imports through the dialog, passed on the final build of that commit.

| Dataset | Flow | Outcome | Time |
|---|---|---|---|
| EuRoC `cam_april`, `imu_april` | both folders imported through the dialog (default bindings) → intrinsics (AprilGrid) → camera–IMU through the recording review window (Calibrate enabled at the end of the replay) → result viewer → adopt → export | both adopted; IMU noise *Needs suitable data* ("imu0 has 72 s of data; … needs 2.0 h or more"), set to "not now", no next step left | 34 s |
| TUM-VI `dataset-calib-imu-static2.npy` | import through the dialog (file) → IMU noise through the recording review window → result viewer → adopt | suitable, validation passed, adopted | 37 s |
| KITTI 2011_09_26 drive 0119 | folder imported through the dialog (image_00 → camera, velodyne_points → LiDAR) → intrinsics (board set) adopted → LiDAR–camera (target copied from the same recording) | validation failed (distance scale, normal agreement: the documented single-shot-intrinsics effect), failed checks with advice, caution, adopt blocked, "not now" | 6 s |
| Hilti 2021 UZH run 2 (60 s window) | LiDAR–IMU | validation failed (KI-4), failed checks, trajectory plot, caution, adopt blocked | 283 s |

All four flows, with the review windows, passed again on the build of the camera–IMU review commit
(times above).

### Recording review windows

The approved intrinsics capture window's principles (replay with a slider, overlays on the data, bars
measured against the existing checks' thresholds, Calibrate enabled only when every bar meets its check)
carry over; each kind has its own indicators. A full bar means "this aspect meets its check", never "passed".

| Kind | Indicators | Real-data run |
|---|---|---|
| Camera intrinsics | corners, X/Y/size/skew coverage, accepted frames | EuRoC `cam_april` (guide run) |
| IMU noise | per-second accel/gyro plots, time at rest against `duration_s`, sample-rate jitter, gravity deviation | TUM-VI imu-static2: 111.4 h at rest at 199.4 Hz |
| Camera–IMU | target in view per frame, rotation rate per IMU axis and in the weakest direction against `rotational_excitation`, accelerometer change, camera/IMU overlap | EuRoC `imu_april`: target in 468 of 480 detected frames, weakest direction 0.52 rad/s (needs 0.20), overlap 71.9 s |

### Visual checks

EuRoC rig workspace (cam0, cam1, imu0), KITTI drive 0119, synthetic IMU noise and LiDAR–IMU
workspaces: Workflow page, Status, History and result viewers; the KITTI failed LiDAR–camera result shows
"Why it did not pass" with measured values and limits. Screenshots of EuRoC and KITTI stay local. Camera–IMU review window on EuRoC `imu_april` (end of the
replay: corners drawn, all bars at their check, Calibrate enabled), screenshot local.

## Sanitizers

ASan + LSan (`scripts/dev.sh build asan && scripts/dev.sh test asan`, leak detection on, Qt offscreen
suppressions in `tests/lsan.supp`): 134/134 passed (manual and dataset-gated tests skipped). The first run
found a heap-use-after-free in `describe_run` (a pointer into a temporary vector of validations, read after
the loop; reached from the History run list and the result viewer); fixed, and the affected GUI and
evidence tests pass under ASan. The review windows' tests (`GuiFlow`, `ImuCapture`, `CameraImuCapture`):
18/18 under ASan on the camera–IMU review commit.

## Not covered

- The intrinsics capture window on real data is exercised by the guide run only
  (`Gui.GuideFirstCalibration`), not by an assertion-based dataset test.
- Review windows for LiDAR–camera and LiDAR–IMU (not built yet).
- External parameter import of each format through the GUI dialog (the dialog is tested with a Kalibr file;
  every format is tested through the engine in `test_interchange`).
- Camera–IMU and LiDAR–IMU flows on TUM-VI 1024 and on the own Basler data (not yet recorded).
- Performance with many runs: the History run list asks for every run's state (each looks at the
  adopted slots); fine for tens of runs, not measured for hundreds.
- The real Jetson display, live cameras and the Basler SDK (hardware; not operated in this phase).
- GUI on ARM64: the emulated Jetson-like container (aarch64, NVIDIA OpenCV 4.8.0, `scripts/docker_check.sh`) builds and tests the headless preset only: 107/107 passed on 5b2d14c. The GUI build on ARM64 and the real Jetson are not covered.
