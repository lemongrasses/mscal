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
| Adopted / Adopted as candidate — accuracy not formally accepted | the second for kinds with a caution (LiDAR–camera, LiDAR–IMU: KI-2/3/4) |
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
| `test_gui_flow` (10) | synthetic, real widgets | **empty workspace → add sensor → import (dialog) → create (prefilled) → run → validate → result viewer → adopt (dialog) → History → export → reopen → recording changed: "Check data" shows "Outdated — data changed or missing"**; wrong target (run failed, explained with the intrinsics checklist), formally stricter acceptance (validation failed, failed check with limit and advice shown, adopt dialog blocked), repeated runs; cancel (LiDAR–IMU) and an interrupted run (aborted after reopening); real synthetic LiDAR–camera run adopted with the caution, then outdated after recalibrating the intrinsics (Next button leads through the recalibration); external parameters through the import dialog (format `auto`, sensor slots follow the kind) used as the intrinsics input of a LiDAR–camera run; formally stricter acceptance on an adopted result ("Outdated — acceptance settings changed", Next "Run again"); IMU recording review (moving segment found, task over the segment at rest); camera–IMU recording review (Calibrate disabled until the weakest direction meets the check, task keeps the bound intrinsics input); LiDAR–IMU recording review (rotation about z only: x/y named, Calibrate disabled; all axes: enabled at the end, task created; the KI-4 caution shown in the window); LiDAR–camera recording review (Calibrate disabled until every frame the run searches is seen, then the window's frame and board count equal the run's `camera_frame` and `boards_detected`; LiDAR drawn in under the default prior; KI-2 caution) |
| `test_imu_capture`, `test_camera_imu_capture` (2 + 2), `LidarImuE2E` (review part) | synthetic; dataset runs (gated on `MSCAL_DATASETS`) | IMU noise: longest segment at rest, task threshold used, TUM-VI imu-static2 long enough; camera–IMU: z-only rotation named as the weak direction and not enough, all axes enough, EuRoC `imu_april` enough; LiDAR–IMU: the review's figures against the synthetic run's diagnostics (angular acceleration identical, weakest rotation 0.396 vs 0.413 rad/s), single-axis recording not enough |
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
| KITTI (LiDAR–camera part) | through the recording review window: frame 1 of 17, 13 boards posed at 5.0–7.7 m, camera normal diversity 0.50; the run used the same frame and 13 detected boards, 11 with LiDAR points, diversity 0.34 | full bars, still validation failed (distance scale, normal agreement): the window's indicators are preflight guidance | 14 s |
| Hilti 2021 UZH run 2 (60 s window) | LiDAR–IMU through the recording review window: weakest rotation 0.17 rad/s (needs 0.20; x axis 0.18), so Calibrate stays disabled and the task is created from the form | validation failed (KI-4; and the rotation excitation the window showed), failed checks, trajectory plot, caution, adopt blocked | 278 s |

All four flows, with the review windows, passed on the build of the LiDAR–IMU review commit (times above);
EuRoC, TUM-VI and KITTI again on the LiDAR–camera review commit (the Hilti window there only gained the preflight note).

### Recording review windows

The approved intrinsics capture window's principles (replay with a slider, overlays on the data, bars
measured against the existing checks' thresholds, Calibrate enabled only when every bar meets its check)
carry over; each kind has its own indicators. A full bar means "this aspect meets its check", never "passed".

| Kind | Indicators | Real-data run |
|---|---|---|
| Camera intrinsics | corners, X/Y/size/skew coverage, accepted frames | EuRoC `cam_april` (guide run) |
| IMU noise | per-second accel/gyro plots, time at rest against `duration_s`, sample-rate jitter, gravity deviation | TUM-VI imu-static2: 111.4 h at rest at 199.4 Hz |
| Camera–IMU | target in view per frame, rotation rate per IMU axis and in the weakest direction against `rotational_excitation`, accelerometer change, camera/IMU overlap | EuRoC `imu_april`: target in 468 of 480 detected frames, weakest direction 0.52 rad/s (needs 0.20), overlap 71.9 s |
| LiDAR–IMU | each scan from above (colour = height), rotation between scans per IMU axis and in the weakest direction against `rotational_excitation`, angular acceleration against `angular_acceleration_excitation`, scan pairs against the run's 50, the KI-4 caution | Hilti UZH run 2 (60 s): weakest 0.17 rad/s (needs 0.20), angular acceleration 0.81 rad/s², 597 pairs |
| LiDAR–camera | camera image with each board's corners (posed or not) and the nearest LiDAR scan under the coarse prior `initial_T_cam_lidar`; boards posed in the frame the run would use against `board_planes`, their camera normal diversity against `normal_diversity`, frames the run searches looked at; the KI-2/KI-3 caution | KITTI drive 0119: 13 boards, diversity 0.50 |

Agreement with the run (the same statistic, computed before solving):

| Kind | Recording | Window | Run | Why they differ |
|---|---|---|---|---|
| Camera–IMU | EuRoC `imu_april` | 0.517 rad/s | 0.478 rad/s | the run leaves out pose pairs whose camera rotation disagrees with the gyro (kept 1241 of 1401) and removes the gyro bias; the window says so when within 15 % of the check |
| LiDAR–IMU rotation | synthetic / Hilti | 0.396 / 0.167 rad/s | 0.413 / 0.166 rad/s | the run uses registered scan pairs only, inliers, bias removed |
| LiDAR–camera frame / boards detected | synthetic / KITTI | frame 0, 13 boards (KITTI) | same frame, same boards | equal by construction (the run's own detection, PnP and frame choice) |
| LiDAR–camera boards / diversity | KITTI | 13 posed, 0.50 | 11 with LiDAR points, 0.34 | the window sees only the camera: upper bounds |
| LiDAR–IMU angular acceleration | synthetic / Hilti | 0.605 / 0.811 rad/s² | 0.605 / 0.811 rad/s² | same samples, same computation (`GyroSeries`) |

Every review window says so in the window: "Preflight guidance: a full bar means the recording meets what that
check needs as input, not that the calibration will pass or is accurate." The tests hold these with regression guards (camera–IMU and LiDAR–IMU rotation 15 % on real data, 5 % synthetic;
angular acceleration 1e-6 relative).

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
18/18 under ASan on the camera–IMU review commit; with the LiDAR–IMU review (`GuiFlow`, `ImuCapture`,
`CameraImuCapture`, `LidarImuE2E`): 15/15 under ASan; with the LiDAR–camera review (`GuiFlow`, `Capture`): 20/20.

## Not covered

- The intrinsics capture window on real data is exercised by the guide run only
  (`Gui.GuideFirstCalibration`), not by an assertion-based dataset test.
- What the review windows cannot see: whether LiDAR odometry follows the scans (LiDAR–IMU) or which boards the
  LiDAR sees (LiDAR–camera), and none of the post-solve checks.
- External parameter import of each format through the GUI dialog (the dialog is tested with a Kalibr file;
  every format is tested through the engine in `test_interchange`).
- Camera–IMU and LiDAR–IMU flows on TUM-VI 1024 and on the own Basler data (not yet recorded).
- Performance with many runs: the History run list asks for every run's state (each looks at the
  adopted slots); fine for tens of runs, not measured for hundreds.
- The real Jetson display, live cameras and the Basler SDK (hardware; not operated in this phase).
- GUI on ARM64: the emulated Jetson-like container (aarch64, NVIDIA OpenCV 4.8.0, `scripts/docker_check.sh`) builds and tests the headless preset only. The GUI build on ARM64 and the real Jetson are not covered.

## ARM64 (emulated)

`scripts/docker_check.sh` builds and tests a `git archive` snapshot of HEAD in the Jetson-like image under
QEMU (emulated, not a Jetson). Results apply to the named commit only.

| Commit | Build | Tests | Notes |
|---|---|---|---|
| d47f554 | full rebuild, 956 s | 118/118 passed (6 dataset tests skipped: no data in the container) | first bounded run; includes the four review windows |
| 2168c35 | stopped at 120 s on purpose | — | `MSCAL_CHECK_TIMEOUT_S=120`: the container ended itself (exit 124), the summary was published by the trap, the container was removed |
| 1bb1bf2 | full rebuild, 1028 s | 125/125 passed (6 dataset tests skipped) | includes the device layer (`Devices.*`); pylon adapter not built (option off); container exited 0 and was removed |

Earlier results (107/107 on 5b2d14c; a run on the code of 1076834 whose 118 tests passed at 14:53 UTC on
Oct 23 but which never wrote its summary and stayed up for four days) do not verify later commits. The
cause of that hang was not determined: the tests had finished and the final copy step never ran. The
check is now bounded instead: detached named container with `--init`, CPU / memory / process limits, a
hard time limit inside the container, a host-side wait with timeout, `docker logs` saved, the container
always removed, `ctest --timeout` per test, results written from a trap.
