# mscal vNext architecture (living document)

Short, current description of how vNext is built. Decisions with alternatives are in
`docs/adr/`. Requirements: *mscal v1 requirements baseline* (2026-10-16) as amended in the
2026-10-21/22 design discussion.

## Layers

| Layer | Library | Responsibility |
|---|---|---|
| core | `mscal_core` | `Result`/`Error`, IDs (ULID), hashes, time, crash-safe file IO, workspace lock |
| model | `mscal_model` | Versioned JSON records: Workspace, Sensor, Dataset, Task, Run, Validation, AdoptionEvent, ExternalParameterSet; outcome rules; slot keys |
| store | `mscal_store` | The only code touching workspace files: lock, immutable records, Run `.partial` → seal, recovery of unsealed runs as Aborted, adoption log (seq + CRC, torn last line quarantined) |
| data | `mscal_data` | Dataset readers (`euroc_asl`, `image_folder`, `kitti_raw`, IMU files), point-cloud scans, sampled-hash fingerprints over the files a reader uses |
| targets | `mscal_targets` | Checkerboard (one or two square sizes, ADR-0013) / AprilGrid / checkerboard-set configs (Kalibr YAML + JSON), object points, detectors (OpenCV, AprilRobotics apriltag with 1- or 2-bit tag borders; several checkerboards of unknown size per image after Geiger et al. 2012) |
| devices | `mscal_devices` | Data acquisition (ADR-0007, `docs/devices.md`): `Device` / `StreamSink` (plain types, no setters), `Recorder` (ASL + `capture.json`, one host-receive time base, device stamps beside it, counted drops), replay and simulated sources, hardware gates (all closed) |
| algorithms | `mscal_algorithms` | Algorithm/validator contracts and built-in registry: camera intrinsics (pinhole-radtan [+k3], pinhole-equi), IMU noise (Allan), camera–IMU rotation/time offset, LiDAR–camera (board planes) |
| engine | `mscal_engine` | Services for CLI and GUI: sensors, dataset import/check, tasks, runs (one solver, worker thread, cancel, preflight), validation, acceptance re-evaluation, adoption, status reasons, export (JSON, camchain YAML, OpenCV YAML, HTML) |

## Core model in one paragraph

A **Task** (kind, sensors, algorithm, settings, datasets, validation-data spec, acceptance
settings) is executed as a **Run**, which copies everything it used and is sealed (immutable)
when it finishes. A **Validation** evaluates a sealed Run with the algorithm's validator;
checks are Mandatory / Required / Optional / Advisory and the outcome is Passed / Failed /
Inconclusive / NotEvaluated. Adopting a Passed acceptance Validation appends an event that
makes the Run the **Active** result of its slot (kind + sensors). Validity reasons (Invalid,
Stale, Blocked by upstream, dataset changed) are computed from the records, never stored;
the Active pointer only moves on adoption.

An algorithm input binds the Active result of its slot, or an **ExternalParameterSet** the Task
names for it: a calibration not solved by mscal (vendor certificate, datasheet, document, prior
system, reference dataset), imported from a file with its source and frame conventions. It is
never a Run, never Active and cannot be adopted; Runs and exports record it as an external input.

## Ported from legacy

| vNext | From `legacy/m8h-final` |
|---|---|
| `targets` AprilGrid detector and object points | `backends/apriltag_detector`, `calibration/camera_intrinsics/src/aprilgrid_object_points.cpp` (corner convention unchanged) |
| `targets` checkerboard detector, Kalibr YAML parsing | `backends/opencv_detectors`, `backends/target_detection` |
| `data` EuRoC/ASL reader | idea of `adapters/euroc_camera` (rewritten) |
| `algorithms/imu_noise` Allan deviation and N/K/B fits | `backends/allan_variance` (MATLAB parity kept; unit conversions re-derived) |
| `tests/fixtures`, `references/matlab` | kept as is |

Rule: lower layers never depend on higher ones; no GUI framework below `apps/gui`.

## Build

- CMake ≥ 3.22, C++20 (GCC 11). Presets: `dev` (GUI on), `headless` (no Qt, -Werror),
  `release`. Use `scripts/dev.sh build|test|run`.
- Dependencies: system OpenCV 4, Eigen 3, yaml-cpp; nlohmann_json, CLI11, apriltag, GoogleTest and
  (optional, `MSCAL_WITH_CERES`) Ceres Solver from the system if found, else fetched at pinned
  releases (Ceres 2.2.0 built Eigen-only, no glog/SuiteSparse/LAPACK/CUDA).
- GUI: Qt Widgets 5.15 (the Jetson's version; Qt 6 also accepted).

## Status

| Stage | State |
|---|---|
| 0 Skeleton + core utilities | done |
| 1 Data model + workspace store | done |
| 2 Camera intrinsics end to end (engine + CLI) | done; evidence in `docs/evidence/camera_intrinsics.md` |
| 3 CLI end-to-end tests (synthetic always, real datasets when `MSCAL_DATASETS` is set) | done |
| 4 Qt Widgets GUI (`apps/gui`): status, sensors & datasets, tasks & runs, history | done (offscreen widget test; not yet used on the Jetson display) |
| 5 IMU noise (Allan variance), `.npy` / ASL / CSV IMU readers | done; evidence in `docs/evidence/imu_noise.md`; since 2026-12-17 missing samples are estimated and fail `rate_jitter` (`docs/evidence/imu_loss.md`) |
| 6a Input binding (algorithms declare sensor slots and upstream inputs; Runs copy the Active values) | done |
| 6b Camera–IMU rotation + time offset initialisation (`camera_imu_rotation`) | done on EuRoC and TUM-VI 1024 px; evidence in `docs/evidence/camera_imu.md` |
| 7a Multi-checkerboard detection (`checkerboard_set`), intrinsics from board sets | done; KITTI 13/13 boards |
| 7b KITTI raw reader (images, Velodyne `.bin`/`.txt`), stream kind `lidar` | done |
| 7c LiDAR–camera, target-based (`lidar_camera.target_planes` 1.5: free distance scale, equal boards, held-out normal check, optional board-normal rotation, advisory board outline; since 2026-12-11 boards posed only from corners within the validated area of use of the intrinsics, as camera–IMU; since 2026-12-16 the KI-2 translation sensitivity of the layout reported as Advisory information, with no threshold) | done on synthetic known answer; five KITTI calibration drives 1.72° / 16.6 cm mean from KITTI's reference (KITTI boards all at 5–8 m: rotation/translation trade-off not observable, KI-2/KI-3); evidence in `docs/evidence/lidar_camera.md` |
| 7d External parameter sets (`mscal params`; KITTI, Kalibr formats) as task inputs | done |
| 8 Camera–IMU full extrinsic (`camera_imu`: + translation by IMU pre-integration, linear) | done; EuRoC 10 mm, TUM-VI 1.4 mm from references; since 2026-12-11 (camera_imu 1.2, camera_imu_rotation 1.1) only corners within the validated area of use of the Active intrinsics are used (copied into the Run's input binding, run schema v2); external intrinsics or a declared area alone give Inconclusive (`docs/evidence/validation_cycle3.md`); since 2026-12-17 (camera_imu 1.3, camera_imu_rotation 1.2, lidar_imu 1.3) motion across an IMU gap is left out and `imu_support` is Required and `lever_arm_support` shown as Advisory (`docs/evidence/imu_loss.md`); since 2026-12-22 (camera_imu 1.4, camera_imu_rotation 1.3) each stream of an mscal recording is timed by its own clock where that runs (`docs/evidence/camera_imu_live.md`); later that day (camera_imu 1.5, camera_imu_rotation 1.4, camera_intrinsics 1.2, lidar_camera 1.6) how an AprilGrid is printed is decided by the fit of its corners (`docs/evidence/aprilgrid_print.md`) |
| 8b Camera–IMU nonlinear refinement (`refine = ceres`, option; Ceres 2.0/2.2) | done: synthetic 0.03° / 2 mm vs linear 0.2° / 20–80 mm; real data mixed (EuRoC/TUM-VI) → stays an option, linear is the default; evidence in `docs/evidence/camera_imu.md` |
| 9 LiDAR–IMU, motion-based (`lidar_imu.odometry_alignment` 1.1: LiDAR odometry with local map, rates + refined time shift, lever arm by pre-integration); ROS 1 bags converted offline (`scripts/convert`), LiDAR streams in the ASL layout | done on synthetic known answer (32-beam 30 s: 0.006° / 1.3 mm / 0.3 ms, validation Passed); Hilti 2021 0.14° / 32 mm from the provider calibration, validation Failed (the SLAM walk lacks rotation about every axis; odometry 1.8 % short vs Vicon, KI-4); evidence in `docs/evidence/lidar_imu.md` |
| 10 GUI calibration workflow (ADR-0006): capture window for camera intrinsics over replayed data (corners, X/Y/Size/Skew coverage, radial reach toward the image edge against the area of use with the extrapolated band (validator 1.2 `radial_coverage`, estimate from the image centre), declared area of use, accept/reject, Calibrate over the accepted frames) | first slice done (synthetic and EuRoC cam_april: 101 frames accepted, fx within 0.1 % of the full-recording result); kept as is until the owner has used it; workflow plan in the engine (`engine::plan_workflow`, `mscal workflow`): steps from the sensors and the algorithms' declared roles and inputs, order from the dependency graph, state and next action from the records; LiDAR steps carry a caution (accuracy not formally accepted, KI-2/3/4) into the plan, viewers and exports; GUI Workflow page (first tab: sensors, steps by stage, next-step button leading to the page that does it); result viewers per kind (`engine::result_evidence`, computed in memory from sealed runs: intrinsics residuals / per-view error / coverage / radial error / view overlays, Allan curves with fits, rate correlation and per-axis rotation, LiDAR trajectory, board table and distances; kind-specific quality hints and advice for failed checks); states and data suitability with one label on every surface, complete GUI flows tested (synthetic every commit, EuRoC/TUM-VI/KITTI/Hilti on demand), see `docs/evidence/gui_workflow.md`; live sources (native SDK) later, after owner approval |
| 11 System integration: calibration interchange (`docs/interchange.md`: Kalibr, OpenCV, ROS camera_info, KITTI, mscal JSON; every kind round-trips), rosbag2 → ASL conversion (`scripts/convert/rosbag2_camera_imu.py`), acquisition and native SDK architecture (ADR-0007, accepted 2026-10-28), device layer (`src/devices`, `mscal devices`, `mscal record`), timing requirements (`docs/timing.md`), recording review windows per kind over replay (`engine::ImuCaptureSession`, `engine::CameraImuCaptureSession`, `engine::LidarImuCaptureSession`, `engine::LidarCameraCaptureSession`) | interchange and conversion done (synthetic round trips, reference files); review windows for IMU noise (TUM-VI imu-static2), camera–IMU (EuRoC `imu_april`) LiDAR–IMU (Hilti) and LiDAR–camera (KITTI) done, figures checked against the runs' diagnostics, preflight guidance only; device layer offline part done (replay and simulated sources, Recorder, gates; synthetic tests); Basler adapter compiled behind `MSCAL_WITH_PYLON` (never run against hardware); hardware disabled; rig timing open |
