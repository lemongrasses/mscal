# Known issues (open)

An issue stays here until its cause is found and fixed. "Could not reproduce" does not close one.

## Review 2026-12-11: what the existing data can still investigate

Data on the development PC: EuRoC, TUM-VI 512/1024 (with Kalibr references), five KITTI raw calibration drives
(with KITTI's references, which differ between days), Hilti 2021 UZH run 2 (Vicon prism) and LAB_Survey_2 (published
IMU ground truth). Not available: real rig recordings, near-and-far board scenes, the Koide set (download refused).

| Issue | Investigable with existing data? | What | Status |
|---|---|---|---|
| KI-4 odometry scale | **Yes** | LAB_Survey_2 ground truth had never been used | Done 2026-12-11: odometry ≈ 0.8 % long on LAB, not short; the IMU-specific part of trajectory_scale possibly the alphasense accelerometer (hypothesis; entry below) |
| KI-3 vertical offset | **Partly** | KITTI points carry no laser index, but the HDL-64E's upper and lower laser blocks are separable by elevation: fit the board planes from each block alone and see whether the vertical offset follows one block (laser elevation calibration) or both (method). Cannot decide against a better reference | Next |
| KI-2 one-depth boards | **Partly** | KITTI cannot provide near and far boards. A candidate check on the spread of board distances can be designed on synthetic scenes (known answer, near/far vs one depth) and confirmed to flag every KITTI scene; whether it is sufficient needs real near/far data | After KI-3 |
| KI-7 limitation (one-cell band) | No new question | The band errors are measured (cycle 2); the owner kept the band and the capture window now shows it | Closed for now (owner decision) |
| KI-7 downstream, LiDAR–camera | Yes | Apply the area of use as for camera–IMU | Done 2026-12-11 (addendum 5) |
| TUM-VI 512 camera–IMU (benchmark limitation, not a KI) | **Yes** | The detector finds too few consecutive frames at 512 px; the frames are there to improve detection on | Candidate after the above |

## KI-5 Intrinsics validation accepts calibrations from a single image — resolved 2026-10-29

- Seen: 2026-10-28, benchmark on b39b368 (`docs/evidence/benchmark.md`, reference-tool comparison).
  On the KITTI calibration drives (static scene) the duplicate-frame filter leaves one distinct image
  per camera; its 13 board views satisfy `min_views` (10), and results with cx −104 px, cy −84 px or
  fx +9.5 % from KITTI's reference pass validation (only the Advisory `focal_std_ratio` objects).
  Wrong intrinsics then give consistent but wrong LiDAR–camera extrinsics that also pass (10.9°, 44 cm).
- `min_views` counts board views, not distinct frames or poses. Open; no fix in the benchmark cycle.
- 2026-10-29: validator `camera_intrinsics.reprojection` 1.1.0 adds `independent_frames` (Mandatory, ≥ 10 distinct
  images), `pose_diversity` (Required, ≥ 5° tilt spread), `distortion_monotonic` (Required, invertible over the
  observed area) and Advisory `distortion_monotonic_corners` / `extrapolation_ratio`; `coverage_fraction` is
  Required. Results validated with 1.0 keep their status with a "validate again" notice.
- Regression (`docs/evidence/validation_cycle1.md`, re-validation of the 283 sealed benchmark runs): gross
  errors (> 10 px) passing validation 128 → 3; every KITTI single-image calibration rejected
  (`independent_frames`); no TUM-VI run newly rejected. The remaining 3 are KI-7.

## KI-7 Intrinsics: distortion used far beyond the data can still pass — resolved 2026-11-04 (limitation below)

- Seen: 2026-10-29 regression. Three TUM-VI 512 frame subsets (27–37 px model RMS against the reference,
  edges up to 240 px, reprojection 0.6–0.9 px) pass validator 1.1: their distortion is monotonic but
  extrapolated; only the Advisory `extrapolation_ratio` (1.62–1.71 > 1.5) flags them, and two moderate
  cases (4–8 px) sit at ≈ 1.51. Making it Required needs a principled threshold first (owner decision).
- Fix (validator 1.2, `benchmark_plan.md` addendum 2): the result is validated over an **area of use** (the
  lit image radius measured from the calibration images, or a radius the task declares). Required
  `radial_coverage`: corners of two frames + one grid cell must reach it; Required `distortion_monotonic`
  over all of it. Regression (`docs/evidence/validation_cycle2.md`): gross errors passing 3 → 0, false
  acceptance 118 → 13, false rejection 0; 88 good TUM-VI / EuRoC-k3 results are no longer validated for the
  whole image (they pass for a declared area of use).
- Limitation: within the one-cell band beyond the data the extrapolation error against the reference can
  still reach ≈ 10 px (TUM-VI 1024 subset1, 8 % of the image).
- Downstream (resolved 2026-12-11, `benchmark_plan.md` addendum 3): camera–IMU (camera_imu_rotation 1.1,
  camera_imu 1.2) leaves out corners beyond the validated area of use of its Active intrinsics, copied into
  the Run's input binding (run schema v2). A Required check `intrinsics_area_of_use` passes only for a
  validated area; external intrinsics or a radius declared on the camera–IMU task alone give Inconclusive
  (owner, 2026-12-11: a declared ROI is not a validated ROI). Re-adopting the intrinsics within another area
  makes the camera–IMU result stale. Evidence: `docs/evidence/validation_cycle3.md`.
- LiDAR–camera (resolved 2026-12-11, `benchmark_plan.md` addendum 5): `lidar_camera.target_planes` 1.4 poses each
  board from its corners within the same area; validator 1.4 has the same Required `intrinsics_area_of_use`
  (external intrinsics → Inconclusive), and results stay candidate results (KI-2/KI-3). Synthetic: narrowed to
  330 px, 40 corners and 2 of 9 boards left out, answer 0.27° / 0.4 cm; KITTI (external K_00) records "no
  validated area".
- Owner decisions (2026-12-11): the one-cell band stays (the capture window shows it as extrapolated, KI-7
  indicator); `extrapolation_ratio` stays Advisory until evidence supports a principled Required threshold.

## KI-6 IMU noise: random walk unstable across windows, unchecked — resolved (reporting) 2026-10-29

- Seen: 2026-10-28, benchmark on TUM-VI imu-static2: K is 0.10–2.34 of TUM's value across 9 h to 111 h
  windows (white noise N within ±2 % across the same windows). No check reports the instability.
- 2026-10-29: algorithm `imu_noise.allan` 1.1.0 records where K is read (τ, local slope, independent clusters) and
  K of each half (estimates unchanged); validator 1.1.0 adds Advisory `random_walk_slope`, `random_walk_clusters`,
  `random_walk_halves` and reports white noise and random walk separately (validation data, result viewer,
  `mscal validate`, `calibration.json`, comments in `imu.yaml`): random walk is "not established" unless all
  three pass on every axis. The K estimator is unchanged.
- Regression: estimates identical in 17 of 17 TUM-VI windows; white noise reliable in 17, random walk "not
  established" in 17 (too few clusters at the read point, halves up to 15× apart). An unstable K is now
  never reported as reliable; a better K estimate needs other data (much longer or a different method).

## KI-2 LiDAR–camera validation passes runs with large translation error on KITTI

- 2026-10-28 benchmark: confirmed on the hold-out cameras image_01..03 (51 passed runs outside 0.5° /
  5 cm, 12 failed runs inside it, the closest ones failing `normal_agreement` / `leave_one_board_out`).
  KITTI's references themselves differ by up to 1.0° / 6.8 cm between days.
- 2026-10-29 (owner: LiDAR results must not be represented as formally accuracy-accepted on the current checks):
  validation records of cautioned kinds (LiDAR–camera, LiDAR–IMU) carry `accuracy_acceptance: not_accepted`;
  outcome texts read "passed — checks only, accuracy not formally accepted" (CLI validate/history, GUI
  validations, viewer, HTML), "Checks passed — ready to adopt (accuracy not formally accepted)" before
  adoption, exports are `formal_checks_only` with `accuracy_acceptance` in calibration.json, a line in the KITTI
  txt and a comment in the YAML; the adopt dialog shows the limitation. Adoption and export stay possible
  (research use). Validation logic unchanged; the accuracy problem itself stays open.
- 2026-11-04 (owner: keep adoption for research and comparison, but separate candidate results from formal
  accuracy acceptance; never deliver them as formally accepted system results): one vocabulary on every
  surface: "candidate result: checks only, accuracy not formally accepted", "Adopted as candidate",
  export status `candidate` (calibration.json schema v3; v2 `formal_checks_only` still read),
  `accuracy_acceptance.result_class: candidate`, "CANDIDATE export" in the CLI and GUI.

- Seen: 2026-10-22, algorithm/validator 1.2.0, five KITTI raw calibration drives (reference-tool
  comparison, `docs/evidence/lidar_camera.md`). point_to_plane runs 15–24 cm from KITTI's
  reference pass acceptance (two of five drives per prior setting); 0058 passes or fails with the
  prior at the same error. Outcomes do not track the error for either method.
- The checks constrain residuals, scale and held-out normals, none of which sees a translation
  along the weakly constrained (vertical) direction.
- Cause (2026-10-22, displacement analysis): every KITTI board is 4.9–7.8 m away; rotation and
  translation trade off about that depth (candidates agree within 2–10 cm at the boards, differ by
  17–60 cm at 20 m). No check on these scenes can see the trade.
- The board-outline check is in as **Advisory** (1.3.0, owner decision); on KITTI it does not
  separate the candidates (reference itself +2–5 cm). Not a fix.
- Treat a Passed LiDAR–camera validation on scenes with boards at one depth as unverified. Next
  candidates: a check (or Required condition) on the spread of board distances, and real data
  with near and far boards.

## KI-3 Systematic vertical offset of point_to_plane on KITTI

- 2026-10-28 benchmark: negative on all 20 drive–camera pairs (hold-out cameras included), 12–22 cm on
  12 of them; smallest (1–6 cm) on drive 0119, the development drive.

- Mean dt y −15.7 cm over five drives against KITTI's reference; board_normals −1.1 cm. Not seen on
  synthetic data. Which one is right is undecided (the reference is a toolbox output). The
  board-outline re-run (2026-10-22, one drive at a time, ~250 MB) cannot decide it either: the
  candidates differ mainly by a rotation/translation trade at the board depth (see KI-2).

## KI-4 LiDAR odometry about 2 % short on real data (lidar_imu 1.1)

- 2026-10-29, second recording (Hilti LAB_Survey_2): trajectory scale from the accelerometer fit 0.98–0.99
  (UZH 0.93–0.98); the extrinsic agrees with the provider calibration within 0.18–0.44° / 6–25 mm on all three
  IMUs; not compared with the OptiTrack trajectory yet.
- Seen: 2026-10-23, Hilti 2021 UZH run 2, Ouster OS0-64, against Vicon (prism): displacement over
  1 s windows, median ratio 0.970 with scan-to-scan registration (1.0), 0.980 with a local map of
  10 scans (1.1). Synthetic scene: 0.994–1.002.
- Effect: the lever-arm fit sees a shortened trajectory (trajectory_scale, Required: 0.91 with 1.1).
- The local map removed part of it (the ring-pattern pull).
- Breakdown (2026-10-23, `scripts/hilti/odometry_vs_vicon.py`): by rotation over the 1 s window
  0.983 / 0.986 / 0.985 below 40 deg/s, **0.943 above 40 deg/s** (65 windows); by speed no trend
  (0.97–1.03). Best Vicon/LiDAR stamp alignment −50 ms, ratio 0.981 after it (time offset is not
  the cause). So: ~1.5 % independent of motion (range scale or the reference — unresolved) plus a
  larger shortfall in fast rotations (de-skew or registration during fast turns).
- lidar_imu 1.2 (four forward de-skew iterations; fixes fast rotation on synthetic data) did not
  change it: 0.978 overall, 0.929 above 40 deg/s. So the fast-rotation part is probably not
  de-skew; remaining suspects: the Vicon prism track during fast turns, range scale.
- 2026-12-11, LAB_Survey_2 against its published ground truth (`docs/evidence/lidar_imu.md`,
  `scripts/hilti/odometry_vs_groundtruth.py`): the odometry is ≈ 0.7–0.9 % **long** (1 s displacement ratio 1.007
  after the +40 ms stamp offset, 1.009 as stamped; rotation 1.008), not short; fast turns (> 40°/s) 0.98 as on UZH.
  trajectory_scale differs by IMU on the same odometry (alphasense 0.978, ADIS 0.992, Ouster 0.993): ADIS and Ouster
  match the 0.8 % odometry alone; the alphasense's further ≈ 1.4 % is possibly its accelerometer scale (hypothesis:
  fitted gravity 9.50 m/s², static |a| only ≈ 0.3 % below the ADIS). No single fixed range scale explains LAB (long)
  and UZH (short); the fast-rotation shortfall is in the odometry on both recordings.
- Next: a recording with calibration motion; look at fast-rotation windows. Option, not
  taken: de-skew with the gyro once rotation and time shift are known — it would feed the IMU into
  the LiDAR trajectory it is calibrated against, so it needs a separate check that it does not bias
  the result.

# Resolved

## KI-1 `Targets.CheckerboardDetectionOnRenderedImage` aborted under ASan with leak detection — resolved 2026-10-23

- Seen: 2026-10-22, `asan` preset, `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1`,
  `ctest -E Gui -j 8`. Result "Subprocess aborted" after 0.50 s; the run log was not kept with
  `--output-on-failure`, so the sanitizer message is unknown.
- Not reproduced since: the test alone with `--repeat until-fail:10`; non-GUI unit tests at `-j 16`
  x3; the original set (`-E Gui -j 8`, with the end-to-end tests) x3 — all passed.
- Not seen without leak detection (dev, headless, asan presets, CI).
- Suspects (unverified): a leak report from OpenCV's thread pool at exit under parallel load, or
  a resource limit under parallel load. The committed `asan` preset runs with `detect_leaks=0`.
- Next: when it happens again, keep the full output (`--output-on-failure`, `ASAN_OPTIONS` with
  `log_path=`). Re-check periodically with
  `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1:log_path=/tmp/asan ctest --test-dir build/asan -E Gui -j 8 --repeat until-fail:5`.
- Cause (2026-10-23, reproduced with `log_path`): LeakSanitizer "8208 byte(s) leaked in 2
  allocation(s)" from `operator new[]` inside `libtbb.so.2` (Intel TBB, OpenCV's parallel backend),
  still live at exit when TBB workers are being torn down — third-party, timing dependent, no mscal
  frame. Not an mscal leak.
- Fix: `tests/lsan.supp` (narrow: `libtbb.so`; plus the Qt offscreen platform's screen and fontconfig
  for the GUI tests, 656 bytes per test, no mscal frame), and the `asan` preset now runs **with** leak
  detection (`detect_leaks=1`, suppressions); GUI tests get full malloc stacks so the narrow
  suppressions match. Verified: full asan suite x3 at `-j 8` (the original setting), 89/89 each.
