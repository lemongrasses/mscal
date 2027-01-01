# LiDAR–IMU (motion-based) — evidence log

## Data path (offline conversion, owner decision)

ROS 1 bags are converted outside mscal by `scripts/convert/rosbag1_lidar_imu.py` (needs the
`rosbags` Python package, which reads the bz2/lz4 chunks) into the EuRoC-ASL layout:
`mav0/<imu>/data.csv`, `mav0/<lidar>/data.csv` + `data/<ns>.xyzit` (float32 x y z intensity t, t in
seconds after the scan timestamp), `sequence.json` (bag, sha256, topics, frame ids, window). Points
stay in the message frame. The time of each point comes from the cloud's field `t` or `time`; a cloud with
neither needs the option for the column number (time = column / columns per turn × sweep time) or the one
that asks for 0, otherwise the converter stops and writes nothing. The `euroc_asl` reader treats a stream whose files are point clouds as a
LiDAR stream.

Hilti SLAM Challenge 2021 `UZH_Tracking_Area_Run_2.bag` (CC BY-NC-SA, outside the repository),
inspected before conversion: Ouster `/os_cloud_node/points` 64 × 2048 in frame `os_sensor`, per-point
`t` uint32 ns from 0 to 99.8 ms after the header stamp (stamp = start of the sweep);
`/alphasense/imu` 199.8 Hz (`imu_sensor_frame`), `/os_cloud_node/imu` 100 Hz (`os_imu`),
`/alphasense/imu_adis` 817 Hz. 60 s window from 10 s: 600 scans, 910 MB, import 0.56 s / 55 MB.

**calibration.yaml convention (real-data check).** Ouster IMU vs alphasense IMU from their
angular velocities (independent quick check, |w| correlation + Kabsch): time offset −1.0 ms,
correlation 0.9994, rotation ≈ 180° about x. Against the yaml's `os_imu` entry read as the child's
pose in its parent (ROS tf, p_imu = R p_os_imu): 0.17°; read as the inverse: 0.56°; quaternions are
x y z w. The Ouster points are in `os_sensor`, child of `os_lidar` (identity rotation, z −0.036 m),
so the reference LiDAR pose is T_imu_os_sensor = T_imu_os_lidar · T_os_lidar_os_sensor.

## Algorithm `lidar_imu.odometry_alignment` 1.2.0 (kind `lidar_imu`)

Conventions: `T_lidar_imu`: p_lidar = R p_imu + t (`T_imu_lidar` is its inverse, the LiDAR pose in
the IMU frame); `timeshift_lidar_imu_s`: t_imu = t_lidar + shift.

1. LiDAR odometry, independent of the IMU: each scan registered to the previous one by point-to-plane
   Gauss–Newton (Huber) on plane cells (0.6 m voxel hash; cells must be planar *and* spread in two
   directions — a single scan ring is a line), source = 0.25 m voxel centroids. De-skew with the
   per-point times: the first pass at constant velocity from the scan's own pair (lags the sweep by
   one period), passes 2–3 along the previous pass's trajectory. Scan 0 is re-de-skewed once the
   first pair's motion is known. Since 1.1.0 the refinement passes register each scan to a local map
   of the last 10 de-skewed scans in the world frame (0.1 m voxel centroids; `map_scans`), not to the
   previous scan alone. Since 1.2.0 the forward pass iterates de-skew and registration four times
   per scan (it was two): under strong angular acceleration the constant-velocity start otherwise
   leads the refinement passes into wrong solutions (synthetic, 3x rotation speed ~140 deg/s:
   worst pair 4.4 deg -> 1.3 deg, path length 1.145 -> 1.018; starting the refinement from the
   true trajectory gives 1.2 deg / 1.006, so the start was the main cause). Scans are read one at
   a time per pass.
2. Rates from consecutive registered poses (failed pairs skipped); time shift by |w| correlation,
   then refined with the full angular velocity (`refine_shift`: vector residual with R and the gyro
   bias fixed, re-estimated at the best shift); rotation and gyro bias by Kabsch with outlier
   rejection. Same on each half.
3. Lever arm, gravity and accelerometer bias by linear IMU pre-integration between LiDAR poses
   0.5 s apart (the camera–IMU estimator with the LiDAR in place of the camera); free-scale fit as a
   diagnostic; each half.

Validator `lidar_imu.checks` 1.0.0: Mandatory — rotation-rate excitation ≥ 0.2 rad/s (smallest
axis), angular-acceleration excitation ≥ 0.2 rad/s² (lever arm), |w| correlation peak ≥ 0.9;
Required — rate residual ≤ 0.05 rad/s, failed odometry pairs ≤ 5 %, |‖g‖ − 9.81| ≤ 0.1 m/s²,
|1 − trajectory scale| ≤ 3 %, halves: rotation ≤ 1°, time shift ≤ 5 ms, translation ≤ 3 cm;
Optional — accelerometer residual ≤ 0.1 m/s; Advisory — translation std ≤ 1 cm, time-shift margin.
Parameter uncertainty never decides the outcome (requirements 4.12.13).

## 1.4.0: matching with the surroundings, a choice on trial (KI-52)

`odometry_map = surroundings`; `last_scans` stays the usual way and calculates as before. Judged 2026-12-25 on 60 clean and 72 faulty simulated recordings
and two public real ones: `research/lidar_imu/RESULTS_LANDING.md`. *Synthetic:* with quick turning 1.5 mm off in the middle (5.9 at most) against 75 (136) mm.
*Real:* the mounting is not confirmed (19 to 37 mm from the provider's). A run says which way it used and that it is on trial.

## 1.4.1, checks 1.3.0: the LiDAR's turning against the gyro's, advisory (KI-38, KI-52)

The odometry does not use the gyro, so the gyro can tell where a path that fits everywhere is wrong. Three rows, for both ways of the odometry, that decide nothing: the share of the gyro's turning that the
path shows (0.98 to 1.02), the largest step off (1°), the drift over 10 s (0.5° beyond 1 % of the turning). Limits and reasons: `research/lidar_imu/GYRO_CHECK.md`. The result is calculated as before.
How often a row speaks, on the program of 1.4.1 (*synthetic*, 60 recordings, seeds 341 to 350; right = within 1°, 3 cm and 5 ms):

| | Right results: a row speaks | Wrong results: a row speaks | Passed, wrong and silent |
|---|---|---|---|
| Usual way, quick turning (step 2) | 3 of 3 | 27 of 27, among them all 7 that pass | 0 |
| Usual way, step 3's turning | 0 of 21 | 0 of 9 (none passes: the scale check) | 0 |
| `surroundings`, step 2 | 0 of 30 | none wrong | 0 |
| `surroundings`, step 3 | 0 of 30 | none wrong | 0 |

*Real*, Hilti with `surroundings`: a row speaks in 1 of 6 runs (UZH run 2, third IMU: drift 0.54°). Whether those results are right is not known.
A row that is silent proves nothing: a path of the wrong length and a steady drift are not seen. A run made before 1.4.1 says "skipped". The number is stored in the run's diagnostics (`against_gyro`).

## 1.4.2: a recording that begins within a sweep (KI-67)

`surroundings` only. The middle of the sweep comes from up to nine scans and no longer from the first alone. *Synthetic*, first scan cut short, 8 recordings: within 0.4 mm of the whole recording's result, up to 9.4 mm before.
Whole recordings and the usual way are calculated as before. Rule and results: `research/lidar_imu/SWEEP_MIDDLE.md`, `RESULTS_SWEEP_MIDDLE.md`.

## Synthetic known answer (`test_lidar_imu`)

Room 12 × 8 × 4 m with four boxes; smooth trajectory exciting all rotation axes; IMU 400 Hz with
biases and noise (gyro 1e-3 rad/s, accel 1e-2 m/s² per sample); spinning LiDAR 10 Hz, ±25°
elevation, every point ray-cast at its own firing time (1 cm range noise); Ouster-like mount
(≈180° about x + 5.6°), t_il = (0.05, −0.03, 0.12) m; LiDAR clock 15 ms behind the IMU.

| case | rotation | translation | time shift (true 15.0 ms) | validation |
|---|---|---|---|---|
| estimator on the *true* LiDAR poses (16 s) | 0.011° | — | 15.03 ms | — |
| 16 beams × 512, 16 s | 0.11° | 47 mm | 16.6 ms | Failed (scale, halves) |
| 32 × 1024, 30 s, 1 odometry pass | 0.083° | 48 mm | 13.0 ms | Failed |
| 32 × 1024, 30 s, 2 passes | 0.035° | 9.9 mm | 13.7 ms | Failed (halves 33.5 mm) |
| 32 × 1024, 30 s, 3 passes, scan-to-scan (1.0.0) | 0.033° | 10.0 mm | 14.1 ms | Passed |
| 32 × 1024, 30 s, 3 passes, local map of 5 scans | 0.010° | 3.5 mm | 14.4 ms | Passed |
| 32 × 1024, 30 s, 3 passes, local map of 10 (1.1.0) | 0.006° | 1.3 mm | 14.7 ms | Passed |
| **same, 1.2.0 (four forward iterations; test)** | **0.007°** | **1.6 mm** | **14.7 ms** | **Passed** |
| 32 × 1024, 60 s, 2 passes | 0.010° | 9.1 mm | 13.7 ms | Passed |
| rotation about one axis only | — | — | — | Failed (rotational excitation) |

Findings: the |w| correlation alone was 2.9 ms off even on true poses (broad peak for smooth
motion); the vector refinement fixes the estimator (15.03 ms). With odometry poses the remaining
errors are noise-limited by the odometry (rates ≈ 0.012 rad/s, positions ≈ 3 mm per pair) and by
de-skew convergence; a sparse 16-beam scan over 16 s leaves the lever arm to ≈ 4 cm and validation
fails it, as it should.

**Correction 2026-12-25 (KI-60):** the 2.9 ms came from the scene and not from a broad peak. Its gyro read zero whenever
the rig turned slower than 0.5 rad/s. With the gyro put right the correlation alone is 0.08 ms off on the true poses and
0.14 ms with odometry poses. All rows of the table were made with the old scene. The test's own case (32 × 1024, 30 s) with
the program of today:

| Scene's gyro | rotation | translation | time shift (true 15.0 ms) | validation |
|---|---|---|---|---|
| as it was | 0.007° | 1.75 mm | 14.65 ms | Passed |
| put right | 0.006° | 2.73 mm | 14.69 ms | Passed |

Regression guards in `RecoversKnownExtrinsicAndTimeOffset`: rotation < 0.05°, translation < 10 mm,
|Δshift| < 1.5 ms, outcome Passed, adopted and exported (`lidar_imu.yaml`).

## Hilti 2021 UZH tracking area run 2 (reference-tool comparison, 2026-10-23)

60 s window, Ouster vs each IMU, defaults (`scripts/hilti/compare_lidar_imu.py`):

| | rotation vs calibration.yaml | translation | time shift | validation |
|---|---|---|---|---|
| Ouster – alphasense IMU, 1.0.0 (scan-to-scan) | 0.35° | 162 mm off | +16.4 ms | **Failed** |
| Ouster – Ouster IMU, 1.0.0 | 0.26° | 195 mm off | +17.5 ms | **Failed** |
| Ouster – alphasense IMU, 1.1.0 (local map) | 0.14° | 32 mm off | +15.8 ms | **Failed** |
| Ouster – Ouster IMU, 1.1.0 | 0.25° | 55 mm off | +16.4 ms | **Failed** |
| **Ouster – alphasense IMU, 1.2.0** | **0.13°** | **16.8 mm off** | +11.0 ms | **Failed** |
| **Ouster – Ouster IMU, 1.2.0** | **0.24°** | **21.8 mm off** | +12.0 ms | **Failed** |

(The 1.2.0 Hilti runs were made before the version bump, so their run records say 1.1.0; the code was
1.2.0's.) With 1.2.0 the halves agree on the time shift within 0.37 ms (1.1.0: 1.8 ms); trajectory scale
0.947, accelerometer residual 0.047 m/s. calibration.yaml gives no time offset to compare with.

1.1.0 also moved gravity from 8.74 to 9.56 m/s², trajectory scale from 0.86 to 0.91 and the halves'
translation difference from 23 cm to 2.1 cm.

- Rotation agrees with the provider's calibration within 0.3°; the two time shifts differ by
  1.1 ms, matching the −1.0 ms between the two IMUs found independently.
- The recording is a SLAM walk, not a calibration motion: rotation-rate excitation 0.16–0.17 rad/s on
  the weakest axis (Mandatory ≥ 0.2 fails); with 1.1.0 also gravity (9.56 m/s²), trajectory scale
  (0.91) and the rate residual (0.062 rad/s) fail. The validation does not pass a result this
  recording cannot support.
- Runtime 277 s / 67 MB (1.0.0), 206 s / 96 MB (1.1.0) for 600 Ouster scans × 3 passes.
- *Superseded 2026-12-15 (last section): wrong tracked point.* **Odometry vs Vicon** (`/vicon/phasma`, taken as the prism;
  the odometry is turned into a prism trajectory with /tf_static imu → prism and the yaml's LiDAR
  pose): displacement over 1 s windows, median ratio odometry / Vicon (508 windows > 0.2 m):
  1.0.0 scan-to-scan ≈ 0.970 (LiDAR origin vs prism, before the prism correction), 1.1.0 local map
  **0.980** (prism-exact, median |difference| 40 mm). Still about 2 % short on real data (synthetic:
  0.994–1.002); `docs/known-issues.md` KI-4.

## Hilti 2021 LAB_Survey_2 against the published ground truth (2026-12-11, KI-4) — superseded

**The numbers and the reading of this section are superseded by the next one.** The ground-truth file interleaves two
copies of one trajectory, stamped about 35 ms apart; this comparison mixed them. Kept as the record of what was reported.

`odometry_vs_groundtruth.py` (removed 2026-12-15) compared the LiDAR odometry of the cycle-1 lidar_imu 1.2 runs
(`~/mscal_bench/cycle1_lab`, whole recording, 135.5 s, 1357 scans) with `ground_truth/LAB_Survey_2_imu.txt`
(the published trajectory of the alphasense IMU frame, 100 Hz). The odometry is moved to the IMU with the
provider calibration; displacement norms and rotation angles over 1 s windows are compared (no world
alignment needed).

The odometry times of each run are relative to its own IMU stream's first sample (`--origin-ns` per run: imu0
1629728522001137600, imu1 1629728522037356078, imu2 1629728521956291691); the odometry itself is the same in the
three runs (path 41.45 m), so the comparison is one comparison, repeated:

| Run (IMU) | Displacement ratio odometry / ground truth, as stamped: median (IQR), n | After the best time offset | Rotation ratio (> 5°) | trajectory_scale of the run |
|---|---|---|---|---|
| alphasense `imu` | 1.0091 (0.986–1.031), 752 | 1.0070 at +40 ms | 1.0078 | 0.978 |
| Ouster `os_imu` | 1.0090 (0.987–1.031), 752 | 1.0070 at +40 ms | 1.0080 | 0.993 |
| ADIS `imu_adis` | 1.0091 (0.987–1.031), 752 | 1.0070 at +40 ms | 1.0078 | 0.992 |

The best offset (+40 ms, speed correlation 0.966) is one offset between the LiDAR stamps and the ground-truth stamps.
By window rotation the ratio is 1.010–1.016 below 40°/s and 0.98 above; by speed no trend (0.98–1.02).

Reading (reference comparison; the ground truth is the provider's, accuracy not stated here):
- On this recording the LiDAR odometry is **not short**: it is ≈ 0.7–0.9 % long against the ground truth. UZH run 2
  (same LiDAR model) gave 1.5–3 % short against the Vicon prism, so no single fixed range scale explains both
  recordings; a range-scale component on either recording is not excluded by this.
- trajectory_scale ≈ 1 / 1.008 = 0.992 is what a 0.8 % long odometry gives with a correct accelerometer: the ADIS and
  Ouster IMUs (0.992, 0.993) fit that. The alphasense IMU (0.978) needs a further ≈ 1.4 %; an accelerometer scale
  of that IMU is a hypothesis (its fitted gravity 9.50 m/s² supports it; its static |a| at the start, 9.73–9.77
  m/s², differs from the ADIS's by only ≈ 0.3 %), not established.
- The smaller ratio in fast rotations (0.98 above 40°/s) is seen here too, as on UZH: that part is in the
  odometry during fast turns, not in the reference.

## LiDAR odometry scale: corrected baseline (reference comparison, 2026-12-15, KI-4)

Method, checks and reading were fixed before the numbers (`benchmark_plan.md`, addendum 6 and amendment 6a). No algorithm
change. `scripts/hilti/odometry_scale.py` replaces `odometry_vs_vicon.py` and `odometry_vs_groundtruth.py`. lidar_imu 1.2
at `6ce4991`, whole recordings; the trajectories are bit-identical to the sealed 1.2.0 runs.

Self-test (known scale 0.98 and 1.00, 35 ms offset, noise, drift, on both references): scale within 0.0002, offset within
1.1 ms. Scale = odometry length / reference length, 10 s windows:

| Recording, reference point | Scale (95 % interval) | 5 s / 20 s windows | Time offset | Residual RMS | Above / below 40°/s |
|---|---|---|---|---|---|
| LAB_Survey_2, IMU, repeated series | 0.9970 (0.9905–1.0096), 12 windows | 1.0025 / 0.9992 | −36.7 ms | 16.9 mm | 0.9909 / 1.0030 |
| LAB_Survey_2, IMU, single series | 0.9970 (0.9906–1.0097) | 1.0026 / 0.9993 | −3.4 ms | 17.0 mm | 0.9908 / 1.0033 |
| UZH run 2, prism | 0.9783 (0.9717–0.9836), 7 windows | 0.9746 / 0.9752 | −50.9 ms | 52.0 mm | 0.9264 / 0.9780 |
| **UZH run 2, `optitrack_marker`** | **0.9818 (0.9766–0.9882)** | 0.9803 / 0.9787 | −23.2 ms | 26.8 mm | 0.9726 / 0.9818 |
| UZH run 2, fitted point | 0.9834 (0.9817–0.9856) | 0.9827 / 0.9795 | −17.5 ms | 20.6 mm | 0.9768 / 0.9832 |

**Tracked point.** The fitted point is 42 mm from `optitrack_marker` and 325 mm from the prism, and the marker's residual
is 48 % lower, so by rule 6a Vicon tracks the marker. The earlier comparison used the prism.

Reading, by the rules fixed beforehand:
- **UZH run 2: scale error established**, about 1.8 % short, stable over the window lengths.
- **LAB_Survey_2: no scale claimed.** The interval includes 1, and the 5 and 10 s scales differ by 0.55 % (limit 0.5 %).
  The earlier "0.7–0.9 % long" is withdrawn.
- **Recording-specific.** The same LiDAR model gives no common scale, so no fixed range correction is justified.
- **Fast rotation: not established as a separate effect** (−0.9 % on UZH, −1.2 % on LAB; the rule asks for more than 1 % on
  both). Most of the shortfall reported for UZH in fast turns (0.93–0.94) came from the wrong point.

Not established: whether the 1.8 % lies in the odometry or in the scale of the Vicon data. A test that needs neither
assumption is the IMU's accelerometer against the Vicon trajectory alone; not done. Two recordings with one LiDAR model,
12 and 7 windows: a baseline, not a general result.
