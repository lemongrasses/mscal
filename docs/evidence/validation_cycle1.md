# Validation-reliability cycle 1: regression against the benchmark baseline (2026-10-29)

Owner request (2026-10-29): fix the validation defects the benchmark found (KI-5, KI-6, the representation of
LiDAR results) without changing calibration algorithms to match references and without relaxing
thresholds; then re-run the relevant benchmark cases and compare. Checks, thresholds and method were fixed
in `benchmark_plan.md` addendum 1 (and amendment 1a) before any regression run.

**Evidence type:** reference-tool comparison, as in the benchmark (no ground truth). Raw records under
`~/mscal_bench/cycle1_*`; scripts `scripts/bench/revalidate.py`, `compare_cycle.py`, `compare_imu.py`.

## What changed (code)

| Commit | Change | Calibration results |
|---|---|---|
| 497319d | intrinsics validator 1.1: `independent_frames` (Mandatory), `pose_diversity` (Required, ≥ 5°), `distortion_monotonic` (Required, over the observed area), Advisory `distortion_monotonic_corners` / `extrapolation_ratio`, `coverage_fraction` Required; older validations get a "validate again" notice | unchanged (validator only) |
| 7c0fa0a | IMU noise algorithm 1.1 (random-walk diagnostics) and validator 1.1 (white noise and random walk assessed separately) | unchanged (estimates identical, below) |
| 6f6f522 | LiDAR results (kinds with a caution) never represented as accuracy-accepted; adoption and export stay possible | unchanged; validation logic unchanged |
| 7f37645 | `calibration.json` schema v2: status `formal_checks_only` and `accuracy_acceptance` for those kinds; v1 still read | unchanged (export format) |

## Method

The 530 sealed benchmark runs (all kinds except IMU noise) were **re-validated** with the new binary: new
validation records, runs untouched. Accuracy and solver success are therefore those of the baseline by
construction, and every change in acceptance is a validation-logic change. The 17 IMU-noise windows were
re-run (new diagnostics) and their estimates compared with the baseline.

## Results

### Camera intrinsics (283 runs)

| | Baseline (validator 1.0) | New (validator 1.1) |
|---|---|---|
| Gross errors (> 10 px model RMS against the reference) passing validation | **128 of 133** | **3 of 133** |
| Passing runs outside the plan's 1 px criterion (false acceptance) | 260 of 269 | 118 of 269 |
| False rejections against the 1 px criterion | 0 | 0 |
| Newly rejected runs within 3 px of the reference (possible false rejections) | — | 3 |

| Dataset group | Runs | Passed before | Passed now | Deciding check |
|---|---|---|---|---|
| TUM-VI calib-cam1–8 (512 / 1024) | 108 | 104 | 104 | — (no change) |
| EuRoC cam_april / cam_checkerboard | 28 | 28 | 27 | `distortion_monotonic`: cam1 with k3 folds inside its observed area (0.966) |
| KITTI calibration drives, 4 cameras | 140 | 135 | 0 | `independent_frames` (one distinct image per camera; KI-5) |
| own smoke capture | 7 | 7 | 0 | `pose_diversity` 1.9–2.9° (< 5°); these runs were 11–37 px off (fx +2 … +9 %) |

- **Possible false rejections (3):** KITTI 0108 image_00 (default and two subsets), 2.95 px RMS from KITTI's
  reference, rejected because it comes from one image. The rule is right in principle (one image cannot
  establish intrinsics); the agreement with the reference is not evidence that the data was sufficient.
- **Still passing with gross error (3):** TUM-VI 512 frame subsets (calib-cam2 cam0 subsets 4/5, calib-cam8
  cam0 subset 5): 27–37 px model RMS, edge differences up to 240 px, reprojection 0.6–0.9 px. Their
  distortion is monotonic but used far beyond the data: the Advisory `extrapolation_ratio` is 1.62–1.71 (>
  1.5) on exactly these, and ≈ 1.51 on two moderate cases (4–8 px). Making it Required is an owner
  decision (below); it was not changed after seeing these results.
- Advisory flags (do not decide): `distortion_monotonic_corners` 86 (fisheye corners beyond the data; the
  published TUM-VI 1024 calibration has the same property), `extrapolation_ratio` 54, `focal_std_ratio` 166.

### Camera–IMU (control, 53 runs)

No validator change: 53 of 53 outcomes identical; false acceptance 0, false rejection 0, as before.

### LiDAR–camera (180 runs) and LiDAR–IMU (14 runs)

Validation logic unchanged by design (the owner asked not to tune the solver to KITTI; the checks' known
blind spots, KI-2, are not fixed here): outcomes identical, so the 51 false acceptances and 12 false
rejections of LiDAR–camera against KITTI remain, as do LiDAR–IMU's 12 false rejections (low excitation).
What changed is the representation: all 194 new validation records carry `accuracy_acceptance:
not_accepted`, and no surface shows an unqualified "passed" or "formal" (tested in
`Consistency.SameStateInPlanCliWorkflowAndExport` and `LidarCameraE2E`).

### LiDAR–IMU on a second recording: Hilti 2021 LAB_Survey_2 (new, owner-approved download)

Checked before downloading (research by subagent, confirmed by me on primary sources): the only other
Hilti 2021 sequence with an independent 6-DoF reference (OptiTrack; there is no separate "RPG Drone
Testing Arena" sequence, that link points to the UZH run). 135.7 s, 8.94 GB, recorded 2021-08-23, SHA-256
verified against Hugging Face. Same topics (Ouster points, Alphasense, Ouster and ADIS IMUs). Its
`/tf_static` equals `calibration.yaml` exactly for os_lidar, os_sensor, os_imu and imu_adis, so the
provider calibration applies although the file is dated 26.08. Excitation before the runs (the review
session's statistic, cross-checked on UZH): weakest rotation 0.138 rad/s, below the 0.2 check and below UZH
(0.153); angular acceleration adequate (0.52 rad/s² and up).

| IMU | Whole (135.6 s) | First half |
|---|---|---|
| Alphasense | 0.22° / 9.5 mm | 0.33° / 24.6 mm |
| Ouster internal | 0.30° / 23.1 mm | 0.44° / 6.1 mm |
| ADIS | 0.18° / 10.9 mm | 0.32° / 23.7 mm |

All six are within the plan's criterion (0.5° / 30 mm) against the provider calibration, and validation fails
all six (rotation excitation 0.14–0.16 rad/s, gravity magnitude, segment translation): the same pattern as
UZH. Time shift +9.4 … +11.0 ms on every IMU, as on UZH (+9.2 … +12.0 ms); the provider states none, so
this is unverified. Trajectory scale from the accelerometer fit 0.98–0.99 (UZH 0.93–0.98, KI-4). The 6-DoF
OptiTrack trajectory checks odometry scale (KI-4), not the extrinsic; that comparison was not run.
Runtime 2.5–5.5 min per run, single-threaded, 0.1 GB.

**Second download: not recommended now.** LAB confirms the UZH result on an independent recording, but
both are hand-held with too little tilt rotation for the validator; the remaining Hilti 2021 sequences
have no 6-DoF reference, and those recorded on 08-09 use a different calibration tree. A recording made
for calibration (rotation about every axis), e.g. on the own rig, would add more than another hand-held
survey.

### IMU noise (17 windows re-run)

| | |
|---|---|
| N, K, B against the baseline | identical in 17 of 17 windows (the algorithm change only adds diagnostics) |
| White noise | reliable in 17 of 17 (outcome passed, as before) |
| Random walk | **not established** in 17 of 17: too few independent clusters where K is read in 14 windows (3.7–7.7, needs 9; even the full 111 h reads K at τ ≈ 23 h), halves disagreeing (up to 2^3.87 ≈ 15×) and in 6 windows no +½ slope at the read point. Matches the benchmark's K spread of 0.10–2.34× the reference |
| Runtime cost | the halves now cover the full τ range: median wall time 33.4 → 43.1 s (whole 111 h), 8.2 → 10.0 s (27.8 h windows), 2.6 → 3.1 s (9.3 h windows); CPU +15–32 %; peak RSS unchanged (7.7 / 2.4 / 1.3 GB). Same machine, single runs, not a controlled timing benchmark |

Per-window table: `~/mscal_bench/cycle1_imu_compare.md` (reproduced in `benchmark_tables.md` when the
tables are regenerated).

### ARM64 (emulated)

`scripts/docker_check.sh` on 88bfd37 (the regression commit; 7f37645, export schema v2, is not covered):
emulated ARM64 container with the Jetson's OpenCV 4.8.0, not the real Jetson. Build ok (1056 s), 131 of
131 tests passed (the container builds without the GUI), container exited 0 and was removed.

## Decisions for the owner

1. **`extrapolation_ratio` Advisory → Required (≤ 1.5)?** It would reject the 3 remaining gross intrinsics
   cases and also borderline good ones (≈ 1.51); the threshold would need a principled basis first.
2. **Block LiDAR adoption?** Adoption stays possible as decided on 2026-10-23, now with the limitation on
   every surface. Blocking it (outcome capped at inconclusive) would remove "Adopted" for LiDAR kinds.
3. **A second Hilti download:** not recommended (above); a dedicated excitation recording would add more.
4. **EuRoC-type k3 models** pass the Required distortion check when the fold lies beyond the data (corner
   fold flagged as Advisory); with k3 the camera–IMU result on EuRoC is better (0.08° vs 0.33°).
