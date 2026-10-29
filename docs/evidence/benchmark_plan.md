# Calibration benchmark: inventory and plan (fixed 2026-10-28, before any benchmark run)

Purpose (owner, 2026-10-28): decide, on the public datasets available, whether the five calibration
algorithms are validated well enough to move to real-device integration. This plan is committed before
the harness exists; the criteria, variants and hold-out set below are fixed. Algorithms and validation
thresholds are the baseline and are not changed during the benchmark (harness and evaluator bugs may be
fixed). A significant, reproducible defect found here is reported after the baseline run; any fix is a
separate cycle and is evaluated separately.

**Baseline:** the commit that adds this file (every result row records the revision it ran on).

## 1. Inventory

No dataset here has calibration **ground truth**. Every reference is a published calibration made by a
calibration tool, usually on the same or the same-session data, so agreement mostly means "agrees with
the reference tool". Time-shift references of 0 are hardware-synchronisation claims, not measurements.

| Dataset / sequence | Kinds | Reference (type) | Reference limitations | Development use (`docs/evidence/*`) |
|---|---|---|---|---|
| EuRoC `cam_april` (cam0, cam1) | intrinsics | MH_04 `cam0/sensor.yaml` (published, Kalibr); **cam1: none on disk** (MH_04 cam1 has no sensor.yaml) | same calibration release as the calibration sets (cam0 `T_BS` identical), not the same session as MH_04's images | cam0: detector changes chosen on it (2-bit tags, sub-pixel); cam1: never run |
| EuRoC `cam_checkerboard` (cam0, cam1) | intrinsics | as above | as above | cam0: k3 conclusion drawn on it; cam1: never run |
| EuRoC `imu_april` (cam0, cam1 + IMU) | camera–IMU | calibration-set `T_BS` per camera, IMU `T_BS` = I (published, Kalibr); time shift 0 (hardware sync claim) | Kalibr on (probably) these recordings | cam0: spline approach rejected on it; cam1: never run |
| EuRoC `imu_april` (IMU) | IMU noise | — | 72 s | **unsuitable** (needs ≥ 2 h at rest) |
| TUM-VI `calib-cam1_512_16` (cam0, cam1) | intrinsics | `pinhole-equi-512` camchain (published, Kalibr) | Kalibr, probably on the TUM-VI calibration sequences incl. this one | cam0: 2-bit decoder needed; cam1: never run |
| TUM-VI `calib-cam1_1024_16` (cam0, cam1) | intrinsics | `pinhole-equi-1024` camchain (Kalibr) | as above | cam0: three detector defects fixed on it, refinement window chosen against the reference; cam1: never run |
| TUM-VI `calib-imu1_512_16` (cam0, cam1 + IMU) | camera–IMU | `pinhole-equi-512/camchain-imucam-imucalib.yaml`, timeshift 0.0 | Kalibr; hardware-synchronised claim | cam0: failed before, motivated `separate_corners`; cam1: never run |
| TUM-VI `calib-imu1_1024_16` (cam0, cam1 + IMU) | camera–IMU | `pinhole-equi-1024` camchain-imucam | as above | cam0: evaluated, used for the Ceres-default decision; cam1: never run |
| TUM-VI `imu-static2` (111 h) | IMU noise | TUM page values (from their Allan plots; one value per sensor type) | same sensor and recording; read from plots; no bias-instability value | evaluated whole; unit factors derived first; sub-windows never run |
| KITTI raw calibration drives 0119, 0225, 0108, 0072, 0058 (image_00) | intrinsics, LiDAR–camera | each date's `calib_cam_to_cam.txt` K/D, `calib_velo_to_cam.txt` (KITTI toolbox) | toolbox output on these drives; static scene, 11–35 frames, boards at 5–8 m (KI-2) | 0119: heavy (checkerboard-set detector, 1.1 free scale); others: 1.2/1.3 decisions and the mount prior |
| KITTI image_01..03 (same drives) | intrinsics, LiDAR–camera | K_0x/D_0x; `T_camx_velo = T_x0 · T_0velo` (R_0x/T_0x map cam0 → cam x; checked: T_01 = −0.537 m) | as above, plus the stereo extrinsic chain | never run |
| Hilti 2021 UZH Tracking Area run 2 (89.5 s) | LiDAR–IMU | provider `calibration.yaml` (Calibration V2 26.08.2021; recording 2021-09-02); convention p_parent = R p_child + t (checked in `scripts/hilti/compare_lidar_imu.py`) | provider calibration, method not stated; no time offset; Vicon is ground truth of the trajectory only (KI-4), not of the extrinsic | 10–60 s window with Alphasense IMU and Ouster IMU: convention settled, 1.1 local map; ADIS IMU and other windows: never run |
| Hilti (cameras) | camera–IMU | — | no calibration target in the run | **unsuitable** |
| KITTI drives (IMU) | LiDAR–IMU | `calib_imu_to_velo.txt` | static scene, no motion | **unsuitable** |
| own `camera_checkerboard_smoke_002` | intrinsics | `ref_result/cam_left_0607.yml` (earlier OpenCV calibration) | same images, another tool; camera unknown | evaluated (legacy "Phase 1 reference") |
| Koide LiDAR–camera (Zenodo) | — | — | not downloaded (blocked 2026-10-22) | — |

## 2. Accuracy criteria (benchmark criteria, chosen before running)

These are this benchmark's criteria for "agrees with the reference", **not** product acceptance and not
the validators' thresholds; validation always runs with the default acceptance settings.

| Kind | Accurate when | Also reported |
|---|---|---|
| Camera intrinsics | model difference over the image ≤ 1.0 px max and ≤ 0.5 px RMS (grid over the central 90 % of the image: unproject with the reference, project with the result) | fx, fy, cx, cy differences; reprojection RMS |
| IMU noise | white noise N within ±25 % and random walk K within 0.5–2× of the TUM value, every axis | bias instability B (no reference) |
| Camera–IMU | rotation ≤ 0.5°, translation ≤ 20 mm, \|time shift − 0\| ≤ 2 ms | stereo consistency: T_cam1_cam0 from the two cameras' results vs the reference |
| LiDAR–camera | rotation ≤ 0.5°, translation ≤ 50 mm | error per axis; boards with points; distance scale |
| LiDAR–IMU | rotation ≤ 0.5°, translation ≤ 30 mm | time shift (no reference); IMU-to-IMU consistency |

**Validation agreement**, relative to these criteria: outcomes are kept apart (Passed / Failed /
Inconclusive / run failed). False positive = Passed but not accurate; false negative = Failed or
Inconclusive but accurate. Because the references are tool outputs, a "false positive" can also be a
reference error; the report says which side the evidence points to.

## 3. Variants (consistent configurations)

Defaults everywhere unless listed. Settings that differ per dataset are fixed per dataset, not per run:
the target file shipped with the data; `camera_model` pinhole-equi for TUM-VI, pinhole-radtan otherwise.

| Kind | Variants per case | Repeatability |
|---|---|---|
| Intrinsics | default (k3 off); `estimate_k3` on (radtan only) | 5 random 50 % frame subsets (seeds 1–5, `frames` setting) |
| IMU noise | whole recording | disjoint windows: 4 × 27.8 h, 12 × 9.3 h (`start_s` / `end_s`) |
| Camera–IMU | intrinsics: mscal's own (from the paired camera sequence) and the reference (external input); `max_shift_s` 0.1 and 0.2 | the algorithm's halves; cam0 vs cam1 consistency |
| LiDAR–camera | intrinsics: reference K/D (external) and mscal's own (same drive); prior: default, mount prior (0, −0.08, −0.27), reference rotated by 2°, 5°, 10°, 20° (fixed-seed axes), reference shifted by 0.1 m and 0.3 m | 4 cameras per drive |
| LiDAR–IMU | windows: 10–60 s (development), 0–89.5 s, 0–45 s, 45–89.5 s; `max_shift_s` 0.1 (and 0.2 on the whole run) | 3 IMUs (Alphasense, Ouster internal, ADIS) |

The LiDAR–camera prior is documented as coarse to about 10°; failures beyond that are reported as a
robustness bound, not a defect. Runs are serial; wall time, CPU time and peak RSS come from
`/usr/bin/time -v` around `mscal run` (32-core x86 PC; emulated ARM64 timings are not used).

## 4. Batches (in order; failed runs are kept with their message and diagnostics, never re-run to pass)

1. Intrinsics, development sequences (cam0 of EuRoC ×2, TUM-VI ×2, KITTI ×5, own).
2. IMU noise windows.
3. Camera–IMU cam0 (EuRoC, TUM-VI 512, 1024).
4. LiDAR–camera image_00, all drives and priors.
5. LiDAR–IMU, Alphasense and Ouster IMUs, all windows (one extra conversion of the whole run with the
   three IMUs).
6. Downloads (explained below), then the **hold-out batch, run once at the end, no changes from it**:
   EuRoC cam1, TUM-VI cam1 (both resolutions), KITTI image_01..03, the ADIS IMU, and the new TUM-VI
   sequences. Partially independent: the existing ones share recording sessions with development data.

Outputs: raw records under `~/mscal_bench/` (outside the repository; no images or dataset excerpts are
committed); scripts under `scripts/bench/`; the numeric report in `docs/evidence/benchmark.md`.

## 5. Downloads

Existing data is insufficient in two places:

- **Intrinsics and camera–IMU:** every sequence with a reference was used in development. TUM-VI publishes
  further calibration sequences recorded with the same rig and covered by the same 512 px reference:
  `calib-cam2…8_512_16` (198, 237, 183, 265, 244, 104, 141 MB) and `calib-imu2…4_512_16` (623, 566,
  512 MB), about 3.1 GB, sizes checked with HEAD requests. Planned for batch 6.
- **LiDAR–IMU:** one 89.5 s recording. Further Hilti 2021 sequences are several GB each, and only those
  recorded after the 26.08.2021 calibration should use `calibration.yaml`. They need the owner's go-ahead;
  until then LiDAR–IMU is reported as single-recording evidence.

## Addendum 1 (2026-10-29): validation-reliability cycle, fixed before any regression run

Owner request: fix the validation defects found by the benchmark (KI-5, IMU random walk, LiDAR
representation) without changing calibration algorithms to match references and without relaxing
thresholds. This addendum fixes the new checks and the regression method before they are run.

### New and changed checks

| Kind | Check | Class | Threshold | Metric and rationale |
|---|---|---|---|---|
| Intrinsics | `independent_frames` | Mandatory | ≥ 10 frames | distinct images among the calibration views (several boards in one image are one frame); the existing `min_views` threshold, now applied to frames (KI-5) |
| Intrinsics | `pose_diversity` | Required | ≥ 5° | spread of the target tilt (std of the normal's angles to the optical axis) in the weakest direction. Synthetic sweep (`CameraIntrinsics.PoseDiversitySweep`, 25 views, 0.3 px noise, known answer): spread 2.9° → fx error median 9.8 % (max 15 %); 5.3° → 0.8 % (max 4.0 %); 10.6° → 0.5 % (max 0.9 %). A multi-board single image looks diverse on this metric; `independent_frames` is what catches it |
| Intrinsics | `distortion_monotonic` | Required | none (pass / fail) | the radial distortion r_d(r) (radtan) or θ_d(θ) (equidistant) increases monotonically out to the image corners, i.e. the model is invertible over the whole image (radtan up to r = 10, about 84°; equidistant up to 180°) |
| Intrinsics | — amended 2026-10-29, before any regression run (see below) | | | |
| Intrinsics | `extrapolation_ratio` | Advisory | ≤ 1.5 | image-corner distorted radius / largest observed corner radius: how far the polynomial distortion is used beyond the data |
| Intrinsics | `coverage_fraction` | Optional → **Required** | 0.4 (unchanged) | owner asked for coverage to be checked; it can no longer be turned off per task |
| IMU noise | `random_walk_slope` | Advisory | \|slope − 0.5\| ≤ 0.15 | local log-log slope at the τ where K is read; K is only meaningful on a +½ region |
| IMU noise | `random_walk_clusters` | Advisory | ≥ 9 | independent clusters T/τ at that τ; Allan-deviation relative uncertainty ≈ 1/√(2(n−1)) ≤ 25 % |
| IMU noise | `random_walk_halves` | Advisory | \|log2(K₁/K₂)\| ≤ 1 | K from the first and second half of the range agree within a factor 2 |

IMU noise quality, reported separately from the outcome (which still reflects white noise): **white
noise reliable** when `white_noise_fit`, `duration_s`, `rate_jitter` and `split_consistency` pass;
**random walk reliable** only when the three random-walk checks pass on every axis, otherwise "not
established" with the reasons. The K estimator itself is unchanged.

LiDAR–camera / LiDAR–IMU (kinds with a caution): validation logic unchanged; every validation record
and export carries `accuracy_acceptance: not_accepted` with the reasons, and no surface shows an
unqualified "passed", "accepted" or "formal". Adoption stays possible (owner decision 2026-10-23),
labelled "accuracy not formally accepted".

### Regression method

- Validator changes are evaluated by **re-validating the sealed benchmark runs** (b39b368 runs; new
  validation records, runs untouched) with the new validator. Accuracy and solver success are then
  identical by construction; every change in acceptance is a validation-logic change.
- IMU noise needs new run diagnostics (no estimate changes): the 17 windows are re-run and N/K/B are
  checked to be identical to the baseline before the quality flags are compared.
- Camera–IMU is re-validated as a control (no validator change: expect zero change).
- Measures per kind: false acceptance and false rejection against the plan's criteria (unchanged), run
  success, and the baseline-passed cases that change outcome, each listed.
- Intrinsics, additionally (the 1 px criterion leaves no accurate runs to reject): **gross error** =
  model difference > 10 px RMS; a newly rejected run with ≤ 3 px RMS is listed as a possible false
  rejection.
- A new check that rejects good data is reported as such, not retuned.

### Amendment 1a (2026-10-29, before any regression run)

`distortion_monotonic` as written (monotonic out to the image corners) would reject TUM-VI's **published**
1024 calibration: its equidistant θ_d(θ) stops increasing at θ = 107° (θ_d 1.70) while the lit image
corners are at θ_d 1.91 (found when the e2e dataset test's TUM-VI 1024 intrinsics failed the check; the
512 reference has no fold). No calibration constrains the model where there is no data, so:

| Check | Class | Rule |
|---|---|---|
| `distortion_monotonic` | Required | the distortion increases monotonically out to the **largest observed corner radius** (the model is invertible where the data is) |
| `distortion_monotonic_corners` | Advisory (new) | the same out to the image corners: information about use beyond the data |
| `extrapolation_ratio` | Advisory | unchanged (image-corner radius / largest observed radius ≤ 1.5) |

Consequence known before the regression: EuRoC cam_april with `estimate_k3` folds at 0.924, beyond its
observed 0.89 but before its corners (0.997): it passes the Required check and fails the Advisory one.
