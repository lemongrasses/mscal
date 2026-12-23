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

## Addendum 2 (2026-11-04): intrinsics model validity over the image (KI-7), fixed before any regression run

Owner request (2026-11-04): three gross intrinsics errors still pass (KI-7); a distortion model that folds
inside the usable image must not be only Advisory; design checks from image coverage and model validity,
do not tune thresholds to the benchmark.

**What motivated the design (diagnosis, done before this addendum):** for the 136 EuRoC / TUM-VI runs,
the difference to the reference was split by radius. Inside the largest observed corner radius the three
gross cases are 1.6–4.4 px RMS; beyond it (inside the lit image) 54–69 px. Beyond the data, runs that look
alike on every existing measure differ by 1–70 px, and `extrapolation_ratio` does not separate them (gross
1.62–1.71; others 1.5–2.0 at 1–6 px). TUM-VI images are lit to the corners (99 % of pixels), whose rays
are about 100° off the axis; no planar-target view in any TUM-VI recording reaches beyond about 80°
(264 px of 362 at 512). Accuracy where there is no data cannot be validated; the checks below therefore
require the data to reach the area where the model is used, instead of thresholding how far it is
extrapolated. Thresholds are the existing coverage grid's cell and pass/fail rules, not values fitted to
these runs.

### Definitions (validator 1.2)

| Term | Definition |
|---|---|
| Lit pixel | per-pixel maximum over up to 60 calibration images (Gaussian blur σ 2 px) ≥ 10 % of that image's 99th percentile |
| Valid image radius R_valid | the largest radius from the principal point whose 2 px ring is at least half lit; the image-corner radius when the images cannot be read (strict fallback) |
| Area of use R_use | R_valid by default; the task's `radial_coverage` threshold (px) when set: the user declares a smaller area of use, recorded in the validation and the exports ("validated within r ≤ R_use px") |
| Grid cell c | the existing coverage grid's cell, min(W/8, H/6) px |
| Supported radius R_s | per distinct frame the largest corner radius; R_s = the second largest of these (reached by at least two independent frames) |

### Checks

| Check | Class | Rule | Rationale |
|---|---|---|---|
| `radial_coverage` (new) | Required | R_s + c ≥ R_use | radial distortion is a function of the radius; it is determined only over the radial range of the data. Data must reach the outermost cell-wide band of the area of use. Angular gaps are `coverage_fraction`'s concern |
| `distortion_monotonic` | Required | monotonic (invertible) out to R_use (normalised: R_use / min(fx, fy)) | owner: a fold inside the usable image is a defect, not information. Replaces "out to the observed radius" (amendment 1a) |
| `distortion_monotonic_corners` | Advisory | unchanged: out to the image corners | information when the corners are beyond the valid image radius |
| `coverage_fraction` | Required | ≥ 0.4, unchanged; grid cells whose centre lies beyond R_valid are left out of the denominator | dark corners of a fisheye image cannot be covered |
| `extrapolation_ratio` | Advisory | R_use / R_s ≤ 1.5 (pixel radii; was corner / observed, normalised) | information |

Considered, not adopted: a threshold on `extrapolation_ratio` (does not separate, above); agreement of two
calibrations from disjoint halves of the frames (measures variance only, misses a shared extrapolation, and
sits close to the owner rule that parameter uncertainty is Advisory only).

### Consequences stated before the regression

- TUM-VI: no run reaches the outer band (R_valid ≈ 330–340 px at 512, ≈ 675 px at 1024; c = 64 / 128 px),
  so TUM-VI intrinsics fail `radial_coverage` unless the user declares a smaller area of use. The
  published TUM-VI 1024 calibration folds inside its lit corners (amendment 1a) and would fail
  `distortion_monotonic` over the whole image as well.
- EuRoC `estimate_k3` runs whose distortion folds before the (lit) image corners fail `distortion_monotonic`
  (open owner decision 4 of cycle 1 is resolved by this rule). The e2e expectations change accordingly:
  a requirement change, not a weakened test.
- The benchmark's camera–IMU cases import the reference intrinsics, so they are unaffected; in a user
  workflow a camera–IMU task needs passing intrinsics or imported external intrinsics.

### Regression method

As addendum 1: re-validate the 283 sealed intrinsics runs with validator 1.2 (runs untouched; accuracy and
solver success identical by construction). Primary measure unchanged (central-90 % model difference, the
1 px criterion and the 10 px gross-error line); possible false rejections (≤ 3 px RMS, passed with 1.1,
rejected now) listed. Secondary, reported beside it: the difference inside R_s and between R_s and R_valid,
leaving out grid points where the reference itself is not invertible. Camera–IMU re-validated as a
control. A new check that rejects good data is reported as such, not retuned.

## Addendum 3 (2026-12-11): camera–IMU within the validated area of use of its intrinsics (KI-7 downstream), fixed before any regression run

Owner decisions (2026-12-11): camera–IMU must respect the validated area of use (ROI) of its camera
intrinsics; observations outside it must not silently receive formal validation. A user-declared ROI is
not a validated ROI, in particular for externally imported intrinsics: without sufficient evidence the
outcome stays Inconclusive, never Passed. After corners outside the area are excluded, the remaining
observations must be checked for sufficiency for calibration and validation. The one-cell
`radial_coverage` tolerance stays; `extrapolation_ratio` stays Advisory.

### Definitions

| Term | Definition |
|---|---|
| Validated area of use R_v | `area_of_use.radius_px` of the intrinsics' acceptance validation (validator ≥ 1.2) that made them Active, around its `principal_point`. It may come from a radius the intrinsics task declared: validator 1.2 then checked that the data reaches it (`radial_coverage`) and that the model is invertible over it, so it is validated, not only declared |
| Declared area R_d | camera–IMU setting `intrinsics_area_px` (> 0): a radius the user declares for the intrinsics, around their principal point. Never validated by mscal |
| Area applied R_a | min(R_v, R_d) when both exist, else whichever exists; none when neither exists |
| Area source | `validated` (R_v exists and R_a = R_v), `validated, narrowed by the task` (R_v exists and R_d < R_v), `declared` (no R_v), `none` |

R_v is copied into the Run's input binding when the Run starts (run record schema v2: `area_of_use` on
the binding; v1 runs read with none), like the intrinsics values themselves.

### Algorithms (camera_imu_rotation 1.1, camera_imu 1.2)

- Corners farther than R_a from the principal point are left out before the target pose is solved; a
  view with fewer than the existing 12 corners left is not posed. Recorded in the run diagnostics
  `intrinsics_area_of_use`: R_a, source, corners and views detected, kept and excluded, poses with and
  without the area (the second solved only for the count; never used).
- No other change: every existing minimum (≥ 20 frames, ≥ 50 consecutive posed frame pairs, lever-arm
  triples) and every validation statistic is computed from the kept observations only. A run that
  fails a minimum after the exclusion says how many views the area excluded.

### Validators (camera_imu_rotation.checks 1.1, camera_imu.checks 1.3)

| Check | Class | Rule |
|---|---|---|
| `intrinsics_area_of_use` (new) | Required | Passed when the source is `validated` or `validated, narrowed by the task` and the run used no corner beyond R_a. Skipped (outcome Inconclusive) when the source is `declared` (external intrinsics, or Active intrinsics validated before 1.2, with a declared radius) or `none`, or the run predates the area (older algorithm version): the corners the run used are not within a validated area of use. Failed if a corner beyond R_a was used |
| `area_views_retained` (new) | Advisory | views posed with the area / views posed without it ≥ 0.8: information on how much of the recording the area removed |

Sufficiency after the exclusion is decided by the existing checks, all evaluated on the kept
observations: `rotational_excitation` and `correlation_peak` (Mandatory), `residual_rms`, the two-halves
checks, `gravity_magnitude`, `trajectory_scale` (Required). No threshold changes.

### Consequences stated before the regression

- Every camera–IMU run with external intrinsics (the benchmark's 53 camera–IMU runs import the reference
  intrinsics; the GUI flow tests do too) becomes Inconclusive, with or without a declared radius. To be
  formally validated, a camera–IMU result needs intrinsics validated by mscal.
- Camera–IMU results adopted before this change keep their state; validating them again gives
  Inconclusive (the run predates the area): run the task again.
- EuRoC (area = the lit image, ≈ the whole image): few or no corners excluded; results expected within
  the existing guards (0.5°, 20 mm).
- TUM-VI 1024 (intrinsics validated within the declared r ≤ 560 px, ≈ 84°): corners beyond 560 px are
  excluded. Whether the guards (0.5°, 5 mm) still hold is the result of this regression, reported either
  way; guards are not changed.

### Regression method

1. Dataset e2e (`tests/e2e/test_cli_datasets.py`, reference comparison): EuRoC and TUM-VI 1024 camera–IMU
   rotation and full extrinsic, linear and `refine = ceres`, as before; report corners and views kept, and
   the differences to the references before (from the cycle-2 evidence) and after.
2. TUM-VI 512 (calib-cam1 + calib-imu1, intrinsics declared r ≤ 280 px): same report, observation only (the
   benchmark's 512 camera–IMU runs were already rejected by validation).
3. Control: re-validate the benchmark's 53 sealed camera–IMU runs with the new validators (runs untouched):
   expected Inconclusive by construction (above); any other outcome is reported.
4. Synthetic: known-answer runs with corners beyond a validated area (excluded, answer unchanged within
   the existing tolerance), with external intrinsics and a declared area (Inconclusive), and with too few
   views left (the run fails and names the exclusion).

## Addendum 4 (2026-12-11): camera–IMU baseline with validated and adopted intrinsics, fixed before the run

Owner request (2026-12-11): re-run the 27 camera–IMU cases that addendum 3 moved from Passed to Inconclusive,
to establish an updated baseline.

Why a re-run alone is not enough: cycles 1–3 bound mscal's own intrinsics to camera–IMU as an *imported
parameter set* (`own_intr*` variants: the intrinsics run exported and imported back). Under addendum 3 an
imported set has no validated area of use, so re-running unchanged would give Inconclusive by construction.

Change (harness only, `scripts/bench/bench.py --intrinsics active`): for the `own_intr*` variants the
intrinsics run is validated with the default acceptance settings and, for the TUM-VI fisheye lenses, the
radius the dataset e2e declares (`radial_coverage` 560 px at 1024, 280 px at 512; EuRoC: the lit image),
then adopted; camera–IMU binds the Active result. If the intrinsics validation does not pass, the case is
recorded as `setup_failed` with the reason (no fallback to the imported set). `ref_intr` variants are
unchanged (published intrinsics imported): Inconclusive by design, reported as such.

Scope: all 53 camera–IMU cases of the batches `camera_imu`, `holdout_camera_imu`,
`holdout2_camera_imu_1024` (the 27 plus the 26 that were already Failed or Inconclusive), at one commit, with
the Release (headless) binary. No algorithm, validator or threshold change; accuracy criteria as in the plan
(0.5°, 20 mm, 2 ms). Reported per case: outcome before (cycle 3) and now, accuracy, corners and views the
area excluded. Results go to `~/mscal_bench/cycle4_<commit>/` (outside the repository) and the summary to
`docs/evidence/validation_cycle3.md`.

## Addendum 5 (2026-12-11): LiDAR–camera within the validated area of use of its intrinsics, fixed before the regression

Owner request (2026-12-11): apply the camera–IMU rule of addendum 3 to LiDAR–camera too, although its results stay
candidate results (KI-2, KI-3; never formally accuracy-accepted).

- Definitions (R_v, R_d, R_a, sources) as addendum 3; the shared implementation is `src/algorithms/src/area_of_use.*`.
  `intrinsics_area_px` is a LiDAR–camera setting too.
- Algorithm `lidar_camera.target_planes` 1.4: corners farther than R_a from the principal point are left out before a
  board is posed; a board with fewer than the existing 12 corners left is not posed. Diagnostics
  `intrinsics_area_of_use` as camera–IMU with `"unit": "boards"` (views = boards). A run left with fewer than 3 posed
  boards fails and says how many the area removed. No other change: a kept board's extent and centre (LiDAR point
  selection, board outline) come from all its detected corners, as before (board geometry does not depend on the
  intrinsics).
- Validator `lidar_camera.plane_checks` 1.4: Required `intrinsics_area_of_use` and Advisory `area_views_retained`,
  rules as addendum 3. `accuracy_acceptance` stays `not_accepted` (candidate) whatever the outcome.
- Review session (GUI "Review recording…"): poses boards within the same area; says which boards the area loses and
  that external intrinsics give an Inconclusive validation.

Consequences stated before the regression: LiDAR–camera runs with external intrinsics are Inconclusive; sealed 1.3
runs re-validated with 1.4 are Inconclusive ("the run predates the area"); KITTI (intrinsics validated over the lit
image, boards at 5–8 m spread over the image) is expected to lose few or no corners. Regression: the KITTI dataset
e2e and the synthetic known answer (area narrowed so boards are lost: answer within the existing tolerance; too
narrow: the run fails and names the area).

## Addendum 6 (2026-12-15): corrected baseline for the LiDAR odometry scale (KI-4), fixed before the numbers

Owner request (2026-12-15): establish a corrected baseline for KI-4 before modifying the algorithms. No algorithm,
validator or threshold change in this addendum.

### Why the earlier numbers are not a baseline

1. **LAB ground truth misread (2026-12-11).** `LAB_Survey_2_imu.txt` has 134 156 rows whose stamps are rounded to
   10 ms and run backwards 12 596 times. It interleaves two copies of one trajectory: 33 280 poses that occur 3-4
   times each with the same stamp ("repeated" series), and 25 782 that occur once ("single" series). The single
   series is the repeated one stamped about 35 ms later (median residual 0.4 mm after the shift).
   `odometry_vs_groundtruth.py` sorted by stamp and kept the first row of each, which alternates between the two.
   Found without using the LiDAR odometry.
2. **Biased metric.** The median ratio of displacement *norms* counts noise as length: with an error of standard
   deviation e per axis across a displacement d the ratio grows by about (e/d)^2.
3. **Typed time origins.** The origin of the odometry times was typed per run (wrong once on LAB). The trajectory
   has one row per scan, so the scan's own stamp is used instead; the printed times only check the match (1 ms).

### Method (`scripts/hilti/odometry_scale.py`, replaces both earlier scripts)

| Item | Definition |
|---|---|
| Odometry | lidar_imu 1.2 at the commit of this addendum, whole recordings: UZH run 2 and LAB_Survey_2. Compared with the sealed 1.2.0 runs (expected identical) |
| Reference | UZH: `/vicon/phasma` (prism). LAB: the repeated series, mean pose per 10 ms stamp (position of the alphasense IMU) |
| Same point | the odometry is moved to the reference point with the provider calibration |
| Time offset | one per recording: minimises the summed residual of the windows' similarity fits, -200 to +200 ms in 5 ms steps, then a parabola |
| **Scale s (primary)** | windows of 10 s without overlap; per window a rotation, a translation and the projection of the odometry on the reference (similarity fit with the reference as regressor); s = sum of numerators / sum of denominators. Odometry noise does not bias it |
| Interval | 95 % bootstrap over the windows (10 000 resamples, fixed seed) |
| By motion | 1 s displacements projected on the reference's, rotated by their window's fit; pooled for rotation 0-10, 10-20, 20-40 and above 40 deg in the second |
| Sensitivity | windows of 5 s and 20 s; LAB with the single series; the earlier norm ratio beside it |

Windows with less than 0.5 m of reference path are left out.

### The estimator is checked first

`--selftest`: each reference trajectory, with a known scale (0.98 and 1.00), a 35 ms offset, 10 mm noise per axis and
a slow heading drift injected, must return the scale within 0.001 and the offset within 3 ms. Otherwise no
result is reported.

### How the result is read (fixed now)

- **Scale error established** on a recording: the interval excludes 1 and |s - 1| > 0.5 %.
- **One common scale** (range scale, or the method): both established with the same sign and overlapping intervals.
- **Recording-specific**: established on one only, or with opposite signs. No fixed range correction is justified.
- **Fast rotation**: a separate effect if the bin above 40 deg/s differs from the bins below by more than 1 %, with the
  same sign on both recordings.
- A recording whose windows leave a residual above 3 cm RMS, or whose 5, 10 and 20 s scales differ by more than
  0.5 %, is reported as unstable, and no scale is claimed for it.

Two recordings from one provider and one LiDAR model are a baseline, not a general result.

### Amendment 6a (2026-12-15, before any scale of the real odometry was computed): which point Vicon tracks

The provider states two candidates for the point behind `/vicon/phasma`, and they differ. The bag's `/tf_static` has
the prism 0.27 m and `optitrack_marker` 0.59 m above the IMU; `calibration.yaml` puts the marker at the prism (its
marker entry differs from the bag's by 83 deg and 320 mm). The wrong point adds a lever-arm error that grows with
rotation, the very symptom reported for UZH in fast turns. Therefore, for UZH only:

- The scale is computed for both points, and for a point fitted by least squares (three coordinates in the LiDAR
  frame, minimising the same summed residual, offset re-estimated).
- The point with the lower residual is used, if it is lower by more than 20 % and the fitted point lies within 5 cm of
  it. Otherwise the tracked point counts as unknown, and the UZH scale is reported as a range without a claim.
- Both are reported, whichever is used. LAB is not affected: its reference is the trajectory of the IMU itself.

## Addendum 7 (2026-12-15): root causes of KI-3 and KI-2 (LiDAR-camera on KITTI), fixed before any run

Owner request (2026-12-15): investigate the root causes of KI-2 and KI-3 on the existing data, evidence-based, without
tuning for KITTI or Hilti. This addendum changes no algorithm, validator or threshold. KITTI's `calib_velo_to_cam` is
a toolbox output: agreement with it is never, on its own, evidence that a hypothesis or a change is right.

**The gap to explain** (algorithm 1.2, image_00, five drives): point_to_plane 15.7 cm above the reference (mean dt y),
board_normals 1.1 cm; 1.7 and 1.2 deg of rotation.

**Step 0, baseline.** Both methods on the five drives with lidar_camera 1.4 at this commit (K_00/D_00 external, mount
prior), and an offline port of the solver (`scripts/kitti/ki3_analysis.py`) that must reproduce `mscal run` within
0.1 deg and 1 cm on each drive. Without that the analysis below is not used.

| # | Hypothesis | Test | Supported when | Excluded when |
|---|---|---|---|---|
| H1 | **Weak geometry amplifies small board-level errors**: the boards hardly constrain one combination of pitch, height and distance scale | Weakest direction of the point-to-plane problem on each drive's boards; the misfit per board [mm] that moves dt y by 15 cm; the direction of the difference between the two methods | at most 10 mm of misfit moves dt y by 15 cm, and the two methods differ along that direction (cosine of at least 0.9) on at least 4 of 5 drives | more than 30 mm are needed |
| H2 | **The method itself is biased** on this geometry (gating, weighting, free scale) | Points simulated exactly on the boards along the real rays, 2 cm range noise, known pose; 20 seeds per drive | mean dt y error above 3 cm with one sign on at least 4 drives | mean error below 1 cm |
| H3 | **Systematic ranges per laser** of the HDL-64E | LiDAR only: residual of each laser (ring) against the planes of the boards it hits, planes fitted without the camera | the per-laser offsets of two drives correlate (r above 0.5) on at least 8 of 10 drive pairs | r below 0.2 on most pairs |
| H3x | The same, as an intervention | Offsets estimated on four drives, applied to the fifth, both methods solved again | the mean dt y of point_to_plane moves by more than half of the gap between the methods | it moves by less than 10 % of it |
| H4 | **One laser block** (the HDL-64E has two, split by elevation) is off | Both methods with the points of one block only, boards hit by both blocks only | the offset follows one block (difference between blocks above 10 cm, same sign on 4 drives) | the blocks agree within 5 cm |
| H5 | **A constant elevation error** (0.205 deg is corrected by published odometry code; to be confirmed at the source) | Points rotated by that elevation, solved again | dt y moves by more than half of the gap | by less than 10 % of it |
| H6 | **Black and white squares** give different ranges | LiDAR only: residual of bright and dark returns on each board | a difference above 5 mm with one sign on most boards; then solved with one class only, read as H3x | below 2 mm |
| H7 | **The camera side** (board poses, intrinsics) | The same boards seen by the four cameras: tilt of each board between camera and LiDAR normal, about the horizontal axis | the tilt pattern differs between cameras and the offset follows the camera | the pattern is the same in all four |

Several can hold: H1 says why a small error becomes 15 cm, H3-H7 say where the small error comes from. **If no source
test is supported, the cause is reported as not found**, whatever H1 says.

### KI-2: what a scene must offer for the translation to be validated

On **synthetic** scenes only (known pose, generated board layouts, no KITTI geometry or numbers):

- Layouts: 4-12 boards, tilts up to 45 deg, nearest board at 2-6 m, farthest at 1-5 times that distance; 200 layouts.
- Errors injected: range noise 2 cm, and per board a systematic plane offset of 5 mm and a tilt of 0.3 deg (standard
  deviations), and a distance-scale error of 1 %. These stand for target flatness, range bias and corner bias; they
  are assumptions, stated as such, and the result is reported for half and twice their size as well.
- Outcome per layout: error of the extrinsic at the boards, at 10 m and at 20 m, and of the translation.
- Candidate metrics from geometry alone: farthest / nearest board distance; spread of the distances over their mean;
  shift of dt y per mm of board misfit (the gain of H1). The last is geometry, not an estimated uncertainty: it uses no
  residuals (rule 4.12.13 stands).
- A metric is usable when one threshold separates layouts whose translation error (95 % quantile over 20 error draws)
  is below 5 cm from the others with at most 10 % wrong on each side, on layouts not used to choose it (half / half).
- Only then KITTI, once: which of the sealed runs that passed with more than 5 cm of error it would flag, and which
  accurate ones. The threshold is not moved afterwards.

### Afterwards

A change of the algorithm needs a supported cause, an improvement on synthetic data with that cause injected, and no loss
without it. A new check starts as a proposal with its evidence; what it decides (Advisory or Required) changes
outcomes, so that is the owner's decision.

### Amendment 7a (2026-12-15, after H1-H7 were seen; H8 not yet run): is the reference itself off?

What H1-H7 gave (`docs/evidence/lidar_camera.md`): removing per-laser range offsets, estimated from LiDAR data of the
other four drives, leaves point_to_plane where it was (mean dt y -15.7 to -16.3 cm) and moves board_normals onto it
(-1.1 to -14.3 cm). Two methods that now agree differ from KITTI's reference by about 15 cm. The plan took the
reference as the measure of the gap; that assumption now needs a test of its own. The tests so far all use
distances to planes, as the toolbox does, so they cannot provide it.

**H8, the checkerboard pattern as seen by both sensors.** Black and white squares return different intensities. For the
LiDAR points on a board, the intensity is correlated with the image brightness at their projection, as a function of a
shift within the board plane (+-8 cm, squares are 9.95 cm). The best shift is how far an extrinsic misplaces the
pattern, vertically and horizontally. It uses no plane distance and no board normal.

- Extrinsics compared: KITTI's reference; point_to_plane; point_to_plane and board_normals after the per-laser
  correction (offsets of the other four drives).
- Checked first on a known answer: intensities made from the image along the real rays for a known pose, 20 % noise; an
  imposed vertical shift of 0 and 4 cm must be found within 1 cm (median over boards). Otherwise not used.
- A board counts when its best correlation is at least 0.3 and the maximum is not at the edge of the range.
- **Reading:** an extrinsic is supported against another on a drive when its median absolute vertical shift over the
  boards is smaller by more than 1 cm. The reference is called off when it loses to point_to_plane on at least 4 of 5
  drives, and point_to_plane is called off in the opposite case. Anything else: undecided.
- Limits: boards are 5-8 m away, so it tests the extrinsic at that depth only (KI-2 remains); the lasers' elevation
  angles enter directly (0.2 deg is 2.5 cm at 7 m) and are the same for all extrinsics compared.

### Amendment 7b (2026-12-15, after H1-H8 and an exploration of the residuals were seen; not yet run)

Post-hoc: the idea comes from the same five drives. One run, then KI-3 is written up whatever it gives.

**H4 cannot be run as planned.** Only 3-4 boards are hit by both laser blocks, and they do not fix a pose (no solution).
Instead both methods use all boards with the points of one block at a time. The blocks then see different boards, so
the result is descriptive and the question counts as not answered.

**H9, laser offsets tilt the boards that few lasers hit.** Seen in H7: the LiDAR normal of many boards hit by 5-13 lasers
is 2-8 deg off about the horizontal axis, equally in all four cameras and not with one sign. The estimator of H3 leaves
every board's plane free, so it cannot see a trend over the lasers of a board.

- Offsets: along-ray residual of each laser on each board against the *camera's* board plane under KITTI's reference,
  with one free constant per board (no free tilt) and the same 15 mm prior.
- For each board, offsets from **the other four drives and without the board's own place**: the boards stand in nearly
  the same places every day, so a board's own error would otherwise pass as a laser's. Same place: centres within 1 m.
- Compared: the board's tilt before, and the tilt the offsets predict (before minus after correcting the points). Boards
  hit by at most 15 lasers.
- Controls first, on ideal points: (a) made-up laser offsets of 15 mm must be found supported; (b) made-up tilts of the
  board places (3 deg, the same on every drive) without laser offsets must not be. Otherwise the test is not used.
- **Supported** when correlation is above 0.7 and the RMS tilt falls by at least 30 %, over all drives together and on at
  least 4 of 5 drives. **Excluded** when the pooled correlation is below 0.3 or the RMS does not fall. Otherwise undecided.
- **Effect on the gap:** both methods solved with the offsets of the other four drives. These offsets were measured
  against the reference, so moving towards it proves nothing; the H8 pattern shift judges: better when the median
  vertical shift falls by more than 1 cm on at least 4 of 5 drives.

### Amendment 7c (2026-12-15): H9's control failed; the rule is loosened before the real result is seen

By 7b H9 is **not usable**: of five draws of made-up laser offsets, one came out "undecided" (correlation 0.74); all
five draws of made-up board tilts were rejected, as they should be. The script stopped there, and nothing was computed on
the real tilts. The control shows that the test can miss an effect, not that it invents one. So, disclosed as a rule
loosened after a failed control:

- Both error rates are measured on 20 new draws each (seeds 100-119). The test is used only if at most 1 of 20 draws of
  board tilts is called supported. The detection rate is reported beside the result; it has no limit.
- It is read one way: **only "supported" counts**. "Excluded" or "undecided" is reported as no finding.
- Everything else stays as in 7b, including the thresholds. No further change after this.

## Addendum 8 (2026-12-22): LiDAR–IMU on a ground vehicle, fixed before any run

Owner, 2026-12-22: download data, work on the vehicle case, refer to several open papers and different algorithms. This addendum changes no
algorithm, validator or threshold. **Known when it was written:** the published tables of arXiv 2608.25135 and 2312.14035 and the
calculation in `lidar_imu_vehicle_survey.md`. Not known: the content of the data (not downloaded) and any result of mscal on it.

### Data

- Zenodo 10.5281/zenodo.22098085 (CC BY 4.0), md5 `63a6281578a5ca74de7f10102b8e5ef9`: **every** bag in it with a LiDAR and an IMU.
- Left out only for the data itself, decided and written down before any result is seen: unreadable bag, fewer than 50 scans, no overlap of
  LiDAR and IMU, IMU without accelerometer.
- Window: from 10 s before the vehicle first turns (mean |rate| over 1 s above 0.05 rad/s; else from the start), 120 s, or to the end if
  shorter. The same window for every tool. The present mscal is also run on the whole bag.
- Per bag, before running: name, type, unit, sign and range of the point-time field. The converter writes 0 for a field it does not know;
  such a bag is not run until its times are read correctly. Also gaps, rates, and stamps that stand still.
- Groups: one platform with one mounting. Flat and tilted sequences, and different recording days, are separate groups until it is shown
  that nothing was remounted.

### Tools

| Tool | Settings |
|---|---|
| mscal `lidar_imu`, as on `main` 1935a33 | defaults |
| GRIL-Calib | the authors' settings for the platform, else for the same LiDAR; played at normal speed |
| licalib_tilted_ground | the authors' settings for the platform, only the window changed |

One setting per platform, no tuning after a result. Whatever has to be changed to make a tool run is listed. As a check of the installation,
licalib_tilted_ground is also run once with the authors' own window; if it does not come near their published value, its results are not used
until the reason is known.

Starts, for tools that take one: the published measured mounting (S0), and the same with +5° about each axis and +20 cm on each axis (S1), and
with −5° and −20 cm (S2). On one sequence per platform the IMU height is also given 5 cm too large. GRIL-Calib is played three times on one
sequence per platform with S0, to see what playing alone changes. It counts as refused when it has no result 60 s after the end of the bag. It
stops by itself when it thinks it has enough, so the span it really used is recorded.

licalib_tilted_ground needs, for tilted ground, gravity in the IMU frame from a flat recording. It gets the flat sequence the authors' settings
name; else the first flat sequence by name of the same platform. It is listed as an input. If no flat sequence with the same mounting exists,
the tilted run is done without that term and marked.

Cap for each run: 2 hours and 24 GB of memory. More counts as failed, "too expensive", and is not repeated with a shorter window.

### Quantities

Everything is converted to `T_imu_lidar` (the LiDAR's pose in the IMU frame) and `t_imu = t_lidar + shift`. The **axis** is the one the vehicle
turns about, in the IMU frame: the largest eigenvector of the second moment of the gyro rates (mean removed), pooled over all sequences of the
group, pointing up by the accelerometer. One axis per group, the same for every tool. (Not the direction of gravity: on a slope the two differ,
and with a vertical value metres off, 1° of difference would put centimetres into the horizontal part.)

| Quantity | Definition |
|---|---|
| Tilt | difference of rotation, the part across the axis [deg] |
| Yaw | difference of rotation, the part about the axis [deg] |
| Horizontal lever arm | the part of the translation across the axis; differences as the length of the 2D vector [cm] |
| Vertical lever arm | the part along the axis [cm] |
| Time offset | `shift` [ms] |

GRIL-Calib writes LiDAR to IMU, and a time that is subtracted from the IMU's stamps, so it should equal `shift`. Not taken on trust: for every
tool one bag is run again with 20 ms added to the IMU stamps, and `shift` has to grow by 20 ms. The rotation's direction is checked against the
measured mounting (Husky: the IMU's z axis points down). This settles the sign, not which moment of the sweep a tool means by a scan's time, which
can shift the value by up to one sweep. **Time offsets are therefore compared only within a tool**, unless that moment is established for each.

### How it is judged

Limits are the ones `lidar_imu` already uses between halves: **1°, 3 cm, 5 ms**.

First each sequence, for each tool and quantity: *refused* (or failed, or no value); *depends on the start* (S0, S1, S2 differ by more than the
limit); else *determined*. Then the group, over its determined sequences, always with "n of N determined":

| Word | Means |
|---|---|
| **Given** | It comes from an input (for both reference tools the vertical lever arm, from the heights). Never counted as accuracy |
| **Not determined** | Fewer than three sequences are determined, or fewer than half of them |
| **Not repeatable** | Two determined sequences of the group differ by more than the limit |
| **Repeatable** | All determined sequences of the group agree within the limit |

- If GRIL-Calib's three playbacks of one sequence already differ by more than the limit, the quantity is "not repeatable (playback)" for that
  platform, and no dependence on the start is claimed from it.
- Repeatable is not accurate. The difference from the measured mounting is shown and not judged; above 5° or 20 cm it is called a gross
  disagreement and looked into.
- Every value is listed. The largest difference between two sequences is given beside the standard deviation (n − 1), which says little for 3
  to 7 sequences.
- For mscal: excitation on each axis, which checks failed and at what value, **and** the numbers of the run, since a run can succeed where the
  validation refuses it. mscal takes no start; its two halves are shown instead. A failed run is kept with its message.

### Expected (written down to be proven wrong)

1. mscal's validation refuses every flat sequence on `rotational_excitation`.
2. Tilt is the best determined quantity in all tools; mscal's unvalidated runs also give a usable tilt, but a yaw angle that is not repeatable.
3. mscal's vertical lever arm on flat ground is meaningless (metres off, or no solution).
4. In the reference tools the vertical lever arm follows the given IMU height one to one.
5. The horizontal lever arm is not repeatable within 3 cm for at least one reference tool. By the calculation in the survey, two 120 s drives
   with 0.5 rad/s of turning already differ by about 3 cm from noise alone, so this would not by itself speak against a tool.

M2DGR and the owner's drive UGV_20261007 are not part of this comparison. Adding either needs an amendment before it is run.

### Amendment 8a (2026-12-22, before any run, no data on this PC yet)

Found while reading the two tools' settings and source on the web. Limits, sequences and verdict words are unchanged.

- **a. One setting per platform and ground type**, not one per platform. Reason: the authors have separate indoor and outdoor files for both
  platforms.
- **b. For GRIL-Calib, S1 and S2 move only the translation**, and no independence of the start is claimed for its rotation. Reason: it has no start
  value for the rotation and always begins at identity.
- **c. GRIL-Calib's S0 is the measured mounting, converted into its convention** (IMU position in the LiDAR frame, −Rᵀp). Reason: the authors' own
  Husky value looks like −p without the rotation, about 0.96 m from that. **This S0 rests on our reading of the convention**, from the source and
  not yet tested. The authors' own value is therefore run on one Husky sequence beside it, and both results are shown.
- **d. For licalib_tilted_ground, S1 and S2 move the start and the prior on the translation together.** Reason: its settings hold a prior equal to
  the start, which would otherwise hide a dependence on the start.
- **e. Gravity from a flat recording follows the rule above** (first flat sequence by name), with the authors' value shown beside it. Reason: their
  settings give a value but do not name the sequence it came from.

The criteria are closed again. A further change needs the managing session's agreement first; after the first run there are no changes, only
notes of what was found.

### Amendment 8b (2026-12-22, before any run, no data on this PC yet)

Written after the authors' per-sequence result files in the repository of licalib_tilted_ground had been seen. The reason for it comes from the
settings and the source, not from those results. Limits, sequences and verdict words are unchanged.

- **Additional run on the tilted Husky sequences**, licalib_tilted_ground: `flat_ground_assumption` false, and gravity in the IMU frame from the first
  flat sequence (rule e), in m/s². Everything else as in the authors' settings, with the same starts. The authors' settings stay the **main run**.
  The verdict rules apply to each of the two separately, and both are shown.
  Reason: the authors' settings for these sequences have `flat_ground_assumption: true`. In the source the orientation term then expects the
  ground normal along gravity and leaves the flat-ground gravity unused, so the tilted-ground term described in the paper does not run.
- **Erratum to 8a (d):** licalib_tilted_ground has no prior on the translation. The value `Trans_prior` is read and printed, and used nowhere
  else in the source, so the reason given there is wrong. The procedure is unchanged: S1 and S2 set both values.

The file is closed until the first run, and after the first run for good.

## Addendum 9 (2026-12-23): AprilGrid corners (KI-18, KI-22) and bent boards (KI-23), fixed before any run

The owner agreed to all three on 2026-12-23. They reach the program together, so versions move once; they are measured one after the other.

### Steps

| Step | What | Data |
|---|---|---|
| A0 | Today's program, twice | all |
| A1 | KI-18 alone: 0.5 px (in the picture that was searched) out of every AprilGrid corner, before it is moved out or refined | all |
| A2 | KI-22 on top of A1: the candidates below | development only |
| A3 | A1 + the one chosen in A2 | all, once |
| A4 | KI-23 on the corners of A3 | all |

Data, variants and references are those of sections 1 to 3. **Development**: cam0 of EuRoC `cam_april` and `imu_april`, and of TUM-VI calib-cam1 and calib-imu1 at 512 and
1024 px. **Hold-out**: the other AprilGrid sequences and cameras. They are not new: their results of today, and what half a pixel does to
some of them by calculation, were seen (`aprilgrid_half_pixel.md`). They are held out from the choice in A2 only.
**Control**: all checkerboards (EuRoC, KITTI, own), intrinsics and LiDAR–camera.

The rig's AprilGrid is bent. Its recordings are shown for A1 to A3 and decide nothing.

### Quantities

Difference from the published values, for each run: model difference (RMS), fx [%], cx, cy [px]; camera–IMU rotation [deg], translation [mm], time
offset [ms]. Spread: the smallest and largest value among today's default run and its five subsets (A0). For simulated boards: distance from the true corner.

### Stop signs (then it is reported and nothing is adjusted)

A1 is compared with A0, and A3 with A1, so the two causes are not mixed.

1. **Intrinsics, each AprilGrid case.** The default run's model difference or |fx| difference is larger than the largest of the six runs of that case before the step;
   or the median of the model difference over all cases is larger than before.
2. **Principal point.** A1: over the cases with separated corners, |mean cx| or |mean cy| difference (signed mean, 512 px and 1024 px apart) is larger than before,
   or the RMS over these cases of the cx or of the cy difference is: taking out a common error lowers it, so if the scatter grows, something else happened. The single
   cases are listed and marked better or worse, not judged; more worse than better in |cx| or in |cy| at one size goes into the first line of the report. A3: |cx| or |cy| of a case is larger than the largest of its six runs in A1.
3. **Camera–IMU at EuRoC and TUM-VI 1024 px.** With mscal's own intrinsics: a run is above the largest of its group (EuRoC; TUM-VI 1024 px) before the step, in rotation or translation.
   With the published intrinsics, A1: the rotation does not move by what half a pixel makes at that focal length (0.106° at TUM-VI 1024 px) within 0.02°; A3: as with its own.
   In every case: a run accurate before by section 2 is not any more. TUM-VI 512 px is shown and not judged: today it is 0.8 to 5° off.
4. **A run that succeeds before the step fails after it.**
5. **Control.** Any checkerboard result differs from A0 by more than the two A0 runs differ from each other. If those two are identical, it has to be identical.
6. **Checks.** A check changes from Failed or Inconclusive to Passed while the result is not nearer to the published value. Every changed outcome is listed, in both directions.
7. **The simulation before the change (x and y apart).** If the error of separated corners is not 0.5 px in x and in y (within 0.1 px, `upsample` 1), work stops before any code takes 0.5 px out.

**These rules were shaped by calculations on the stored results of 2026-10-28, before any run**, and by the managing session's additions (the RMS and sign 7). The first draft judged |cx| and |cy| case by case. Half a pixel taken out
by calculation would have broken that rule in 6 of the 19 cases with a published value, all at 512 px, although the mean and every model difference with separated corners get better or stay: within one recording the
subsets differ less than the recordings differ from each other, so the rule punished taking out an error common to all. In the same way the
rotation with the published intrinsics would have broken a limit of "the largest today" (0.083° against 0.070°).

Weak spot, known now: at calib-cam2 and calib-cam8 (512 px) the subsets differ by up to 37 px in model difference, so sign 1 can hardly fire there. The median is meant for that.

### What counts as better

- **A1:** simulated corners within 0.1 px of the truth on average, in x and in y, separated and not, with and without `upsample`; x and y shown apart; and at TUM-VI 1024 px, |cx| and |cy|
  difference (signed mean) smaller than today. EuRoC is not expected to show it.
- **The simulation carries the proof**, as the published values leave a question in y (see Expected, 1). So its own pixel convention is checked: each simulated picture also holds a
  checkerboard, drawn by the same code, and the checkerboard search has to find its corners within 0.1 px of the truth too, in x and in y.
- **Shown, not judged:** for each EuRoC camera, the principal point from the checkerboard minus that from the AprilGrid, before and after. It depends on no published convention.
- **A2 / A3:** simulated corners nearer to the truth on blurred pictures, and no stop sign.

### How the window is chosen (A2)

Candidates for the half-window: fixed 2 (today), 3, 4, 5, 6 px; and 1/20, 1/15, 1/10 of the tag's shortest side in the picture, never under 2 or over 6 px. Each for not separated
corners only, then the best one also for separated corners.

Simulated boards with known corners: tag sides of 25, 40, 60, 100 and 180 px, blur 0.7, 1.2, 1.8 and 2.5 px,
gaps between the black squares of 0, 1, 2 and 4 px and of 0.3 tag sides, facing and tilted by 40°, separated and not, with noise.
1. Out: a candidate with a stop sign against A1 on the development data, or worse than the 2 px window by more than 0.02 px (RMS) in any simulated case.
2. Of the rest, the smallest RMS over all simulated cases. Within 0.02 px of each other: the smaller window.
3. Separated corners are refined only if that passes 1 as well. (Measured once with 2 px, and worse: EuRoC 0.44 to 1.55 px, TUM-VI 1024 px 0.25 to 1.14 px.)
4. If nothing but 2 px is left, KI-22 stays open and A3 is A1.

A smaller reprojection error alone is no reason for a choice.

### Bent boards (A4)

- The value: how far the board's middle stands out of the plane of its corners [mm], along the rows and along the columns, with its own uncertainty.
- The public boards are taken as flat. **Nobody measured that**, so a warning there is *called* a false alarm and may be a real bend.
- Proposed limit 3 mm. Shown: the value of every default run and subset on every public board, and how many would warn at 2, 3, 4 and 5 mm, and how many stay silent.
- The limit is fixed by the managing session after that, not by this file. Advisory in every case.

### Expected (written down to be proven wrong; numbers marked c are calculated from the stored results)

1. TUM-VI, separated corners: mean principal point +0.62 / +0.37 px becomes +0.12 / -0.13 px (c) at 1024 px, and +0.50 / +0.31 becomes 0.00 / -0.19 px (c) at 512 px. Focal lengths
   and RMS do not move. RMS over the cases, cx / cy: 0.62 / 0.38 -> 0.12 / 0.16 px at 1024 px (2 cases), 0.57 / 0.36 -> 0.26 / 0.27 px at 512 px (11 cases) (c). Single cases at
   512 px: cx 8 better and 3 worse, cy 6 better and 5 worse (c). **In y the step overshoots**: the published values alone do not say that it is half a pixel there. Median model difference over all cases 1.16 -> 1.03 px (c).
2. Camera–IMU with mscal's own intrinsics: the rotation hardly moves, as the principal point takes the shift up.
3. Camera–IMU with the published intrinsics, TUM-VI 1024 px: the rotation moves by 0.106° (c), and **does not get nearer** to the published value: 0.039 to 0.070° becomes
   0.046 to 0.083° (c), four of eight runs better, four worse. So this does not speak for the half pixel. It only shows that the change arrives.
4. EuRoC, not separated: under 0.5 px of change in A1, so checkerboard minus AprilGrid stays about where it is: +1.5 / -1.8 px (cam0) and -4.4 / -2.7 px (cam1) in the stored results.
5. KI-22 gives nothing on EuRoC and TUM-VI (sharp pictures).
6. No checkerboard changes.

The stored results are older than today's way of deciding whether the corners are separated, so the groups may turn out a little different.

### Amendment 9a (2026-12-23): "no refinement" is a candidate too

**Added after the simulated boards were seen**, and before any real recording was calculated with it. Stop signs, data and the rule of choice are unchanged.

- **What was seen** (300 kinds of pictures, 6 of each; today's library, the change applied outside it). Before the change the corners are off by +0.500 / +0.501 px (x / y) separated and
  +0.496 / +0.497 px not separated and not refined; the checkerboard in the same pictures by 0.000 / 0.000. So sign 7 does not fire.
  With the half pixel out, not separated corners are 0.086 px (RMS) from the truth without refinement, and 0.538 px with today's window of 2 px.
- **Why:** the library fits lines to the tag's edges, over their whole length. The refinement looks at a small window around the corner, and across a gap between the black squares that window holds two
  corners. Larger windows hold more of both, and are worse in the simulation wherever there is a gap.
- **The candidate:** no refinement of not separated corners (`subpix_window` 0). Separated corners are not refined today, so then both are treated alike.
- **Against it:** the simulation is ideal (straight edges, even blur, no lens distortion, no ink that ran). EuRoC and TUM-VI decide. If it breaks a stop sign there, it is out like any other candidate.
- **The 2 px window stays the one all are compared with** (rule 1), after the half pixel is out.

What it would change for stored tasks, if it wins:

- Every run stores `subpix_window` in its resolved target, and so do tasks made by the page. A stored 2 goes on meaning 2: such a task, run again, gets corners without the half pixel but still refined with 2 px. It
  cannot be told whether somebody chose the 2 or only got the default, so it is not changed silently. Only targets made after the change get 0.
- An old record without the field goes on meaning 2.
- A run says in its resolved target what it used, so two runs of different age can be told apart.
- With an AprilGrid whose print is not stated, the program compares both ways of finding corners by how flat the board comes out. Other corners can turn that decision round. Every recording in which it does is listed.

The page searches large pictures at half size. There +0.056 / +0.058 px stay on average with the half pixel out (measured, simulated boards, separated), inside the 0.1 px. Where
they come from is *read in the library's code, not measured*: the half-size picture takes every second pixel, so the first guess of an edge lies half a pixel too far right and
down; the search along the edge then takes a weighted mean over 3 px to either side of that guess, and an edge blurred wider than that keeps a little of it.

### Amendment 9b (2026-12-23): two causes of A1's fired signs are tested before anything goes on

**Written after A1 was seen, before any of this was run.** A1 fired 22 lines. Two are rounding and two are checks on single subsets. For the other 18 a cause was named and not proved. No sign, limit or
number of A1 changes, and all 22 lines stay in the record as fired. A2 waits.

**Proof 1: is it the choice of pictures?** (Sign 3 with own intrinsics, 10 lines.) TUM-VI 1024 px cam0, calib-imu1 to 4, and EuRoC cam0.

- Run: the camera's intrinsics on one fixed list of pictures, with the program of A0 and with that of A1, no pictures held out. Then camera–IMU on each recording, each program with its own intrinsics.
- The list: the pictures that both default fits kept in A0 and in A1. The fit may still drop some. Then those are taken off for both, and both are fitted again, until both use the
  same pictures (at most 5 rounds; if they never do, the proof failed). The list is chosen by this rule only, never by the result.
- Compared with the group's largest rotation and translation error in A0, as in sign 3: TUM-VI 1024 px 0.061656 deg and 2.6448 mm, EuRoC 0.332040 deg and 9.1269 mm. **"Above" means by more than
  0.001 deg or 0.1 mm.** These limits are the runs repeated here, so without a margin the last digits would decide. What has to be explained is 0.007 to 0.015 deg.
- The proof counts only if both programs decide the board's print alike, and as in the stored runs. If the list turns out to be the one A0 used, A0 has to give its stored results again.

| Outcome | It means |
|---|---|
| TUM-VI: cx and cy move by -0.500 px (within 0.01), the rotation by at most 0.005 deg, and no error is above the group's largest | the choice of pictures was the cause |
| An error with the half pixel out is above the group's largest, and without the change it is not | the half pixel does it: stop, KI-18 does not land |
| Without the change an error is above the group's largest on the fixed list as well | the list does it, not the half pixel; reported, the managing session decides |
| Anything else | not explained; reported, the managing session decides |

EuRoC is judged by the last three rows and by "no error above the group's largest" only. Its corners are not separated and are refined with 2 px, so the half pixel does not arrive as a whole (simulated: 0.17 of 0.50 px is left before the change), and
-0.500 px is **not** expected there. Its group is a single result and its corners really do move, so a small growth can come out even if nothing is wrong.
If it is above by more than the margin it is still reported as fired, and the managing session decides.

**Proof 2: was 0.106 deg the wrong calculation?** (Sign 3 with published intrinsics, 8 lines, 0.064 to 0.081 deg.) It took the whole half pixel as a turn of the camera.

- Calculation, no picture: TUM-VI's board (6 x 6 tags of 88 mm) is projected with the published 1024 px intrinsics of each camera, all corners are moved by -0.5 px in x and y, and the pose is solved again with the intrinsics held.
  Shown by distance (0.4 to 2 m) and tilt (0, 20, 40 deg): the turn, and the board's sideways move.
- The same for the poses of the board in the stored pictures of calib-cam1 at 1024 px. The poses of the four IMU recordings are not stored, so this is a stand-in for them.
- Explained if, for both cameras, the size of the average turn (the length of the mean turn vector) over those stored poses is 0.06 to 0.08 deg, with the signs measured in A1 (camera axes: x plus, y minus, z small). Otherwise not.
- From the stored A0 and A1 results, for the eight lines: lever arm error before and after, mean and RMS of the rotation error before and after. Shown, not judged.

If both causes hold, KI-18 lands in its turn and A2 starts. If one does not, nothing goes on before the managing session has decided.

**How proof 1 was read (written after it ran).** The managing session had ordered: "If the rotation error is still above the group's largest with the pictures fixed, the half pixel itself does it: stop, KI-18 does not
land." The table above splits that case (third row), and the managing session had not read the split before the run. With the pictures fixed, the old program is above the limit too, at TUM-VI and at EuRoC: by the
first wording the proof fired, by the table it was for the managing session to decide. It accepted the split and the margin afterwards, because the first wording compared with the stored limit and not with the old program on the same pictures.
TUM-VI is accepted as explained. EuRoC cam0 is **open**, to be judged with A2.

**Proof 2 did not pass its rule**: 0.100 deg (cam0) and 0.102 deg (cam1), where 0.06 to 0.08 was asked for.

### Amendment 9c (2026-12-23): the turn from turning speeds

**Written after proof 2 failed, before this is run.** The guess: camera–IMU takes its rotation from turning speeds between neighbouring pictures, not from the average pose, and the turn that half a pixel makes differs
from pose to pose. Then the rotation it finds is not the average turn.

- Pictures: calib-imu1 to 4 at 1024 px, cam0 and cam1, all pictures. The board is found once in each. Intrinsics: the published ones. The program's own functions are used for pose, turning speeds, time shift and rotation.
- **a, the corners as found and moved by -0.5 px:** each through pose, turning speeds and rotation. How far does the rotation move?
- **b, the turn calculated:** at every pose the board is projected, moved by -0.5 px and solved again, without any measured corner. Each pose is turned by its own calculated turn; then as in a.
- **c, the average turn** over the same poses, from the moved corners and from the calculation.
- **d, control:** every pose turned by the same average turn. If the differences between poses are the cause, the rotation has to move by that average here.

Controls, or the test does not count: the rotation of the corners as found is A0's stored one, and that of the moved corners A1's, each within 0.001 deg.

**Explained if** a and b each come out within 0.01 deg of the movement measured in A1, in all eight lines, **and** d gives the average turn within 0.005 deg. a alone would prove little: it is nearly A1 over again, and only shows that
nothing but the corners changed. b and d carry the guess. Anything else: not explained, stop.

**Result (written after it ran): explained, eight of eight.** a and b agree with A1 within 0.0001 deg, d with the average turn, the controls within 0.00001 deg. Numbers of A1 and of the proofs: `aprilgrid_half_pixel.md`. The managing session accepted
it, KI-18 lands and A2 starts.

### Amendment 9d (2026-12-23): how A2 is judged, written before A2 runs

Candidates, data and the rule of choice are those of addendum 9 and 9a. The simulated boards were seen before 9a. This says what was left open.

- **Compared with A1**, on the development cases only: intrinsics of EuRoC `cam_april` cam0 and calib-cam1 cam0 at 512 and 1024 px (default, k3 where it exists, five subsets), camera–IMU of `imu_april` and calib-imu1 at 512 and 1024 px, cam0.
- **Signs, as for A3:** 1; 2 (|cx| or |cy| of a case larger than the largest of its six runs in A1); 3 (with mscal's own and with the published intrinsics, each against the largest of its group in A1: rotation, translation; and accurate before,
  not any more), 512 px shown and not judged; 4; 6. Sign 5: no checkerboard passes through this code; those of A3 judge it.
- **Margins:** sign 3 more than 0.001 deg or 0.1 mm (as in 9b); signs 1 and 2 more than 0.0001 px or %, so that rounding does not decide (A1's cause 3). Each fired sign is listed with its size.
- **Simulated cases** for rule 1 and 2: not separated, half pixel out, full-size and half-size search, each kind of picture by itself.
- **Control:** the program of the candidates with the 2 px window has to give A1's results exactly. If not, nothing of A2 counts.
- **By name, for every candidate:** EuRoC cam0, where A1 left a question: model difference (A0 1.74, A1 2.32 px), cx, cy, checkerboard minus AprilGrid, and the camera–IMU rotation. Nearer to A0 is no aim, nearer to the published values is.
- **Known weakness:** EuRoC is the only development recording that is really not separated. TUM-VI's 1024 px corners are separated, so a window for the others cannot change them unless it turns a print decision round; calib-cam1 at 512 px is taken as not separated, and
  wrongly (KI-17). The group of EuRoC in sign 3 is one result.
- The candidates are switched by a variable in a test build that is never committed.
- Nothing is chosen or changed before the managing session has seen the table.

**Result (2026-12-23, written after it ran): every candidate is out. The 2 px window stays, KI-22 stays open, A3 is A1.** Decided by the managing session, by the rule above. Control: the test build with 2 px gives A1 exactly, 28 of 28 runs. No print decision turned round.

"Worse in": kinds of simulated pictures, of 461, in which the candidate is worse than 2 px by more than 0.02 px. "Signs": lines fired on the development recordings; EuRoC with its own intrinsics counts twice (two search ranges). The rest is EuRoC cam0; the published values are the aim.

| Window | Simulated RMS [px] | Worse in | Signs | Model difference [px]: default (mean with subsets) | cx / cy [px] | Checkerboard minus AprilGrid, cx / cy [px] | Rotation error [deg]: own / published intrinsics | Lever arm error [mm]: the same |
|---|---|---|---|---|---|---|---|---|
| 2 px (today) | 0.54 | - | 0 | 2.32 (3.05) | -2.29 / -0.57 | +2.10 / -1.68 | 0.347 / 0.253 | 8.9 / 9.5 |
| none | 0.12 | 7 | 9 | 2.50 (2.95) | -2.54 / +0.08 | +2.35 / -2.33 | 0.306 / 0.257 | 8.5 / 8.5 |
| 3 px | 0.71 | 175 | 8 | 2.11 (2.69) | -1.92 / +0.79 | +1.73 / -3.04 | 0.237 / 0.313 | 8.2 / 8.8 |
| 4 px | 0.75 | 201 | 10 | 2.27 (2.67) | -2.09 / +0.81 | +1.90 / -3.06 | 0.264 / 0.343 | 8.3 / 9.1 |
| 5 px | 0.93 | 232 | 6 | 2.32 (2.56) | -2.09 / +0.92 | +1.90 / -3.16 | 0.250 / 0.240 | 8.8 / 9.6 |
| 6 px | 1.14 | 281 | 7 | 2.14 (2.47) | -1.95 / +0.33 | +1.76 / -2.58 | 0.276 / 0.265 | 7.4 / 8.1 |
| 1/20 of the side | 0.79 | 140 | 2 | 2.28 (2.87) | -2.28 / -0.52 | +2.09 / -1.73 | 0.342 / 0.253 | 9.3 / 9.5 |
| 1/15 | 0.90 | 182 | 3 | 2.33 (2.80) | -2.39 / -0.02 | +2.20 / -2.23 | 0.345 / 0.239 | 10.1 / 10.3 |
| 1/10 | 1.00 | 216 | 4 | 2.40 (2.71) | -2.20 / +1.04 | +2.01 / -3.29 | 0.240 / 0.287 | 9.0 / 9.3 |

Signs with their sizes. 1, 2 and 6 all are calib-cam1 512 px cam0 (sign 6: model difference before → after of a run in which a check passes now):

| Window | Fired |
|---|---|
| none | 1: model difference 2.28 (largest 1.20); 1: dfx 0.85 (largest 0.67); 2: dcx -0.39 (largest 0.31); 6: subset1 0.50 → 5.83 px; 6: subset2 0.69 → 3.32 px; 6: subset4 0.34 → 2.84 px; 6: subset5 0.31 → 6.40 px; 3: EuRoC ref_intr rotation 0.257 (group 0.2525); 1: median 0.8927 → 2.2841 px |
| 3 px | 6: default 0.89 → 1.07 px; 6: subset1 0.50 → 0.98 px; 6: subset2 0.69 → 2.89 px; 6: subset3 1.20 → 7.70 px; 6: subset4 0.34 → 3.72 px; 6: subset5 0.31 → 3.48 px; 3: EuRoC ref_intr rotation 0.3132 (group 0.2525); 1: median 0.8927 → 1.0700 px |
| 4 px | 1: model difference 10.33 (largest 1.20); 1: dfx 1.32 (largest 0.67); 2: dcx -0.43 (largest 0.31); 2: dcy -0.74 (largest 0.56); 6: subset1 0.50 → 23.34 px; 6: subset2 0.69 → 13.40 px; 6: subset3 1.20 → 8.89 px; 6: subset4 0.34 → 4.59 px; 3: EuRoC ref_intr rotation 0.3434 (group 0.2525); 1: median 0.8927 → 2.2710 px |
| 5 px | 1: model difference 59.30 (largest 1.20); 1: dfx 14.16 (largest 0.67); 2: dcx 6.07 (largest 0.31); 2: dcy 1.49 (largest 0.56); 6: subset2 0.69 → 55.86 px; 1: median 0.8927 → 2.3195 px |
| 6 px | 1: model difference 62.74 (largest 1.20); 1: dfx 24.21 (largest 0.67); 2: dcx 11.90 (largest 0.31); 2: dcy -6.62 (largest 0.56); 6: subset2 0.69 → 178.85 px; 3: EuRoC ref_intr rotation 0.2645 (group 0.2525); 1: median 0.8927 → 2.1358 px |
| 1/20 of the side | 3: EuRoC own_intr translation 9.29 (group 8.91); 3: EuRoC own_intr_shift0.2 translation 9.29 (group 8.91) |
| 1/15 | 3: EuRoC own_intr translation 10.07 (group 8.91); 3: EuRoC own_intr_shift0.2 translation 10.07 (group 8.91); 3: EuRoC ref_intr translation 10.26 (group 9.53) |
| 1/10 | 3: EuRoC own_intr translation 9.02 (group 8.91); 3: EuRoC own_intr_shift0.2 translation 9.02 (group 8.91); 3: EuRoC ref_intr rotation 0.2866 (group 0.2525); 1: median 0.8927 → 0.8935 px |

- **No refinement** is out by 7 kinds of simulated pictures, all without a gap between the black squares, 2 of them at full size, and by its signs. It is better than 2 px by more than 0.02 px in 439 of the 461. Most of its signs are calib-cam1 512 px cam0, which is searched with the wrong print (KI-17).
  Choosing it now would be a rule changed after the results.
- **EuRoC cam0 stays open.** The model difference was 1.74 px before KI-18 and is 2.32 px since; the best window reaches 2.11 px and makes the rotation with the published intrinsics worse. cx stays about 2 px off with all of them.

### Amendment 9e (2026-12-23): how A4 is judged, written before it runs

Corrected once the same morning, also before anything ran: the first text's control could not have failed (residuals of a solve put back unchanged come out as they went in), it did not say which uncertainty belongs to the larger of two values, and it counted 16 default results of TUM-VI where there are 18.

A3 is A1, so the pictures are those of A1's runs. Nothing is searched or calculated again in the program; the board's shape is solved from the stored corners, outside it.

**The shape.** z = a X² + b Y² + c X Y, with X and Y from -1 to 1 over the outermost corners of the board (of the whole board, not of what was seen). a is how far the two ends of the middle row lie behind the board's middle, b the same for the middle column [mm]; that is what a ruler shows. Plus = the middle stands out towards
the camera. c is the twist. Solved together with the camera (the model of the run), a pose for each picture and, for an AprilGrid, one shift of the tag corners outwards. Start: the run's result and a flat board. Pictures: those the run used to calibrate.

**The values** that are judged: |a| and |b|, each with its own uncertainty. Shown beside them: the larger of the two diagonals |a + b ± c|, and a and b without the corner shift.

**The uncertainty u:** the larger of the formal one (scaled by the residuals) and the one from leaving out each fifth of the pictures in turn (blocks in time, jackknife: the root of 4/5 of the summed squares about the mean).

**What a limit L would do,** for each of the two:

- *Would warn:* value - 2 u > L; or value > L and 2 u <= L.
- *Cannot tell:* 2 u > L, and no warning.
- *Quiet:* the rest.

The run warns if one of the two warns. It is silent (cannot tell) if none warns and at least one cannot tell; also with fewer than 8 pictures, or when the solve or one of the five does not end within 100 steps. Beside it the strict count, value - 2 u > L alone, to see how many warnings rest on the second half of the rule.

L = 2, 3, 4 and 5 mm. Default runs and the five subsets; k3 is the same pictures and is left out. EuRoC and TUM-VI are the public boards. The own checkerboard is shown apart. **KITTI is not judged:** each of its boards is another one and is seen in one position only, so there is no
shape to solve; the check would be silent there.

**No public board is known to be flat:** no measurement of any of them was found in the files of the data. A warning is *called* a false alarm.

**Is it the board or the method?** TUM-VI is taken as one board in 18 default results (sixteen at 512 px, two at 1024 px), EuRoC's AprilGrid is one in two. A real bend has to come out with the same sign and size in all of them, in both cameras. The spread of a and b over them is set beside the usual u. **If the spread is much larger than u, u is too small and the counts are not to be trusted;** that then stands first in the report. In four of the 18 (calib-cam1_512 and calib-cam8_512, both cameras) the program decided for the other print than in the rest; they are named and also counted apart.

**Before the run,** on four runs (EuRoC AprilGrid and checkerboard cam0, TUM-VI calib-cam2_512 cam0 and calib-cam1_1024 cam0): with a flat board and no shift the solver has to give the run's own result again: fx, fy, cx, cy within 0.1 % of fx, RMS within 0.002 px. If not, stop.

**Controls, or the table does not count,** on every default run: corners are calculated for a flat board and for one with a = 4 mm, with the camera and the poses of the solve; on them go the found residuals, each picture's whole field multiplied by +1 or -1 at random (ten draws, fixed seed; the pattern within a picture stays). Judged on the runs that are not silent at 3 mm:

- the mean over the draws is within 0.5 mm plus its own standard error of what was put in, for a and for b;
- over all these runs together, single draws lie within 2 u of what was put in at least 85 times in 100 (95 would be right).

What the control cannot show: an error of the lens model that looks like a bend. Only the comparison between cameras and recordings of the same board can.

**The rig, not judged:** its AprilGrid recordings of 2026-12-11 19:24, 12-16 and the three of 12-22, read only. They have no stored run of A1. Its pictures: the board searched as separated with the half pixel out, then 50 pictures with at least 24 corners, evenly over the recording, and beside it one still picture per hold where there are at least 8 holds (as in `two_boards.md`); the camera is first solved flat.
Expected from `two_boards.md`: a about +6.5 mm, b about +2.5 mm. The ruler is the real check.

**Expected:** EuRoC under 2 mm in every default run. TUM-VI: not known; the subsets at 512 px mostly silent.

Nothing in the program changes before the managing session has read the table and fixed a limit.

**Result of A4 (2026-12-23).** Measured on real recordings, except where it says control. Every run by itself: [bent_board_runs.md](bent_board_runs.md). The solver gave the four runs' own results again, the controls hold: worst mean error 0.25 mm, 845 of 920 single values within 2 u (91.8 %; 95 would be right).

First, as the rule asks: **u is too small for b and for the twist, hardly for a.** Over the 18 default results of TUM-VI a and b both spread by 0.5 mm (standard deviation), the usual u is 0.3 mm; the spread squared, against u squared, is 1.3 for a, 5.5 for b, 6.5 for c (1 would be right). The two cameras of one recording agree better than
the recordings do (calib-cam6: a -1.2 and -1.0, b +1.2 and +1.0 mm). The board itself may have changed between them, or it is the method: not known. With 0.5 mm added to every u
(done after the fact, root of squares) no count of warnings changes; one default result (at 2 mm) and at most two more subsets become silent.

| Would warn / silent / quiet | runs | 2 mm | 3 mm | 4 mm | 5 mm |
|---|---|---|---|---|---|
| Public, default | 22 | 0 / 0 / 22 | 0 / 0 / 22 | 0 / 0 / 22 | 0 / 0 / 22 |
| Public, subsets | 110 | 0 / 19 / 91 | 0 / 9 / 101 | 0 / 8 / 102 | 0 / 3 / 107 |
| Own checkerboard (smoke_002), default | 1 | 1 / 0 / 0 | 1 / 0 / 0 | 0 / 0 / 1 | 0 / 0 / 1 |
| Own checkerboard (smoke_002), subsets | 5 | 2 / 3 / 0 | 4 / 0 / 1 | 1 / 0 / 4 | 0 / 0 / 5 |

KITTI's 20 default results and 100 subsets are not in it, they were not solved (see above). All silent public subsets are TUM-VI's. Those of the four recordings decided for the other print (calib-cam1_512, calib-cam8_512, both cameras) are 11, 7, 7 and 3 of 20 at 2, 3, 4 and 5 mm; the rest 8, 2, 1 and 0 of 70. One subset has too few pictures
(calib-cam8_512 cam1 subset2, 7). No public board warns, so there is none to name; none is known to be flat by measurement either. In mm, + = middle towards the camera, default results:

| Board | a (along the rows) | b (along the columns) | usual u |
|---|---|---|---|
| EuRoC AprilGrid, cam0 / cam1 | +0.9 / +0.9 | +1.2 / +1.4 | 0.2 to 0.4 |
| EuRoC checkerboard, cam0 / cam1 | +0.5 / +0.3 | +0.4 / +0.6 | 0.1 to 0.4 |
| TUM-VI, 18 results | -1.2 to +0.7 | -0.8 to +1.2 | 0.3 |

**The own checkerboard warns: a false alarm, from a lens term the run leaves out.** a is -3.2 ± 0.7 mm (middle away from the camera). Tried after the fact: k3 solved together with the shape (the solver gives the five stored k3 runs again). Then a is -0.5 ± 0.6 mm and b +2.0 ± 0.6 mm; no warning at 3 mm in the default run or the
five subsets, at 2 mm in four of the six. EuRoC's values also get smaller with k3 (AprilGrid b from +1.2 / +1.4 to +0.5 / +0.5; checkerboard all within 0.2). The rig's AprilGrid does not change (at most 0.1 mm). TUM-VI's lens model has its four terms already.

**The diagonals are not judged,** only a and b. They are larger: EuRoC's AprilGrid 2.1 and 2.8 mm, the own checkerboard 3.7, the rig's AprilGrid 7.7 to 9.5. A limit of 3 mm is one for a and b.

**The twist c is not judged.** TUM-VI shows about +1 mm in calib-cam1 to cam4 and near 0 in the others.

**The rig, not judged** (50 pictures evenly / one still picture per hold). Pictures above three times the median error were left out first, which 9e did not say: 1, 0, 3, 1 and 0 of the 50. Here too ± may be too small:

| Recording | a | b |
|---|---|---|
| AprilGrid 12-11 19:24 | +6.5 ± 0.1 / +6.7 ± 0.2 | +2.5 ± 0.2 / +2.6 ± 0.2 |
| AprilGrid 12-16 | +6.3 ± 0.1 / +6.4 ± 0.3 | +2.8 ± 0.3 / +2.5 ± 0.5 |
| AprilGrid 12-22, first | +6.8 ± 0.3 / +6.9 ± 0.2 | +2.0 ± 0.4 / +1.9 ± 0.5 |
| AprilGrid 12-22, second | +7.9 ± 0.6 / +6.9 ± 0.4 | +0.2 ± 0.6 / +0.5 ± 1.1 |
| AprilGrid 12-22, third | +6.2 ± 0.8 / +5.8 ± 0.4 | +1.2 ± 1.0 / +2.6 ± 0.5 |
| Checkerboard 12-11 | -0.7 ± 0.2 / -0.6 ± 0.3 | +0.3 ± 0.1 / +0.4 ± 0.1 |

The AprilGrid would warn at every limit from 2 to 5 mm in all ten solves, the checkerboard at none. For the ruler: laid along the middle row, the gap at the two ends together with the middle touching should be about 6 to 7 mm each side; along the middle column about 2 mm.

### Amendment 9f (2026-12-23): the bent-board check with k3, written before it runs

Decided by the managing session after reading A4's result: the method with k3 and the limit of 3 mm, both as candidates. **Both were chosen after seeing the data.** The values with k3 of EuRoC, the own checkerboard and the rig are known already (above); new are the controls with k3, the larger u and the counts by it.

**Changed against 9e:**

- Where the run's lens model is the normal one without k3, k3 is solved together with the shape, starting from 0. A run that has k3, and the fisheye model, stay as they are. The run's own result is not touched.
- u is the one of 9e with 0.5 mm added (root of squares): the spread between TUM-VI's recordings.

**Unchanged:** the shape, the values, the rule (would warn / cannot tell / quiet), the runs, 2 to 5 mm shown. The limit is 3 mm.

**Controls,** on every default run, ten draws, fixed seed, as in 9e; judged on the runs that are not silent at 3 mm by the new u:

1. Flat, and a = 4 mm, with the camera of the new solve: the mean within 0.5 mm plus its standard error of what was put in, for a and for b.
2. Single draws within 2 u at least 85 times in 100. Here u is **without** the 0.5 mm: the calculated corners have no spread between recordings, and with it this control could hardly fail.
3. **The one that decides: does k3 swallow a bend?** On every default run of the normal lens model, silent or not: flat, a = 4 mm, and b = 4 mm, put on two cameras: the one of the new solve, and the one of 9e's solve, which has no k3. k3 is free in the solver each time. Same margins as 1. If one fails, this stops and k3 is not the answer.

**What 3 mm means:** what the method can tell from flat on the public boards, not what harms a result. In the simulation of `two_boards.md` 2 mm already cost 1.3 to 1.6 % of the focal length. **Quiet does not mean flat.** The ruler on the rig's two boards is the first independent check. Expected there: AprilGrid about 6 to 7 mm at both ends along
the middle row, about 2 mm along the middle column (less certain); checkerboard under 1 mm along rows and columns.

**Words, proposed.** On the page as a note, only when it warns; the direction with the larger value is named, ± is u:

- Ends behind the middle: "The board seems bent: along its rows the two ends lie 6.5 mm (± 0.5) behind the middle; more than 3 mm. A bent board gives a wrong focal length. Check it with a ruler along the middle row, and use a flat board."
- Middle behind the ends: "The board seems bent: along its rows the middle lies 4.0 mm (± 0.7) behind the two ends; more than 3 mm. (the rest the same)"
- For columns: "along its columns", "along the middle column".

In Details always, both directions with ±, and one of:

- Quiet: "No bend above 3 mm found. A smaller one can still change the focal length."
- Cannot tell: "The pictures cannot tell whether the board is bent by 3 mm. Tilt the board more, and in more directions."
- No value: "Board shape not checked: fewer than 8 pictures.", "Board shape not checked: each board is seen in one position only." or "Board shape not checked: the calculation did not end."

**Result of 9f (2026-12-23).** Every run by itself: [bent_board_runs.md](bent_board_runs.md), the last three columns.

| Would warn / cannot tell / quiet | runs | 2 mm | **3 mm** | 4 mm | 5 mm |
|---|---|---|---|---|---|
| Public, default | 22 | 0 / 1 / 21 | **0 / 0 / 22** | 0 / 0 / 22 | 0 / 0 / 22 |
| Public, subsets | 110 | 0 / 20 / 90 | **0 / 11 / 99** | 0 / 8 / 102 | 0 / 3 / 107 |
| Own checkerboard, default | 1 | 1 / 0 / 0 | **0 / 0 / 1** | 0 / 0 / 1 | 0 / 0 / 1 |
| Own checkerboard, subsets | 5 | 3 / 1 / 1 | **0 / 0 / 5** | 0 / 0 / 5 | 0 / 0 / 5 |

All that cannot tell at 3 mm are TUM-VI subsets, eight of the eleven from the recordings decided for the other print. KITTI is not in it, as in 9e.

**Controls (synthetic noise pattern on calculated corners), all three hold:**

1. Worst mean error 0.39 mm.
2. 856 of 920 single values within 2 u, 93.0 %. By data: TUM-VI 95, own 100, **EuRoC 83**: there u without the 0.5 mm is somewhat small. The rule was for all together.
3. **k3 does not swallow a bend.** On the five default runs with the normal lens model and both cameras, 4 mm put in comes out as 3.87 to 4.08 mm along the rows and 3.95 to 4.12 mm along the columns; flat as at most 0.13 mm.

**The rig, not judged:** the AprilGrid warns at 3 mm in all ten solves (a +5.8 to +7.8, b +0.2 to +2.8 mm), the checkerboard in neither (a -0.7 and -0.6, b +0.3 and +0.4 mm).

**What the check does not see:** a twisted board, its corners alternately up and down, with rows and columns straight. The twist is solved but not judged.

**Accepted by the managing session (2026-12-23), with the words above.** One addition: Details carries the numbers in every state in which there are any: rows and columns in mm with ± u, and the twist marked "not judged"; then the sentence of the state.

**Built the same day** as `board_shape` in the intrinsics validator 1.5.0. Its own code, run on the stored corners: the same values and uncertainties as the table's to 0.0001 mm and the same state at 3 mm in all 138 runs; KITTI's 120 all "each board is seen in one position only". One sentence was added for a record that does not say which board it was.

### Amendment 9g (2026-12-23): the fast trial fit while collecting (KI-16), written before any side-by-side number exists

A first version (08:28 the same day) was replaced before any run: it counted pictures where the guard falls back, and there both sides agree by construction.

**What changes.** While collecting, the page keeps a trial calibration of the pictures taken so far. It gets the choice *fast*: OpenCV solves its equations by LU instead of SVD and leaves out the uncertainties, which the trial does not use. The check after Stop and the run keep the *full* fit of today.
Both start from zero every time. Known so far: single solves of nine sets of pictures agree to 0.0000001 px in the focal length (measured the same morning). Not known: whether ENOUGH stays the same.

**The guard.** When the fast trial is not solved, or its error is above the limit ENOUGH has while collecting (0.95 times that of `rms_px`), the whole trial is done again in full, and that one counts.

**How it runs.** The pictures of a recording go in order of time through the page's own code: the live session, a picture taken when the board is held still and is new. After every picture taken, from the 8th on to the 80th or the end of the recording, the trial is made twice from the same pictures, full and fast with the guard. Each side keeps its own memory
of whether ENOUGH was said. Every picture of the recording is looked at; the page leaves some out when the computer is busy.

**Compared after every picture:**

| | What | Rule |
|---|---|---|
| 1 | solved or not | the same |
| 2 | the pictures used and the pictures left out | the same |
| 3 | every bar met or not, by the limits themselves, by the stricter ones while collecting, and by the latter with only the pictures in the fit | the same |
| 4 | the verdict: ENOUGH by each of the three, and as the page says it | the same |
| 5 | error, tilt, principal point (x, y), the reach worked out with that trial (with two holds and with three) | the largest difference is reported, not judged |
| 6 | what the page asks for next | how often it differs is reported, not judged |
| 7 | the guard | how often it fell back, and why: not solved, or error above the limit; reported |
| 8 | the fast trial as it came, before the guard, on 1 to 5 | reported, not judged |
| 9 | the page's ENOUGH against the full fit by the plain limits, which is what the check after Stop uses | the fast side never says ENOUGH where that says no, unless today's full side does so at the same picture; both counts reported |

**What counts as evidence.** Where the guard fell back, both sides are the full fit and agree by construction. So only pictures that kept the fast result count, and their number is given for each recording. A recording with none is "not tested by this", not "the same". Where the guard falls back the trial costs both fits, so nothing is gained there.

**The same** means: 1 to 4 identical at every picture of every recording, and 9 holds. **If not,** the fast choice is not turned on while collecting, nothing is adjusted, and it is reported. One case where the fast side says ENOUGH and the full side does not is named by itself.

**Recordings:**

- EuRoC `cam_april` and `cam_checkerboard`, both cameras.
- The own checkerboard (smoke_002; its pictures have no times, so each new one is taken as held still), and the rig's checkerboard of 2026-12-11 19:16.
- The rig's AprilGrid of 2026-12-11 19:24 and of 2026-12-16.
- The rig's three of 2026-12-22, read only: files listed before and after, no check run on them, nothing written beside them.
- Two hard cases: TUM-VI `calib-cam2_512` cam0, whose fisheye lens the trial's model does not fit; and EuRoC `cam_april` cam0 with pictures taken that are almost alike (novelty 0.02 instead of 0.2).

**Controls, or the comparison does not count.** The same again, guard on and fallbacks counted, with a fast fit made wrong on purpose (test builds only), on EuRoC `cam_april` cam0 and `cam_checkerboard` cam0:

- the principal point held at the picture's middle;
- the solve stopped after 5 steps, and after 10 (today: at most 100). This is like the risk named below.

At least one of 1 to 4 has to differ in at least one of these controls, at a picture that kept the fast result. A control where every picture fell back is void. If none differs, the comparison is too blind to prove anything, and the fast choice stays off.

**What it cannot show.** A fast trial that passes the guard is not solved a second time. Its error is honest: it is worked out afterwards from the camera and poses that came back. But when the equations cannot be solved, LU takes no step, and OpenCV ends as if it were done; a fit that stopped early with a small error would have a tilt and a principal point
that are not the best ones. The comparison sees that only where it happens in these recordings. The check after Stop, in full, decides in any case.
The two sides are compared in step, picture by picture. On the page the trial runs beside the collecting, so a quicker one is fresher and ENOUGH may come some pictures earlier than today. That is expected and not measured here.

**After the build:** the full suite, then this, then the whole trial timed once more with the PC alone (55 pictures, EuRoC AprilGrid cam0; 15.0 s in full by its parts), and QR beside LU at 55 pictures, for the record. The Jetson is not measured.

**Result of 9g (2026-12-23, 08:53 to 09:10): the same.** On the PC, OpenCV 4.5.4, real recordings; 8 runs at a time, one core each, the data folders mounted read-only. The three recordings of 12-22 were listed before and after: unchanged. The code is that of the commit with this choice.

| Recording | pictures taken | compared | kept fast | fell back (error) | 1 to 4 differ | ENOUGH said, full / fast | error, largest difference | tilt | principal point | reach |
|---|---|---|---|---|---|---|---|---|---|---|
| EuRoC `cam_april` cam0 | 54 | 45 | 45 | 0 | 0, 0, 0, 0 | 21 / 21 | 7e-09 px | 1e-08° | 4e-06 px | 3e-06 px |
| EuRoC `cam_april` cam1 | 51 | 42 | 42 | 0 | 0, 0, 0, 0 | 25 / 25 | 1e-08 px | 8e-09° | 7e-07 px | 9e-07 px |
| EuRoC `cam_checkerboard` cam0 | 67 | 58 | 58 | 0 | 0, 0, 0, 0 | 48 / 48 | 8e-09 px | 4e-08° | 5e-07 px | 4e-07 px |
| EuRoC `cam_checkerboard` cam1 | 28 | 19 | 19 | 0 | 0, 0, 0, 0 | 9 / 9 | 0e+00 px | 7e-08° | 4e-07 px | 4e-07 px |
| own checkerboard, smoke_002 | 14 | 5 | 5 | 0 | 0, 0, 0, 0 | 0 / 0 | 1e-09 px | 3e-08° | 8e-07 px | 4e-07 px |
| rig checkerboard, 12-11 19:16 | 44 | 35 | 35 | 0 | 0, 0, 0, 0 | 0 / 0 | 3e-09 px | 6e-10° | 3e-06 px | 2e-06 px |
| rig AprilGrid, 12-11 19:24 | 60 | 51 | 1 | 50 | 0, 0, 0, 0 | 0 / 0 | 0e+00 px | 9e-09° | 4e-06 px | 3e-06 px |
| rig AprilGrid, 12-16 | 45 | 36 | 36 | 0 | 0, 0, 0, 0 | 0 / 0 | 3e-08 px | 2e-08° | 8e-06 px | 5e-06 px |
| rig, 12-22, first | 60 | 51 | 51 | 0 | 0, 0, 0, 0 | 27 / 27 | 1e-08 px | 5e-08° | 4e-06 px | 5e-06 px |
| rig, 12-22, second | 45 | 36 | 36 | 0 | 0, 0, 0, 0 | 0 / 0 | 1e-08 px | 1e-07° | 3e-06 px | 3e-06 px |
| rig, 12-22, third | 29 | 20 | 20 | 0 | 0, 0, 0, 0 | 0 / 0 | 4e-08 px | 6e-08° | 7e-06 px | 7e-06 px |
| hard: `cam_april` cam0, almost alike | 80 | 79 | 71 | 8 | 0, 0, 0, 0 | 5 / 5 | 9e-09 px | 2e-08° | 1e-06 px | 1e-06 px |
| hard: TUM-VI `calib-cam2_512` cam0 | 4 | 0 | 0 | 0 | not tested by this | 0 / 0 |  | | |  |

Compared at 477 pictures; 419 kept the fast result, and there and everywhere else 1 to 4 were identical. What the page asks for next never differed. The fast trial before the guard gave no difference in 1 to 4 either. Row 9: neither side ever said ENOUGH where the full fit by the plain limits says no.

What limits it:

- **TUM-VI was not tested.** Only 4 pictures were taken, too few for a trial. So nothing is known for a lens the trial's model does not fit.
- **"Not solved" never happened.** That part of the guard is only tested with made-up results.
- On the rig's AprilGrid of 12-11 19:24 the guard fell back at 50 of 51 pictures: its error is around 1 px. No gain there; it counts as evidence with one picture.
- ENOUGH was said in 6 of the 12 runs compared (one recording is in there twice, and each EuRoC recording once per camera). The first trial is at the 10th picture, not the 8th: some are held out, and a trial needs 8 without them.
- Row 9 uses the full fit of the pictures taken live. The check after Stop chooses its pictures anew from the recording, so that check itself was not run here. Row 9 did not fire in any control either: alone it shows little. What carries the result is that 1 to 4 are identical.
- In the almost-alike run the counts 10 to 17 come twice: the way the AprilGrid is printed was decided anew, and pictures were dropped.

Controls, fast fit made wrong on purpose; at pictures that kept the fast result:

| Control | compared | kept fast | differ in 1, 2, 3, 4 |
|---|---|---|---|
| principal point held, `cam_april` | 45 | 45 | 0, 9, 5, 5 |
| 5 steps, `cam_april` | 45 | 13 | 0, 8, 4, 4 |
| 10 steps, `cam_april` | 45 | 31 | 0, 1, 0, 0 |
| principal point held, `cam_checkerboard` | 58 | 58 | 0, 15, 3, 1 |
| 5 steps, `cam_checkerboard` | 58 | 40 | 0, 21, 3, 1 |
| 10 steps, `cam_checkerboard` | 58 | 58 | 0, 14, 11, 9 |

All six differ, none is void: the comparison sees a wrong fit. The guard alone would not have caught them: with the principal point held it never fell back.

The whole trial, 55 pictures, PC alone, median of 5: EuRoC `cam_april` cam0 14.95 s in full, 0.25 s fast (two solves each); `cam_checkerboard` cam0 12.83 s and 0.23 s. QR instead of LU, one solve: 0.57 s and 0.72 s against 0.13 s and 0.23 s. Not measured on the Jetson.

**Addition to 9g (2026-12-23, 09:16), made after the result above and before its run.** The planned hard case with a fisheye lens, TUM-VI `calib-cam2_512` cam0, gave 4 pictures and no trial. In its place: TUM-VI `calib-cam1_1024`, cam0 and cam1.

- **Why this one:** of the five TUM-VI recordings at 1024 px it has by far the most pictures the page would take: 49 (cam0) and 54 (cam1); the others 17 to 22. They were counted without making a trial. What a trial gives on it was not known when it was chosen.
- **Judged as 9g:** rows 1 to 4 at pictures that kept the fast result, and row 9. A difference keeps the fast way off, and the code does not land as it is. If the guard falls back at every picture, it is again "not tested by this".
- The fast trial before the guard is reported beside it, as in row 8: with this lens the error may be above the limit throughout.
- Same program, same settings, data read-only. No controls again: they are of the same program.

**Result of the addition (09:26): again not tested by the rule, but the fast fits themselves agree.** With this lens the trial's error is 2.6 px and more, far above the limit, so the guard fell back at every picture.

| Recording | taken | compared | kept fast | fell back (error) | fast before the guard: 1 to 4 differ | error, largest difference | tilt | principal point | reach |
|---|---|---|---|---|---|---|---|---|---|
| TUM-VI `calib-cam1_1024` cam0 | 49 | 40 | 0 | 40 | 0, 0, 0, 0 | 5e-08 px | 1e-07° | 4e-07 px | 3e-07 px |
| TUM-VI `calib-cam1_1024` cam1 | 54 | 45 | 0 | 45 | 0, 0, 0, 0 | 3e-08 px | 6e-08° | 2e-06 px | 1e-06 px |

- On these two the page takes the full fit every time, so the fast one cannot change what it says. There is no gain in time either.
- "Not solved" did not happen here either.
- The proof and this addition ran on fa50db1 with this change. The commits that came onto the main line since then, up to 31ebaef, do not touch the trial's code (compared file by file); the full suite was run again on both together.

### Amendment 9h (2026-12-23, 11:31): are there cut tags in real recordings (KI-34), written before the measure ran on any of them

**The question.** A tag of the AprilGrid whose black border is cut by a straight bright edge is still read, and the edge is taken for its side. Found in a simulation. Does it happen in real recordings: by a cover, a hand, glare, the board's edge, the picture's edge?

**The measure.** The camera is given (the one stored for that camera; for the rig that of the checkerboard). The board's bend and the corner shift of the search are solved from 80 pictures of the recording; with a fisheye lens the board is taken as flat. Then, for every picture with at least 4 tags:

1. The board's pose, robustly: corners that do not fit lose their weight.
2. For each side of each tag: how far its two corners lie towards the tag's middle from where the board says, the smaller of the two, less the picture's middle value over all sides [px].
3. **A tag is marked when that is more than 0.6 px, and more than 6 times the usual scatter of a side, both in the recording and in the picture** (scatter: 1.48 times the median size).

**Controls, passed before this was written (simulation: research's session 13, 1581 pictures, 42066 tags).** The limit was chosen on them, with the whole session seen.

- 111 tags have a side truly more than 1.5 px inside, in 26 pictures. All 111 are marked, in all 26.
- 52 more tags are marked. All lie under the cover's edge and are truly 0.8 to 1.5 px inside: smaller cuts. In the 795 pictures without a cover no tag is marked.
- 26 pictures have a pose more than 2 degrees off (research counted 20, by the program's own calculation). In 19 of them a tag is marked. The other 7 (2.0 to 3.2 degrees) have no marked tag: something else.
- The scatter there is 0.05 px. Real recordings have more, so there the limit is higher and small cuts stay unseen. That is stated for each.

**Real recordings:** the rig's AprilGrid of 2026-12-11 19:24 and of 2026-12-16; the rig's three of 2026-12-22 (read only, listed before and after); EuRoC `cam_april` and `imu_april`; every TUM-VI calibration recording, 512 and 1024 px; both cameras where there are two. Every picture. Each searched the way its stored run was.

**A mark is not yet a cut.** Every marked tag is looked at in the picture, or 60 per recording, evenly in time, when there are more. It counts as cut only when the black border is seen to be narrower on that side, with what covers it. Otherwise: blur, no visible reason, cannot tell. Marks and seen cuts are reported apart.

**What the measure would see on a real recording.** In 300 pictures of each recording the outer side of a whole outermost row or column of the tags read is moved inwards by 1, 2, 3 and 5 px, on paper only. Reported: how many of these tags are marked. **When fewer than half are marked at 3 px, the recording cannot answer the question for cuts of that size**, and it is said so, not "none".

**Reported per recording:** pictures and tags looked at, scatter, the limit in force, marks, seen cuts with their reason and size.

**What it cannot show.** A cut of a whole outermost row can be taken partly for a turned board, more so with few tags. A side that is out by less than the limit. A tag that was not read any more. The corners come from a tool built before the half-pixel correction (KI-18); that moves all corners alike.

#### Result of 9h (2026-12-23)

**Yes, it happens on the rig, and the edge of the picture does it.** A tag that is partly outside the picture is still read, and its corners are put just inside the picture. No cover, hand, glare or board's edge was found cutting any of the 257 marked tags.

Rig: real-hardware recordings. EuRoC, TUM-VI: public recordings.

| recording | pictures searched / measured | tags | scatter, usual limit [px] | marked | seen cuts (pictures) | size measured [px] | on paper 2 / 3 px marked |
|---|---|---|---|---|---|---|---|
| rig 2026-12-11 19:24 | 1748 / 1154 | 33764 | 0.33, 1.99 | 15 | 10 (6) | 2.4 to 4.9 | 0.23 / 0.68 |
| rig 2026-12-16 | 1826 / 1820 | 62463 | 0.23, 1.41 | 16 | 16 (13) | 1.7 to 5.9 | 0.60 / 0.88 |
| rig 2026-12-22, first | 4188 / 2889 | 88983 | 0.22, 1.29 | 49 | 33 (27) | 1.4 to 6.0 | 0.61 / 0.77 |
| rig 2026-12-22, second | 6133 / 2418 | 74110 | 0.27, 1.59 | 32 | 6 (4) | 2.1 to 3.6 | 0.26 / 0.68 |
| rig 2026-12-22, third | 2402 / 1682 | 51150 | 0.21, 1.25 | 40 | 40 (25) | 1.4 to 6.9 | 0.62 / 0.87 |
| EuRoC cam_april cam0 | 1450 / 856 | 18465 | 0.17, 1.09 | 48 | 8 | | 0.68 / 0.91 |
| EuRoC cam_april cam1 | 1449 / 873 | 19391 | 0.19, 1.15 | 18 | 2 | | 0.67 / 0.91 |
| EuRoC imu_april cam0 | 1439 / 1409 | 45802 | 0.19, 1.15 | 32 | 2 | | 0.73 / 0.93 |
| TUM-VI 1024 px, 5 recordings, both cameras | 8771 / 8771 | 301729 | 0.08 to 0.12, 0.60 to 0.72 | 2 | 0 | | 0.99 to 1.00 / 1.00 |
| TUM-VI 512 px, 12 recordings, both cameras | 12697 / 3258 | 25632 | 0.04 to 0.10, 0.60 to 0.63 | 5 | 0 | | 0.69 to 1.00 / 0.72 to 1.00 |

- Every recording passes "half at 3 px". Cuts of 2 px: the first and the fourth rig recording cannot answer.
- EuRoC `imu_april` cam1: not looked at, the pictures are missing in this copy. The live recordings are unchanged (file list before and after).
- **How "the black border is narrower" was decided.** By eye in the pictures, and with a second measure made after the marks were seen: the tag is compared with the usual look of the same tag, and the share missing at one side is searched. It uses no board and no lens. Control on session 13: 0.99 correlation with the first measure on the 163 cut tags, -0.12 to 0.14 px (1 to 99 %) on uncut ones.
- All 105 rig cuts are confirmed by it (0.8 to 7.8 px missing). All lie along the picture's edge; in 4 of them a last line of white is still visible outside.
- The other 47 rig marks are not cuts of the marked side. In 43 the black is narrower by 0.4 to 1.4 px, mostly on both opposite sides alike: movement blur, some with a pose from few tags. In two, blurred as well, nothing is missing. One more (1.7 px) is blurred too, with nothing in front of it. One has another corner outside the picture.
- EuRoC: the 12 miss 1.5 to 3.1 px and are nearer than 3 px to the picture's edge (1.5 px chosen afterwards). In the other 86 the side found lies on the visible black border; probably the lens model is off near the picture's edge.
- **About covers this says little.** In these recordings hardly anything is held in front of the board.

**The control again, corrected.** The "true corners" used in 9h contain 0.3 px of noise that is not in the pictures (found by the research session). Against the drawn pose: 102 tags have a side truly more than 1.5 px inside, in 24 pictures; all are marked, and still none without a cover. Smallest true movement marked: 0.67 px. Pictures more than 2 degrees off: 22, not 26; 20 of them have a marked tag. The 7 "something else" were the noise. Research's count of 20 holds for the program's own calculation (21 with the better fitting of the two poses; one more, 2.3 degrees, only with the corners used here).

**Added after the marks had been seen, so not covered by the rule:**

- The measure asks for both corners of a side, so it misses a tag with only one corner outside. An estimate from the board's calculated place, rig only: **455 tags in 435 of 9963 pictures (4.4 %) reach more than 1 px outside the picture and are read all the same.** Their worst corner is off by 4.5 px in the middle, 14 px at most (all tags: 1 to 2 px at 95 %).
- A trial on the stored corners: leave out each tag that has a corner found nearer than G px to the picture's edge (half a pixel of KI-18 taken off).

| G [px] | tags left out, rig | of the 455 still in | cuts still in (of 101 with no white seen outside) |
|---|---|---|---|
| 1 | 0.09 % | 241 | 101 |
| 2 | 0.21 % | 85 | 83 |
| 3 | 0.31 % | 5 | 6 |
| 4 | 0.37 % | 0 | 0 |
| 5 | 0.42 % | 0 | 0 |

- With G = 4, tags left out elsewhere: EuRoC 1.64, 1.59 and 0.76 %, TUM-VI 0.03 % (1024 px) and 0.02 % (512 px).
- With G = 4 the rig's pose changes in 827 of 9963 pictures: 0.14 degrees in the middle, 0.94 at 95 %, 5.6 at most; more than 1 degree in 39. In 11 more pictures fewer than 4 tags are left. Which pose is right is not known, there is no truth. What it changes in a camera or camera + IMU result is not measured.

**Proposal for a guard (not built, for decision).** Leave out a tag when one of its corners is found nearer than 4 px to the picture's edge.

- Costs: practically no time (9 microseconds per picture, measured in Python on the PC). It loses good tags in the outermost 4 px, where the lens distortion shows most.
- A bent board or a strong lens cannot mislead it: it uses only the found corners.
- 4 px was chosen after the numbers were seen, on one camera with blurred pictures (about 1.9 px).
- **It does not help against a cover inside the picture**, the case of the simulation. For that, the comparison with the tag's own pattern looks promising: no board, no lens. Not tried as a guard: time, false alarms and blur are open.

### Amendment 9i (2026-12-23, accepted by the managing session 11:53): tags near the picture's edge left out (KI-35), written before any before/after run

**The change.** A tag is left out when one of its corners, as handed out, is nearer than 4 px to the edge of the picture. 0 = off. Before = the same program with 0, so nothing else differs. The reference tool has the same guard: Kalibr, `GridCalibrationTargetAprilgrid.hpp`, option `minBorderDistance`, 4.0 px by default (read in its source). It checks before the corners are refined; here the corners as handed out are checked, because those were measured in 9h.

**Known beforehand (counted on the corners of 9h):** share of pictures that lose a tag: EuRoC 26, 24 and 18 %, rig 3 to 13 %, TUM-VI 1024 px 0 to 4 %, 512 px 0 to 2 %. So EuRoC can show an effect, TUM-VI hardly.

**0. Proof that it is only this.** With 0: corners identical to those of the program without the setting, on every picture of one rig, one EuRoC and one TUM-VI recording. With 4: every tag kept has identical corners. Runs in which no searched picture loses a tag: identical results. The default and 4 set explicitly: identical results. Otherwise stop.

**1. Simulation, corners and pose known.** Boards moved across the picture's edge, sharp and blurred (1.9 px), camera given. Pose error with and without, for the pictures that lose a tag. Stop if the median or the 95 % value is larger with the guard, or if a tag wholly inside and more than 5 px from the edge is lost.

**2. Public recordings against the reference.** Camera: EuRoC cam_april cam0, cam1; TUM-VI calib-cam1 at 1024 px and calib-cam1 to 8 at 512 px, both cameras; the default run and the five subsets of KI-18's comparison. Camera + IMU: EuRoC imu_april cam0, TUM-VI calib-imu1 to 4, with published and with own intrinsics.
Stop signs:
- a. a run fails that succeeded, or the print decision turns round;
- b. camera: the default run's model difference to the reference is larger with the guard than the largest of its six runs without;
- c. camera, EuRoC: the median of the model difference over the 12 runs is larger with the guard;
- d. camera + IMU: rotation, time or lever arm error is larger with the guard than the largest of its group without;
- e. a verdict or a check goes from passed to failed.

**3. Rig, reported, nothing claimed.** 12-11 19:24: focal length and the board's bend, with and without, beside the checkerboard's. The three of 12-22, read only, as far as they compute. Only sign: a run that succeeded fails.

**4. Collecting, by replay**, the three of 12-22 and EuRoC cam_april cam0: at which picture ENOUGH and "Nearly there" come, pictures taken, the coverage picture's fields and the reach, with and without. Stop if ENOUGH does not come any more, or comes more than 10 s of recording later: a sign that brings it to the managing session, not a statement that less is harmless. The seconds are reported in any case, and where and by how much the coverage picture or the reach loses at the edges.

**A stop sign means:** the guard is not made the default; it is reported and nothing is adjusted. Fits may keep other pictures by tiny differences (KI-31): then the run is repeated on one fixed list of pictures and reported beside it; the sign stays fired. What the managing session decides after that is marked as decided after the numbers.
**No sign:** default 4 px, also when the results do not get better. That is said as it is.

#### Result of 9i (2026-12-23, 14:57)

**Stop signs fired in part 1 (one) and part 2 (7 rows, 5 separate cases). Parts 0, 3 and 4: none.** Nothing was adjusted, no other margin was tried. "A -> B" is always without -> with the guard. What the text above left open was written down before the numbers it concerns; where it was later, it says so.

**0. Proof that it is only this** (rig: real-hardware recording; EuRoC, TUM-VI: public recordings).

- Pictures compared, each at full and half size: rig 2026-12-16 1826, EuRoC `cam_april` cam0 1450, TUM-VI calib-cam1 1024 px cam0 436. With 0 all are as with the program without the setting. With 4 every kept tag has identical corners.
- Tags left out, full size: rig 174 of 62463, EuRoC 314 of 18465, TUM-VI 18 of 13554.
- Default (then 4) and explicit 4: identical in 175 of 175 runs. With and without the guard: 117 identical, 58 differ. 56 of the 58 have a picture that loses a tag. The other two, TUM-VI calib-imu2 1024 px cam0 with own intrinsics, lose none; the difference comes through the intrinsics of calib-cam1 (with published intrinsics the case is identical). Accepted by the managing session.

**1. Simulation** (synthetic: 800 drawn boards, sharp and blurred, each searched four ways; error of the whole rotation against the drawn pose, over the pictures that lose a tag). A sign counted in each of the eight groups and in all together; that was written before the run.

| blur, search | pictures | median [deg] | 95 % [deg] |
|---|---|---|---|
| blur 0.8 px, full, not separated | 243 | 0.046 -> 0.032 | 0.537 -> 0.182 |
| blur 0.8 px, half, not separated | 226 | 0.048 -> 0.032 | 0.431 -> 0.168 |
| blur 0.8 px, full, separated | 234 | 0.057 -> 0.047 | 0.323 -> 0.219 |
| blur 0.8 px, half, separated | 221 | 0.059 -> 0.050 | 0.301 -> 0.213 |
| blur 1.9 px, full, not separated | 224 | 0.125 -> 0.116 | 0.642 -> 0.617 |
| blur 1.9 px, half, not separated | 212 | 0.134 -> 0.123 | 0.641 -> 0.648 |
| blur 1.9 px, full, separated | 230 | 0.060 -> 0.046 | 0.397 -> 0.220 |
| blur 1.9 px, half, separated | 220 | 0.058 -> 0.045 | 0.319 -> 0.203 |
| all together | 1810 | 0.072 -> 0.057 | 0.450 -> 0.331 |

- **The sign:** blur 1.9 px, half size, not separated, the 95 % value 0.641 -> 0.648 deg.
- No tag wholly inside and more than 5 px from the edge was lost, no board was lost.
- Smaller in 981, larger in 826 of the 1810 searches. Where a cut tag had been read (1135): median 0.093 -> 0.061. Where only whole tags were lost (675): median 0.045 -> 0.052.
- Cut tags read 1349, left out 1339, staying 10, all at half size, not separated; worst corner of these 11.8 px off.

*Added after the sign, at the managing session's request; it does not un-fire it:*

- In the group that fired, picture by picture: smaller in 112, larger in 100 of 212, median difference -0.003 deg. The 95 % value lies between the 201st and the 202nd picture. With the pictures redrawn 20000 times, 95 % of its changes lie between -0.12 and +0.11 deg.
- Of the 11 worst pictures there with the guard, a cut tag stays in 1; in 4 every cut tag read was left out; in 6 only whole tags were lost.
- A second set of 800 other boards, one set, fixed before it was drawn: no sign; that group 0.161 -> 0.141 (median) and 0.727 -> 0.603 deg (95 %), smaller in 106, larger in 115 of 221. Cut tags read 1490, left out 1479, staying 11: 9 at half size, one at full size with separated corners, and one tag read with a wrong number (KI-36).
- Against the guard there: the 95 % value of the position, blurred, not separated, 0.079 -> 0.083 (full) and 0.075 -> 0.080 tag sides (half); 95 % of the rotation where only whole tags were lost, 0.326 -> 0.364 deg.
- Half size is used only in the live view while collecting (pictures 1400 px wide or more) and by `mscal detect` when asked for. No result comes from it.

**2. Public recordings against the reference.** a, b, c: not fired. d and e fired:

| sign | case | value | limit |
|---|---|---|---|
| d | EuRoC, own intrinsics, time (two rows: two time settings) | 0.163 -> 0.237 ms | 0.163 |
| d | EuRoC, published intrinsics, time | 0.117 -> 0.167 ms | 0.163 |
| d | TUM-VI calib-imu1 1024 px cam0, own, rotation (two rows) | 0.0740 -> 0.0745 deg | 0.0740 |
| d | TUM-VI calib-imu2 1024 px cam1, published, time | 0.2600 -> 0.2603 ms | 0.2600 |
| e | calib-cam8 512 px cam0, default run, `extrapolation_ratio` (Advisory) | 1.36 -> 1.51 | 1.5 |

In the case of e one picture loses a tag lying wholly inside, 1.5 px from the edge; the fit then throws the picture out and the reach falls from 316 to 288 px. The verdict was failed before and stays failed.

Repeated on one fixed list of pictures (those both arms had kept):

- EuRoC time, own intrinsics: 0.166 -> 0.249 ms. calib-cam8: 1.52 in both, which says nothing on the sign, because the picture concerned is not on the list.
- calib-imu1: not repeated, its camera run had used the same 50 pictures. With published intrinsics no pictures are chosen.

| EuRoC camera, 12 runs (k3 apart) | as run | fixed list |
|---|---|---|
| model difference, median [px] | 3.73 -> 2.69, smaller in 11 | 3.48 -> 3.00, smaller in 9 |
| cam0 alone, median [px] | 3.05 -> 1.92 | 2.95 -> 2.33 |
| cam0, default run [px] | 2.32 -> 0.83 | 1.34 -> 1.57 |
| focal length error larger with the guard | 8 of 12 | 8 of 12 |
| k3, cam0 / cam1 [px] | 1.80 -> 1.86 / 1.08 -> 1.55 | 1.66 -> 1.97 / 1.63 -> 1.77 |

- EuRoC camera + IMU, own intrinsics: rotation error 0.347 -> 0.211 deg, lever arm 8.9 -> 5.8 mm; fixed list 0.108 -> 0.128 deg, 6.7 -> 5.6 mm. Published: 0.253 -> 0.247 deg, 9.5 -> 8.3 mm.
- TUM-VI camera, 1024 px: 3 runs better, 4 worse, 5 the same; 512 px: 1 better, 4 worse, 91 the same, the largest change calib-cam8 cam0 default 1.34 -> 2.13 px.
- TUM-VI calib-imu3 512 px cam1, own: rotation 3.47 -> 3.91 deg, time 8.42 -> 10.21 ms.
- *Deviation:* the reference named for EuRoC cam1 holds no camera values. Used instead, fixed before any comparison was seen: the dataset's values as quoted in OpenVINS. Sign c does not depend on it (cam0 alone).

**3. Rig** (real-hardware recordings; no reference, nothing claimed). No run fails, no camera verdict changes; `board_shape` fails in all ten AprilGrid runs, with and without.

| recording | focal length [px] | moves | bend along the rows [mm] | pictures in both arms |
|---|---|---|---|---|
| 12-11 19:24 | 2137.0 -> 2133.2 | -0.18 % | 7.01 -> 7.01 | 49 of 49 |
| 12-16 | 2180.8 -> 2183.1 | +0.11 % | 6.39 -> 6.38 | 50 of 50 |
| 12-22, first | 2102.0 -> 2102.0 | 0 | 7.00 -> 7.00 | 44 of 44 |
| 12-22, second | 1920.9 -> 1935.4 | +0.75 % | 7.18 -> 7.10 | 48 of 49 / 48 |
| 12-22, third | 1999.3 -> 2029.4 | +1.51 % | 6.02 -> 6.25 | 23 of 50 |

- The checkerboard of 12-11 gives 2412.3 px and no bend above 3 mm. On a fixed list (added): second +0.86 %, third +0.08 %.
- Camera + IMU, three of 12-22 and 12-16, the checkerboard's camera in both arms: `gyro_alignment` moves by 0.06 to 0.16 deg and up to 1.0 ms, `accel_lever_arm` by 1.5 to 9.9 mm, `gyro_attitude` by up to 0.044 deg, 0.01 ms and 0.2 mm. All 24 validations fail, with and without. What an AprilGrid camera would add is not measured.
- The three recordings of 12-22 are unchanged (file list before and after).

**4. Collecting, by replay,** the camera in step with the view and every trial waited for, each arm twice with identical output, so the load plays no part.

| | ENOUGH, s of recording (picture) | pictures taken | cells covered of 48 | reach in the four quarters [px] |
|---|---|---|---|---|
| EuRoC cam0 | 53.0 (1062) -> 58.3 (1167) | 55 -> 52 | 48 -> 48 | 411, 397, 385, 383 -> 392, 389, 384, 381 |
| rig 12-22, first | 80.9 (1619) -> 40.2 (805) | 60 -> 58 | 48 -> 48 | 958, 1007, 1059, 1014 -> 954, 1044, 1092, 1009 |
| rig 12-22, second | never -> 103.4 (2069) | 45 -> 47 | 46 -> 46 | 996, 964, 1102, 998 -> 988, 971, 1109, 1007 |
| rig 12-22, third | never -> never | 29 -> 32 | 39 -> 40 | 971, 967, 1110, 1059 -> 1037, 950, 1093, 1074 |

- The fitted centre moves too, so not all of the change in reach is the guard. The earlier ENOUGH on the rig is not traced to a cause.
- "Nearly there" came in none of the replays. With every trial waited for it hardly can, so its delay in the real live view is not measured.

**Decision (managing session, 2026-12-23, 14:59, made after the result): the guard is not made the default.** A fired sign means that, by the rule above. The setting stays in the program, 0 = off, with 4 px as the value the guide names. KI-35 stays open.
Its reasons, as given: two of the signs are too small to mean anything (0.0740 -> 0.0745 deg, 0.2600 -> 0.2603 ms) and the one of part 1 lies within the draw; but EuRoC's time error grows with own and with published intrinsics and on the fixed list, and a whole tag near the edge is lost and takes a picture and an Advisory check with it. On the other side the results with a reference do not get clearly better.

**What the guard does not catch:** cut tags read with every corner more than 4 px inside, see part 1 and KI-35.
**What could come next, not built, a question for the owner:** a guard that leaves out only the tags that are cut, not the whole tags near the edge. In part 1 the gain is in the first and the price in the second.
