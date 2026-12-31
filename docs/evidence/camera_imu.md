# Camera–IMU — evidence log

Two algorithms:

- `camera_imu_rotation.gyro_alignment` 1.0.0, kind `camera_imu_rotation`: rotation,
  `timeshift_cam_imu_s` and gyro bias from angular velocities (an initialisation; translation
  not estimated, so it can never become the Active full extrinsic).
- `camera_imu.accel_lever_arm` 1.0.0, kind **`camera_imu`**: the full extrinsic — the same
  rotation/time-shift/gyro-bias estimate, plus translation, gravity and accelerometer bias from
  IMU pre-integration between target poses (section "Translation" below). Only the Active
  intrinsics are bound; no IMU noise model is used (unweighted least squares — no datasheet
  defaults).

## Conventions (C2)

Taken from the references' own files, not from memory:

- TUM-VI `results-imucam-imucalib.txt`: `T_ci: (imu0 to cam0)` = `T_cam_imu` in
  `camchain-imucam-imucalib.yaml`, i.e. **p_cam = T_cam_imu · p_imu**; and
  "timeshift cam0 to imu0: [s] (**t_imu = t_cam + shift**)", value 0.0.
- EuRoC `sensor.yaml` `T_BS` is sensor → body with body = IMU, so **T_cam_imu = T_BS(cam0)⁻¹**.

mscal results use these Kalibr conventions and state them in the result (`conventions`).
`test_camera_imu` pins them with synthetic known answers: rotation, gyro bias and time shifts of
+12.3 ms and −20 ms are recovered (shift within 1 ms, rotation within 0.2°), and the EuRoC `T_BS`
inversion is checked with a point round trip.

## Method (C3)

1. Target poses per frame by PnP with the **bound Active camera intrinsics** (input `intrinsics`).
2. Camera angular velocity between consecutive posed frames: exp([ω]×Δt) = R_ct(k) R_ct(k+1)ᵀ.
3. Gyro mean over the same interval shifted by the candidate time shift (exact integral of the
   piecewise-linear gyro).
4. Time shift: maximum Pearson correlation of |ω| over ±`max_shift_s` (1 ms grid, parabolic refine).
5. Rotation: Kabsch/SVD alternated with gyro-bias estimation and residual-based outlier rejection.
6. Consistency evidence: the same on the first and second half of the recording.

Validator checks: rotational excitation (mandatory), correlation peak (mandatory), angular-velocity
residual, rotation and time-shift difference between halves (required), inlier fraction (optional),
time shift vs search window (advisory).

## EuRoC (reference comparison, 2026-10-22)

Workspace: intrinsics from `cam_april` (AprilGrid, `estimate_k3=true`) adopted, then
`camera_imu_rotation` on `imu_april` (cam0 + imu0) bound to that Active result.

| | value |
|---|---|
| frame pairs / inliers | 1401 / 1242 |
| correlation peak | 0.996 |
| angular-velocity residual | 0.030 rad/s |
| rotational excitation (sqrt eigenvalues) | 0.48 / 0.53 / 0.84 rad/s |
| halves: rotation / time-shift difference | 0.26° / 0.28 ms |
| **rotation vs EuRoC T_BS(cam0)⁻¹** | **0.083°** |
| **timeshift_cam_imu** | **−0.48 ms** (EuRoC is hardware-synchronised; no published value) |
| acceptance validation | Passed |
| run time | 3.8 s |

`e2e_cli_datasets` guards: rotation within 0.5° of `T_BS⁻¹`, |shift| < 2 ms (regression guards).

## TUM-VI 512 px (`dataset-calib-imu1_512_16`) — not usable with the current detector

The run completed but validation **failed** (correctly): only 194 of 1038 frames posed, 53 frame
pairs, halves disagreed by 71 ms and 5.5°. Re-run after 741cd8b (with the all-frames 512 px
intrinsics adopted): still 194 / 1038 posed and 53 pairs, halves 37 ms / 4.4°, failed — the
detector, not the pose code, limits this recording.

Root cause (investigated with the new `mscal detect` tool): on TUM-VI's printed AprilGrid the tag
borders touch the small corner squares, so all black merges into one connected region and the
AprilRobotics detector (connected-component quads) finds almost no tags — at 512 px and at 1024 px
alike. Shrinking black by 1 px before detection (`separate_corners`) separates the regions: on
1024 px frames detection went from **0/31 to 31/31 frames (4396 corners)**. At 512 px the code
cells (~3 px) do not survive the shrink. The per-run probe enables separation only when it at least
doubles the decoded tags (EuRoC: +9% → off). After separation the edge-fitted quad corners are used
without `cornerSubPix` (see `camera_intrinsics.md`, TUM-VI 1024).

## TUM-VI 1024 px (reference comparison, 2026-10-22)

Workspace: `pinhole-equi` intrinsics on `dataset-calib-cam1_1024_16` (all 436 frames searched;
probe chose 2-bit borders + separation) adopted, then `camera_imu_rotation` on
`dataset-calib-imu1_1024_16` bound to that Active result. Reference: TUM's Kalibr
`pinhole-equi-1024/camchain-imucam-imucalib.yaml`.

| | value |
|---|---|
| frames posed / frame pairs / inliers | 1038 / 1036 / 1023 |
| correlation peak | 0.99999 |
| angular-velocity residual | 0.0055 rad/s |
| rotational excitation (min sqrt eigenvalue) | 0.60 rad/s |
| halves: rotation / time-shift difference | 0.014° / 0.022 ms |
| **rotation vs TUM `T_cam_imu`** | **0.055°** |
| **timeshift_cam_imu** | **+0.19 ms** (TUM: 0.0) |
| acceptance validation | Passed |

`e2e_cli_datasets` guards the same: rotation within 0.5° of TUM's `T_cam_imu`, |shift| < 2 ms.
The 512 px recording remains unusable (detector); 1024 px is the TUM-VI evidence.

## Translation (kind `camera_imu`)

Method: linear visual-inertial alignment. The IMU is pre-integrated (gyro bias removed, rotation
from the gyro) between target poses a, b, c about `window_s` = 0.5 s apart; eliminating the IMU
velocities at a and b gives, per triple, three equations linear in the lever arm `t_ci`, gravity
in the target frame, the accelerometer bias and (diagnostic fit) the camera trajectory scale `s`.
Camera positions enter only as differences over 0.5 s, so PnP noise is not amplified.
Unweighted least squares with outlier rejection; the translation covariance is inflated by the
overlap of the sliding triples (~2·window/frame interval).

A first version differentiated a spline of the camera positions twice (p̈) instead. It was
rejected on evidence: on EuRoC the translation was 23–124 mm off depending on the knot spacing,
with an attenuated trajectory scale of 0.83–0.93 (noise in p̈ biases the fit) — coarse knots
smooth away real acceleration, fine knots amplify pose noise.

Validator `camera_imu.checks`: rotational excitation (the hard observability check: every
axis rotated) and correlation peak (mandatory); gyro residual, | |g| − 9.81 | ≤ 0.1 m/s²,
|1 − s| ≤ 3 %, rotation / time-shift / translation difference between halves ≤ 1° / 5 ms / 2 cm
(required); velocity residual ≤ 0.1 m/s (optional); translation std ≤ 5 mm and time shift vs
window (advisory). The translation std was a required check in the first version; it is parameter
uncertainty and was made advisory (requirements 4.12.13).

### Synthetic known answer (`test_camera_imu`)

Smooth 6-DoF motion in front of a target, poses at 20 Hz (1 mm / 0.05° noise), IMU at 200 Hz
(gyro noise 0.003 rad/s, accelerometer 0.03 m/s², biases, gravity), lever arm 9.1 cm, shift
12.3 ms: lever arm recovered to 0.6 mm (reported std 4.0 mm, conservative), |g| 9.808, scale
0.9991, accelerometer bias within 2 cm/s². Full chain (shift, rotation, bias, then lever arm,
all estimated): within 5 mm. With the rotation scaled down 50× the (advisory) translation std
exceeds 5 mm and the mandatory rotational-excitation check (< 0.2 rad/s) rejects the run.

### Reference comparisons (2026-10-22)

| | EuRoC `imu_april` (vs `T_BS(cam0)⁻¹`) | TUM-VI 1024 `calib-imu1` (vs Kalibr `T_cam_imu`) |
|---|---|---|
| rotation | 0.083° | 0.055° |
| **translation** | **10.0 mm** (t = 70.6, −20.2, 0.4 mm; ref 65.2, −20.7, −8.1) | **1.4 mm** (46.6, −48.8, −70.7; ref 47.1, −47.9, −69.7) |
| time shift | −0.48 ms | +0.19 ms (ref 0.0) |
| translation std / halves | 2.5 mm / 4.3 mm | 1.0 mm / 5.9 mm |
| \|g\| / trajectory scale | 9.795 / 0.996 | 9.775 / 0.9999 |
| velocity residual | 0.016 m/s | 0.005 m/s |
| acceptance | Passed | Passed |
| run time | 4.4 s | 7.8 s |

`e2e_cli_datasets` guards: translation within 20 mm (EuRoC) and 5 mm (TUM-VI) of the
references, acceptance passed. A joint nonlinear refinement (e.g. continuous-time, Kalibr-style)
is not implemented; it would need a nonlinear least-squares library (decision pending).

## Nonlinear refinement (`refine = ceres`, algorithm 1.1.0 option; 2026-10-23)

Owner's request: add a Ceres refinement for camera–IMU, keep the linear method as the baseline, compare
accuracy, stability and cost on synthetic data, EuRoC and TUM-VI, and do not force it if it does not
clearly help.

**Method** (`camera_imu/vi_refine.cpp`): batch adjustment from the linear solution. Per posed frame the
IMU orientation, position and velocity (target frame); T_cam_imu, time shift, constant gyro and
accelerometer biases, gravity. Residuals: every target corner as the difference between predicted and
observed unit rays (tangent plane of the observed ray × focal length; fixed Active intrinsics; exact
for TUM-VI's fisheye), Huber 1 px; IMU pre-integration between consecutive frames (first-order bias
Jacobians), whitened by covariances propagated with unit noise densities and scaled by gyro / accel
variance factors re-estimated from the residuals (no IMU noise model assumed). Time shift as a
first-order pose correction (gyro rate, velocity), re-linearised with the pre-integration in 4 outer
passes. The halves are refined too, so the split-half checks score the refined output; refined runs
add the Required check `refined_reprojection_rms` ≤ 1 px. Ceres 2.0 (apt) or 2.2.0 (fetched, Eigen only);
the sparse backend is chosen at run time (Eigen sparse, else SuiteSparse, else dense). Verified with
Ubuntu 22.04's apt `libceres-dev` 2.0.0 in a container: builds with -Werror, `test_camera_imu_refine`
passes with the same errors as with 2.2.0 (radtan 0.0167° / 1.59 mm, fisheye 0.0106° / 1.77 mm),
3–4× slower (7–10 s per refinement). ASan + LeakSanitizer: camera–IMU tests clean (11/11).

**Adoption rule, fixed before the results:** default only if it beats the baseline on synthetic data
across seeds (rotation, translation, time shift), does not worsen TUM-VI against its reference, does
not worsen the halves' agreement, and its cost is acceptable; otherwise an option.

**Synthetic, known truth** (`test_camera_imu_refine`; 40 s, 7×9 board, 0.3 px corner noise, 200 Hz IMU
with EuRoC-class noise densities and biases, 7 cm lever arm, 12 ms offset; 3 seeds × pinhole-radtan
and fisheye; the same corners feed every variant):

| variant | rotation | translation | time shift error | time |
|---|---|---|---|---|
| linear (shipped) | 0.18–0.30° | 19–84 mm | −3.7 … +8.3 ms | 0.11 s |
| linear + vector time shift | 0.11–0.22° | 22–86 mm | −3.7 … +4.4 ms | 0.22 s |
| **Ceres** | **0.007–0.034°** | **1.3–1.8 mm** | **−0.44 … −0.09 ms** | 2.0–2.7 s (32 threads) |
| Ceres from a 1° / 2 cm / 5 ms perturbed start | 0.005–0.035° | 1.3–1.8 mm | −0.44 … −0.01 ms | |

Shift corrections shrink over the outer passes; the corner noise estimate is 0.30 px (true 0.3). The
linear baseline is weaker here than on EuRoC because the smooth sinusoidal motion gives a broad |w|
correlation (peak 0.62–0.83 vs 0.996 on EuRoC). The vector time-shift variant alone does not help
reliably and is not offered.

**Real data (reference-tool comparison: the references are Kalibr batch estimates):**

| | EuRoC linear | EuRoC Ceres | TUM-VI 1024 linear | TUM-VI 1024 Ceres |
|---|---|---|---|---|
| rotation vs reference | 0.083° | 0.246° | 0.055° | 0.063° |
| translation vs reference | 10.0 mm | 8.8 mm | 1.4 mm | 1.7 mm |
| time shift (ref ≈ 0, hardware-synchronised) | −0.48 ms | +0.05 ms | +0.19 ms | +0.15 ms |
| halves: rotation / translation | 0.26° / 4.3 mm | 0.135° / 2.4 mm | 0.014° / 5.9 mm | 0.028° / 1.9 mm |
| reprojection RMS (refined) | — | 0.51 px | — | 0.23 px |
| run time | ~4 s | 17 s | ~8 s | 16 s |

EuRoC with EuRoC's published cam0 intrinsics (MH sequences' sensor.yaml, entered by hand as an
external parameter set): linear 0.309° / 9.4 mm / −0.16 ms, **Ceres 0.018° / 5.4 mm / −0.02 ms**
(halves 0.31° / 10.9 mm). With the intrinsics the reference was made with, the refinement reproduces
EuRoC's calibration; with mscal's intrinsics the rotation moves by ~0.16°. Batch adjustment propagates
intrinsics differences into the rotation; the rate-based linear rotation is nearly insensitive to them.

**Decision: `refine = ceres` stays an option; the default remains `none`.** Synthetic: clearly better.
Real data as run: mixed — TUM-VI slightly worse against its reference (+0.008°, +0.3 mm), EuRoC
rotation sensitive to the intrinsics, the halves better on EuRoC and partly on TUM-VI. Revisit when
intrinsics and camera–IMU are refined jointly or on the owner's rig data.

### Correction 2026-12-25 (KI-57, algorithm 1.7.2)

**The refined numbers above and in the other evidence files were calculated with a fault:** the pre-integration turned the mean acceleration of an interval by the attitude at its start instead of its middle. Today's plain method and gyro
attitude are not touched. No earlier number is changed here; this table says how far the fault moved the refined result. Same stored corners, same camera values, only `vi_refine.cpp` differs (the calculation called by a research tool, not
through a run of the program):

| | Before | After | Moved by |
|---|---|---|---|
| Synthetic, no noise, 15 s, 100 Hz (new test) | 12.93 mm, -0.54 ms | 0.13 mm, 0.00 ms | |
| Synthetic with noise, 40 s, 200 Hz, radtan, 8 seeds, RMS | 0.019 deg, 1.56 mm, 0.15 ms | 0.024 deg, 1.69 mm, 0.10 ms | |
| The same, fisheye | 0.025 deg, 1.64 mm, 0.33 ms | 0.036 deg, 1.75 mm, 0.12 ms | |
| EuRoC, published intrinsics, from the reference | 0.018 deg, 5.4 mm, -0.02 ms | 0.021 deg, 5.6 mm, -0.04 ms | 0.027 deg, 1.2 mm, 0.02 ms |
| TUM-VI 1024 `calib-imu1`, published intrinsics, from the reference | 0.081 deg, 2.3 mm, +0.11 ms; halves 2.1 mm | 0.082 deg, 1.8 mm, +0.08 ms; halves 0.8 mm | 0.003 deg, 0.9 mm, 0.03 ms |
| Rig 170834 (no reference) | -13.87 ms; halves 8.9 mm | -13.61 ms; halves 7.3 mm | 0.043 deg, 1.9 mm, 0.26 ms |
| Rig 174713 (no reference; did not pass its checks) | -21.74 ms; halves 2.5 mm | -21.72 ms; halves 2.4 mm | 0.027 deg, 1.0 mm, 0.02 ms |

- **With noise the fix as the program runs it helps the time shift only.** Nearer in 14 of the 16 runs (`MSCAL_REFINE_SEEDS=8`); the lever arm in 9, the turning in 7, and the turning's RMS is larger, 0.031 against 0.022 deg.
  Before the fix one of the 16 broke the test's own limit for the time shift (1.08 ms, limit 1), from the perturbed start; after it none did.
- **The loss in turning is not the fix, it is the estimate of the IMU's noise** (the same 16 runs, a private copy with the noise held at what was put in): turning 0.022 before and 0.023 after, lever arm 1.49 and 1.64 mm (after nearer in 7 of 16),
  time shift 0.913 and 0.056 ms (nearer in 16 of 16).
- **Open, found with it (KI-58):** the refinement estimates the IMU's noise from its own residuals, and too low, so it trusts the IMU too much. Gyro: 5 to 180 times too low before, 8 to 180 after. Accelerometer: 1.1 to 1.7 times before, **2 to 12 times
  after**, as the fault no longer adds to the residuals. The estimate was not changed here.
- On the rig the accelerometer's estimated noise falls to a third and a quarter with the fix. Part of it was the fault; that the lower value is the right one is not shown, see the point above.
- The comparisons of methods stand as they are: they rest on differences larger than 2 mm, or say that no difference is shown. Differences under 2 mm between "refined" and another method (TUM-VI: 0.9 to 2.0 mm) are not safe
  any more in either direction and were not calculated again. Nor were the simulated sessions of the guide's recipe, where no difference was shown.
- *Tried and not taken:* the exact derivatives by the accelerometer bias as well. They change the synthetic results by 0.01 mm at most.

## Against Kalibr on the owner's recording of 2021 (reference-tool comparison, 2027-01-01)

19 s, 640 x 480, 100 Hz IMU. Both methods refuse it, mainly for too little turning (0.08 rad/s about the weakest axis, 0.2 asked). Rotation and arm against Kalibr's: open. Time offset: 9 to 11 ms apart, and the gyro fits the program's value better. Neither a
confirmation nor a refutation: [result](kalibr_camera_imu_result.md).
