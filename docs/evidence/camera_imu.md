# Camera–IMU (rotation and time offset) — evidence log

Algorithm `camera_imu_rotation.gyro_alignment` 1.0.0, kind `camera_imu_rotation`. An
initialisation: rotation `T_cam_imu`, `timeshift_cam_imu_s` and gyro bias from angular
velocities. **Translation is not estimated**; the kind is deliberately not `camera_imu`, so a
rotation-only result can never become the Active full camera–IMU extrinsic.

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
