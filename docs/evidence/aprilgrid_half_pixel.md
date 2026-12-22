# The half pixel of AprilGrid corners (KI-18)

2026-12-22: evidence and a proposal. **2026-12-23: built, after stop signs had fired**; what fired and why the work went on is in the next section. The rest of this file is as it was written before.
Numbers are measured unless marked *calculated*, *read* (from the code) or *expected*.

## Built 2026-12-23: the comparison, what fired, and the decision

Plan, stop signs and amendments, each written before its run: `benchmark_plan.md`, addendum 9, 9b, 9c. Evidence: public recordings and simulated boards. The rig's AprilGrid recordings were not part of it.
516 runs with the program before (twice, identical) and after.

**As expected**

- Simulated boards, 300 kinds of pictures: separated corners +0.500 / +0.501 px off before, 0.000 / +0.001 after. Not separated and not refined +0.496 / +0.497, then -0.004 / -0.003; refined with 2 px +0.166 / +0.166, then -0.001 / 0.000.
- Separated corners, the same pictures used (75 runs): cx and cy move by -0.500 px, within 0.000003.
- 341 checkerboard results identical. No run fails that succeeded. No print decision turned round.

| Separated, against the published values | cx: mean | cx: RMS | cy: mean | cy: RMS | Better / worse cx, cy |
|---|---|---|---|---|---|
| 1024 px, 2 cases | +0.62 → +0.14 | 0.62 → 0.14 | +0.37 → -0.19 | 0.38 → 0.24 | 2/0, 1/1 |
| 512 px, 12 cases | +0.49 → -0.01 | 0.55 → 0.25 | +0.29 → -0.21 | 0.35 → 0.28 | 9/3, 6/6 |

Median model difference over all cases 1.16 → 0.99 px. In y the change goes past zero, as the plan had said.

**What fired: 22 lines, four causes**

| Lines | Sign | Where | Cause |
|---|---|---|---|
| 10 (5 results, each with two search ranges) | 3, own intrinsics: rotation error above the largest of the group | TUM-VI 1024 px cam0, calib-imu1 to 4: 0.074, 0.073, 0.069, 0.072 deg, limit 0.062. EuRoC cam0: 0.347, limit 0.332 | TUM-VI: other pictures in the intrinsics fit (KI-31). EuRoC: one picture less (outlier rejection), and that is only a part; see proof 1 |
| 8 | 3, published intrinsics: rotation moves by something else than 0.106 ± 0.02 deg | calib-imu1 to 4 at 1024 px, cam0 / cam1: 0.081 / 0.078, 0.073 / 0.075, 0.064 / 0.066, 0.066 / 0.073 | the 0.106 was the wrong calculation, see proof 2 |
| 2 | 1: focal length difference above the largest of its six runs | calib-cam3 cam1 and calib-cam6 cam1, 512 px | rounding, 9th digit; the default run was the largest itself |
| 2 | 6: a check passes and the result is not nearer | calib-cam1 1024 px cam0, subset 3: `radial_coverage` 633 → 693 px (limit 680), `distortion_monotonic` 1.780 → 1.844 (limit 1.782), model difference 0.67 → 0.73 px. calib-cam5 512 px cam1, subset 4: `distortion_monotonic` stays 1.760, its limit goes from 1.791 to 1.749, 0.77 → 0.79 px | the first: other pictures (KI-31). The second: the limit moved, not the result (KI-30) |

**Proof 1: fixed pictures.** Intrinsics on one list of pictures with both programs, then camera–IMU. Rotation error, deg:

| Recording | Stored, before | Fixed, before | Fixed, after |
|---|---|---|---|
| calib-imu1 (33 pictures) | 0.0617 | 0.0673 | 0.0673 |
| calib-imu2 | 0.0613 | 0.0664 | 0.0664 |
| calib-imu3 | 0.0566 | 0.0595 | 0.0595 |
| calib-imu4 | 0.0596 | 0.0635 | 0.0635 |
| EuRoC cam0 (48 pictures) | 0.3320 | 0.3409 | 0.3469 |

TUM-VI: explained, the half pixel adds nothing (less than 0.00001 deg) and the choice of pictures alone crosses the limit. EuRoC: **open**. 0.009 deg come from one picture less and 0.006 with the half pixel; cx moves by -0.49 px, cy only by -0.20.

**Proof 2: the size of the turn.** The first try failed its rule: the average turn over the board poses of calib-cam1 is 0.100 to 0.102 deg, where 0.06 to 0.08 was asked for. The second (9c) used all pictures of the four IMU recordings: from each pose's own
calculated turn, through the turning speeds as the program does it, the movement of all eight lines comes out within 0.0001 deg. The average turn over the same poses is 0.092 to 0.095 deg, and giving every pose that same turn brings it back in full. So the turn differs from pose to pose, and
camera–IMU sees less than the average. Pictures, corners and pairs were the same before and after; the pairs kept after outlier rejection differ by 2 to 6 of about 1000. A guess that most of the shift becomes a sideways move of the board was wrong for the turn.

**Every run with a changed check: 24, and 3 changed verdicts.** Left out of the first report of A1 by mistake, added before the change went in. "Pictures" are those the fit kept, of at most 50.

| | Run | Verdict | Pictures, before → after | Checks (value before → after) |
|---|---|---|---|---|
| 1 | tumvi/calib-cam1_512/cam0 default | failed | 34 → 28 (27 in both) | `distortion_monotonic` passed → failed (1.882 → 1.537); `distortion_monotonic_corners` passed → failed (1.882 → 1.537) |
| 2 | tumvi/calib-cam1_512/cam0 subset1 | failed | 14 → 13 (12 in both) | `distortion_monotonic` failed → passed (1.646 → 1.852) |
| 3 | tumvi/calib-cam1_512/cam0 subset5 | failed | 29 → 16 (16 in both) | `distortion_monotonic_corners` passed → failed (1.862 → 1.803) |
| 4 | tumvi/calib-cam1_1024/cam0 default | failed → **passed** | 34 → 50 (34 in both) | `distortion_monotonic` failed → passed (1.747 → 1.9); `radial_coverage` failed → passed (638.4 → 710.9, limit 678) |
| 5 | tumvi/calib-cam1_1024/cam0 subset1 | passed → **failed** | 50 → 36 (36 in both) | `radial_coverage` passed → failed (707 → 631.2, limit 678) |
| 6 | tumvi/calib-cam1_1024/cam0 subset3 | failed → **passed** | 37 → 50 (37 in both) | `distortion_monotonic` failed → passed (1.78 → 1.844); `radial_coverage` failed → passed (633.2 → 693.1, limit 680) |
| 7 | tumvi/calib-cam1_512/cam1 subset1 | failed | 24 → 15 (15 in both) | `distortion_monotonic` passed → failed (1.876 → 1.634); `distortion_monotonic_corners` passed → failed (1.876 → 1.634) |
| 8 | tumvi/calib-cam1_1024/cam1 default | failed | 36 → 36 (the same) | `distortion_monotonic` failed → passed (1.742 → 1.742) |
| 9 | tumvi/calib-cam3_512/cam1 subset4 | failed | 46 → 46 (the same) | `distortion_monotonic` failed → passed (1.774 → 1.774) |
| 10 | tumvi/calib-cam4_512/cam1 subset1 | failed | 46 → 47 (46 in both) | `distortion_monotonic` failed → passed (1.701 → 1.814) |
| 11 | tumvi/calib-cam5_512/cam0 subset1 | failed | 50 → 50 (the same) | `extrapolation_ratio` failed → passed (1.525 → 1.427, limit 1.5) |
| 12 | tumvi/calib-cam5_512/cam0 subset2 | failed | 49 → 49 (the same) | `extrapolation_ratio` failed → passed (1.591 → 1.48, limit 1.5) |
| 13 | tumvi/calib-cam5_512/cam0 subset4 | failed | 50 → 50 (the same) | `distortion_monotonic` failed → passed (1.82 → 1.82); `extrapolation_ratio` failed → passed (1.588 → 1.486, limit 1.5) |
| 14 | tumvi/calib-cam5_512/cam1 subset4 | failed | 50 → 50 (the same) | `distortion_monotonic` failed → passed (1.76 → 1.76) |
| 15 | tumvi/calib-cam7_512/cam0 subset5 | failed | 27 → 27 (the same) | `distortion_monotonic` failed → passed (1.907 → 1.907) |
| 16 | tumvi/calib-cam8_512/cam0 default | failed | 35 → 36 (35 in both) | `extrapolation_ratio` failed → passed (1.519 → 1.356, limit 1.5) |
| 17 | tumvi/calib-cam8_512/cam0 subset2 | failed | 17 → 18 (17 in both) | `distortion_monotonic` passed → failed (1.917 → 1.691); `distortion_monotonic_corners` passed → failed (1.917 → 1.691) |
| 18 | tumvi/calib-cam8_512/cam1 subset3 | failed | 12 → 10 (10 in both) | `distortion_monotonic` passed → failed (1.92 → 1.732); `distortion_monotonic_corners` passed → failed (1.92 → 1.732) |
| 19 | tumvi/calib-imu2_512/cam0 own_intr | failed | posed 109 → 109, pairs kept 93 → 96, intrinsics fit 34 → 28 | `segment_rotation_diff` failed → passed (1.204 → 0.5907, limit 1); `trajectory_scale` failed → passed (0.03618 → 0.02927, limit 0.03) |
| 20 | tumvi/calib-imu2_512/cam0 own_intr_shift0.2 | failed | posed 109 → 109, pairs kept 93 → 96, intrinsics fit 34 → 28 | `segment_rotation_diff` failed → passed (1.204 → 0.5907, limit 1); `trajectory_scale` failed → passed (0.03618 → 0.02927, limit 0.03) |
| 21 | tumvi/calib-imu2_512/cam1 ref_intr | failed | posed 121 → 121, pairs kept 103 → 106, published intrinsics | `segment_rotation_diff` passed → failed (0.6206 → 1.012, limit 1) |
| 22 | tumvi/calib-imu4_512/cam0 own_intr | failed | posed 217 → 217, pairs kept 61 → 65, intrinsics fit 34 → 28 | `correlation_peak` failed → passed (0.8868 → 0.9068, limit 0.9); `trajectory_scale` failed → passed (0.04135 → 0.02154, limit 0.03) |
| 23 | tumvi/calib-imu4_512/cam0 own_intr_shift0.2 | failed | posed 217 → 217, pairs kept 61 → 65, intrinsics fit 34 → 28 | `correlation_peak` failed → passed (0.8868 → 0.9068, limit 0.9); `trajectory_scale` failed → passed (0.04135 → 0.02154, limit 0.03) |
| 24 | tumvi/calib-imu4_512/cam0 ref_intr | failed | posed 217 → 217, pairs kept 61 → 65, published intrinsics | `correlation_peak` failed → passed (0.885 → 0.9038, limit 0.9) |

- **The three verdicts** (4, 5, 6) come from the pictures kept. Over all twelve runs of calib-cam1 1024 px cam0, default and five subsets, before and after: with all 50 pictures the reach is 693 to 711 px and `radial_coverage` passes (3 runs), with 34 to 38 it is 626 to
  638 px and it fails (9 runs), whichever program it was. The limit is 676 to 680 px. See KI-31.
- **Seven runs with the same pictures** (8, 9, 11 to 15): the distortion found is the same and the usable picture radius became smaller, by 6 to 25 px, so a check that failed passes. See KI-30.
- 10: one picture more. 1 to 3, 7 and 16 to 18: 512 px, not separated, so the corners change and with them the pictures kept. 19 to 24: 512 px camera–IMU, near the limits.
- A test expected "failed" for run 4 (`e2e_cli_datasets_tum1024_camera_imu`). It now asks that the verdict follows the reach. The 512 px test goes on asking for "failed".

**What does not speak for the change**

- EuRoC cam0: model difference 1.74 → 2.32 px, cx -1.68 → -2.29 px. Checkerboard minus AprilGrid, cx / cy: cam0 +1.49 / -1.81 → +2.10 / -1.68, cam1 -4.41 / -2.65 → -4.48 / -2.12. The two boards do not agree better.
- Camera–IMU at 512 px, all bad before: calib-imu4 cam1 1.7 → 6.2 deg, calib-imu3 cam1 1.7 → 3.5; calib-imu4 cam0 2.0 → 1.6, calib-imu2 cam0 0.47 → 0.25.
- Camera–IMU with the published intrinsics: rotation error 0.054 → 0.035 deg on average, 5 of 8 nearer and 3 farther. Lever arm error RMS 1.94 → 1.97 mm. This is no evidence for the half pixel: the size of the effect is that of the remaining differences.

**Decision (managing session, 2026-12-23):** the change goes in. TUM-VI and the size of the turn are explained; the proof that the half pixel is right is the simulated boards. EuRoC cam0 does not stop it, and was to be judged with A2. A2 is decided: no other window is better by its rule, EuRoC cam0 stays open (KI-22), and the next version does not wait.

**Results made before and after it.** The notes about old corners are worked out from the versions in the records each time they are shown. Nothing is stored, and no record has a new form. A result imported from a file has none (KI-26).

## In short

- Every corner found with the black squares *separated* is off by +0.5 px in x and in y. Proven in a simulation with known corners.
- *Not separated* corners normally are not, as they are refined in the picture. But on the rig recordings the refinement leaves them near
  where they started, so they keep the shift too. That is why the two ways hardly differ there: both are shifted. In the simulation small gaps with strong blur do the same.
- *Separated*: a calibration takes the shift up into its principal point, by exactly 0.5 px; the focal length and the errors stay. *Not separated* on the
  rig: everything moves a little (focal length 4 to 5 px, principal point 1 to 4 px), within what those recordings can tell.
- TUM-VI, against the published values: the principal point is too large by 0.62 / 0.37 px (x / y) at 1024 px and by 0.50 / 0.31 px at 512 px.
- On the rig half a pixel is 0.012 to 0.013° (*calculated*), far below what its AprilGrid recordings can tell. The rig's result in use comes from a checkerboard and is not affected.
- Proposed: take the half pixel out of all AprilGrid corners, with new algorithm versions. Not urgent.

## Cause

*Read:* the AprilTag library counts from the edge of the first pixel (`apriltag_quad_thresh.c`, "adjust for pixel center bias": 0.5). OpenCV and the
rest of mscal count from its centre. `src/targets/src/detectors.cpp` takes the library's corners over without subtracting the 0.5.
With `upsample` 2 the shift is a quarter of a pixel.

## Simulation: known corners

Mean error in px, x / y. Board of 3 x 3 tags; "trial" subtracts 0.5 before the corners are moved out and refined.

| Case | Now | Trial |
|---|---|---|
| Separated, tags of 50, 101 and 181 px, blur 0.5 and 1.0 px | +0.49 / +0.50 | -0.01 / 0.00 |
| Separated, `upsample` 2 | +0.24 / +0.25 | about 0 |
| Not separated, sharp (blur 0.5 and 1.0 px) | 0.00 to +0.01 | 0.00 to -0.01 |
| Not separated, blur 1.8 px, gap 1 to 2 px | +0.41 to +0.49 | -0.07 to +0.03 |
| Not separated, blur 1.8 px, wider gaps | +0.03 to +0.07 | about +0.01 |
| Not separated, blur 1.8 px, no gap, tag 50 px (16 corners only) | +0.55 / +0.46 | -0.20 / +0.03 |

## Recordings: the same tags found both ways

Separated minus not separated, mean over all corners, px, x / y. This shows a *difference* of the two ways, not which is right.

| Recording | Corners | Now | Trial |
|---|---|---|---|
| EuRoC `cam_april` cam0 | 3510 | +0.49 / +0.48 | 0.00 / -0.02 |
| EuRoC `cam_april` cam1 | 3326 | +0.46 / +0.54 | -0.04 / +0.05 |
| Rig 2026-12-16 | 8984 | +0.07 / +0.11 | 0.00 / +0.06 |
| Rig 2026-12-11 19:24 | 3000 | +0.06 / +0.09 | 0.00 / +0.02 |

**Why the rig does not show it.** The trial moves every separated corner by exactly -0.5 px. So the change of the difference tells how far the
*not separated* corners moved, on average (*calculated* from the table):

| Recording | Not separated corners moved, x / y |
|---|---|
| EuRoC `cam_april` cam0, cam1 | -0.01 / -0.01 px, both |
| Rig 2026-12-16 | -0.43 / -0.45 px |
| Rig 2026-12-11 19:24 | -0.44 / -0.44 px |

On EuRoC the refinement finds the same corner wherever it starts. On the rig the corner follows its start almost fully, so the library's half pixel stays in (KI-22).
The reason is the blur, 1.8 to 1.95 px on the rig against 0.7 px on EuRoC; the gaps are small on both (`two_boards.md`).

## Principal point

**Same pictures, now and trial** (pinhole-radtan; "spread" is the range when each fifth of the pictures is left out in turn):

| Recording | fx | cx | cy | RMS | Spread cx / cy |
|---|---|---|---|---|---|
| Rig 12-16, separated | 2167.36 → 2167.36 | 953.25 → 952.75 | 614.43 → 613.93 | 0.787 → 0.787 | 8.0 / 6.0 |
| Rig 12-16, not separated | 2187.45 → 2191.45 | 947.33 → 951.52 | 604.42 → 606.07 | 0.880 → 0.870 | 4.8 / 5.7 |
| Rig 19:24, separated | 2097.22 → 2097.22 | 915.09 → 914.59 | 629.50 → 629.00 | 1.117 → 1.117 | 9.8 / 6.3 |
| Rig 19:24, not separated | 2144.70 → 2149.41 | 909.03 → 911.73 | 627.62 → 628.39 | 1.065 → 1.050 | 18.1 / 14.9 |

| EuRoC `cam_april` cam0, separated (101 pictures) | 462.61 → 462.61 | 373.94 → 373.44 | 245.77 → 245.27 | 0.583 → 0.583 | 1.0 / 2.0 |
| EuRoC `cam_april` cam0, not separated (84 → 85 pictures) | 459.78 → 459.47 | 364.02 → 363.73 | 248.20 → 247.93 | 0.542 → 0.543 | 1.0 / 0.9 |

**EuRoC does not confirm the half pixel either.** Only the separated corners are shifted there, so the two ways should differ by about 0.5 px. They differ
by +9.9 / -2.4 px, and by +9.7 / -2.7 px in the trial. Something else is much larger, and it is not explained: the pictures used are not the same (101
against 84), nor are the corners in them. The spread within one way (1 to 2 px) does not show it.

Separated: exactly half a pixel. Not separated: other corners after the refinement, so everything moves a little, within the spread.

**Against published values: TUM-VI** (stored results, public reference made with Kalibr; mscal minus reference, px).
The reference counts from pixel centres: its 512 px and 1024 px values fit each other to 0.07 px that way, and miss by 0.18 to 0.27 px counted from the edge
(*calculated*, taking the small pictures as 2 x 2 pixels averaged).

| Pictures | Results | x: mean (range) | y: mean (range) |
|---|---|---|---|
| 1024 px, separated | 2 | +0.62 (+0.60 to +0.65) | +0.37 (+0.27 to +0.47) |
| 512 px, separated | 11 | +0.50 (+0.13 to +0.89) | +0.31 (-0.09 to +0.60) |
| 512 px, not separated | 5 | +0.45 (-0.08 to +1.66) | +0.33 (-0.48 to +1.97) |

With the half pixel out the separated rows would be +0.12 / -0.13 and 0.00 / -0.19 (*calculated*). The last row is too scattered to say anything.

## The checkerboard against the AprilGrid, 2026-12-11 and 12-16

It cannot confirm the half pixel, and the half pixel does not explain it. The stored results:

| Result | fx | cx | cy |
|---|---|---|---|
| Checkerboard 12-11, 162 pictures (in use) | 2423.7 | 944.3 | 619.0 |
| AprilGrid 12-16 (not separated) | 2201.6 | 934.0 | 594.0 |
| AprilGrid 12-11 19:24 (separated) | 2137.0 | 906.4 | 637.3 |

(Most of it comes from a bent AprilGrid, found later: `two_boards.md`.) They differ by 10 to 38 px in the principal point and by 9 to 12 % in the focal length. Taking out 0.5 px changes none of the conclusions drawn then.

## Camera + IMU

A shift of the corners turns the camera by 0.5 px / focal length about x and about y, **unless the intrinsics carry the same shift**; then the two cancel.

- Rig: the intrinsics are from a checkerboard, the camera + IMU board is an AprilGrid, so they do not cancel. 0.012 to 0.013° about each axis (*calculated*, fx 2200 to 2424).
- TUM-VI 1024 px with Kalibr's intrinsics: *expected* (-0.075°, +0.075°, 0) in the camera's axes. Stored results, mean of four recordings each, against
  Kalibr: cam0 (-0.050, +0.017, +0.014), cam1 (-0.037, +0.035, 0.000). Direction as expected, size a quarter to two thirds. With mscal's own
  intrinsics: cam0 (-0.037, -0.043, +0.014), cam1 (+0.003, -0.029, +0.005).
  **So this does not confirm the size, and the change is not expected to bring the rotation closer to Kalibr's**: the remaining differences are as large as the effect.

## Stored results the change would touch

Counted from the run records. Nothing stored is edited; a new calculation would give other numbers.

| Where | Separated: principal point 0.5 px less | Not separated: small changes, depending on blur and gap |
|---|---|---|
| Rig workspace | 1 intrinsics | 1 intrinsics, 6 camera + IMU, 6 rotation only |
| Benchmark | 111 intrinsics, 49 camera + IMU | 86 intrinsics, 49 camera + IMU, 6 rotation only |

Checkerboard results do not change. In 16 failed camera + IMU runs of the benchmark the print could not be
told. For a separated result no check is expected to change its answer, except a `radial_coverage` within about 1 px of its limit (the farthest image
corner is measured from the principal point); not run.

## Proposal

1. In `detectors.cpp`, for every AprilGrid corner right after decoding: `p / upsample - 0.5`, before it is moved out and refined.
2. New versions, as the numbers change: `camera_intrinsics` 1.2 → 1.3, `camera_imu_rotation` 1.4 → 1.5, `camera_imu` 1.5 → 1.6, `lidar_camera` 1.6 → 1.7
   (it accepts an AprilGrid too). Validators and limits stay.
3. A test with the simulated board: mean error of the corners below 0.1 px in x and in y, both ways. It fails today for *separated*.
4. The benchmark's AprilGrid runs again, compared with the references above, before it goes in.

**To decide with it:** intrinsics made from an AprilGrid *before* the change and used for camera + IMU *after* it no longer cancel. At TUM-VI's focal
length that is 0.075° about two axes, on the rig 0.012 to 0.013°. A note in the run is enough in my view; a refusal is too much.

## Not covered

- EuRoC `cam_april` cam1 (106 pictures) gives +1.5 / -4.3 px between the two ways, so it does not confirm the half pixel either. The difference of 10 px on cam0 is not explained.
- One simulated board, seen without perspective or lens distortion worth naming; the half-size search used while collecting was not measured by itself.
- TUM-VI is two cameras of one rig, so the 13 separated results are not 13 independent proofs.
