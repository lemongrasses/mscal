# The half pixel of AprilGrid corners (KI-18)

2026-12-22. Evidence and a proposal; **nothing in the program is changed**. The trial change was made for the measurements only and taken out again.
Numbers are measured unless marked *calculated*, *read* (from the code) or *expected*.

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
