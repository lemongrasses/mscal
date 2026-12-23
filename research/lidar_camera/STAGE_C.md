# Stage C, the KITTI building drives: lists of runs a and b

Written 2026-12-24, before any method ran on a street drive. **Public data against KITTI's own reference, building only.** NID alone, all points, limits of ADR-0010 section 7, unchanged. No picture and no excerpt of KITTI is stored here.

**The rule** (ADR-0010 section 11): "The held-out drives are touched only if at least one method is within 0.5 deg and 10 cm of KITTI's reference for the whole drive on BOTH 0005 and 0035. Otherwise stage C stops there and comes back to the managing session."

## How a drive is read (`kitti.py`)

- Pictures as taken, lens distortion removed with KITTI's values. Grey cameras: left = 00, right = 01. The reference is KITTI's `velo_to_cam`, for the right camera followed by the step from 00 to 01.
- Every scan is untwisted with the car's own speed and turn rate from its GPS/IMU unit. That uses KITTI's `imu_to_velo`, a second calibration of theirs.
- **The picture's moment.** KITTI's readme: the cameras are triggered when the laser looks exactly forward. The picture's time stamp comes 17 ms later than that moment, nearly constant on both drives. Two readings: a late stamp, or a late picture.
  **The main runs follow the readme:** picture = forward moment. At 4 to 5 m/s the other reading is 7 to 8 cm of driving. It is tried as a control below. Chosen from the readme, before any fit; it is not changed afterwards, whichever fits the reference better.
- People and cars that move are not removed.

## Run a: the board room, only to see that it runs

Five standing drives (2011_09_26_0119, 09_28_0225, 09_29_0108, 09_30_0072, 10_03_0058), both grey cameras, 5 scans evenly over the drive with the nearest picture: 10 fits, each started 2° and 10 cm off the reference. Everything there is 5 to 8 m away and has been looked at many times
(KI-2, KI-3). The errors are given; nothing is concluded from them.

## Run b: 2011_09_26_drive_0005 and _0035, 33 fits per drive at most

Usable scans: those with a picture from both cameras. Every start is off by a turn and a shift in random directions, drawn per fit. **We know the reference here; a real run would not.**

| Fits | Scans | Start | Read against |
|---|---|---|---|
| **Whole drive, left camera** | 20, evenly | 2°, 10 cm | **The rule: 0.5° and 10 cm** |
| Whole drive, right camera | the same 20 | 2°, 10 cm | Left to right against KITTI's stereo step: 0.3° and 5 cm |
| Two halves, left camera | the first 10, the last 10 | as the whole drive | 0.3° and 5 cm between them |
| 10 stretches × 2 cameras | the drive in 10 equal stretches, 5 scans evenly in each | 2°, 10 cm | How many of 20 are within 0.5° and 10 cm (section 7) |

Reported apart, **outside the rule**, left camera, the same 20 scans:

| Fits | What |
|---|---|
| 5 far starts | 5° and 20 cm off: does the reach of the synthetic scene hold? |
| Control "late" | The picture 17 ms after the forward moment, as the stamps say. It shows how much of a miss could come from the moment of the picture, which a standing rig does not have |
| Control "not untwisted" | The scans as measured. The same for untwisting |
| Left against right turns | Scans turning left by more than 2°/s against right by more than 2°/s, at most 10 of each, evenly. **Fewer than 5 of either: "time offset not known"**, no fit. Limit 0.3° / 5 cm |

- **How "not known" is counted:** in a column of its own. It is not a refusal of a right result, and not a pass of that check either.
- For every answer also the distance in pixels from the reference at 5, 10, 20 and 50 m: the mean over a grid of 5 × 3 places of the picture.
- With every number it is said whether untwisting or the car's motion could explain a miss. The owner's rig will stand still; a miss from motion does not speak against that case.
- The checks (other starts, near and far, the 72, the wrong inputs) are run d, with a list of its own.
