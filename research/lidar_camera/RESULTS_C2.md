# Stage C, run c (picture points), the second look, and the standing rig: results

Runs of 2026-12-24, 02:08 to 03:38, by the lists in PICTURE_POINTS.md, SECOND_LOOK.md and STANDING.md, each written before its runs. Errors are degrees / centimetres. Numbers and drive names only; nothing of KITTI's data is stored here.

## Verdict

**The rule (0.5° and 10 cm, whole drive, left camera, on BOTH drives) is met by neither method. Stage C stops; the held-out drives stay closed.**

| Whole drive, left camera, against KITTI's reference | 0005 | 0035 |
|---|---|---|
| NID, run b | 3.54 / 56.4, missed | 0.51 / 13.3, missed |
| **Picture points, run c** | **0.29 / 5.8, met** | **0.19 / 24.8, missed** |
| Second look, NID | 7.42 / 396.0, outside | 0.38 / 7.6, inside |
| Second look, picture points | 0.17 / 2.8, inside | 0.17 / 16.6, outside |

The verdict comes from runs b and c. The second look does not change it and would not have: neither method is inside on both.

## Which `surface.py` ran

| sha256 | Used by |
|---|---|
| 59c533ef39189e958b2de34e1cd99d1a1d2ff88c3d0afa44790be237274f6181 | run c: all 68 KITTI fits and 51 of the 56 synthetic runs |
| 15f462b3c05c32e96d31f111cccd3096f7ddf3fd74b86fe8fec0d8820b1fee9f (the file here) | the other 5 synthetic runs, the second look, the standing rig |

The first one crashed when a fit had run away so far that no LiDAR point was left in the picture. That now counts as "too little", as the list says. The 5 runs it stopped were repeated; nothing else was changed.

## Run c, part 1: synthetic, known answer (56 runs)

| Recording | Right (0.5 / 10) | Right, but refused | Wrong and passed |
|---|---|---|---|
| 5 places; 32, 64, 128 lines, and 64 lines with 90° view | 16 of 16 (worst 0.19 / 2.5) | 12 | 0 |
| Moving; 32, 64 lines | 8 of 8 | 0 | 0 |
| 5 places, distances × 0, 0.1, 0.25, 0.5 | 16 of 16 | 15 | 0 |
| Must be refused: one_plane, one_depth, far, no_texture | 1 of 16 | all 16 refused | 0 |

- Five standing places give a right answer, but too little for the halves to confirm it.
- **An expectation in the list was wrong:** turning on the spot (× 0) also gave the shift. The standing part below shows when that holds.

## Run c, part 2: KITTI (public data against KITTI's reference, building only)

**These fits used a reader that corrected the scans for the car's motion a second time** (see the correction in RESULTS_C.md). They stay as they are, because the rule was judged on them. "Second look" is the same list with that one thing changed.

| Picture points | 0005, run c | 0005, second look | 0035, run c | 0035, second look | Limit |
|---|---|---|---|---|---|
| **Whole left** | 0.29 / 5.8 | 0.17 / 2.8 | 0.19 / 24.8 | 0.17 / 16.6 | 0.5 / 10 |
| Whole right | 0.32 / 7.5 | 0.21 / 3.9 | 0.20 / 23.4 | 0.18 / 15.4 | 0.5 / 10 |
| Left to right against KITTI's stereo step | 0.05 / 1.7 | 0.05 / 1.1 | 0.05 / 3.1 | 0.05 / 3.8 | 0.3 / 5 |
| Halves against each other | 0.24 / 4.3 | 0.18 / 2.4 | **0.54 / 23.9** | **0.51 / 19.6** | 0.3 / 5 |
| First half, second half | 0.44 / 4.0, 0.22 / 6.0 | 0.30 / 4.4, 0.13 / 2.4 | 0.33 / 9.7, 0.41 / 32.7 | 0.32 / 6.0, 0.41 / 24.4 | |
| Left against right turns | **0.17 / 22.5** | **0.21 / 10.5** | **0.75 / 35.1** | **0.34 / 17.6** | 0.3 / 5 |
| Turning left, turning right | 0.18 / 9.3, 0.11 / 14.0 | 0.15 / 4.4, 0.10 / 6.5 | 0.82 / 44.0, 0.28 / 10.5 | 0.44 / 22.4, 0.28 / 9.0 | |
| Stretches within 0.5 / 10 | 6 of 20 | 13 of 20 | 0 of 20 | 5 of 20 | |
| Five far starts (5°, 20 cm) | all 0.29 / 5.8 to 5.9 | all 0.17 / 2.8 | all 0.19 / 24.8 | all 0.17 / 16.6 | |
| Control "late" | 0.27 / 2.0 | 0.17 / 2.6 | 0.20 / 30.6 | 0.18 / 22.2 | |
| Control "car's motion" | 1.00 / 46.1 | 1.01 / 45.8 | 0.39 / 32.3 | 0.38 / 31.2 | |
| Control "not untwisted" | 0.17 / 2.8 | the same fit | 0.17 / 16.6 | the same fit | |
| Whole left, pixels off at 5 / 10 / 20 / 50 m | 5 / 2 / 4 / 5 | 3 / 2 / 2 / 3 | 19 / 9 / 5 / 3 | 13 / 6 / 4 / 3 | |
| Median distance of the points used, pixels | 0.90 | 0.68 | 0.78 | 0.62 | |

Bold = a check that refuses.

- **Would a run have noticed?** 0035: yes, the halves refuse it, and so do the turns; the other starts and near/far do not. 0005: the turns refuse a result that is right.
- The far starts come back to the same answer on both drives, also where it is wrong. **Agreement between starts says nothing about being right.**

## The second look, NID

| NID | 0005, run b | 0005, second look | 0035, run b | 0035, second look | Limit |
|---|---|---|---|---|---|
| **Whole left** | 3.54 / 56.4 | 7.42 / 396.0 | 0.51 / 13.3 | 0.38 / 7.6 | 0.5 / 10 |
| Whole right | 7.46 / 167.2 | 7.62 / 142.4 | 0.51 / 12.8 | 0.49 / 17.0 | 0.5 / 10 |
| Left to right against KITTI's stereo step | 6.95 / 117.8 | 9.29 / 359.0 | 0.09 / 3.4 | 0.14 / 9.6 | 0.3 / 5 |
| Halves against each other | 3.08 / 40.1 | 3.32 / 30.9 | 0.58 / 29.5 | 3.17 / 43.7 | 0.3 / 5 |
| Left against right turns | 3.26 / 29.2 | 2.96 / 21.1 | 0.36 / 13.0 | 0.37 / 10.5 | 0.3 / 5 |
| Stretches within 0.5 / 10 | 0 of 20 | 0 of 20 | 4 of 20 | 4 of 20 | |
| Far starts within 0.5 / 10 | 0 of 5 | 0 of 5 | 2 of 5 | 0 of 5 | |

- The halves refuse NID on both drives, also the whole-drive result on 0035 that is inside. That one is not firm: all five far starts end outside.
- The correction does not help NID. It helps the picture points nearly everywhere.
- Every whole-drive number came out as the control "not untwisted" had given it before; that was the check of `second_look.py`.
- **It is a second look at the same data: better numbers are no new evidence that a method is good.**

## Stretches, all runs (bold = within 0.5 / 10)

Picture points, run c:

| Stretch | 0005 left | 0005 right | 0035 left | 0035 right |
|---|---|---|---|---|
| 1 | 0.30 / 14.4 | 0.48 / 21.9 | 0.19 / 10.4 | 0.15 / 12.1 |
| 2 | 0.24 / 16.0 | 0.46 / 11.3 | 0.19 / 11.7 | 0.20 / 12.7 |
| 3 | 0.53 / 40.7 | 0.69 / 33.5 | 1.01 / 10.0 | 1.47 / 14.2 |
| 4 | 0.58 / 20.0 | 0.50 / 59.9 | 0.60 / 11.5 | 0.99 / 12.2 |
| 5 | 0.41 / 11.0 | 0.61 / 6.0 | 0.38 / 11.7 | 0.39 / 12.5 |
| 6 | 0.24 / 19.5 | **0.25 / 7.4** | 1.35 / 53.5 | 1.19 / 47.5 |
| 7 | 0.09 / 12.0 | **0.18 / 9.4** | 1.03 / 55.8 | 0.44 / 39.6 |
| 8 | **0.11 / 1.4** | **0.12 / 6.1** | 0.74 / 47.3 | 0.36 / 35.7 |
| 9 | 0.14 / 10.4 | **0.16 / 9.1** | 0.57 / 23.6 | 0.54 / 23.1 |
| 10 | 0.32 / 13.2 | **0.27 / 5.2** | 1.46 / 35.2 | 1.05 / 28.9 |

Picture points, second look:

| Stretch | 0005 left | 0005 right | 0035 left | 0035 right |
|---|---|---|---|---|
| 1 | 0.29 / 14.5 | 0.48 / 22.0 | **0.11 / 4.2** | **0.11 / 5.7** |
| 2 | **0.26 / 7.6** | **0.45 / 6.9** | **0.19 / 8.2** | **0.23 / 9.1** |
| 3 | 0.44 / 18.1 | 0.49 / 14.7 | 0.88 / 6.5 | 1.65 / 13.1 |
| 4 | 0.36 / 13.7 | 0.54 / 58.8 | 0.58 / 8.0 | 1.00 / 9.4 |
| 5 | **0.21 / 6.2** | **0.31 / 3.4** | 0.34 / 11.2 | **0.36 / 9.9** |
| 6 | 0.23 / 12.1 | **0.13 / 3.4** | 0.77 / 29.8 | 0.66 / 25.8 |
| 7 | **0.16 / 7.2** | **0.10 / 4.2** | 0.76 / 33.0 | 0.30 / 19.4 |
| 8 | **0.07 / 1.3** | **0.10 / 2.7** | 0.57 / 32.7 | 0.28 / 23.0 |
| 9 | **0.10 / 7.0** | **0.11 / 6.4** | 0.44 / 14.1 | 0.48 / 13.7 |
| 10 | **0.22 / 7.6** | **0.31 / 5.1** | 1.03 / 23.3 | 0.90 / 21.7 |

NID, second look (run b is in RESULTS_C.md):

| Stretch | 0005 left | 0005 right | 0035 left | 0035 right |
|---|---|---|---|---|
| 1 | 2.50 / 9.5 | 3.69 / 27.4 | 3.18 / 61.9 | 1.83 / 21.5 |
| 2 | 3.43 / 20.3 | 6.57 / 35.7 | 0.67 / 49.1 | 0.65 / 16.8 |
| 3 | 7.58 / 55.2 | 16.15 / 72.0 | **0.34 / 6.3** | **0.36 / 7.3** |
| 4 | 12.07 / 273.6 | 11.96 / 66.8 | **0.38 / 2.4** | 1.13 / 14.9 |
| 5 | 0.87 / 29.2 | 2.61 / 33.8 | 0.78 / 28.3 | 0.90 / 32.1 |
| 6 | 1.93 / 12.0 | 0.97 / 11.1 | 2.01 / 58.4 | 2.72 / 122.3 |
| 7 | 1.03 / 10.2 | 3.80 / 32.7 | 0.86 / 47.9 | **0.40 / 7.8** |
| 8 | 1.18 / 10.6 | 3.56 / 30.4 | 0.72 / 35.4 | 0.51 / 19.5 |
| 9 | 1.19 / 55.7 | 1.77 / 59.9 | 0.81 / 16.6 | 0.98 / 26.8 |
| 10 | 3.05 / 31.0 | 3.70 / 82.4 | 0.63 / 16.8 | 1.18 / 25.2 |

## The rest of the miss on 0035

Looked at after the results. No fit was made for it, and it changes no verdict. Second look, picture points, left camera; along = along the driving direction.

| | Median speed | Off along the way |
|---|---|---|
| 0005, whole | 4.2 m/s | -1.0 cm |
| 0035, whole | 4.7 m/s | **+16.2 cm** |
| 0035, first half | 6.4 m/s | +4.8 cm |
| 0035, second half | 3.2 m/s | +24.1 cm |

- *Calculated by the managing session, not tested:* 16.2 cm at 4.6 m/s equals about 35 ms.
- **The table speaks against one fixed cause.** A fixed time offset would be larger in the faster half; it is smaller. An error of the reference would be the same in both halves and on both drives, which share one reference (same day); it is not.
- So something in the second half of 0035 itself is the likelier place. What, is **not known**; the registration between scans, things that move, and what is in view were not examined.
- Speeds are medians over all scans of the drive or of its half, from the car's GPS/IMU unit.

## A standing rig (synthetic, informative, an easy scene)

Picture points, 10 recordings per line, start 2° and 10 cm off.

**(a) How many places?** Right in all 100 recordings; median error at most 0.05 / 1.1, largest 0.13 / 1.6. What changes is whether the halves accept it:

| Places | 5 | 8 | 10 | 15 | 20 |
|---|---|---|---|---|---|
| Accepted of 10, 32 lines | 3 | 10 | 10 | 10 | 10 |
| Accepted of 10, 64 lines | 2 | 10 | 10 | 10 | 10 |

**From 8 places on** the halves accept a right result in at least 8 of 10, there and at every larger number tried. Between 5 and 8 nothing was tried.

**(b) Turning on the spot, when the LiDAR's own motion has errors.** 10 places, 64 lines. Right of 10 / of these accepted by the halves:

| Turns | Distances | as registered | 0.02° / 0.5 cm | 0.05° / 1 cm | 0.1° / 4 cm | 0.2° / 8 cm |
|---|---|---|---|---|---|---|
| All axes | × 0 (on the spot) | 10 / 10 | 10 / 2 | 9 / 0 | 2 / 0 | 1 / 0 |
| All axes | × 0.25 | 10 / 10 | 10 / 5 | 10 / 0 | 1 / 0 | 0 / 0 |
| All axes | × 1 | 10 / 10 | 10 / 8 | 10 / 0 | 6 / 0 | 2 / 0 |
| Vertical only | × 0 (pan head) | **0 / 0** | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Vertical only | × 0.25 | 10 / 9 | 10 / 2 | 8 / 0 | 2 / 0 | 0 / 0 |
| Vertical only | × 1 | 10 / 10 | 10 / 9 | 10 / 1 | 5 / 0 | 2 / 0 |

- **A pan head on one spot never works,** also with near-perfect LiDAR motion (median 11.6 / 64). Turning on the spot works only about several axes and with near-perfect motion.
- **Places really apart hold best.** × 1 means up to 0.8 m to the side, 0.2 m up, 0.5 m ahead; more was not tried.
- **How well the LiDAR's motion between places is known decides.** Median error at × 1, all axes, level by level: 0.03 / 0.5, 0.06 / 1.0, 0.13 / 2.1, 0.25 / 6.8, 0.54 / 24.2. From 0.05° / 1 cm on, the halves refuse nearly every right result.
- None of the 300 was wrong and accepted.
- What a real Ouster standing still reaches in this registration is not known. The scene is easy: this says what is too little, not what is enough.
