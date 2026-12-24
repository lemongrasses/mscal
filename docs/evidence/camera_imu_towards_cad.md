# Which way of calculating the recordings of 2026-12-23 comes out where the CAD says?

**The owner's question** (to the managing session, 2026-12-23, evening): after the analysis, see whether some way of adjusting or calculating today's data gives an extrinsic close to the CAD drawing.

**The danger:** trying things until the number fits the CAD is fitting to the reference, and then its closeness says nothing. So everything below is written before it is run, and there are two kinds of answer, never mixed:

- **(a) Without the CAD.** Neither the CAD nor the tape enters the calculation or the choice between variants. The distance is read off at the very end.
- **(b) With the CAD as a known value.** The place is given, wholly or in part. Closeness is then by construction and is **no evidence**.

Nothing becomes "passed" by this and no limit moves. What comes out is a candidate value of an experiment, which the owner can look at and decide about. The IMU in the CAD: **orientation confirmed by the owner 2026-12-24, place on the posts inferred**; its camera side is firm.

## The list, written before any of it is run (18:26, 2026-12-23)

**Accepted by the managing session on 2026-12-23, before any of it was run.** The points marked "added" below were written after that and also before any run: the managing session's three additions, and what a review of the plan found open.

**Already seen, so not blind:** the distances of the three methods on 170834 with both calibrations (2424 px: today 150, refined 11, gyro attitude 12 mm; 2378 px: 103, 19, 18), and what whole boards only do there. On 174713 only the lever arm's length by today's method. So I know that 2424 px lies nearer to the CAD on 170834. **Added:** on 174713 the places of variants 1 to 6 are being calculated now, but the table script now holds back place, tape and CAD until the deciding number is in. The number that decides was chosen to be one I have not looked at. The managing session has read the rig's own two results of the day (today's method, 2378 px, the installed program 4922a9b), the place included, and gave them to the owner. That is one of the six cells per recording. It has not passed on the one of 174713, as far as this session knows.

### The variants of kind (a)

| No. | Variant | New unknowns or rules |
|---|---|---|
| 1, 2, 3 | Today, refined, gyro attitude, as the program has them, 2424 px | none |
| 4, 5, 6 | The same with the adopted 2378 px | none |
| 7, 8, 9 | 1, 2, 3 with badly wrong poses left out by a rule that uses the camera only | the rule, from [the study of the bad poses](camera_imu_bad_poses.md) |
| 10 | Gyro attitude, IMU of 170834 timed evenly by counting (174713 has running stamps and stays) | none |
| 11 | Gyro attitude with the focal length as one more unknown, found by the accelerometer; from 2424 px | 1 |
| 12 | The same with the board's size as well | 2 |

1 to 6 by the program, the rest by the research tool and the Python reference. No variant is added after the first result. If one cannot be calculated, that is its row.

**The rule of 7 to 9** may use: the pose's own uncertainty, its corner error, the number of tags, the ratio of its two answers. The gyro only labels the bad poses on the recording where the limit is worked out; on the other one only camera quantities are used. **Added:** the exact form of the rule, and how its limit is set, is committed after the bad-pose study and before 7 to 9 are run. Its limit is worked out on 170834 and applied to 174713, and the other way round; the result on a recording is always with the limit from the other one.

**Fixed by the managing session before 7 to 9 ran (18:38):** the rule is the one committed in 6e5c88a: a least number of tags, 22 on 174713 and 17 on 170834. If a variant of 7 to 9 is left, both 17 and 22 are run on the recordings of 2026-12-22 and shown side by side; neither is picked afterwards. Every table says of 7 to 9: **the quantity was chosen on both recordings, of the same rig, board and day.**

### The number that decides, without CAD and tape

**How well the extrinsic found on one recording predicts the acceleration in the other.** Rotation and lever arm from 170834 are held on 174713 (and the other way round); only what belongs to a recording is fitted there: gravity's direction, the biases, the time shift. The number is the middle error between the accelerometer and the camera's path, in m/s over 0.5 s,
the mean of the two directions. It is taken for all variants on the same moments: only pictures with the whole board. Each variant uses its own camera calibration there; the accelerometer is the same yardstick for all.

- **Added: what is held and what is fitted there.** Held for every variant: rotation, lever arm, scale 1. For 11 and 12 also the focal length and board size found on the first recording. Fitted: gravity's direction, biases, time shift.
- **Added: one accelerometer for all.** On 170834 the scoring uses the evenly counted IMU times for every variant, so 10 differs only in how its extrinsic was found.
- **Added: can the number see the place at all?** Before any variant is scored: gyro attitude's own lever arm from the other recording is moved by +-10, 20 and 40 mm along each IMU axis, and the rise of the number is given against its 95 % range. Also the count of usable 0.5 s stretches and the turning in them, per recording. If 40 mm along an axis cannot be seen, the number cannot decide the place along that axis, and the report says so.
- **How "beyond chance" is measured:** the held recording is cut into blocks of 10 s, which are drawn again 200 times; the number is recalculated each time for both variants on the same blocks. One is better only if the 95 % range of the difference, as the mean of both directions, does not hold 0 **and** the difference has the same sign in both directions. The count of blocks is reported; 170834 may have few, and then the range is coarse.
- **Which are left:** the variant with the lowest number, and all that are not told apart from it. If that is more than one, the report says **"not decided by this"** and gives them all. Nothing else breaks the tie, not simplicity, not the order of the list, least of all the CAD.
- What this can show: that one *estimate* predicts better here. It is one estimate per recording, so it does not show that one *method* is better.
- Each variant that is left is then calculated once from **both recordings together**: one rotation and one lever arm; gravity, biases and time shift for each. That is a candidate value of kind (a). Its halves: first halves of both against second halves of both. Only gyro attitude can be solved so; if today's or refined is left, its two results are given side by side with their difference, and no joint value is made up.
- For the variants that are left only, as information after everything else: the same calculation on the three recordings of 2026-12-22. The board bulged then, so it says less.
- **Only then** the distances to the CAD stretch and to the tape's point are read off, for all variants.
- Possible outcome, said beforehand: the number may not tell 2424 from 2378 px, as a wrong focal length mostly moves the place along the view and changes little else. Then that is the answer, both are given, and the choice between them is not made by this.

### The variants of kind (b), on gyro attitude, both recordings together, with **both** calibrations (added: with 2424 px alone the one nearer to the CAD would have been built in)

| No. | Given | Found |
|---|---|---|
| b1 | the whole place: the middle of the CAD stretch (+72.5, +60.1, -19.9) mm; also its two ends | gravity, biases |
| b2 | only y and z, as the lens leaves x open | x and the rest |
| b3 | the place as a weighted value: 12 mm in x, 8 mm in y, 2.5 mm in z (one sigma: the stretch, the open sensing point, the module's height) | everything |

What counts there as evidence (**added**, replacing "how much the error grows"): on the same data a given place nearly always fits worse than a free one, so growth alone says little. So the CAD's place is scored by the same deciding number, against the place found by (a) on the *other* recording, with the same 95 % range. The growth on the same data is given too, as information. **Rotation and time shift cannot be evidence with this method:** it finds them from the turning alone, before the lever arm, so the CAD does not change them. That is so by construction and will be said in the table.

### Reported for every variant

At the top of the result: that the distances on 170834 were known beforehand, and that the number may not separate the focal lengths. With every candidate value: 174713 does not count under the choice rule (correlation 0.855).

Kind (a) or (b); the camera's place in the IMU's axes; the rotation against the one with exactly parallel axes (x = +Y, y = +Z, z = +X); time shift; halves; the program's checks that fail; the number that decides; and last, the distance to the CAD stretch and the tape's point. And one sentence on how to defend it to someone who does not know the CAD.

**Expected:** 2, 3 and 7 to 12 lie close together at 2424 px, about 1 to 2 cm from the CAD. The rule for bad poses helps today's method much and the others little. 2424 and 2378 px will not be told apart, or only just. 12 is the least certain, as it needs a push forward and one to the side. In b1 the error grows by little.

## Result 1: can the number see the camera's place? Yes, from about 20 mm on along x and y, 40 mm along z

Real-hardware recordings, 2424 px, script `research/camera_imu/e47_held.py new1 new2`, before any variant is scored. It is the check on one estimate (the Python reference of gyro attitude); no place was printed.

| | 170834's extrinsic on 174713 | 174713's extrinsic on 170834 |
|---|---|---|
| Stretches (2 x 0.5 s, whole boards) / blocks of 10 s | 1569 / 26 | 733 / 10 |
| Turning in a stretch: middle, 90 % below | 5.4, 15.8 deg | 6.5, 18.7 deg |
| The number, 95 % range | 9.70 (6.99 to 12.48) mm/s | 5.27 (3.92 to 7.94) mm/s |

Change of the number (mm/s) when the camera's place is moved along an IMU axis; `*`: the 95 % range of the change does not hold 0.

| Axis | Held on | -40 mm | -20 | -10 | +10 | +20 | +40 |
|---|---|---|---|---|---|---|---|
| x (along the view) | 174713 | +3.68* | +1.32* | +0.51 | +0.05 | +0.96* | +3.61* |
| x | 170834 | +3.17* | +0.63* | -0.11 | +0.89* | +2.20* | +4.44* |
| y | 174713 | +4.13* | +1.78* | +0.73 | +0.97* | +2.50* | +4.68* |
| y | 170834 | +2.83* | +0.78* | +0.31 | +0.83* | +2.02* | +4.47* |
| z | 174713 | +1.20* | +0.22 | +0.07 | -0.06 | +0.33 | +1.31* |
| z | 170834 | +2.20* | +0.71 | +0.17 | +0.53* | +1.10* | +2.61* |

So 40 mm shows on every axis in both directions, and the number may be used. Differences of 10 mm are mostly **not** seen, so variants that lie that close together will come out as "not decided by this". 170834 has only 10 blocks, so its ranges are coarse.

## Result 2: the number that decides (18:59, 2026-12-23; no distance to CAD or tape read off yet)

Real-hardware recordings; `e48_twelve.py`, 1569 stretches in 26 blocks on 174713, 733 in 10 blocks on 170834. Lower is better. "Against 5": the mean difference to the lowest and its 95 % range.

| No. | Variant | On 174713 | On 170834 | Mean, mm/s | Against 5 | |
|---|---|---|---|---|---|---|
| 1 | today, 2424 px | 40.42 | 15.38 | 27.90 | +21.0 (+15.9 to +26.8) | **worse** |
| 2 | refined, 2424 | 9.53 | 5.13 | 7.33 | +0.42 (-0.19 to +1.82) | not told apart |
| 3 | gyro attitude, 2424 | 9.61 | 5.31 | 7.46 | +0.56 (-0.26 to +1.33) | not told apart |
| 4 | today, 2378 px | 36.25 | 16.18 | 26.21 | +19.3 (+14.9 to +23.8) | **worse** |
| 5 | refined, 2378 | 9.45 | 4.35 | **6.90** | | the lowest |
| 6 | gyro attitude, 2378 | 9.80 | 4.51 | 7.15 | +0.25 (-0.92 to +0.90) | not told apart |
| 7 | today, least number of tags | 25.53 | 11.94 | 18.73 | +11.8 (+8.0 to +19.9) | **worse** |
| 8 | refined, least number of tags | 9.36 | 5.19 | 7.28 | +0.38 (-0.36 to +1.27) | not told apart |
| 9 | gyro attitude, least number of tags | 9.76 | 5.18 | 7.47 | +0.57 (-0.70 to +1.53) | not told apart |
| 10 | gyro attitude, 170834 counted evenly | 10.05 | 5.27 | 7.66 | +0.76 (-0.66 to +1.60) | not told apart |
| 11 | gyro attitude, focal length unknown | 8.95 | 4.89 | 6.92 | +0.02 (-1.04 to +0.87) | not told apart |
| 12 | the same, board's size unknown too | 9.65 | 4.91 | 7.28 | +0.38 (-1.12 to +1.28) | not told apart |

7 to 9: the quantity of the rule was chosen on both recordings, of the same rig, board and day.

- **Today's method is worse than the others, in all three forms (1, 4, 7).** It predicts the other recording three to four times worse; with the rule for bad poses about 2.7 times.
- **Between the other nine: not decided by this.** That includes 2424 against 2378 px. They are all carried on. One estimate predicts better here, not that a method is better.
- **A lead, not a decision, on the focal length.** Variant 11 finds, from the accelerometer, that 2424 px is too long by 1.29 % (+-0.66) on 170834 and 1.46 % (+-0.11) on 174713, so about 2389 px. That is nearer to the adopted 2378 than to 2424 px. The stated errors are those of the fit only. On 170834 it was 2424 px that lay nearer to the CAD, so this speaks **against** taking 2424 because of the CAD.
- Variant 12 finds the board smaller than its file by 0.33 % (+-0.15) on 174713, which is 494.4 mm for 496 (the owner's ruler: 494 x 495). On 170834 it finds 2.8 % (+-0.6), which the ruler excludes. So 12 is not to be relied on for 170834.

Halves, for the variants not in the program's table:

| No. | 170834 | 174713 |
|---|---|---|
| 7 | 0.60 deg, 48.6 mm, 1.21 ms | 0.39 deg, 55.5 mm, 0.31 ms |
| 8 | 0.13 deg, 10.5 mm, 0.88 ms | 0.09 deg, 6.3 mm, 0.01 ms |
| 9 | 0.22 deg, 6.6 mm, 0.23 ms | 0.26 deg, 8.3 mm, 0.05 ms |
| 10 | 0.43 deg, 6.0 mm, 0.21 ms | 0.21 deg, 8.7 mm, 0.05 ms |
| 11 | 0.23 deg, 27.6 mm, 0.18 ms | 0.21 deg, 10.9 mm, 0.05 ms |
| 12 | 0.23 deg, 51.1 mm, 0.18 ms | 0.21 deg, 9.6 mm, 0.05 ms |

What I had expected and was wrong about: the rule for bad poses helps today's method only partly.

## Result 3: the places, read off last (19:17, 2026-12-23)

**To be read first:** the distances on 170834 with variants 1 to 6 were known before the plan was written; and the deciding number does not separate the focal lengths. 174713 does not count under the choice rule. Everything here is a **candidate of an experiment**: nothing is passed or proposed for use. "CAD" is the distance to the CAD stretch (*CAD reference, IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred*), "tape" to (+70, +50, -30) mm. Places are the camera's in the IMU's axes, mm.

### Kind (a), without the CAD: each recording

| No. | 170834 | CAD / tape | 174713 | CAD / tape | Apart |
|---|---|---|---|---|---|
| 1 today, 2424 px (**worse**) | (-89.5, +44.9, -1.0) | 150 / 162 | (-24.7, +50.5, -13.9) | 84 / 96 | 66 mm |
| 2 refined, 2424 | (+62.3, +53.0, -11.2) | 11.2 / 20.6 | (+62.1, +50.8, -18.0) | 9.5 / 14.4 | 7.2 |
| 3 gyro attitude, 2424 | (+60.8, +52.0, -11.4) | 11.7 / 20.8 | (+60.1, +50.5, -16.1) | 10.3 / 17.1 | 4.9 |
| 4 today, 2378 px (**worse**) | (-43.2, +42.9, -19.5) | 103 / 114 | (+4.4, +47.5, -29.9) | 57 / 66 | 49 |
| 5 refined, 2378 | (+99.7, +50.6, -28.6) | 18.7 / 29.8 | (+97.7, +48.5, -33.5) | 21.2 / 27.9 | 5.7 |
| 6 gyro attitude, 2378 | (+98.6, +49.3, -28.2) | 18.4 / 28.7 | (+97.0, +48.5, -32.5) | 20.3 / 27.2 | 4.7 |
| 7 today, least tags* (**worse**) | (-17.3, +51.2, +3.3) | 80 / 93 | (+2.4, +49.6, -8.3) | 58 / 71 | 23 |
| 8 refined, least tags* | (+60.3, +52.7, -12.6) | 10.4 / 20.1 | (+61.1, +49.0, -18.3) | 11.2 / 14.7 | 6.9 |
| 9 gyro attitude, least tags* | (+61.2, +51.3, -13.8) | 10.7 / 18.5 | (+62.3, +51.3, -16.5) | 9.5 / 15.6 | 3.0 |
| 10 gyro attitude, counted | (+60.7, +50.5, -12.7) | 12.0 / 19.7 | (+61.7, +50.7, -16.5) | 10.0 / 15.9 | 3.9 |
| 11 focal length unknown | (+85.1, +51.3, -13.8) | 10.7 / 22.2 | (+87.3, +50.8, -17.0) | 9.8 / 21.7 | 4.0 |
| 12 and board's size | (+76.6, +50.8, -13.5) | 11.3 / 17.8 | (+86.5, +50.9, -17.0) | 9.6 / 21.0 | 10.6 |

\* The quantity of the rule was chosen on both recordings, of the same rig, board and day.

### Kind (a), the candidates: both recordings together (for refined there is no such solve; see its two rows above)

| No. | Place | CAD / tape | Halves | From exactly parallel axes | Shift 170834 / 174713 |
|---|---|---|---|---|---|
| 3 | (+61.3, +49.8, -14.4) | 11.7 / 17.8 | 0.19 deg, 4.8 mm | 0.98 deg | -13.27 / -21.61 ms |
| 6 | (+96.8, +46.9, -32.1) | 20.8 / 27.0 | 0.25 deg, 1.8 mm | 1.04 deg | -13.27 / -21.60 |
| 9* | (+61.8, +50.3, -14.4) | 11.2 / 17.7 | 0.25 deg, 4.6 mm | 0.95 deg | -13.25 / -21.61 |
| 10 | (+61.1, +50.0, -13.1) | 12.1 / 19.1 | 0.06 deg, 6.0 mm | 1.00 deg | -13.37 / -21.61 |
| 11 | (+86.7, +49.9, -15.1), 1.42 % shorter focal length | 11.3 / 22.4 | 0.19 deg, 8.2 mm | 0.98 deg | -13.27 / -21.61 |
| 12 | (+85.7, +50.0, -14.9), 1.41 %, board 0.39 % smaller | 11.3 / 21.7 | 0.19 deg, 5.5 mm | 0.98 deg | -13.27 / -21.61 |

The solve itself states 0.3 to 0.5 mm (2 mm along x for 11 and 12); the 5 to 14 mm between the recordings show that this is far too small. The program's checks do not exist for these solves.

### Kind (b), with the CAD given: closeness is by construction and no evidence

The deciding number against the free place of the *other* recording (mm/s; range 95 %):

| Given | 2424 px | 2378 px |
|---|---|---|
| b1 the whole place, middle | +1.11 (+0.51 to +1.86) **worse** | +2.15 (+1.45 to +4.01) **worse** |
| b1 near end (sensor) | +0.66 (+0.16 to +1.43) **worse** | +3.66 (+2.53 to +6.38) **worse** |
| b1 far end | +2.41 (+1.37 to +3.08) **worse** | +1.20 (+0.86 to +2.72) **worse** |
| b2 y and z only | +0.70 (+0.23 to +1.36) **worse**; x comes out +62.2 | +1.28 (+0.77 to +2.40) **worse**; x comes out +99.1 |
| b3 weighted | 0.00, not told apart; place (+61.3, +49.8, -14.5) | -0.03, not told apart; place (+96.7, +46.9, -31.9) |

**What this does and does not say.** The CAD's place predicts worse than a place found the same day with the same board and calibration. The latter shares those errors with the recording it is scored on, the CAD does not, and the ranges only measure chance within a recording. So this does **not** show whether the CAD or a shared error is off. (b) was not run near the 2389 px of variant 11 either.

**Control, added after the results** (`e50_control.py`): the place found on 2026-12-22, another day, scored the same way: with 2424 px +0.40 (+0.05 to +1.01), also "worse"; with 2378 px +0.05 (-0.14 to +0.69), not told apart. So with 2424 px a mere change of day is enough for "worse". The CAD's loss is larger than the control's in both (+1.11 and +2.15), but that is a hint and not proof.

b3 is **uninformative**: the solve states 0.3 to 0.5 mm, which swamps the CAD's weight, while the recordings differ by 5 to 14 mm. Rotation and shift are those of (a) by construction.

### Information: gyro attitude on the three recordings of 2026-12-22 together (the board bulged then, so it says less)

| No. | Place | CAD / tape | Halves | First against last recording |
|---|---|---|---|---|
| 3 | (+55.2, +56.6, -13.4) | 8.1 / 23.2 | 0.24 deg, 9.0 mm | 0.38 deg, 16.6 mm |
| 6 | (+97.5, +53.2, -35.9) | 20.8 / 28.3 | 0.25 deg, 9.3 mm | 0.41 deg, 23.4 mm |
| 9, N = 17 | (+56.0, +55.8, -14.1) | 7.7 / 21.9 | 0.24 deg, 9.1 mm | 0.25 deg, 18.4 mm |
| 9, N = 22 | (+55.4, +55.4, -13.7) | 8.4 / 22.5 | 0.31 deg, 10.3 mm | 0.26 deg, 18.5 mm |
| 10 | (+56.1, +56.6, -14.7) | 6.8 / 21.7 | 0.49 deg, 2.5 mm | 0.36 deg, 16.9 mm |
| 11 | (+76.4, +56.8, -13.8), 0.98 % shorter | 6.9 / 18.7 | 0.24 deg, 8.3 mm | 0.38 deg, 19.9 mm |
| 12 | (+71.5, +56.8, -13.6), 0.86 %, board 1.07 % smaller | 7.1 / 17.8 | 0.24 deg, 8.4 mm | 0.38 deg, 19.2 mm |

### Rotation, shift, halves and failed checks per recording

Each cell: 170834 / 174713. The program's checks exist only for 1 to 6 (170834: cc513ba, 174713: 87dc65d). On 174713 the mandatory correlation fails for all six; it is not repeated here. Halves of 7 to 12: Result 2.

| No. | From exactly parallel, deg | Shift, ms | Halves, place, mm | Failed checks |
|---|---|---|---|---|
| 1 | 1.22 / 1.04 | -14.37 / -23.61 | 38.1 / 51.9 | scale, halves in place, stated error / the same, and halves in shift |
| 2 | 0.91 / 0.94 | -13.87 / -21.65 | 11.8 / 4.4 | scale (of its start), corner error, stated error / the same |
| 3 | 1.08 / 1.04 | -13.22 / -21.59 | 9.9 / 7.0 | scale (0.0314 against 0.03) / none other |
| 4 | 1.41 / 1.24 | -14.36 / -22.54 | 28.8 / 25.4 | scale, halves in place, stated error / the same |
| 5 | 0.99 / 0.97 | -13.87 / -21.74 | 9.0 / 3.1 | scale (of its start), corner error, stated error / the same |
| 6 | 1.17 / 1.12 | -13.22 / -21.57 | 8.7 / 3.4 | **none** / none other |
| 7 | 1.19 / 1.01 | -13.55 / -21.57 | 48.6 / 55.5 | |
| 8 | 0.94 / 0.91 | -13.96 / -21.93 | 10.5 / 6.3 | |
| 9 | 1.16 / 0.95 | -13.23 / -21.61 | 6.6 / 8.3 | |
| 10 | 1.20 / 1.00 | -13.36 / -21.61 | 6.0 / 8.7 | |
| 11 | 1.14 / 1.00 | -13.24 / -21.61 | 27.6 / 10.9 | |
| 12 | 1.14 / 1.00 | -13.24 / -21.61 | 51.1 / 9.6 | |

## What this answers

1. **Yes: without using the CAD, today's recordings come out about 10 to 21 mm from where the CAD says**, with nine of the twelve ways of calculating. This distance is to a line of 27.5 mm along x, so it does not see an error in x as long as x is on that line. The one that does not is today's method (57 to 150 mm).
2. **Which of the nine is right along the view (x) is not decided:** +61 mm with 2424 px, +97 mm with 2378 px, +86 mm when the accelerometer finds the focal length. The CAD cannot decide it either: its own stretch is 27.5 mm long in x, because it does not say where in the lens the camera's centre is. What decides it is a camera calibration that can be trusted.
3. **Across the view, y hardly depends on the variant, z only on the calibration:** y is +47 to +50 mm (both recordings together) where the CAD says +60; z is -13 to -15 mm with 2424 px and -32 with 2378 px, where the CAD says -20. But **the y of the rig is not that well known**: on 2026-12-22 the same variants gave +55 to +57 mm (2424 px) and +53 (2378), so y moved by 6 to 7 mm between the days (the board bulged on the 22nd). The gap to the CAD is 10 to 13 mm on one day and 3 to 7 on the other, so it is no steady offset. *(Corrected at the end of this document: true for gyro attitude only.)*
   **The question for the owner is the IMU's sensing point.** If it is the middle of the module, the CAD's place moves by 17 mm in x *and* 15.5 mm in y, to x +42 to +69, y +44.6. The distances then become 7.5 mm (variant 3), 8.0 (9), 8.7 (10), 30.2 (6), 18.9 (11), 18.0 (12), instead of 12, 11, 12, 21, 11, 11. So the answer changes which focal length *looks* nearer to the CAD, one more reason not to pick the calibration by it.
4. **The rotation is about 1 deg from exactly parallel axes, nearly all of it about the IMU's x axis**, in every variant left and on both days.

**How each would be defended to someone who does not know the CAD:**
- 2, 3, 5, 6, 8 to 12, from one recording: "found on one recording, it predicts the accelerometer on the other as well as any other we tried". One estimate predicts better here than today's, not that a method is better. Halves in place: refined 3 to 12 mm, gyro attitude 3 to 10; 11 and 12 up to 28 and 51 mm on 170834.
- The values from **both recordings together** have no recording left that they could be tested on. For them there are only the halves (2 to 8 mm) and the 5 to 14 mm between the two recordings. A third recording would be the test.
- 11: also "the accelerometer finds the same focal length on both recordings, within its error". 12: weak, as its board size on 170834 is excluded by the ruler.
- 1, 4, 7 (today's method): **not defensible**, they predict the other recording 2.7 to 4 times worse.
- (b): not defensible as a measurement of the place; it is the CAD's.

**What would settle it:** the owner's word on where the IMU sits and where its sensing point is, and a camera calibration that can be trusted (for x). Refined on the recordings of 2026-12-22: at the end of this document.

## Added at the end: 2026-12-22 recording by recording (information only; the board bulged)

Refined by the research tool (2, 5, 8), gyro attitude by the Python reference (3, 6). Places in mm; CAD distance in brackets for refined.

| Recording of 12-22 | 2 refined, 2424 | 5 refined, 2378 | 8 refined, N = 17 | 8 refined, N = 22 | 3 gyro att., 2424 | 6 gyro att., 2378 |
|---|---|---|---|---|---|---|
| first | (+59, +49, -14) (12.5) | (+96, +48, -32) (19.4) | (+52, +51, -18) (11.4) | (+53, +51, -17) (11.4) | (+52, +54, -15) | (+91, +51, -33) |
| second | **(+492, +67, -16) (406)** | **(+274, +83, -12) (189)** | **(-26, +46, -18) (86)** | (+37, +49, -19) (23.9) | (+53, +55, -19) | (+96, +52, -37) |
| third | (+56, +49, -11) (14.3) | (+95, +46, -37) (23.6) | (+57, +49, -12) (14.0) | (+57, +48, -11) (14.8) | (+57, +61, -12) | (+102, +56, -40) |

- **Refined breaks down on the second recording**, with both calibrations. As known from the rig's table, its result hangs there on its start, today's method. Fewer bad poses make it less wrong, not right. Both N are shown and none is picked. Gyro attitude does not break down on it.
- **This corrects point 3 of the answer above.** There y "moved by 6 to 7 mm between the days". That is so for gyro attitude only. Refined gives +46 to +51 mm on the first and third recording, the same as on 12-23. On the same recording the two methods are up to 12 mm apart in y (third, 2424 px). So whether y moved is **not known**; it is known to about 1 cm across these recordings, and the gap to the CAD's +60 is of that size.
- The place along the view goes with the focal length on this day too: about +52 to +59 mm with 2424 px, +91 to +102 with 2378 (without the runs that broke down).
