# The judge for the open-place work: results, 1 January 2027 (KI-52, KI-65, KI-38)

> **Not on `next`.** "Ours" below is the program of the branch `work/lidar-imu-open-place` (479391b), which is kept.

**By its rule this does not land: condition 4 fails (299 of 300), B2 fails on one of two recordings and B3 on two of four. No wrong result passed anywhere. The check against the gyro did what it was built for: it found both real faults, one of which my own lines had missed.**

Rule: `JUDGE_OPEN_PLACE.md`, committed before the run. Run 31 December 21:18 to 1 January 01:56, checksums the same after. Held once (21:31 to 21:48) for another session's test suite; the 128-line timing, 7 s old, was started anew, nothing else was repeated. Real recordings of B: the owner's, not in the repository.

## A. The nine conditions (synthetic: 60 clean, 72 with faults; real: Hilti)
| | Holds | Measured |
|---|---|---|
| 1 no wrong result passes | yes | 0 of 60 and 0 of 24 |
| 2 the cure is still there | yes | step 2: 30 of 30 good, 30 of 30 pass |
| 3 no harm | yes | at most -2.0 mm |
| **4 faults are counted** | **no** | **299 of 300** |
| 5 no false alarm | yes | 0 |
| 6 a slip does not pass | yes | 0 of 48 |
| 7 time | yes | 0.92, 0.94, 0.94 |
| 8, 9 real turning, length | yes | gyros 1.0062 and 1.0035 (usual way 1.038 and 1.017); +0.0025, -0.0005 |

- **The missed one:** step 3, 32 lines, seed 351: scan 380, of another room, was placed and the 215 scans from 381 on that were real failed. Refused; the result itself was right (6.1 mm, 0.01 deg).
- **Its cause is step 2's second try** (after the verdict, the same recording): the programs before it (7b17568, and step 1's) count all ten and pass. The one with the second try alone misses 380, like the judged one. A scan that fits nowhere gets a second chance to fit somewhere.
- Known and unchanged: step 3's scale check refuses 14 of 30 right results; Hilti's mounting is up to 28.2 mm farther from the provider's.

**The gyro check**
| | Result |
|---|---|
| G2 synthetic, usual way, step 2 | holds: 7 of 30 would pass without it, all 7 wrong, all 7 refused |
| G3 synthetic, `surroundings` | 0 of 46 right ones refused by it (step 2: 30, step 3: 16) |
| G4 real, Hilti, `surroundings` | **1 of 6 refused:** UZH, third IMU, drift 0.513 deg (0.5 allowed). Two other checks refuse that run too |
| Hilti, usual way | refused in 6 of 6 |

## B. Five real recordings outdoors
| | Scans placed | F2 steps > 1 deg | F3 fast steps | F4 heading, 10 s | Gyro check | Off the IMU-to-IMU result: horizontal, height, yaw |
|---|---|---|---|---|---|---|
| **082925**, never used | 1202 of 1202 | 0 | 116 of 116 | 0.30 deg, holds | passes | 1.6 cm, 3.4 cm, 0.65 deg |
| **083557**, never used | **1418 of 1726** | **7** | **290 of 401** | **48.9 deg** | refuses, rightly | 0.2 cm, 1.3 cm, 0.20 deg |
| 083152 | 954 of 954 | 0 | 235 of 235 | 0.40 deg | passes | 3.3 cm, 21 cm, 2.4 deg |
| 085837 | 2249 of 2249 | 0 | 304 of 304 | 0.32 deg | **refuses, rightly** | 3.3 cm, **42 cm**, 0.01 deg |
| 073327, stands | 215 of 215 | 0 | - | - | share skipped | no result to be had |

- **B1 holds:** none of the ten runs passes. **B2 holds on 082925, fails on 083557. B3 fails:** the usual way is refused on all four, but so is `surroundings` on 083557 and 085837. **B4 holds:** 5.569 m by the path, 5.576 m by the raw scans, heading 0.02 deg, 12 of 12 starts agree (7 % of the points matched). It is the distance between the two standing places, not the 38 m driven.
- 083557: length **not judged on real data**. The line against the wheels stays missed (1.032 to 1.038).
- **083557 is lost at 141 s, where the robot turns round from +62 to -63 deg/s within about a second**, after about 50 s of driving with everything placed, and is not found again.
- **085837: at 25.2 s, as the robot drives off after standing, the path tilts by about 1 deg from one scan to the next, 1.5 deg in the end, and stays so.** Found by the gyro check, seen the same way beside `lodo2.py`. This path is the one of step 2, where I reported "0.53 deg off after 1430":
  that was the heading only. F2 and F4 look at the heading only, so they could not see it. It fits the 42 cm in height and the gravity check's refusal; that it causes them is not shown.

## C. `lodo2.py` as it is, through the same step and checks
| | Ours | lodo2.py |
|---|---|---|
| Real, the four driving recordings: all scans placed | 3 of 4 | **4 of 4** |
| ... gyro check | refuses 2 | **refuses none** (largest step 0.35 to 0.46 deg) |
| ... within B1's distances | 2 of 4 | **4 of 4** (place 0.4 to 2.0 cm, height 0.9 to 6.2 cm) |
| Real, standing recording | 215 of 215 placed | no scan placed, no result |
| Synthetic, 18 clean: right | **18, place at most 5.2 mm off** | 5; place 27 to 43 mm off, none passes |
| Synthetic, foreign and blocked scans, 64 lines | all 50 counted | 2 of 40 counted in three recordings, no result in the fourth |
| Real, Hilti: turning against the three gyros | **1.006, 1.004** | 1.027, 1.014 |
| Wrong and passed | 0 | 0 |

- It uses the LiDAR's own gyro as a start, so the check against a gyro is not independent for it. In the simulation it was given the very gyro that the check uses, and its bias is wrong there because the rig never rests.
- Neither is the method for both places: outdoors `lodo2.py` holds the path, in the simulated rooms ours is the better one by far. Its start from the gyro is probably why it holds: without a gyro the vehicle session's own runs lost the path on both recordings tried.

## What follows
1. `surroundings` with steps 1 and 2 stays on its branch. To mend, each with its rule first: the second try must not place a foreign scan; the loss in a fast turn; the tilt at the drive-off.
2. The recordings of B are all used now. A new judge needs new seeds and a real recording not seen before.
3. The gyro check does not depend on steps 1 and 2. On the usual way it caught 7 of 7. What it costs there cannot be told from passes, because no right result of the usual way passes with or without it: of 24 right ones it objects to 3 of 3 in step 2 and 0 of 21 in step 3, and other checks refuse all 24 too.
   In use: its share fails on 30 of 30 step 2 recordings with the usual way, so none passes any more. It could land by itself, but that would be another program than the one judged: it has to be taken off the two commits below it, get its own tests, and its cost with the older `surroundings` is not measured. So it needs a decision.
