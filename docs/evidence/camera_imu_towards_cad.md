# Which way of calculating the recordings of 2026-12-23 comes out where the CAD says?

**The owner's question** (to the managing session, 2026-12-23, evening): after the analysis, see whether some way of adjusting or calculating today's data gives an extrinsic close to the CAD drawing.

**The danger:** trying things until the number fits the CAD is fitting to the reference, and then its closeness says nothing. So everything below is written before it is run, and there are two kinds of answer, never mixed:

- **(a) Without the CAD.** Neither the CAD nor the tape enters the calculation or the choice between variants. The distance is read off at the very end.
- **(b) With the CAD as a known value.** The place is given, wholly or in part. Closeness is then by construction and is **no evidence**.

Nothing becomes "passed" by this and no limit moves. What comes out is a candidate value of an experiment, which the owner can look at and decide about. The CAD's IMU placement is **inferred, not confirmed by the owner**; its camera side is firm.

## The list, written before any of it is run (18:26; draft until the managing session has read it)

**Already seen, so not blind:** the distances of the three methods on 170834 with both calibrations (2424 px: today 150, refined 11, gyro attitude 12 mm; 2378 px: 103, 19, 18), and what whole boards only do there. On 174713 only the lever arm's length by today's method. So I know that 2424 px lies nearer to the CAD on 170834. The number that decides was chosen to be one I have not looked at.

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

**The rule of 7 to 9** may use: the pose's own uncertainty, its corner error, the number of tags, the ratio of its two answers. Not the gyro. Its limit is worked out on 170834 and applied to 174713, and the other way round; the result on a recording is always with the limit from the other one.

### The number that decides, without CAD and tape

**How well the extrinsic found on one recording predicts the acceleration in the other.** Rotation and lever arm from 170834 are held on 174713 (and the other way round); only what belongs to a recording is fitted there: gravity's direction, the biases, the time shift. The number is the middle error between the accelerometer and the camera's path, in m/s over 0.5 s,
the mean of the two directions. It is taken for all variants on the same moments: only pictures with the whole board. Each variant uses its own camera calibration there; the accelerometer is the same yardstick for all.

- One variant is better than another only if the 95 % range of the difference (blocks of 10 s drawn again, 200 times) does not hold 0, in the mean of both directions. Otherwise they are **not told apart**, and the one with fewer new unknowns and rules is taken, then the lower number in the list.
- The variant that is taken is then calculated once from **both recordings together**: one rotation and one lever arm; gravity, biases and time shift for each. That is the candidate value of kind (a). Its halves: first halves of both against second halves of both.
- Further check, not deciding: the same number on rig 1 to 3 of 2026-12-22 (other days' turning too small, board bulging).
- **Only then** the distances to the CAD stretch and to the tape's point are read off, for all variants.
- Possible outcome, said beforehand: the number may not tell 2424 from 2378 px, as a wrong focal length mostly moves the place along the view and changes little else. Then that is the answer, and the choice between them is not made by this.

### The variants of kind (b), on gyro attitude, 2424 px, both recordings together

| No. | Given | Found |
|---|---|---|
| b1 | the whole place: the middle of the CAD stretch (+72.5, +60.1, -19.9) mm; also its two ends | gravity, biases |
| b2 | only y and z, as the lens leaves x open | x and the rest |
| b3 | the place as a weighted value: 12 mm in x, 8 mm in y, 2.5 mm in z (one sigma: the stretch, the open sensing point, the module's height) | everything |

What counts there as evidence: how much the error against the accelerometer grows against (a) on the same moments, and whether the growth is more than chance (the same 95 % range). **Rotation and time shift cannot be evidence with this method:** it finds them from the turning alone, before the lever arm, so the CAD does not change them. That is so by construction and will be said in the table.

### Reported for every variant

Kind (a) or (b); the camera's place in the IMU's axes; the rotation against the one with exactly parallel axes (x = +Y, y = +Z, z = +X); time shift; halves; the program's checks that fail; the number that decides; and last, the distance to the CAD stretch and the tape's point. And one sentence on how to defend it to someone who does not know the CAD.

**Expected:** 2, 3 and 7 to 12 lie close together at 2424 px, about 1 to 2 cm from the CAD. The rule for bad poses helps today's method much and the others little. 2424 and 2378 px will not be told apart, or only just. 12 is the least certain, as it needs a push forward and one to the side. In b1 the error grows by little.
