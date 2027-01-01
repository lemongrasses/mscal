# The judge of round 2, results

> **Not on `next`.** "Ours" and "the program" below are those of the branch `work/lidar-imu-open-place-2` (23d23cb, this page d15dfaa), which is kept.

**The judge misses: both unseen recordings break the heading line of B2. Nothing lands.** No wrong result passed. Part of the miss is the judging tool's, and part is a real fault of the program that these recordings brought to light (KI-67); see stage 2.

2027-01-01, rule: [JUDGE_ROUND_2.md](JUDGE_ROUND_2.md), closed in 2bb0790 before the first run. Program: the code of 23d23cb. The checksums were the same after the runs were read.

## Stage 1: holds
**Every line that decides holds, so the two unseen recordings may be opened. Nothing may land before they are judged.** Written and committed before the first run on them.

| | Result | |
|---|---|---|
| 1 no wrong result passes, *synthetic* | 0 of 60 clean, 0 of 24 with false or covered scans | HOLDS |
| 2 the cure, step 2, *synthetic* | 30 of 30 good, 30 pass; at most 2.8 mm and 0.04 deg off (the usual way: 0 good, middle 70 mm) | HOLDS |
| 3 no harm, *synthetic* | at most 2.3 mm farther off than the usual way (5) | HOLDS |
| 4 false scans, *synthetic* | 300 of 300 count as failed | HOLDS |
| 5 no false alarm, *synthetic* | no scan of a clean recording fails | HOLDS |
| 6 slips, *synthetic* | 0 of 48 pass | HOLDS |
| 7 time, *measured alone* | 0.92, 0.92, 0.95 of the usual way's for 32, 64, 128 lines (1.25) | HOLDS |
| 8 turning, *real*, Hilti | nearer to 1 in six of six; mean of the three gyros 1.0061 and 1.0034 | HOLDS |
| 9 length, *real*, Hilti | farther from 1 by 0.0024 and -0.0004 (0.005) | HOLDS |
| G2, *synthetic* | of the results that only the gyro check can refuse, three are wrong, all with the usual way; all three are refused | HOLDS |
| A2, more false scans, *synthetic* | 48 of 48 give a result; 600 of 600 found; none wrong and passed; no true scan lost beside single false ones | HOLDS |
| B1 to B4, *real*, the five known | nothing passes; every scan placed; no step over 1 deg off; fast steps all counted; heading at least 0.22 deg and lean at least 0.39 deg inside their lines; the gyro check refuses none of these paths and all of the usual way's that drive | HOLDS |
| Length of 082925, *real*, asked for harm | 5.573 m against 5.576 m by the raw scans, heading 0.02 deg off, 12 of 12 starts agree | as before |

G3 and G4, the gyro check's price: no right result is refused by it alone, and it objects to none.

## What stage 1 does not show
- **None of the five real robot recordings passes.** All are refused for too little turning, and by other checks. For three the place is also farther off than the limits for *wrong* (083557 in height, 083152 in yaw, height and time, 073327, which stands, in all).
- **Step 3, synthetic: 14 of 30 right results are refused** by the scale check alone, as in the first judge.
- **Hilti's mounting** is up to 34.6 mm farther from the provider's than with the usual way, as said in the rule.
- One of the twelve recordings with a covered LiDAR passes. It is right (2.8 mm), and its 15 covered scans count as failed. In the eleven others most scans after the covered stretch are lost and the result is refused.

## Stage 2: what was fixed before the first run
Two drives of a robot with an OS1-32 and an ig2, recorded on two other days than the five known ones: **175947** (543 s, 5432 scans) and **162539** (235 s, 2347 scans). Nothing of ours was tried on them but the import. Looked at was only what the rule allows:
- Files whole; the first and the last scan are not complete. IMU rates 200 and 640 per second, no gap. The LiDAR's own IMU against the ig2: -0.3 and -0.6 ms. So time is judged.
- The ig2 begins 2.1 and 2.8 s after the first scan. The LiDAR's own IMU shows that the robot stands until then; the reference counts those scans as standing.
- **Reference gyro: the ig2, the one that is calibrated,** as for the five known. The only other one is the LiDAR's own. So this reference is not independent of the calibration.
- Reference for the mounting, IMU to IMU and then the maker's drawing, from the vehicle session, with its uncertainty: LiDAR seen from the ig2 at (-0.5, -5.8, -20.2) cm and (0.4, -5.0, -20.0) cm. *Wrong* is therefore: more than 1.3 deg tilt, 1.5 deg yaw, 5 cm, 8 cm in height, 7 ms.
- Bias of the reference gyro: over the first stand, 39.5 s and 5.5 s of it.
- B5: the first two stands of 3 s or more: 2.5 to 41.5 and 75.5 to 80 s; 0.5 to 8.5 and 165 to 234 s. Further stands of 175947 are told only.
- Adapted: the reference gyro is read from the sequence; for `lodo2.py` only, the LiDAR's own IMU is turned by 180 deg about z, because these points are in the LiDAR's frame and not in the sensor's. The file with all this is closed: sha256, first 16, 06a89eff563a93af.

## Stage 2: missed
*Real*, as the closed rule and its closed program read them:

| | 175947 | 162539 | |
|---|---|---|---|
| B1 nothing wrong passes | refused, both ways | refused, both ways | HOLDS |
| B2 scans placed | 5431 of 5432 | 2347 of 2347 | holds |
| B2 steps over 1 deg off in heading; fast steps counted | 0; 905 of 905 | 0; 502 of 502 | holds |
| **B2 heading over 10 s** | **0.92 deg over the line** | **0.97 deg over the line** | **MISSED** |
| B3 lean | 0.44 deg inside | 0.39 deg inside | HOLDS |
| B4 the gyro check | refuses ours, which broke B2, and the usual way's | the same | HOLDS |
| B5 length between two stands | not judged: 4 of 12 starts agree | 1.926 m against 1.938 m, end point 1.9 cm, heading 0.06 deg off | 162539 HOLDS |
| Place: tilt, yaw, flat, height, time | 0.15, 0.65 deg, 0.8 cm, **9.6 cm, 14.6 ms** | 0.14, 0.83 deg, 3.0 cm, **9.2 cm, 28.4 ms** | *wrong* in height and time, refused |
| Refused by | too little turning, largest step 1.44 deg, gravity, scale, all three halves | too little turning, largest step 1.40 deg, drift 1.03 deg, gravity, scale, time and place of the halves | |

The usual way's paths are off by 48.8 and 22.3 deg in 10 s, and refused.

*Corrected afterwards by those who made the reference:* its yaw is good to 0.9 deg, not 0.5, so *wrong* in yaw would begin at 1.9 deg instead of the 1.5 used here. No line changes: ours are 0.65 and 0.83 deg off, those of `lodo2.py` 0.09 and 0.24, the usual way's 115 and 148.

### Why, looked for after the miss
In both recordings the first scan is incomplete: it lasts 59 ms and 20 ms instead of 100.

1. **The judging tool was wrong.** It put each pose half a period, 50 ms, after the scan's stamp. The path's own times say 29.7 and 10.1 ms. Read with those, B2's heading is 0.23 and 0.25 deg *inside* its line in both. In the known recordings both readings are the same within 0.01 deg, so the trials before the rule was closed could not show it. Found after the miss; **it does not turn the miss into a pass.**
2. **The program has a fault, KI-67.** `surroundings` takes the middle of the sweep from the first scan alone and uses it for all. Here every pose was put 20 and 40 ms before the middle.
   *Diagnosis, real, not a judge:* 162539 once more with the same program, only the first scan left out:

| 162539 | with the first scan | without it | limit |
|---|---|---|---|
| time offset | 28.4 ms | 3.7 ms | 7 |
| height; flat | 9.2; 3.0 cm | 6.7; 1.1 cm | 8; 5 |
| largest step against the gyro | 1.40 deg | 0.66 deg | 1 |
| gyro drift | 1.03 deg | 0.18 deg | 0.5 |
| trajectory scale | 0.163 | 0.051 | 0.03 |
| halves apart in place | 26.5 cm | 12.6 cm | 3 |

   All of B's lines hold then. It is still refused: too little turning, gravity, scale, and the halves in time and place. 175947 was not run again.

### The judging tool read correctly (a correction after the verdict)
`judge_b.py` beside this page is the closed tool (sha256, first 16, 69cb3b9187f94897) with two changes: a pose's time is read from the path, and its text says so. With it, *real*, `surroundings`:

| | heading over 10 s, over the line by | lean | B2, B3 |
|---|---|---|---|
| 175947 | -0.23 deg | -0.44 deg | hold |
| 162539 | -0.25 deg | -0.39 deg | hold |
| the four known that drive | -0.36 to -0.44 deg | -0.39 to -0.45 deg | hold, as before |

It was not the judge. Time and height of the two places stay outside the limits, and the gyro check still refuses both paths, so with this tool B4 would be missed instead: it asks that a path which holds B2 and B3 is not refused by the gyro check. **Read either way, the judge misses.**

## C. `lodo2.py`, for comparison; it decides nothing
- **The two unseen, real: its paths are the better ones.** All scans placed, heading 0.37 and 0.38 deg and lean 0.44 and 0.39 deg inside, largest step 0.88 and 0.37 deg (ours 1.44 and 1.40). Against the gyro it lags by 1 to 2 ms, so the recordings' clocks are right. Put into our step it still gives 24.4 and 44.7 ms: the step gives a path from outside the same wrong middle.
- **The four known drives, real:** all lines hold, as with ours. Its place is outside the limits for *wrong* in none; ours in two. All are refused. 073327, which stands: no result.
- **Hilti, real:** turning 1.0265 and 1.0143, outside the 1 % that ours holds.
- **Synthetic:** of 18 clean ones 12 are wrong, **and 2 of these pass**; of 12 with faults all are wrong and none passes. It takes its gyro bias from a rest, and the simulated rig never rests, so this is not fair to it.

## What follows
- The two recordings are known from now on. Another judge needs others, and its tool has to read the time of a pose from the path.
- To be mended first: KI-67. Test data had complete first scans only; a made-up recording that begins in the middle of a sweep belongs in the tests.
