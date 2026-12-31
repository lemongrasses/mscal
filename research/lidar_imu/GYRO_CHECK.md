# Step 4: a check of the LiDAR's turning against the gyro's (KI-52, KI-65)

> **On `next` the three rows are advisory (step 1.4.1): they inform and refuse nothing.** As required checks, the way this rule was written and judged, they are on the branch `work/lidar-imu-open-place` (479391b), which is kept. Results: [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

Written 2026-12-31 18:27, before it is built or tried. For both ways of the odometry. A miss stays a miss.

## Why
- "Placed" does not mean right. *Synthetic:* with step 1's start alone a turn on the spot came out 104 deg wrong with 75 of 75 scans placed. *Real:* a drive with 99 of 99 placed was 3.7 deg off.
- No check there is compares how far the LiDAR turned with how far the gyro says it did. The rotation fit leaves out what does not agree and says only the rest of what is left.
- The odometry uses no gyro (step 2 needed none), so the two are independent. If a gyro start ever comes in, that ends, and this check has to be judged anew.

## What is computed, from counted poses only, with the run's own rotation, time offset and gyro bias
1. *Share:* the LiDAR's turning along the gyro's over the gyro's, all steps, none left out. 1 is right.
2. *Largest step off:* the largest angle between the LiDAR's turn from one counted scan to the next and the gyro's integrated over the same time, none left out.
3. *Drift:* over every 10 s of counted scans in a row, the angle between the two integrated turns, less 1 % of the turning in it. The largest.

## Limits, from what is known and not from these recordings
- Share 0.98 to 1.02. A gyro's scale is commonly good to 1 % or better; the wrong results of KI-52 had 3.6 to 5.6 % too much, the right ones 0.2 to 0.8 %.
- Largest step 1 deg.
- Drift 0.5 deg.
- All three *required*. They can only refuse, never make a result pass that did not before.

## What they cannot see
- A steady drift is taken up by the gyro bias that the run estimates (0.2 deg/s is a possible bias). It shows only where the rig also stands or the drift changes.
- A path of the wrong length. That stays with the scale and gravity checks.
- LiDAR and gyro turning against each other because the mount gives: that is refused, and rightly.

## Judged
- G1 synthetic, made-up open place, turn on the spot, path of step 1's program (104 deg wrong): refused by at least one of the three.
- G2 synthetic, KI-52's turning of step 2 with the usual way: of ten new seeds each wrong result that passes today is refused.
- G3 cost, synthetic: of the recordings that pass today and are right (`surroundings`, new seeds, step 2's turning), none is refused by these three.
- G4 cost, real, Hilti's two recordings with `surroundings`: none of the three refuses. With the usual way (3.8 and 1.7 % too much turning) the first is expected to be refused.
- G5 real, the four driving recordings: the paths before (0.09, 0.28, 0.28 of the turning) are refused; the paths after step 2 are not refused by these three.
- G6 every other test and stored run is judged as before; an older run without these numbers says "skipped", not "passed".
