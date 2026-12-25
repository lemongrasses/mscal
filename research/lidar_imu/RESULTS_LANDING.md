# KI-52: may the corrected way land as a choice on trial? Results

Judged by [LANDING.md](LANDING.md), closed and pushed before the first row. 25 December 2026, 20:06:41 to 22:05:29. 60 of 60 clean, 72 of 72 with faults, 12 of 12 real rows and the time; none repeated, no crash, checksums the same before and after.

**All nine conditions hold: `odometry_map = surroundings` may land as a choice, marked "on trial".** `last_scans` stays the usual way. The mounting on real recordings is as far off as before, and why is still not known.

## The nine conditions

| | Came out | |
|---|---|---|
| 1. No wrong result passes | 0 of 60 clean, 0 of 24 with foreign or blocked scans | holds |
| 2. The cure is still there | step 2: 30 of 30 good, 30 pass | holds |
| 3. No harm | at most 0.2 mm farther off than the old way | holds |
| 4. Faults are counted | 300 of 300 | holds |
| 5. No false alarm | no failed scan in any clean recording | holds |
| 6. A slip does not pass | 0 of 48 pass | holds |
| 7. Time, alone | 1.04, 1.05 and 1.08 times for 32, 64 and 128 lines | holds |
| 8. Real, turning against the gyro | nearer to 1 in 6 of 6; mean 1.006 and 1.003 | holds |
| 9. Real, length | 0.979 and 0.997 (old way 0.982 and 0.997) | holds |

## Clean recordings, simulated, seeds 311 to 320

| | Old way | New way |
|---|---|---|
| Step 2: passes and is wrong | 8 of 30 | 0 of 30 |
| Step 2: place off, middle (largest) | 75 (136) mm | 1.5 (5.9) mm |
| Step 3: passes, none wrong | 0 of 30 | 15 of 30 |
| Step 3: place off, middle (largest) | 14 (181) mm | 4.3 (5.5) mm |

## What failed before, and still does

- **Step 3's share of passes: 15 of 30** (21 the last time; 27 would have been needed). All 15 refused results are right, and the scale check alone refuses them (0.936 to 0.970; 0.97 is needed). So half of the good recordings of step 3 would have to be made again. That is the turning, not the way of matching.
- **Hilti's mounting:** 26.5 and 24.5 mm from the provider's on UZH, 37.4 and 19.2 mm on LAB (cameras' IMU, LiDAR's IMU). The old way: 19.4, 17.6, 9.5 and 23.9 mm. The two recordings give places 17 to 22 mm apart. All 12 results are refused, each at least because the rig turns too little. No scan failed in any of the new way's six.

## With faults put in

- **Blocked LiDAR (1.5 s): 12 of 12 refused, and all 12 had a right result** (at most 6.2 mm off). The path does not find its way back, so 189 or 262 of 600 scans count as failed. That is the price a user pays: a good recording made again.
- **Ten foreign scans:** 5 of 12 pass and are right. **Of the 7 that are refused, 5 are wrong, by 43 to 153 cm,** because the path took up again in a wrong place. Hardly more than the foreign scans count as failed there (11 to 16), so the check on failed scans passes. Three or four other checks refused each: gravity, the distance between the halves and the accelerometer's residual every time, the scale in two.
- **Slips:** 1 of 48 is counted. All 48 are refused, each by at least two checks. The smallest one (2° and 5 cm) is held by the two halves alone in three recordings.

So a wrong path inside the odometry is not noticed by the odometry. The other checks held it every time, never fewer than two of them. What is missing is a check of the LiDAR's turning against the gyro's.

## The numbers of "The next judge", calculated again

They are in [RESULTS_SURROUNDINGS.md](RESULTS_SURROUNDINGS.md), beside the old ones. One of them matters: with quick turning, 7 of 135 pairs of right results are now more than 5 mm apart. The "no" of that pair was therefore changed from 5 to 12 mm, before any recording of the rig exists.
