# Round 2, piece 1: the tilt when a robot drives off (KI-65), results

> **Not on `next`.** "Now" and "after" below mean the program of the branch `work/lidar-imu-open-place-2` (1a28db3), which is kept. It does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

2027-01-01, rule: `DRIVE_OFF_TILT.md`, written before the change. **The tilt that stayed is gone: 1.4 to 1.5 deg before, 0.15 deg on average after. By the letter T2 is missed: 2 scans of 300 are over 0.3 deg, the largest 0.35.** T3, T4 and T5 hold. T1 decides nothing.

## What is in the program (`surroundings` only)
In the passes against a map a point pulls with the weight min(1, (spread / 0.2 m)^2), where the spread is that of its cell's points in the plane's second direction. A cell with one ring in it is narrow, its direction badly known, and it pulls little.
It still counts for whether a scan is placed; share 0.30, rms 0.08 m and gate 0.15 m are untouched. The first pass is as before.

## How 0.2 m was found (*real, development:* the drive-off cut out of 085837, last pass, tilt that stays)
| Tried | Tilt |
|---|---|
| as before | 1.3 to 1.4 deg |
| narrow cells left out, 4 or 5 cm (the rule's first choice) | path lost |
| largest cell 1.6 m | 1.3 deg |
| weight, 0.10 m | 1.06 deg |
| 0.15 m | 0.18 deg |
| **0.20 m** | **0.13 deg** |
| 0.30 m | 0.12 deg |

From 0.15 m on it no longer matters much which width is taken. The value was chosen on this one recording. The other three drives were used in earlier steps, but no value was tried on them for this piece.

## Judged
| | Result | |
|---|---|---|
| T1 *synthetic*, open place, 32 lines, drives off | 0.02 to 0.04 deg **before** the change, 0.01 deg after, range noise 1, 2 and 3 cm | the made-up place does not show the fault, not even with the real robot's height (0.7 m) and slow start; so T2 decides. The test stays as a guard only |
| T2 *real*, 085837 whole, 24 to 54 s | largest 0.347 deg, 2 of 300 scans over 0.3; mean 0.150; the gyro check's rows 0.001, 0.45 deg, 0.08 deg, all inside | **MISSED by 0.05 deg in 2 scans** (limit 0.3); the gyro's rows hold |
| T3 *real*, 082925, 083152, 073327 whole | 1202 of 1202, 954 of 954, 215 of 215 placed, as before; F2: no step over 1 deg off; F3: 116 of 116, 235 of 235 (none in the standing one); F4: under its limit throughout; gyro's rows inside (in the standing one the first has nothing to say) | HOLDS |
| T4 *synthetic*, room, step 2 and 3, 32 and 128 lines, seeds 9101 and 9102 | place -0.25 to +0.66 mm against before (limit +1), all 0.3 to 5.8 mm off; same outcome in all eight | HOLDS |
| T5 time, alone, twice each | 1.014 | HOLDS |

The whole recordings of T2 and of 082925 and 083152 were run with the trial program with the weight switched on. The program committed here gives the same path as that one on the drive-off cut (all 220 poses, to the last digit written).

## Seen besides, not judged (*real*, against the IMU-to-IMU reference; a flat drive says little about the height)
| Place, off in height | before | after |
|---|---|---|
| 085837 | 42 cm | 1.7 cm |
| 083152 | 21 cm | 10.6 cm |
| 082925 | 3.4 cm | 1.1 cm |

All these runs are refused as before (too little turning about two axes, and others); nothing here passes.
083557 is still lost at 141 s: 1415 of 1726 scans, refused by the gyro's rows. The tilt was not its cause. That is piece 3.
On the straights the path is still 3 % longer than the wheels say (F5 of `FAST_TURNS.md`, missed there already).

## Not shown
That one-ring cells are the whole cause. The weight cures the real recording, and such cells do lean by the ray's dip there, but the made-up place with the same kind of noise does not tilt. Something in the real place is still not in it.
