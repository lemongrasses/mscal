# Round 2, piece 3: the path is lost in a fast reversal (KI-65), results

> **Not on `next`.** The program below is that of the branch `work/lidar-imu-open-place-2` (23d23cb), which is kept. It does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

2027-01-01, rule: `FAST_REVERSAL.md` with its additions, each written before it was tried. **083557 is followed from beginning to end now, 1726 of 1726 scans (1416 before). But it is the recording the change was made on, and the loss hung by a hair: whether it holds elsewhere is for the judge's unseen recordings.
On the way a fault of piece 2 was found, a false first scan that shut out all others; it is mended and was judged on new seeds.**

## What is in the program (`surroundings` only)
- **A.** The planes that the first pass's second try compares with are weighted as in piece 1: a narrow cell pulls less. B (other headings to start from) is not in: with A it did nothing, and it would give false scans more chances. C was not tried.
- **(f)** The limit of `FALSE_SCAN.md` (10 deg, 0.5 m) holds in the first pass only once the motion is known, from two placed steps in a row that agree.

## Judged, with the final program
| | Result | |
|---|---|---|
| R1 *real*, 083557 whole | 1726 of 1726 placed; no counted step over 1 deg off; fast steps 401 of 401; drift under its limit; the gyro's rows 0.001, 0.71 deg, 0.15 deg | HOLDS |
| R2 *real*, 085837, 082925, 083152, 073327 whole | 2249, 1202, 954 and 215 scans, all placed; F2 to F4 hold; gyro's rows inside; tilt of 085837 after the drive-off at most 0.34 deg (line 0.35), 2 of 300 scans over 0.3 as before | HOLDS |
| R3 *synthetic*, false scans, seeds 9131 and 9132 | **three of 24 recordings give no result** (step 2, seed 9132, `foreign`, each LiDAR); in the other 21 every false scan is found | **MISSED**, without (f) |
| R3b *synthetic*, in its place, seeds 9133 to 9136, 36 recordings | each gives a result; 240 of 240 and 180 of 180 false scans found; with `foreign` no true scan fails; no wrong result passes, at most 6.4 mm off | HOLDS |
| R4 *synthetic*, room | places as after piece 2 to the last digit; time 0.88 of `next`'s | HOLDS |
| R5 test | 95 of 95 scans, 0.7 cm, **before the change too:** the made-up place does not show the fault, the test guards only | as said |
| Test for (f) | a first scan turned by 25 deg: 73 of 74 others failed before, none after | fails before |

**A price, left out of the first writing of R3b:** one of its 36, step 2, seed 9136, `foreign`, 32 lines, is right (1.0 mm, no true scan lost) and is refused all the same, by `gyro_largest_step` alone: 2.14 deg at 0.5 s. Its first scan is a false one, and the scans beside it are turned by 2.4 deg and then 4.9 deg, so the likely cause is that they are placed less well while the motion is not yet known. The test for (f) saw a smaller effect at the same place. Not mended: the recording is refused, not wrong.

The recordings of piece 2 were repeated with (f): seed 351, the four of 9111 and 9112, 9132, and the covered stretch of 9122: no false scan placed; in the first six at most one true scan fails in the first pass and none at the end.

## How sure
- 083557 cut out from 84 s on is followed without A too; the first pass from six other starts as well. One loss in eight without A, none in eight with it. That shows little by itself.
- What A changes throughout: the first pass travels about 60 % of the last pass's way instead of 50 %. Its turning is about as good as before. It is still a weak first pass.
- In the standing recording the largest step against the gyro is 0.53 deg now, 0.09 before, limit 1. Inside, but nearer.
- None of the five real runs passes: too little turning about two axes, and the segments disagree. Two of the four driving ones are within the limits against the IMU-to-IMU reference (082925, 085837); 083152 and 083557 are 10 and 14 cm off in height.

## Still so
- **A recording that begins while the robot drives and turns** can lose scans or give no result at all: 3 of 6 such cuts of 083557 without A, 2 of 6 with it. Older than this round.
- After a covered stretch of 1.5 s most scans are lost (165 to 360 of about 580). Refused.
