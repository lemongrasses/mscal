# The judge of round 2 for `surroundings` (KI-52, KI-65)

> **Not on `next`.** The program judged here is that of the branch `work/lidar-imu-open-place-2` (23d23cb), which is kept; this rule was committed there before the run (2bb0790; sha256 then 46adfac6b62f363a, this note is the only change). Outcome: it does not land, [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

Written 1 January 2027, before any of the judged runs and before the two unseen recordings were named to me. A miss stays a miss; nothing is changed or repeated after it. Only rows missing after a crash are made again.

**It decides whether this code may land, with `surroundings` still a choice on trial and `last_scans` still the usual way.** It does not decide whether it becomes the method: "The next judge" in [RESULTS_SURROUNDINGS.md](RESULTS_SURROUNDINGS.md) asks for recordings of the rig's own OS1.
Judged is the code of 23d23cb: the start, the fast turns and the gyro check of the first judge ([JUDGE_OPEN_PLACE.md](JUDGE_OPEN_PLACE.md)), and the three pieces of this round ([DRIVE_OFF_TILT.md](DRIVE_OFF_TILT.md), [FALSE_SCAN.md](FALSE_SCAN.md), [FAST_REVERSAL.md](FAST_REVERSAL.md)).

## Two stages
1. **A, A2, G2, and B on the five known recordings.** If a line that decides is missed, the judge ends there: nothing lands, and the two unseen recordings stay unseen for a later round. There are only two.
2. **B on the two unseen recordings,** asked for and opened only when stage 1 holds.

## A. Simulated, and Hilti (real): [LANDING.md](LANDING.md) as it stands
- Its nine conditions and limits, unchanged. New seeds: 361 to 370 clean, 371 and 372 with faults (`landing3.py`). Time: the recording of seed 311, alone. Hilti has been used before; it is asked for harm, not for news.
  *Tried before this rule was closed, real:* both Hilti recordings, the new way with this program. No scan fails; turning 1.0061 and 1.0034 in the mean of the three gyros, length farther from 1 by 0.0024 and -0.0004: 8 and 9 hold. **The mounting is farther from the provider's than with the old way by up to 34.6 mm (28.2 mm in the first judge).** LANDING.md has no condition on it and none is added now; it is reported, and it stays a reason why `surroundings` is not the usual way.
- **G2** of [GYRO_CHECK.md](GYRO_CHECK.md): every wrong result that only the gyro check can refuse is refused by it. G3 and G4, its price, as counts.
- **A2**, more false scans, because this round's faults were found on single seeds: `foreign` and `blocked`, seeds 373 to 376, both turnings, three LiDARs (48 recordings, 600 false scans). Every recording gives a result, every false scan counts as failed, no wrong result passes, and with `foreign` at most 5 true scans fail in any.

## B. Real recordings of a robot
**Two recordings that I have not seen and do not know.** The vehicle session chose and copied them and gives the IMU-to-IMU reference. And the five known ones (082925, 083557, 083152, 085837, 073327), on all of which this code was made or tried: they confirm nothing new and are asked for harm only. Both ways each.

| | Line | Judged on |
|---|---|---|
| **B1** | no result passes that is wrong | all seven, both ways |
| **B2** | `surroundings`: at least 95 % of the scans placed; no counted step more than 1 deg off the reference gyro; 95 % of the fast steps (over 2 deg) count; heading over any 10 s at most 0.5 deg + 0.5 % of the turning off | the two unseen; the five known |
| **B3** | `surroundings`: **the lean**, which the first judge had no line for: means over 1 s, 10 s apart, at most 0.5 deg + 0.5 % of the turning off the reference gyro | the two unseen; the five known |
| **B4** | the gyro check refuses no `surroundings` path that holds B2 and B3, and refuses every result of either way whose path is off in heading or lean by more than the check's own line, 0.5 deg + **1 %** of the turning over 10 s | the first half: all; the second: those that drive |
| **B5** | length between two standing places, as B4 of the first judge (3 cm + 1 %, 0.5 deg) | each unseen one that stands twice for 3 s or more with driving between; otherwise "not judged" |

- *Wrong*: farther from the IMU-to-IMU reference than LANDING.md's limits plus the reference's own uncertainty. For the five known: 1.3 deg tilt, 1.9 deg yaw, 5 cm, 8 cm in height, 7 ms. For the two unseen the uncertainty is the one that the vehicle session gives with them, fixed before the first run. Time is left out if their clocks allow none.
- **The line of B3 was tried on known paths:** the first judge's 085837, which leaned by 1.5 deg, is 0.97 deg over it; this round's five known ones are 0.39 deg or more inside, and the first judge's good 083152 is 0.32 deg inside.
- **Why B4 has the check's own line, and only for those that drive.** Between 0.5 % and 1 % a path breaks B2 or B3 and the check is right to say nothing. And a steady drift goes into the gyro bias that the run estimates, as GYRO_CHECK.md says: *known, real:* the usual way's path of 073327, which stands, drifts by 0.67 deg in 10 s and the check reads 0.17. That recording was seen before this line was written; the first judge's B3 also asked only those that drive.
- A refusal is right on flat ground and counts as right, as before. What refuses is listed.
- **If an unseen recording has no gyro but the LiDAR's own or the one that is calibrated,** that one is the reference and this is said. If it begins while the robot moves, it is judged all the same: that `surroundings` can fail there is known (KI-65) and a failure is a failure.
- Before the first run on an unseen one only these may be looked at: that its files are whole, its length, the rates and clocks of its sensors, its axes, and when it stands (for B5), from the IMU. Nothing of ours is tried on it.
- **One program makes the table of B for all seven** (`judge_b.py`, closed with this rule). It gave the verdicts of the programs used so far on the known paths, and where a path holds its lines its distance from them is the same within 0.1 deg (the largest drift over 10 s by itself within 0.3 deg: the reference gyro's axes are now turned into the LiDAR's before the heading is taken). For an unseen recording only a small file is filled in: where its gyro is, how its axes lie, the reference, the limits for *wrong*, when it stands. That file is closed by its sha256 before the first run.
- **The reference gyro's bias** is its median over a stretch in which the robot stands, found from the IMU. If it never stands for 1 s, one constant per axis is fitted to the path instead; a steady lean is then hidden, and the report says so beside B3.
- An unseen recording that cannot be judged (no LiDAR time per point, broken files) is replaced by none: then B rests on the other one, and that is the first line of the report. With neither, nothing lands.

## C. `lodo2.py` of the vehicle session, as it is
For comparison; it decides nothing. As in the first judge: simulated seeds 361 to 363 (18), the 12 rows with faults of seed 371 with 64 lines, Hilti, the two unseen and the five known. What was said there about its gyro and its bias holds here too. Told: right, wrong, passed and wrong, turning, B1 to B3's numbers.

## It may land when
The nine conditions, G2, A2 and B1 to B4 hold and B5 does not fail. **If any whole run passes with a wrong result, that is the first line of the report.** Then the whole test suite runs once on the tip that is to land.
What a pass would not show: other LiDARs than the OS1 outdoors, other places than flat ground, a start while driving unless an unseen one has it.

## Programs
The code of 23d23cb. sha256, first 16: mscal 586c5e53e5b7105f, scans fd2ac684f554d2b7; mscal with a path put in from outside, for C only, f68498c5c8806b17 (the first judge's: the step after the odometry has not changed since but for the rows' labels); lodo2.py d732f0ff27775747; landing3.py 507340c3088a03d0; judge_b.py 69cb3b9187f94897; the run script 834df3e7e801b707; judge_lodo2.py 562134c7fc312640.

The whole chain was tried once before this was closed, on development seeds 9151 and 9152 and on known recordings, one of them in the place of an unseen one: it runs through, and stage 2 does not start before stage 1 is said to hold.
