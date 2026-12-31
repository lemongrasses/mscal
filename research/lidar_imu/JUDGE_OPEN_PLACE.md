# Step 3: the judge for `surroundings` with its new start, its fast turns and the check against the gyro (KI-52, KI-65)

> **Not on `next`.** The program judged here is that of the branch `work/lidar-imu-open-place` (479391b), which is kept; this rule was committed there before the run (f585da6). Outcome: it does not land, [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

Written 31 December 2026, before any of the runs below. A miss stays a miss; nothing is changed or repeated after it. Only rows missing after a crash are made again.

**It decides whether this code may land, with `surroundings` still a choice on trial and `last_scans` still the usual way.** Whether it becomes *the* method is not decided here: "The next judge" in [RESULTS_SURROUNDINGS.md](RESULTS_SURROUNDINGS.md) asks for recordings of the rig's own OS1.

## A. Simulated, and Hilti (real): [LANDING.md](LANDING.md) as it stands
- Its nine conditions and limits, unchanged. New seeds: 341 to 350 clean, 351 and 352 with faults (`landing2.py`). Time: step 2's recording of seed 311, alone.
- G2, G3 and G4 of [GYRO_CHECK.md](GYRO_CHECK.md) from the same rows. "Passes today" is read as: nothing required refuses it but the three new checks. G3 and G4 are the price and are given as counts, also when they are not zero.

## B. Five real recordings of a slow robot outdoors (OS1-32, flat ground)
082925 and 083557 have not been run whole with any trial. 073327 (stands), 083152 and 085837 were used in development, so they confirm nothing new; they are run again with the final program. Both ways each.

| | Line | Judged on |
|---|---|---|
| **B1** | no result passes that is wrong | all ten |
| **B2** | F2, F3 and F4 of [FAST_TURNS.md](FAST_TURNS.md): no counted step over 1 deg off the ig2's gyro, 95 % of the fast steps count, 10 s drift at most 0.5 deg + 0.5 % | 082925, 083557 |
| **B3** (G5) | the usual way's paths are refused by the gyro check; those of `surroundings` are not | the four that drive |
| **B4** | length, see below | 082925 |

- *Refused by the gyro check* in B3: at least one of its three failed. A usual-way run that gives no result has nothing to refuse and does not break B3; a `surroundings` run without a result does.

- *Wrong* in B1: farther from the IMU-to-IMU result than LANDING.md's limits plus that result's own uncertainty: tilt 1.3 deg, yaw 1.9 deg, 5 cm horizontally, 8 cm in height, 7 ms. That result is a comparison, not the truth.
- **A refusal is right here and counts as right:** on flat ground the height and one axis are weak whatever the method. What refuses is listed, and so are the distances.
- *Length without the wheels.* 082925 stands, drives and stands again. The raw scans of 0.5 to 4.5 s and of 32 to 60 s are matched with each other directly from twelve starts, without the scans between. B4 holds when the distance between the two places agrees with the path within 3 cm + 1 % and the heading within 0.5 deg. If fewer than six starts agree, it is "not judged".
  The starts lie within 0.6 m and 3 deg of the path's own answer, so a path that is far off may come out as "not judged" instead of failed.
  It is not fully independent: the path's last passes see the same ranges, and an error of the ranges themselves shows in neither.
- 083557 never stands again: its length stays **not judged on real data**. The line against the wheels in FAST_TURNS.md stays missed.

## C. The vehicle session's scratch odometry `lodo2.py`, as it is
Beside ours, for comparison; it decides nothing about landing. Its path goes through mscal's own step in place of our odometry, and so through the same checks.
- Simulated: seeds 341 to 343, both turnings, three LiDARs (18), and the 12 rows with faults of seed 351 with 64 lines. Hilti: both recordings. The five real recordings.
- **It needs a gyro at the LiDAR.** The simulated recordings have none, so it is given the simulated IMU's, turned by the true mounting and on the true clock: the same gyro that the check then uses, so the check is not independent for it. Hilti's is the LiDAR's own.
- It takes its bias from the quietest 1280 samples, meant as 2 s, so every gyro is brought to 640 Hz first (100 Hz in the simulation and in Hilti). In the simulation the rig never rests, so that bias is wrong there; it is not mended. *Development, one seed:* 0.46 deg and 17 mm off, refused.
- Told: right, wrong, passed and wrong, turning against the gyro, B1 and B2's numbers. A crash or a path it cannot give is a result.

## It may land when
The nine conditions, G2 and B1 to B3 hold and B4 does not fail. **If any whole run passes with a wrong result, that is the first line of the report.**
Then the whole test suite runs once on the tip of `next`.

## Programs
The code of 479391b. sha256, first 16: mscal f67d334ec0d42177, scans fd2ac684f554d2b7; mscal with a path put in from outside, for C only, f68498c5c8806b17; lodo2.py d732f0ff27775747.
The whole chain was tried on development seeds 9031 and 9032 before this was closed.
