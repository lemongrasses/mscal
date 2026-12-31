# A start in an open place (KI-65): results of step 1, 2026-12-31

> **Not on `next`.** "Now" and "after" below mean the program of the branch `work/lidar-imu-open-place` (c410591), which is kept. It does not land: [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

**In one line: `surroundings` now starts outdoors with 32 lines, and a bad scan at the start is left out. It does not make the recordings usable: the first fast turn is still lost, and a path that starts while driving is counted as good and is wrong.**

Rule: `OPEN_PLACE.md` (sha256 85a453d9..., committed before the change). Program before: 7b17568. The recordings are the owner's, on one PC, not in the repository.

| Line | Kind | Result | Holds |
|---|---|---|---|
| M1 today | synthetic | 0 scans placed in all seven cases | yes |
| M2 clean | synthetic | 75 of 75, at most 0.11 cm and 0.004 deg from the truth | yes |
| M3 foreign scan as scan 0 or 2, many or few points | synthetic | the foreign one failed, 74 of 74 others placed, 0.11 cm, 0.004 deg | yes |
| M4 turned by 34 / 10 deg from scan 3 on | synthetic | the step across is left out both times; my prediction was wrong. But see below | yes |
| M5 nothing else changes | synthetic | 13 of 13 tests there were pass; a simulated room recording gives the same path file byte for byte, 42 s instead of 41 s | yes |
| R1 the standing recording | real | 215 of 215 placed, within 0.37 cm and 0.016 deg | yes |
| R2 first 8 s of the other four | real | all placed. Three within 0.17 cm and 0.007 deg. The fourth is 213 cm: the robot drives off after 6.2 s, so my span was not all standing. Its first 6 s: 60 of 60, 0.07 cm, 0.002 deg | three yes, one **no as written** |

On the fourth, over the whole 8 s: wheels 2.02 m and gyro 7.15 deg, path 2.13 m and 7.13 deg.

## Reported, not judged (real)
- **A start while driving is placed and wrong.** 10 s from the moment a robot drives off: 99 of 99 scans placed, none failed, but the path is 7.51 m against 8.61 m on the wheels, and the heading up to 3.7 deg off the gyro.
  The same drive begun 10 s earlier, standing: length right (8.46 against 8.63 m), heading still 2.1 deg off at the end.
- **083152 whole:** starts, then loses the first fast turn at 37 s; 377 of 954 placed. Seven checks refuse it.
- With the first pass at "no motion" throughout, both were to be expected. It is step 2.

## What M4 does not show
- At scan 3 the map holds three scans, and the turned scan finds 0.28 of its points (34 deg), just under the 0.30. With ten scans in the map it would find 0.40 to 0.45 (`open_place.py`), nearly all on the flat ground, and be placed.
- After it the path at 34 deg never takes up again: 0 of 75 scans count at the end. That refuses the recording, which is safe, but one bad moment in the first three scans costs all of it.
- So the share cannot vouch for the heading on open flat ground. The drive above shows it on real scans. **Proposal: nothing of this lands before a check of the LiDAR's turning against the gyro stands.**
