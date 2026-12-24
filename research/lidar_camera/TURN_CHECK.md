# The pictures' turn as a check of the LiDAR's turn

Written 2026-12-24 and closed before the first counted run. It is a check beside the picture points; the fit does not change. Synthetic only.

## The check
- For every pair of places: the camera's turn from the picture matches alone, refined on the distances to the epipolar lines; and the LiDAR's turn from the registration.
- One mounting turn is found that fits all pairs best, pairs weighted by the calculated deviation of the camera's turn. What is left per pair is the disagreement, in all directions.
- **The number: the median disagreement over the pairs, in degrees. Alarm if it is over the limit.** Fewer than 10 pairs with a camera turn: "not known", which counts as wrong, with or without an error.
- For information: the difference in size alone, which needs no mounting; the mounting turn found, against the method's answer (version 2) and against the truth.
- **It cannot see the shift.** It needs places that turn about more than one axis.

## The test
- The rig's camera (1920 x 1200, 2400 px), OS1 with 32, 64, 128 lines, 10 standing places as in RINGS.md. LiDAR motion errors between two places: none, 0.02 deg / 0.5 cm, 0.05 / 1, 0.1 / 4, one error per place.
- **The limit** comes from seeds 21 to 30, one for all three LiDARs: N = the value that 90 % of the 30 runs without error do not exceed; B = the value that 80 % of the 30 runs with 0.05 / 1 reach. The limit is the square root of N times B; if B is not over N, it is N. `turn_judge.py` does this. The limit is written down and hashed before seed 31 runs.
- **Judged on seeds 31 to 40. Passes, per LiDAR:** no alarm in at least 9 of 10 without error, and an alarm in at least 8 of 10 with 0.05 / 1 and in at least 8 of 10 with 0.1 / 4. With 0.02 / 0.5 it is only reported.
- A LiDAR that misses: "the pictures' turn is no use as a check at this size of error". No second limit is tried.

## Reported beside it, changes nothing
- The error of the camera's own turn per pair, to show whether 0.05 deg is in reach at all.
- What the check gives on Koide's four places. They are two pairs only, so its answer is "not known"; the numbers are given.

## Known before closing
Seed 11, used to find faults, is in no table: median disagreement 0.03 without error, 0.03, 0.06, 0.09 with the three errors. The code was not changed after it.
