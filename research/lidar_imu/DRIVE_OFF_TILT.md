# Round 2, piece 1: the tilt when a robot drives off (KI-65), `surroundings` only

> **Not on `next`.** The change this rule is for is only on the branch `work/lidar-imu-open-place-2` (1a28db3), which is kept. It was judged with the rest and does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

Written 2027-01-01, before the program was changed for it. A miss stays a miss; no limit that decides about a scan or a result is lowered (share 0.30, rms 0.08 m, gate 0.15 m, the gyro's three).

## Known before (real recordings, development, read outside the program)
- 085837 stands for 24 s and drives off. Within 6 s the path tilts by 1.4 to 1.5 deg and stays so, in the first pass already and in each one after it. `lodo2.py` stays within 0.15 deg there.
- **A likely cause: plane cells made of one ring.** Rebuilt in numpy from ten scans of a robot that stands (085837, 083557, 073327): a cell on the ground that holds one ring only is a line plus the range noise. The noise lies along the ray, so
  the plane through both is that of the ray and the ring, not the ground's. Ground cells whose second spread is under 3 cm: 484, 432 and 524 of them, normals tilted by 4 to 10 deg, always towards the LiDAR, and by just the angle at
  which the ray meets the ground (10.3 against 9.8, 8.9 against 8.5, 8.9 against 8.9 deg in the smallest cells). With 3 to 5 cm 2 to 3.4 deg; over 5 cm 1 to 2.4 deg without a direction.
  While nothing moves such a plane does no harm. When the rig drives off, the points must slide along it, and all of them lean the same way.
- They hold only 1 to 2 % of the points, so that they cause the tilt is a guess until it is tried.

## The change
A cell counts as flat only if its points spread in the second direction by at least `min_width_m` as well (standard deviation), besides what is asked today. 5 cm is the first choice: more than twice the range noise of such a LiDAR. 4 cm if with 5 cm fewer than 35 % of the points of a standing scan are matched.
If this alone does not do it, tried next, each alone and named with its result: a largest cell of 1.6 m, so that two rings fall into one cell; the same for the first pass's cells.

## Judged
| | Line |
|---|---|
| T1 | *synthetic*, new test: an open place, 32 lines, range noise along the ray, the rig stands 3 s and drives off: tilt at most 0.3 deg from the truth. Before the change it must fail; if it does not, the made-up place does not show the fault, that is said, and T2 decides |
| T2 | *real*, 085837 whole: the path's tilt against the ig2's gyro at most 0.3 deg over the 30 s from the drive-off, and the gyro check's three rows inside their limits |
| T3 | *real*, 082925, 083152 and 073327 whole: every scan placed as before, F2 to F4 of FAST_TURNS.md hold, the gyro check's rows inside their limits |
| T4 | *synthetic*, a room, step 2 and step 3, 32 and 128 lines, development seeds 9101 and 9102: no result more than 1 mm farther off than before |
| T5 | time on the simulated room at most 1.10 of today's |
083557 is not judged here: it is lost for another reason.

## Added 05:13, after the first trial and before the next
- *Real,* the drive-off cut out of 085837: leaving narrow cells out (4 or 5 cm) does not work. They carry 30 of the 67 % of a standing scan's matched points (rings on everything, not on the ground alone); without them the share falls below 30 % after the drive-off and the path is lost. A largest cell of 1.6 m alone: tilt 1.32 instead of 1.39 deg, no cure.
- **Next, not named above:** narrow cells keep counting for whether a scan is placed, so nothing about that is touched, but they hardly pull. In the fit each point is weighted by its cell's second spread: (spread / 10 cm) squared, at most 1. So a normal that is badly known counts for as little as it is known. The judged lines stay.
