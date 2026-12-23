# Badly wrong poses from boards seen in part: what they are, and what could be done

An experiment on stored corners of the rig's recordings 170834 and 174713 of 2026-12-23 (real-hardware recordings, 2424 px). **Nothing in the program is changed, and no recording is made to count by it.** Why the question came up: [the comparison](camera_imu_comparison.md), "Why is the correlation of 174713 only 0.855?".

## Written before anything of it is computed (2026-12-23, 18:18)

**Known by then:** with whole boards only, the correlation is 1.000 and 0.999 instead of 0.967 and 0.856. In pairs of whole boards the turning speed is within 0.055 rad/s of the gyro's in 99 of 100, in the others within 1.47. Tags cut by the picture's edge are not why corners are worse (170834).

**"Badly wrong", fixed now:** the pose's attitude differs by more than **2 deg** from what the gyro says, starting from its neighbours: the middle of the differences to all poses within 0.5 s before and after, at least four. Rotation, bias and shift are those of the program's gyro attitude for the recording. Why 2 deg: between two pictures
0.055 rad/s is 0.16 deg and 1.47 rad/s is 4.2 deg; 2 deg is over ten times the first and half of the second. The gyro is the judge here, in an experiment. It is not to be the judge in the program (below).

**Counted for both recordings:** how many poses are badly wrong, and their share by the number of tags seen, the board's share of the picture's area, the distance and the tilt.

| Candidate | What is looked at in each badly wrong pose | It is the main cause if, in both recordings |
|---|---|---|
| **The twin** (the managing session's guess): a flat board has two near-equal poses, tilted one way or the other | the second answer of a solver for flat boards (IPPE), refined like the first | in at least half of them the second answer is within 1 deg of the gyro's, and its corner error at most 1.5 times the first's |
| **One bad tag**: blurred or wrongly placed corners | the pose without one tag, for each tag; the best by corner error | in at least half the pose without that tag is within 1 deg |
| **Little hold**: few tags in a small part of the picture, so that small corner errors turn the board far | the pose's own uncertainty, from the corners' places and an error of 1 px | in at least half the difference is within 3 times that uncertainty, and neither of the two above applies |

Expected: the twin is not the main cause. It needs a small picture of the board, and here a tag is large and the board near; the program's solver for flat boards also finds both answers and goes on with the one that fits better (only that one is refined; so a twin could still win where the two fit nearly alike). I expect little hold for most and single bad tags for some. The share of badly wrong poses should fall with the number of tags, to nearly none for whole boards.
If no line is met, the cause is open.

