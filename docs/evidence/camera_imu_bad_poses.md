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


## Result: none of the three causes is met; the cause is open

Script `research/camera_imu/e46_bad_poses.py`, 2424 px; the gyro's side is the program's gyro attitude (170834: cc513ba, 174713: 87dc65d).

| | 170834 | 174713 |
|---|---|---|
| Badly wrong (over 2 deg) | 84 of 1780 (4.7 %) | 178 of 5706 (3.1 %) |
| Difference to the gyro: middle, 99 % below, largest | 0.17, 4.8, 11.1 deg | 0.18, 5.1, 14.5 deg |
| **Twin** | 0 | 2 (1 %) |
| **One bad tag** | 0 | 1 (1 %) |
| **Little hold only** | 32 (38 %) | 57 (32 %) |
| **None of them** | **52 (62 %)** | **118 (66 %)** |

Share of badly wrong poses by what is seen:

| Tags seen | 170834 | 174713 | | Board's share of the picture | 170834 | 174713 |
|---|---|---|---|---|---|---|
| 1 to 5 | 13 of 13 | 22 of 38 | | below 2 % | 15 of 15 | 13 of 13 |
| 6 to 11 | 28 of 57 (49 %) | 102 of 253 (40 %) | | 2 to 5 % | 24 of 36 (67 %) | 107 of 211 (51 %) |
| 12 to 17 | 26 of 72 (36 %) | 47 of 326 (14 %) | | 5 to 10 % | 37 of 136 (27 %) | 54 of 698 (8 %) |
| 18 to 23 | 14 of 95 (15 %) | 6 of 473 (1.3 %) | | 10 to 15 % | 5 of 455 (1.1 %) | 3 of 2149 (0.1 %) |
| 24 to 35 | 0 of 348 | 1 of 1501 | | 15 to 20 % | 1 of 985 | 1 of 821 |
| all 36 | 3 of 1195 | 0 of 3115 | | over 20 % | 2 of 153 | 0 of 1814 |

Distance makes no clear difference (2 to 7 % everywhere). Tilt: below 15 deg 1 to 2 %, over 20 deg 71 and 53 %; the tilt is that of the pose itself, so a badly wrong pose can show a large tilt *because* it is wrong.

- **It is not the twin.** Half of the bad poses have a second answer at all, and it is right in 2 of 262.
- **It is boards of which little is seen**, but they are turned further than independent corner errors of 1 px explain. So the corners of such a piece are probably wrong *together*, in the same sense. What does that is open: candidates are the lens model near the picture's edge, the board's shape, and corners that are in effect not refined (known issue). Not looked into.
- The corner error hardly tells them apart (middle 1.14 against 0.88 px, and 1.24 against 1.14).

## The rule for variants 7 to 9, fixed before any of them is run

Looked at after the definitions above, to choose the quantity (how well it ranks bad above good poses; 0.5 is chance, 1 perfect; both recordings were used for this choice, and the gyro labelled):

| Quantity | 170834 | 174713 |
|---|---|---|
| **Tags seen** | 0.951 | 0.977 |
| Board's share of the picture | 0.947 | 0.971 |
| Own uncertainty at 1 px | 0.948 | 0.930 |
| Tilt | 0.920 | 0.825 |
| Corner error | 0.653 | 0.588 |

**The rule: a pose is left out if fewer than N of the board's 36 tags are seen.** N is the smallest number at which at least 95 % of the badly wrong poses of the recording it is worked out on are left out. It is then applied to the other recording only.

| N worked out on | N | Applied to | Left out | Badly wrong ones caught | Good ones lost | Badly wrong among the kept |
|---|---|---|---|---|---|---|
| 170834 | 22 | 174713 | 1004 of 5706 | 177 of 178 | 15.0 % | 0.02 % |
| 174713 | 17 | 170834 | 130 of 1780 | 64 of 84 | 3.9 % | 1.21 % (from 4.7 %) |

**How the circle is avoided:** the gyro labels poses only on the recording N comes from. On the recording that is calculated the rule sees only the count of tags, so it cannot throw out a pose because it disagrees with the gyro. What stays: both recordings are of the same rig, board and day, and the quantity was chosen on both.

## On paper: in the program

- It would be one number, a least share of the board (17 of 36 is 47 %, 22 of 36 is 61 %), known before any gyro is looked at.
- Cost elsewhere, counted on stored poses, not calculated: at 17 / 22 tags of 36 it leaves out about 0 / 0 % on TUM-VI, 3.6 / 6 % on EuRoC, 1 / 2 % on 2026-12-16, 8 to 13 / 13 to 16 % on the rig's recordings of 2026-12-22 (the higher figure counted at 21).
- To show that nothing gets worse: the three methods with and without it on TUM-VI and EuRoC; the distance to the reference and the halves must not grow by more than they differ between two runs of today's program. Not done.
- It would change what the program counts, so it is a proposal for later. No recording is made to count by it.
