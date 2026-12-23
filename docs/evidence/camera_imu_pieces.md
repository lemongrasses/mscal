# Why are the corners of a small piece of the board wrong together?

An experiment on stored corners of the rig's recordings 170834 and 174713 of 2026-12-23 (real-hardware recordings, 2424 px). **Nothing in the program is changed.** Where it comes from: [badly wrong poses](camera_imu_bad_poses.md): poses from few tags are turned further than independent corner errors of 1 px explain, and it is neither the twin, nor one bad tag, nor little hold alone.

## Written before anything of it is looked at (19:28, 2026-12-23)

**Known by then:** the numbers of that study; where in the picture the corners of whole boards and of pieces lie (170834: most pieces at the lower edge); that bad and good pieces do not differ clearly in turning speed (28 against 34 deg/s, 28 against 19). From other studies: the AprilGrid bulged by about 7 mm until 2026-12-23, was then pressed back, and 1 to 3 mm may be left; its corners are in effect not refined (KI-22). 
**Not known:** the errors of the corners by place in the picture, on the board or in the tag.

**A piece:** a pose with fewer than 18 tags. **The judge:** the board's attitude carried over by the gyro from poses with at least 24 tags within 0.5 s before and after, at least four; pieces without that are not counted, and their number is given. **Badly wrong:** more than 2 deg from it. The judge itself is not a candidate: poses of 24 tags and more agree with their neighbours by the same gyro in all but 4 of about 6160.

**The way:** the errors left in pictures of the *whole* board are gathered into a pattern, on one recording. The pattern is taken out of the pieces of the *other* recording, which are then solved again. If the pattern is the cause, the pieces turn to where the gyro says. Neither the gyro nor a piece has any part in the pattern.

| Candidate | The pattern, or the test | What it would do to the focal length, predicted now |
|---|---|---|
| **A. Lens model**: it does not fit towards the picture's edge | mean error by place in the picture (squares of 120 px; none where fewer than 50 corners lie) | It would change it, but **the direction cannot be said beforehand**; it depends on the sign of the pattern |
| **B. The board's shape**: it is not flat | the height of each tag over the plane, found from whole boards | **Up**: an AprilGrid taken as flat comes out low (the earlier study: 2173 flat, 2394 bent). So 2378 would move towards 2390 to 2410, near the accelerometer's 2389 and under 2424 |
| **C. The corners in the tag** (KI-22, not refined): always off the same way within a tag | mean error of each of the four corners, along the tag's sides | **Hardly**, under 10 px (the earlier study: 2394 to 2399), as the distance from tag to tag stays right |
| **D. Tags move as one piece, by chance**: blur and the tag search shift all four corners alike, differently in each picture | the pose's own uncertainty, with the errors of a tag's corners taken as linked, as measured on whole boards of the other recording | **No direction**: chance does not pull one way, it widens the spread |
| **E. A wrong end of the solver** | the piece solved again, started at the gyro's attitude | **None** |

**What counts as the main cause, in both recordings:**
- A, B, C: at least half of the badly wrong pieces come below 2 deg, **and** the middle difference of all counted pieces falls by at least 30 %, **and** at most a tenth as many pieces become newly wrong as were wrong before.
- D: at least half of the badly wrong pieces lie within 3 times that uncertainty, **and** at least 95 % of the pieces that are not badly wrong do.
- E: at least half come within 1 deg, with a corner error not larger than before.

**A, B and C together** are also tried. If only that meets the limits, the answer is "several together, none alone".
**Control:** A and B with their pattern mirrored left to right. If a mirrored pattern does as well as the true one, the true one is no evidence.
**Open** is the answer if no line is met, if a line is met in one recording only, or if the mirrored pattern does as well.

**The focal length, afterwards and not deciding:** for A, B and C the focal length is solved from whole boards of each recording, with and without the pattern, on the same pictures. Then it is compared with the prediction above. A candidate is not preferred because it would explain 2424, 2378 or 2389 px.

**Limits known beforehand:** both recordings are of the same board and day. The pattern of whole boards hides what a pose can take up itself. Where pieces lie and whole boards do not, there is no pattern; the share of such corners is given. A, B and C are partly alike, so one can pass for another. 165905 (the AprilGrid recording for the camera, the same board and day) is not used; it is the reserve if two patterns come out alike.

**Expected:** D for most. Of the patterns B more than A, C least. A clear single cause would surprise me.

## Added after the first result, before its test is run (19:32)

Pattern C is large and the same on both recordings: every corner lies **inwards** along both sides of its tag, by 0.5 to 0.6 px (170834) and 0.7 px (174713). Two explanations:

| Explanation | Along whole boards, by the tag's side in the picture | On EuRoC and TUM-VI (other boards and cameras) |
|---|---|---|
| **P. The printed tag is narrower than 66 mm**, with the distance from tag to tag as in the file | the shift is a fixed **share** of the side: twice the side, twice the pixels | nothing |
| **S. The search finds corners too far inwards** (blur, KI-22) | a fixed number of **pixels**, or more with blur; the share falls with the side | also there, or nothing if the refinement works there |

Test: whole boards in four equal groups by the tag's side in px, and the inward shift in each, in px and as a share. **P** if from the smallest to the largest group the share changes by less than a quarter of what a fixed number of pixels would make it change, on both recordings; **S** if by more than three quarters; else open. Also by turning speed, in two halves, at like side: more shift when fast speaks for blur.

## Result 1: by the limits "several together, none alone"; the corners in the tag (C) carry most

`e51_pieces.py`; each recording with the pattern learnt on whole boards of the other. Real-hardware recordings.

| | 170834: 118 pieces with a judge (of 142), 63 badly wrong, middle 2.14 deg | 174713: 462 (of 617), 137 badly wrong, middle 1.03 deg | Limits met |
|---|---|---|---|
| A lens | right again 27 (43 %), middle -54 %, newly wrong 1 | 26 (19 %), -7 %, 7 | no |
| B shape | 0, **+25 %**, 14 | 12 (9 %), **+38 %**, 58 | no, it makes them worse |
| **C corners in the tag** | **44 (70 %), -61 %, 0** | **59 (43 %)**, -37 %, 1 | on 170834 yes; on 174713 **no** (43 of the 50 % needed) |
| **A, B, C together** | 53 (84 %), -73 %, 0 | 71 (52 %), -32 %, 2 | **yes on both**, on 174713 barely |
| A mirrored (control) | 16 (25 %), -28 %, 0 | 14 (10 %), +3 %, 4 | |
| B mirrored (control) | 0, +18 %, 10 | 13 (9 %), +19 %, 41 | |
| D linked by chance: within 3 times | badly wrong 43 %, others 95 % | 21 %, 87 % | no |
| E wrong end of the solver | 0 % | 0 % | no |

- The mirrored A does about half as well as the true one, so A counts for little by itself. B alone probably picks up what belongs to C.
- No control was planned for C or for the three together. That is a gap.
- About half of the bad pieces of 174713 stay unexplained.
- **My expectation (D) was wrong.**

## Result 2: the corners lie inwards because of the search, not the print

`e52_inwards.py`, whole boards. "Share": by how much the tags would have to be smaller to fit best.

| Recording | Inwards at each corner, along a side | Share, smallest to largest tags in the picture | Of what a fixed number of px would change |
|---|---|---|---|
| 170834 | 0.48 px | 1.60 to 1.08 % | 300 % (the sides differ little, 76 to 85 px, so weak) |
| 174713 | 0.69 px | 2.02 to 1.39 % (69 to 99 px) | 104 % |
| 12-22, first | 0.23 px | 0.71 to 0.62 % | 75 % |
| 12-22, third | 0.41 px | 1.67 to 0.67 % | 167 % |
| EuRoC | 0.05 px | 0.44 to 0.37 % | 51 % |
| TUM-VI | -0.06 px | -0.26 to -0.09 % | 205 % (the shift is next to nothing) |

- **By the rule: S, the search**, on both recordings of today. The print cannot do it alone either: the same board gives 0.23 to 0.69 px on four recordings.
- **It grows with the turning speed:** in all four size groups of both recordings, and in all eight of 12-22, the faster half lies further inwards (174713, second group: 0.45 against 0.71 px). That fits **blur**. But 0.4 to 0.7 px are also there in the slow halves of today, so blur by turning is not all of it.
- EuRoC and TUM-VI hardly have it. That fits KI-22: there the refinement works, on the rig it does not.

## What it does to the focal length (a check, not deciding)

60 whole boards of each recording, without and with the other recording's pattern; fx in px:

| | None | A | B | C | A, B, C | Corner error, none / C |
|---|---|---|---|---|---|---|
| 170834 | 2287 | 2219 | 2004 | **2580** | 2495 | 0.85 / **0.51** px |
| 174713 | 2331 | 2332 | 2130 | **2437** | 2369 | 1.12 / **0.57** px |

- **My prediction for C (under 10 px) is refuted:** here it is +106 and +293 px. B went down, not up as predicted.
- **None of these numbers is a focal length to use.** The board is hardly tilted in these recordings, so the solve is soft; the same camera comes out between 2287 and 2331 with nothing changed. What they show is that corners 0.5 px inwards can move the focal length from such pictures by far more than the 1.9 % between 2378 and 2424 px, and here **upwards**.
- **Only the calibration in use, 2378 px, was made with this AprilGrid** (170211, after pressing); 2424 px is from the checkerboard and has no tags. So this can concern 2378 px. If it does as here, the true value would lie **above** 2378. **Whether and how much is not known:** its pictures are other ones.
- **Against it speaks the earlier study** ([two boards](two_boards.md), 2026-12-11 and 12-16, the board still bulged): there a wider refinement took the shift away and the focal length hardly moved (2171 to 2178 flat, 2385 to 2391 with the shape free): "the corners explain the shift, not the focal length". The same study saw a **lens focused further away than the board**: 1.7 to 2.3 px of blur, more when nearer. That is a blur without turning, and fits the 0.4 to 0.7 px in the slow halves.

## What could be done (a proposal, nothing is changed)

**Later the same evening:** solved with the *crossings* of tag and small square instead of the program's corners, 89 and 86 % of the badly wrong pieces come right, none newly wrong. So the corner search is the main cause: [proposal](aprilgrid_corner_proposal.md).

*Point 1 is done: [the focal length with the shift as an unknown](camera_focal_inwards.md). It costs the 2378 px about 10 to 20 px, not hundreds; standing still does not remove it.*

1. Find the inward shift in the calibration's own pictures (170211), and what the focal length becomes with it as one more unknown. That is the direct question for the 2378 px, and so for the upper end of the owner's 6 to 10 cm.
2. The earlier study of the two boards found that a wider refinement (4 and 6 px instead of 2) removes the shift (0.00 to 0.05 px). Whether that helps the small pieces is not tried. It is not the only word on it: the benchmark's A2 found no other window better by its own rule.
3. Pictures with less blur: standing still or shorter exposure.
