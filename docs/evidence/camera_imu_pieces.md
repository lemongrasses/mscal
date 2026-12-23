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
