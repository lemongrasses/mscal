# Proposal: AprilGrid corners on boards with small black squares between the tags

**A proposal, on paper. No code of the program is changed.** Asked for by the managing session on 2026-12-23. Evidence so far: corners are read inwards by 0.4 to 0.7 px ([pieces](camera_imu_pieces.md)); it costs the calibration in use about 10 px ([focal length](camera_focal_inwards.md)); KI-22.

## What the corner search uses on the rig's board (read in the code and seen in the pictures)

The owner said on 2026-12-22 that the small black squares are there to give each corner a crossing. **They are right, and the program does not use it.** `src/targets/src/detectors.cpp`, class `AprilGridDetector`:

1. The rig's board is searched *separated*: every black area is first made one pixel thinner (a 3 x 3 maximum), so that the tag comes free of the small squares. This takes the crossing away.
2. The library fits straight lines to the four sides of the tag's black outline; a corner is where two of them cross. The small square has no part in it.
3. Each corner is pushed back out along the tag's diagonal by a fixed 1.41 px, the amount the thinning should have cost.
4. **There is no refinement after that.** `cornerSubPix` runs only for boards searched *not separated*. The `subpix_window` of 2 in the settings has no effect on this board.

In a cut-out of a still picture of 170211 the four corners of a tag are plain crossings of tag and small square, blurred over 3 to 4 px, with 15 px and more of clean black and white around them.
So in KI-22 "in effect not refined" is, for the rig's board as it is searched since 2026-12-22, simply: not refined.

## The check on the stored pictures, written before it is run (19:46, 2026-12-23)

Pictures of the program's solve of 170211 (39) and 165905 (50); real-hardware recordings, read only. In each, around every corner the program gave, the crossing is fitted: two lines, each with a blurred edge, black where both sides are alike. Window: 0.12 of the tag's side, at least 4 and at most 9 px, so that it stays inside the tag's black border and the small square. Then the plain solve (M0) and the one with the shift as unknown (M1), as in the study of the focal length.

- **A is the cause and not only a correlate** if, on both recordings: the crossing lies outwards of the program's corner by the shift found there (0.43 and 0.47 px, within 0.1), what is left of the shift in M1 is under 0.1 px, and the corner error of M0 falls at least as far as M1 brought it (0.56 and 0.47 px, within 0.03).
- **B does as well** if the error with the crossings is not lower than M1's by more than 5 %.
- fx with the crossings is given, and picks nothing. Expected: that of M1, 2388 and 2392 px, within 5.

**Added at 19:47, after that check and before this one is run:** the small pieces of the board on the camera + IMU recordings 170834 and 174713, solved with the crossings. Limits as for the patterns in [pieces](camera_imu_pieces.md): at least half of the badly wrong ones come right, the middle difference to the gyro falls by at least 30 %, at most a tenth newly wrong, on both recordings. Expected: met on 170834; on 174713 better than the pattern C (43 %), as the crossing also takes out what differs from corner to corner.
