# Proposal: AprilGrid corners on boards with small black squares between the tags

**A proposal, on paper. No code of the program is changed. T2, the test on simulated pictures, has FAILED as the limits were written (at the end): the crossing is right only where the small squares touch the tag. In this form it is not to be built.**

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

## Results of the two checks (real-hardware recordings, 2026-12-23; research scripts, the program is unchanged)

**1. The calibration pictures** (`e54_crossings.py`; over 99 % of the corners fitted; blur 1.80 and 1.67 px):

| | 170211: corner error, fx | 165905: corner error, fx |
|---|---|---|
| Program's corners, plain solve | 0.755 px, 2379 px | 0.770 px, 2382 px |
| **B:** program's corners, shift as an unknown | 0.466 px, 2388 | 0.433 px, 2392 |
| **A:** crossings, plain solve | **0.287 px**, 2384 | **0.267 px**, 2392 |
| A and B together | 0.223 px, 2382 (shift left: 0.13 px **outwards**) | 0.207 px, 2390 (0.12 px outwards) |

| Limit written before | 170211 | 165905 |
|---|---|---|
| The crossing lies outwards by the shift, within 0.1 px | 0.54 against 0.43: **missed by 0.01** | 0.55 against 0.47: met |
| Under 0.1 px of shift is left | 0.13: **missed** | 0.12: **missed** |
| The corner error falls as far as with B | met, much further | met, much further |
| B does as well (within 5 %) | **no**, A is 38 % lower | **no**, 38 % lower |

**By the letter "the cause and not only a correlate" is not shown**, as the crossings lie 0.12 to 0.13 px too far out; why is not known (the print of the small squares, or the fit). What is shown: the crossing takes away three quarters of the shift **and** a scatter from corner to corner that no common shift describes (middle half of the differences: 0.03 to 1.00 px).

**2. The small pieces of the board** (`e55_pieces_crossings.py`; 87 to 89 % of their corners fitted):

| | 170834: right again of 63 / middle / newly wrong | 174713: of 137 / middle / newly wrong |
|---|---|---|
| B, as the pattern C of the other recording | 44 (70 %), 2.14 to 0.83 deg, 0 | 59 (43 %), 1.03 to 0.65 deg, 1 |
| **A, crossings** | **56 (89 %)**, 2.14 to **0.63** deg, 0 | **118 (86 %)**, 1.03 to **0.42** deg, 0 |

**All limits met on both recordings.** So the corner search is the main cause of the badly wrong poses, by the limits set for a cause.

## The two ways

| | A. Find the crossing | B. The shift as an unknown |
|---|---|---|
| What it is | Fit two blurred edges crossing at the corner, tag and small square together, in the picture as it is | One number for a run, in the solve for the camera |
| For it | Takes away shift and scatter; helps the calibration **and** each single pose of camera + IMU; needs no tilt | Small change, no picture is searched again; needs no small squares |
| What it cannot do | Boards without small squares; tags so small that blur fills the window (EuRoC's have sides of 26 to 39 px, a window of 3 to 4 px); corners at the picture's edge (11 to 13 % on the pieces) | A shift that differs with distance, blur, turning (0.4 to 0.6 px) or from corner to corner. Camera + IMU has no solve for the camera, so the number would have to be carried over from the calibration, where it may differ (0.45 against 0.5 to 0.7 px) |
| The danger | A crossing of a badly printed square is off, too (0.13 px left here) | When the board is hardly tilted, the shift passes for focal length: +106 and +293 px on whole boards of the camera + IMU recordings. It must not be used there; with the tilts of the two calibrations the control was passed |

**I propose A, and B only as a check:** after A, the shift that is left is worked out and shown. What is left tells whether the corners can be trusted (here 0.13 instead of 0.45 px).

## What would change in the program

1. **`src/targets`:** a new setting of the AprilGrid, `corner_search`: `edges` (as today, **the default**) or `crossing`. `AprilGridDetector::detect` gets one more step after the push outwards, on the picture **before** thinning. Today's way stays, selectable, unchanged.
2. **When it applies:** only for boards with small squares. Decided once per run and written into the record, never corner by corner: two kinds of corners in one run would have two kinds of errors. A corner whose fit fails is left out, not replaced by today's.
3. **To be looked into before building:** whether later steps rely on tags having all four corners; the time per picture (not measured; it matters for the live count, which can stay with `edges`); a tag's real print (one tag's width by ruler or caliper).
4. **Versioned:** the target's record gets the field, and records without it are read as `edges`. The algorithm versions of all steps that take an AprilGrid go up by a minor number (camera intrinsics, both camera + IMU methods, others that use the detector). Sealed runs are not touched. A calibration records which search made it, and camera + IMU says so when its own differs.
5. **B:** a diagnostic number in the camera calibration, no unknown of the result and no limit at first.

## Which tests would show that nothing gets worse (limits before any code)

| | Data | Limit |
|---|---|---|
| T1 | All existing tests and the public runs with `edges` | the same results, value for value |
| T2, simulated | the 461 kinds of pictures of the benchmark's A2, those with small squares; also blur of 0.5 to 2.5 px and white bleeding of 0 to 1 px | in no kind worse than today by more than 0.02 px; at blur 1.5 px and more at most half of today's error |
| T3, public | EuRoC `cam_april`, TUM-VI 512 and 1024 px, intrinsics and camera + IMU, where the rule for using it says yes; and shown, not judged, where it says no | the signs and margins of the benchmark's addendum 9 and 9d: none fires |
| T4, own | 170211, 165905 | corner error at least 30 % below today's; the two focal lengths within 24 px |
| T5, own | small pieces of 170834, 174713, and of a **new** recording | at least half of the badly wrong right, at most a tenth newly wrong |
| T6 | a checkerboard recording of the same day | the AprilGrid's focal length no further from the checkerboard's than today, both with their ranges |

- **What decides between A and B:** T4 and T5, where A has the better numbers already, and T2, where the truth is known. If A fails T2 or T3, B alone stays as a diagnostic.
- **What speaks against A so far:** the earlier test A2 found every wider `cornerSubPix` window worse, wherever black squares were near. This is another fit (it knows that there are two edges and four quadrants) and another kind of board search, but it has **not** been through that test. T2 is the first one to run.
- 170211, 165905, 170834 and 174713 were used to find this out, so T4 and T5 on them are no independent proof. The new recordings are.

## What is not claimed

- The gap to the checkerboard's 2424 px stays: 2384 and 2392 px with crossings.
- What the crossings do to today's camera + IMU results is **not calculated**. If it is, no recording is made to count by it: 174713 stays as it is.

## A question to the managing session: what is a user told whose board has crossings, but who runs `edges`?

Not decided here. (1) **Nothing:** quiet, but the user never learns why single poses are bad. (2) **A note** in the run's record and in the CLI: "this board has small black squares; the corners were read from the tags' outlines; `corner_search` = `crossing` is another way". (3) **An advisory row** with the shift that is left (B's number), for instance above 0.25 px: it says how much it matters in *this* run, and can also fire with `crossing`.
What speaks for (3): on the rig it would have shown 0.45 px, on EuRoC 0.05 and TUM-VI -0.06. What speaks against it: one more row to understand, and its limit has no basis yet beyond five recordings.

## T2, the simulated pictures: made exact before it is run (19:50, 2026-12-23)

- **Pictures:** drawn by the test code's own scene (`tests/unit/aprilgrid_scene.hpp`), tag sides 25, 40, 60, 100, 180 px; blur 0.5, 0.7, 1.2, 1.8, 2.5 px; gaps between tag and small square 0, 1, 2, 4 px; facing and tilted by 40 deg both ways; three pictures each, noise as in A2. **New: white bleeding** 0, 0.5 and 1 px: black shrinks by that much on all sides. A2 had none of it, and there the corners searched *separated* showed no inward shift; so it is the likeliest reason for the rig's. Also boards **without** small squares, to see that they are recognised.
- **Compared:** today's corner (*separated*: from the outline; *not separated*: with the 2 px refinement) against the crossing fitted from that corner, on the same corners. Error: distance from the drawn corner, RMS per kind of picture.
- **The rule for using it, fixed now:** the tags' sides are at least 40 px in the middle, and at least 80 % of the corners can be fitted. A corner counts as fitted if the fit ends within 3 px of its start and what is left is at most a quarter of the half contrast. Kinds where the rule says no are shown, not judged.
- **Passed if, for both searches:** in no judged kind the crossing is worse than today by more than 0.02 px; over all judged kinds of blur 1.8 and of blur 2.5 px its RMS is at most half of today's; and no board without small squares is taken.
- **Expected:** with bleeding, clearly better than half. Without bleeding and *separated*, today's error is 0.2 px, and the crossing about 0.05 to 0.1. Danger: gaps of 4 px on small tags, where the crossing is no crossing any more, and strong blur on tags of 40 px. I do not expect every kind to pass.

## The crossings in today's camera + IMU recordings: what is expected, before the numbers

As information: 174713 does not count and is not made to count; the choice rule's program is `next` with today's search. All pictures of 170834 and 174713, crossings in place of the program's corners (kept: poses with at least 12), then the three methods by the research tool, with 2424 px and the adopted calibration. **Expected:** the correlation of 174713 rises above 0.95 and that of 170834 to about 0.99, as the badly wrong poses go. Today's scale rises from 0.38 and 0.60 to over 0.9, and its halves fall under 20 mm. Refined and gyro attitude change by a few mm, their halves stay under 10 mm. The focal length that the accelerometer finds stays within 10 px of 2389. The place along the view moves little: it hangs on the focal length, not on single corners. If today's method then comes to within 10 mm of the other two, the corner search was its main trouble on this rig.

### The numbers (21:02, 2026-12-23; real-hardware recordings, research scripts): INFORMATION ONLY

**Corrected at 21:24.** The first version (c2d8e13) gave 174713's correlation as 0.937 and 0.776 and called the second one unexplained. Both came from **one picture of 5695**, at 238.33 s: its 12 crossings lie on one line, so its attitude is arbitrary about that line (turned by 30 and 67 deg against its neighbours, which differ by 1 deg). Without it the correlation is 0.995 with either calibration. It was my research tool that let the picture in; the program's own search hands out whole tags. The rows of today's method and refined for 174713 are now without it, as gyro attitude's were.

**174713 still does not count, no calibration is chosen, and the way the corners were found here has failed its simulated test T2 (below).** The program is unchanged. Where 174713's correlation is above 0.9, that is a fact about the corner search and nothing more. Crossings were kept for 99.0 % of the corners in 170834 (1779 of 1780 poses) and 96.9 % in 174713 (5695 of 5706).

| Recording, calibration | Method | Correlation, before to now | Scale, before to now | Halves, before to now | Camera seen from the IMU, mm | From the CAD stretch (*) / the tape |
|---|---|---|---|---|---|---|
| 170834, 2424 px | today | 0.967 to **0.998** | 0.376 to 0.785 | 38 to 40 mm | (+7, +52, -1) | 56 / 70 mm |
| | refined | | | 12 to 14 mm | (+41, +52, -8) | 23 / 37 |
| | gyro attitude | | 0.969 to 0.974 | 10 to 4 mm | (+60, +52, -15) | 10 / 18 |
| 170834, 2378 px | today | now 0.998 | 0.337 to 0.851 | 29 to 18 mm | (+33, +49, -20) | 28 / 38 |
| | refined | | | 9 to 10 mm | (+73, +50, -26) | 12 / 5 |
| | gyro attitude | | 0.974 to 0.973 | 9 to 5 mm | (+97, +49, -32) | 20 / 27 |
| 174713, 2424 px (**) | today | 0.855 to **0.995** | 0.603 to 0.905 | 52 to **73 mm** | (+28, +52, -7) | 34 / 48 |
| | refined | | | 4 to 7 mm | (+58, +52, -14) | 11 / 20 |
| | gyro attitude | | 0.988 to 0.997 | 7 to 9 mm | (+61, +51, -16) | 10 / 16 |
| 174713, 2378 px (**) | today | 0.871 to **0.996** | 0.604 to 0.945 | 25 to **51 mm** | (+52, +49, -25) | 14 / 18 |
| | refined | | | 3 to 5 mm | (+90, +50, -30) | 15 / 20 |
| | gyro attitude | | 0.995 to 0.998 | 3 to 4 mm | (+97, +48, -34) | 21 / 27 |

(*) CAD reference, IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred. (**) One pose of 5695 left out, at 238.33 s, as said above. "Before" is the program's own run, "now" the research tool on the same recording.

Corner error of refined: 0.39 and 0.35 px on 170834, 0.38 and 0.34 px on 174713; before 1.0 and 1.25 px. Focal length by the accelerometer: 2394 +-14 and 2401 +-14 px from 170834, 2392 +-3 and 2391 +-3 px from 174713.

**Against what was expected:**

| Expected | Came out |
|---|---|
| 170834's correlation about 0.99 | Yes, 0.998 |
| 174713's above 0.95 | Yes, 0.995 and 0.996, once the one picture on a line is left out; with it 0.937 and 0.776 |
| Today's scale over 0.9 | Only on 174713 (0.905, 0.945); 170834 0.785 and 0.851 |
| Today's halves under 20 mm | **No,** in one of four only; on 174713 they got worse |
| Refined and gyro attitude move by a few mm, halves under 10 mm | Gyro attitude yes. Refined **no** on 170834: it moved 21 and 27 mm, halves 14 and 10 mm |
| Focal length within 10 px of 2389 | Three of four; the fourth is 12 px off, inside its own +-14 |
| Today's within 10 mm of the other two, if the corner search was its main trouble | **No:** 31 to 65 mm away. The corner search was not its main trouble |

- The pictures are matched much better (a third of the corner error), and the three methods do **not** agree better for it. On 170834 refined and gyro attitude were 2 mm apart and are now 20 and 25 mm apart; on 174713 4 and 8 mm.
- Gyro attitude hardly moves with the corners, on both recordings. That is steadiness, not proof of being right.
- **One wrong picture in 5695 can decide the correlation check:** it took 0.995 to 0.776. The number is a mean over products of turning speeds, and one false jump between two pictures outweighs thousands of right ones. That says something about the measure. The limit of 0.9, the rule and the verdict on 174713 are not touched by it.
- **Where the attitudes change between the two corner sets** (`e60_attitude_change.py`): in the small pieces, not in the whole boards. 170834: 1195 whole boards change by 0.10 deg in the middle, 0.34 at most; 86 pictures of 8 to 15 tags by 2.1; 31 of under 8 tags by 6.4, up to 10. 174713 alike: 3115 whole boards 0.53 deg at most; 159 of under 8 tags 3.0 in the middle, 35 for the picture on a line and 15 for the next.
- Whether those small pieces are what moves refined on 170834 is **not shown** by this: refined fits the corners themselves, and the whole boards' small common shift is in them too. That move stays unexplained.

## T2: FAILED (20:02, 2026-12-23; simulation, 3375 pictures, `draw_corners.cpp` and `e56_simulated_corners.py`)

| | Not separated | Separated (as the rig) |
|---|---|---|
| Kinds judged / not used by the rule / board hardly found | 231 / 440 / 263 | 254 / 268 / 472 |
| **Worse than today by over 0.02 px (limit: none)** | **82** | **99** |
| Blur 1.8 px, all judged: today, crossing (limit: half) | 1.145, **0.779** px | 0.891, **0.853** px |
| Blur 2.5 px, the same | 0.976, **0.867** px | 0.904, **0.854** px |
| Boards without small squares taken (limit: none) | 0 | 0 |

**Why:** all kinds that get worse have a gap of 1 or 2 px between tag and small square, none has gap 0. With a gap the two black corners do not touch; the fit finds the **middle of the gap**, not the tag's corner. With 2 px it is 1.4 to 1.6 px off, where today's outline is 0.06 to 0.3 px off.

White bleeding, separated, all gaps together (px, today to crossing): none 0.18 to 0.21, gets **worse**, 0.9 to 1.0; 0.5 px 0.97, becomes 0.06 to 0.93 by blur; 1 px 1.53, becomes 0.13 to 0.64. So the crossing helps against bleeding and harms with a real gap, and **one picture alone does not tell a gap from bleeding**: both part the two black corners. What tells them apart is how it goes with distance: a gap in the print grows with the tag, bleeding stays in px.

**What this means for the results on the rig above:** they stand as measured (corner error, pieces). That the crossing is the *tag's corner* there holds only if the print has no gap. The 0.12 to 0.13 px that it lies too far out would fit a small gap left in the print of about 0.25 px, or 0.2 mm at these distances. That is a guess after the fact, not tested. The focal lengths of 2384 and 2392 px hang on it only a little: a common shift costs about 22 px per px.

**What stays, and what would have to come first for a new try (a proposal, nothing is started):** the crossing with the gap as **one unknown of the board in mm**, for all pictures of a run together, or a gap measured on the print. It would need its own limits and its own T2, on new kinds of pictures. The owner can settle much of it with a caliper or a close photo: do the small squares touch the tags?
