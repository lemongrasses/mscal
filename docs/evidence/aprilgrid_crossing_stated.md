# Crossings only for a board stated to have no gap: third try for AprilGrid corners

**Plan and limits, written at 21:42 on 2026-12-23 before any picture of it was drawn.** Research only, no program code. Asked for by the managing session after [T2](aprilgrid_corner_proposal.md) and [T2b](aprilgrid_crossing_gap.md) **failed**. Both failures stay as they are.

## The idea

The corner is taken where the tag's corner and the small black square touch: two edges crossing, sharp in both directions, and white bleeding into black from both sides does not move it. T2 failed only on boards with a gap of 1 or 2 px between the two, where the fit finds the middle of the gap. T2b tried to find the gap from the pictures and could not do so well enough. So here the program does not guess: **a person states in the board's file that the small squares touch the tags.** Without that statement nothing changes, `edges` stays the default.

## What is known already, so this is no blind test

- T2: none of the kinds that got worse had a gap of 0. So (a) below is likely to pass. New values and seeds are used, finer steps of bleeding, and small tags are in.
- The rig's board, measured by the managing session on three close photos of the owner: at seven junctions the small squares touch; gap 0.0 +- 0.1 mm. This session has not looked at the photos.
- The rig's own recordings were used to find the crossings. They prove nothing new.

## The rule for using it

Decided **once for a run**, never corner by corner:
1. The board's file says that the squares touch, and the board has small squares.
2. In the run's pictures the tags' sides are at least 40 px in the middle, and at least 80 % of the corners can be fitted (T2's rule).
3. Then all corners of the run are crossings. **A corner whose crossing is not found is left out**, not replaced; a picture with fewer than 12 left is left out, and the count is said.
4. If 2 is not met, the whole run uses `edges`, **and says so with the reason**. Never a mix.

## The simulated test

**Made exact before anything is drawn (22:00):** the pictures are drawn on a grid of 0.1 px instead of 0.2, as a gap of 0.05 mm is only 0.04 px at a side of 55. Bleeding falls on that grid too, so 0.25 and 0.75 px are drawn as 0.3 and 0.8. Boards without small squares, for a3: all sides and blurs, bleeding 0 and 0.5 px. False statements, for (c): gaps of 1 and 2 mm at the sides, blurs of (b), bleeding 0 and 0.5 px. G has to hold in both searches.

Drawn as for T2b (noise, both searches: separated and not). Error: distance from the drawn corner, RMS over a kind.

**(a) Boards without a gap.** Sides 30, 45, 55, 75, 90, 130, 170 px; blur 0.6, 1.0, 1.5, 2.0, 2.4 px; bleeding 0, 0.25, 0.5, 0.75, 1 px; facing, and tilted by 40 deg both ways; 12 pictures for each kind.

| Limit | |
|---|---|
| a1, T2's | in no kind that the rule takes worse than today by more than 0.02 px |
| a2, T2's | over all kinds taken of blur 2.0, and of 2.4 px: at most half of today's RMS |
| a3, T2's | no board without small squares is taken, even when it is stated to have touching ones |
| a4 | of the kinds with sides of 55 px and more, at most a quarter go back to `edges` |

**(b) What a wrong statement costs.** The gap, in mm of a 66 mm tag: -0.2, -0.1, -0.05 (squares overlap the tags), 0.05, 0.1, 0.2, 0.3, 0.5; sides 55, 75, 90, 130 px; blur 1.0, 2.0 px; bleeding 0, 0.5, 1 px. By calculation the corner is off along the diagonal by 0.71 times the gap: 0.1 mm is 0.06 px at a side of 55 px and 0.14 px at 130.

- **The tolerance G** is the largest gap, up to which (and down to minus which) a1 holds in every kind.
- **The rig's board may be stated only if G is at least 0.1 mm**, the uncertainty of the managing session's measurement. If G is smaller, the measurement has to become better first, and nothing is used on the rig.
- Shown as well: the offset in px at the rig's distances, whatever G is.

**(c) When no crossing is found.** Shown: how many corners are left out by side, blur and bleeding; how many runs go back; and whether a badly false statement (gaps of 1 and 2 mm) is noticed by the rule or taken in silence. No limit on the last: it is the price of trusting a statement, and will be named as such.

**A miss of a1 to a4 is a failure.** Then no real picture is looked at and this way is closed too.

## Expected

a1 to a3 are met. a4 I am unsure of: in T2b many runs fell back, but mostly those with a gap *and* bleeding. For (b), with bleeding of 0 today's outline is good (0.06 to 0.3 px), so a gap of 0.2 mm at 130 px (0.29 px off) should already break a1 there: I expect G to be 0.1 mm or just under, and that decides.

## After a pass only

T4 and T5 of the first proposal on 170211, 165905, 170834 and 174713, with the caveat above; the proof has to come from a **new** recording. Building anything in the program waits for the managing session's word.

## Result: PASSED, with nothing to spare on the tolerance (23:14, 2026-12-23; simulation, 5628 pictures, `draw_corners.cpp` and `e62_stated.py`)

| Limit | Not separated | Separated (as the rig) |
|---|---|---|
| Kinds of (a) taken / back to edges / board hardly found, of 175 | 120 / 28 / 27 | 122 / 8 / 45 |
| a1: worse than today by over 0.02 px (none) | **0** | **0** |
| a2: blur 2.0, today to crossing (half) | 1.057 to **0.061** px | 0.906 to **0.054** px |
| a2: blur 2.4 | 1.009 to **0.050** | 0.919 to **0.049** |
| a3: boards without squares taken (none) | **0** of 70 | **0** of 70 |
| a4: sides of 55 px and more, back to edges (a quarter) | **8 of 118** | **5 of 118** |

**(b) G = 0.1 mm.** Kinds that get worse, both searches together, by gap: 0 at -0.1, -0.05, 0, +0.05 and +0.1 mm; 2 at -0.2; 2 at +0.2; 7 at +0.3; 12 at +0.5. The rig's board may be stated only if G is at least 0.1 mm: **met exactly at the limit.** The next step tried, 0.2 mm, fails; what lies between was not drawn.

| The crossing's error with a gap, separated, px | side 55 | 75 | 90 | 130 |
|---|---|---|---|---|
| +0.05 mm | 0.05 | 0.09 | 0.09 | 0.12 |
| +0.10 mm | 0.07 | 0.13 | 0.14 | 0.19 |
| +0.20 mm | 0.13 | 0.22 | 0.24 | 0.33 |

These are averages over the bleedings; with a gap *and* bleeding the error is larger than the 0.14 px at 130 px calculated beforehand. Today's corner is still worse there, since bleeding harms it more. The two lie closest **without** bleeding: 0.13 against 0.19 px.

**(c) A badly false statement is mostly taken in silence.** With a gap of 1 mm 29 of 32 kinds are taken, with 2 mm 15 of 32; of those taken 22 and 15 are worse than today, with an error of 0.6 to 2 px. The rule does not protect against a wrong statement. That is the price of trusting it. In the kinds taken at most 2.5 % of the corners are left out.

**What it rests on for the rig:** the managing session's measurement, 0.0 +- 0.1 mm from seven junctions on three photos, has an uncertainty as large as the tolerance. This session has not checked it. A closer measurement would give the margin that is missing.

**Expected and found:** a1 to a3 as expected; a4 easily met; G as expected.

**Not shown:** a print whose gap differs from place to place, bleeding that differs from side to side, a bent board, motion blur. Error is counted on the corners where a crossing was found.

## T4 and T5 on the four known recordings (23:17; real-hardware recordings, `e54_crossings.py` and `e55_pieces_crossings.py` with the rule's limit of a quarter): T4 met, **T5 MISSED on 174713**

| | Limit | 170211 | 165905 |
|---|---|---|---|
| T4, corner error, today's to crossing | 30 % lower | 0.756 to **0.286** px | 0.779 to **0.262** px |
| T4, focal length by crossings | within 24 px of each other | 2385 px | 2393 px |
| Shown: corners fitted; the tags' sides | | 87 %; 108 px | 92 %; 97 px |

| T5, small pieces of the board | Limit | 170834 | 174713 |
|---|---|---|---|
| Badly wrong ones that come right | half | 36 of 63 (**57 %**) | 37 of 137 (**27 %, missed**) |
| Middle difference to the gyro | -30 % | 2.14 to 0.69 deg (-68 %) | 1.03 to 0.74 deg (**-28 %, missed**) |
| Newly wrong | a tenth | 0 of 118 | 0 of 462 |
| Shown: crossings fitted; pieces with too few | | 56 %; 39 | 19 %; 365 |

- The earlier numbers for the same pieces (56 of 63, 118 of 137) came from the fit **without** the limit on what may be left of the picture (a quarter of the half contrast). That limit belongs to the rule that passed in simulation, so **the rule that passed there and the fit that helped here are not the same one.**
- The limit is not loosened to make 174713 pass. A changed limit is a new rule and needs a new plan and a new simulated test first.
- The simulated pictures had no motion blur, which was my first guess for the cause. The look below speaks against it.

**Where the crossings are lost (23:42, a look, nothing is changed; every 20th or 40th picture):**

| All pictures | 170834 | 174713 |
|---|---|---|
| Fitted and within the quarter | 90 % | **60 to 62 %** |
| Refused by the quarter alone | about 9 % | about 35 % |
| No fit at all; at the picture's edge | 1 %; under 1 % | 2 to 3 %; under 1 % |

- **By the rule itself 174713 would go back to `edges` as a whole** (80 % asked for). T5 there is a miss, but the rule would not have used the crossings on that recording.
- **Not the turning:** in 174713 the slowest quarter of the pictures (under 9.5 deg/s) passes 54 %, the 30 to 46 deg/s ones 75 %. In its small pieces alike: 7 % when slow, 21 to 25 % when fast. Only "no fit at all" grows with the turning (1 to 8 %, in pieces 6 to 38 %).
- **The distance:** 83 % pass under 1.6 m, 73 % to 2.0 m, 55 and 51 % to 2.3 m, and **3 %** beyond. More tilt also passes less (61 to 73 % when facing, 37 % over 12 deg). 170834 was held between 1.6 and 2.25 m and shows nearly no change with distance, but the same with tilt (97 to 57 %).
- So at a distance the picture differs from the fit's model by more than a quarter of the contrast, although the simulated tags of that size (55 to 75 px) passed. What differs is **not shown**: noise against a weaker contrast, focus, or the print's edges. The simulated pictures' noise and contrast were not taken from the rig's pictures.

## What will be read from the next recordings (written at 23:16 on 2026-12-23, before they exist)

For the independent proof. The first new recording of each kind is used, as it is; a bad result is not answered with another recording. The rule is the one above, unchanged (sides of 40 px, 80 % fitted, what is left at most a quarter of the half contrast). First is said whether the rule takes the recording at all; if not, the crossing is **not usable there**, and the limits below are not met.

| Recording | What is read | It counts as proof only if |
|---|---|---|
| Camera calibration with the AprilGrid | corner error with the crossing against today's; focal length by both (T4) | the error at least **30 %** lower; the focal length within **24 px** of the mean of 170211 and 165905 by crossings (2389 px) |
| Camera + IMU (step 2) | the small pieces of the board against the gyro, as for 170834 (T5) | at least **half** of the badly wrong ones (over 2 deg) come right, the middle difference falls by at least **30 %**, at most a **tenth** of the pieces is newly wrong. A piece with too few crossings counts as **not** come right |
| Checkerboard of the same day (T6) | the focal length of both boards, with their ranges | the crossing's is no further from the checkerboard's than today's corner's is |

- With fewer than 20 badly wrong pieces the camera + IMU recording decides nothing (too few), and this is said.
- Shown without a limit: how many corners and pictures are left out, and the correlation, both ways.
- Whether the step 2 recording **counts for the choice between the methods** is decided by the choice rule with today's corners alone. The crossing does not change that.
- These proofs hold for the rig's board, stated without margin, until the gap is measured better.

## A second reading of the managing session's three photos (written at 23:16, before I opened a photo or the script beside them)

A second reading, not a replacement: G is known by now, so mine cannot give the missing margin, whatever comes out. From the files' names I know what they should show: a small square with one, two and four tags' corners.

1. In every photo each junction of a small square and a tag of which at least 60 % of the square's side and an equal length of the tag's two edges are in view, is used. None is left out after it was measured; one that cannot be measured is listed with the reason.
2. The four straight edges at the junction (two of the tag, two of the square) are fitted from the places where the brightness passes the middle between the local black and white, taken only from 15 % to 60 % of the square's side away from the junction, so that the junction itself has no say. Each edge: a straight line, sub-pixel.
3. The corner of the tag and the corner of the square are where their two edges cross. The gap is the vector from one to the other, along the two directions of the board; positive if white lies between them.
4. The scale is the small square's own side in the photo, taken as 0.3 of the tag's side (from the board's file); no lens correction.
5. **The weak point:** bleeding or a wrong threshold moves all black edges by the same amount and looks like a gap (both corners move away from each other) or an overlap. So the reading is repeated with the threshold at 35 and 65 % between black and white; half of the difference is counted as uncertainty, beside the scatter of the junctions.
6. Given are: each junction, the mean, the scatter, and the change with the threshold, in mm. **If the total uncertainty is above 0.1 mm, my reading says nothing** against or for the managing session's.

### What I read (23:43; the owner's three photos, `e66_photo_gap.py`)

Seven junctions are in the photos. By rule 1 (60 % of the square's side on every edge) **four count**; at the other three one edge of the tag runs out of the photo after 48 to 59 %. Positive: white between square and tag.

| mm | Across | Down |
|---|---|---|
| Four that count: mean (from, to) | **-0.035** (-0.065 to -0.009) | **-0.010** (-0.071 to +0.037) |
| Scatter; change with the threshold (half) | 0.026; 0.033 | 0.049; 0.039 |
| **Uncertainty of one junction, both together** | **0.04** | **0.06** |
| The three that do not count, shown: mean | -0.022 | -0.052 |

- Every single value lies between -0.074 and +0.037 mm. **The small squares touch the tags, or overlap them by a few hundredths of a millimetre.** This agrees with the managing session's reading (0.0 +- 0.1 mm; means -0.02 and 0.00).
- My uncertainty is under the 0.1 mm at which the reading would have said nothing. It does **not** give the missing margin: it was made after G was known, and on the same photos. The board stays "may be stated, without margin".
- Not covered: lens distortion, the scale's change with perspective, and the rest of the board; the photos show three places.

## How it would be built (not built: T5 missed on 174713)

From reading the code. The managing session keeps this plan and does not act on it until a rule passes both the simulated test and T5.

- **Two fields of the board,** beside `edge_margin_px` and `separate_corners` (`src/targets`): `squares_touch` (board file: `squaresTouch`), default false, a person's statement that the program never sets; and `corner_search` (`cornerSearch`), `edges` (default) or `crossing`. `crossing` without the statement is refused with a clear error. Records without the fields read as false and `edges`.
- **Schema, decided by the managing session:** `mscal.task.v2` goes up to v3, with v2 still read, because an older program would silently ignore the statement. That `edge_margin_px` (d39675a) came without a new version is a place where the rule was not followed, not the rule.
- **Where:** one step in `AprilGridDetector::detect`, on the picture as it is before the black is thinned, so everything that uses the detector gets it. Whether the whole run goes back to `edges` is decided once, in `resolve_target`, from its sample of up to 20 pictures; it must then run also when the print is stated. The rule was tested on all pictures of a kind, not on 20: that needs its own check.
- **What a run says,** in `diagnostics.board_print` and in the "Board search" note: the search asked for, the one used, why it went back, how many corners and pictures were left out. For instance: "Corners read from the tags' edges, not from the crossings: only 62 % of them could be fitted (80 % needed)."
- **Must change with it:** `fit_blocks` relies on whole tags and compares the two board searches, so it keeps `edges`; `board_shape.cpp` groups corners by tag and is to be checked.
- **Collecting page:** same detector, but at half size for large pictures, and the print can change while it runs. It needs the same decision; if the run's differs, it has to be said. **The time per picture is measured before any live use.**
- **Versions:** a minor step for camera_intrinsics and its validator, camera_imu_rotation, camera_imu, gyro_attitude, lidar_camera. The validator's version makes stored results read as checked by an older one: **stop and tell the managing session first.**
- **Tests:** old records give the same corners bit for bit; `crossing` without the statement refused; a few small drawn kinds, one with motion blur; a board without squares goes back and says so; run and live search decide alike; left-out corners are counted.
- **Not in this step:** the default, the owner's settings, stored results, finding the gap by program, a mix of both corners, the Settings page. For that page the warning would be: "Only if the small squares touch the tags. With a gap of 1 mm the pictures are mostly still used, and the result gets worse."
