# The rule: do the boards' bends explain the gap between their focal lengths?

**Closed 2026-12-31, 18:36, before any run on a recording.** Nothing below changes afterwards. Before it: [the sides as measured](checkerboard_measured_result.md) left 33 px (12-24) and 44 px (12-11) between the two boards.

## Why

The owner laid a straight edge on a board (2026-12-31): "probably bent, can be taken into account, but I cannot describe how". Which board and which way is not known here. What the pictures say (stored results of 12-25) went to the managing session at 18:35, before the owner's description, and is held back from the owner.

## What is solved

- Research solve, **not the program**: `research/own_calib/bend.py`. Lens as in step 1 (fx, fy, middle, k1, k2, p1, p2).
- **Sides fixed as measured:** checkerboard 478 x 420, AprilGrid 494 on top, 496 at the other three.
- **Free: the bend only,** three numbers (along x, along y, twist; a smooth curve, no dents). On 12-25 eleven were free, eight of them in the plane.
- Error: from blocks of 10 s.

| | Recordings | Pictures |
|---|---|---|
| P | checkerboard 200117 (12-24, in use) and 12-11; AprilGrid 165905, 170211 (12-23) | those the program kept |
| A | the same | all; for 12-11 the 159 of 162 that are stored |

## Questions and limits

The gap is checkerboard minus the mean of the two AprilGrid recordings, both boards bent as found.

| | Question | Yes | No |
|---|---|---|---|
| **Q1** | **Does the gap close?** | at most 10 px in all four (P and A, 12-24 and 12-11) | on either day P stays above half of its gap with flat boards |
| Q2 | Does leaving out the worst fitting pictures (12-24) move the focal length less? | at most half of the shift with a flat board | more than 0.8 times |
| Q3 | Is the checkerboard's bend the same on both days (A)? | at most 0.15 mm apart (root mean square over the board, tilt taken off) | 0.25 mm or more |
| Q4a | Is the bend the same with k3 free as well? | the same limits, checkerboard on both days | |
| Q4b | Is the bend from pictures under 25 degrees of tilt the same as from those over it? | the same limits, both days; **open** if the two are further apart than 0.15 mm but a block error in either is over 0.25 mm | |

Between: open. 0.15 and 0.25 mm are the limits of B2 in [idea 6](own_lens_rule.md). **"The bend explains the gap" needs a yes in Q1 and Q3.**

- **B2 itself (two cameras, one board) cannot be asked again.** It was public data (TUM-VI), and nobody has measured that board. The rig has one camera. The rig's measured sides change nothing in it; it stays missed. Q3 is the nearest there is: one board, one camera, two days.

## Bent board or wrong lens

A bend belongs to the board, a lens error to the picture. Q4 asks for that, but only for errors of the kinds tried. **The straight edge is the only proof from outside.** For the checkerboard, seen from the printed side, both ends balanced:

- **The result stands** if the gap along the long side and along the diagonal with the largest gap lies on the side found here (middle or ends) and is at least half as large.
- **Refuted** if either is on the other side by more than 0.3 mm, or less than a quarter of what is found.
- Between: open. The AprilGrid's bend found so far is too small for this test.

Also shown: the focal length with 0.25 to 1.5 times the bend, so that the owner's number can be put in.

## Known beforehand

- With eleven numbers free the two days gave 2403 and 2375 px, 28 apart. **So a "no" in Q1 is expected.**
- **Made-up corners on the rig's real poses, run before this rule was closed** (known answer, 0.15 px of noise): the bend comes back within 0.02 mm. A bend like the one of 12-25 (hollow by 1.2 mm along the long side) taken as flat makes the focal length **11 px too long**, half of it 6. The gap would need about three to four times that bend.
- There a flat board with an unmodelled k3 of -0.1, or with steep pictures 0.3 px too large, did not look bent (at most 0.03 mm), and the second made the focal length 3 px too long all the same. Other errors of the lens or the corners were not tried.
