# The rule: step 1 on the rig's AprilGrid with the board as the owner measured it

**Closed 2026-12-31, 17:54, before any run.** Nothing below is changed after the first run; results get their own file.

## The measurement (owner, 2026-12-31, ruler, whole millimetres)

Top 494 mm, bottom, left and right 496 mm; "the right side may be 495.5"; top and bottom read two or three times, 2 mm apart each time. The doubt of that 2 mm is taken as 0.5 mm (the managing session's estimate, not the owner's).
**Condition:** the owner's top is the row of tags 30 to 35. In the recordings that row was at the top (by gravity). That the board stood the same way up when measured is not confirmed yet.

- By the rule of 2026-12-25 ([own_lens_rule.md](own_lens_rule.md), D: 0.8 mm or more = yes) the reading is a **yes**, under that condition. Predicted: 1.6 to 1.7 mm.
- **Assumed, not measured:** four sides do not fix the shape. The two diagonals were not read, so the slant is unknown; here the board is symmetric about its middle line. Corners in between: straight lines, evenly spaced. Flat.

## Boards

| Name | Bottom, top, left, right (mm) | Why |
|---|---|---|
| file | 496, 496, 496, 496 | as in the file |
| print | 495, 495, 495, 495 | the standard print. The same lens to the last digit is expected: pictures do not show the size |
| **measured** | 496, 494, 496, 496 | the owner's numbers |
| **measured, right 495.5** | 496, 494, 496, 495.5 | the owner's second sentence |
| 1, 1.5, 2.5, 3 mm | 496, 496 minus that, 496, 496 | what the reading's error does |
| **upside down** | 494, 496, 496, 496 | the control: if the owner's top was the other row |
| only narrower | 495, 495, 496, 496 | shows which part comes from the width alone |

## Recordings and solve

A research solve (`research/own_calib/measured_board.py`), **not the program**: mscal cannot take such a board. The program's lens (fx, fy, middle, k1, k2, p1, p2), every corner counting alike. Control: with the file's board and the program's own pictures it must give the program's result within 0.5 px, else nothing counts.

- **P, the program's own pictures:** 170211 (the owner's run), 165905 (0.2.0~rc1).
- **A, all pictures of the stored corners:** 165905, 170211, 174713 (12-23), 203607, 204223 (12-24). Step 2 recordings serve as further pictures of the board. 170834 is left out: weak, known before.
- **Checkerboard, unchanged in every line:** 200117 (12-24), P and A.

## Questions and limits

| | Question | Yes | No |
|---|---|---|---|
| Q1 | Does fx against fy close? P, both recordings | 1 - fx/fy at most 0.05 % in both, with either of the two measured boards | more than 0.10 % in either, with both of them |
| Q2 | Does the middle of the picture scatter less? A, five recordings, across and up/down pooled | at most 0.5 times the file's scatter | more than 0.8 times |
| Q3 | Does the focal length scatter less? A, five recordings, (fx + fy) / 2 | at most 0.5 times | more than 0.8 times |
| Q4 | Does the AprilGrid's focal length come to the checkerboard's? Mean of 165905 and 170211 against 200117 | the gap at most half of the file's, P and A | more than 0.8 times, in either |
| Q5 | Do the pictures fit the measured board better, and which way up? A | misfit (over all five) lower than with the file, and higher upside down than with the file | not lower, or upside down fits as well |

Between yes and no: open. **"The measured board explains step 1's scatter" needs yes for Q1, Q2 and Q5.** A no in any of them: it does not.

## Known when the limits were set

- **The checkerboard shows the same difference between fx and fy:** 0.27 % (200117: 2410.0 and 2416.5) and 0.21 to 0.30 % on 12-11, against 0.20 % with the AprilGrid. So a yes in Q1 can mean "square pixels, and both boards are off", or chance. **It does not show that the camera has square pixels.**
- With the board's shape left free, these recordings gave a trapezoid of 1.6 to 1.7 mm and a width 0.20 to 0.22 % under the height (2026-12-25). So yes in Q1, Q2 and Q5 is expected; the ruler is new, the pictures are not. Middles then repeated within 4 px, with sideways terms left out of the lens; here they stay in.
- Expected for Q4: **no**. A board's shape changes the mean of fx and fy little; the shape-free lens gave 2393 px, the checkerboard 2376 to 2413 by model and pictures.
- Arithmetic: the mean width 495 against 496 is 0.20 %, so the Q1 yes follows from the four numbers almost alone.
