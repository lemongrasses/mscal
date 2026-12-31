# Step 1 on the rig's AprilGrid with the board as the owner measured it: the result

Written 2026-12-31, 17:57. Rule: [aprilgrid_measured_rule.md](aprilgrid_measured_rule.md), committed 17:54:00 before the first run. Rig recordings, a **research solve, not the program**.
With the file's board it gives the program's own numbers within 0.001 px on all three of its runs.

## In short

- **The board is a trapezoid, and step 1 feels it.** The middle of the picture moves by about 40 px. The shape accounts for the 0.2 % between fx and fy *if the camera's pixels are square*; the checkerboard speaks for that since ([measured the same evening](checkerboard_measured_result.md)).
- **It does not explain the focal length.** That scatters as before, and stays as far from the checkerboard's as before.
- By the rule, "the measured board explains step 1's scatter" is **not shown**: one of the three questions it needs is open.

## The measurement

Bottom minus top **+2 mm**, read two or three times (owner). The board was standing and the bottom is the wider side (two sentences of the owner, 2026-12-31). In the recordings the row of tags 30 to 35 was at the top (accelerometer). So the
owner's top is that row, and the condition in the rule is met. The prediction of 2026-12-25 was +1.6 to +1.7 mm; its rule says **yes**. Left minus right: 0 to +0.5 mm, predicted 0 within 0.2 to 0.3.

## The five questions

| | File | Measured | Measured, right 495.5 | By the rule |
|---|---|---|---|---|
| Q1. 1 - fx/fy, 165905 and 170211 | 0.199, 0.206 % | **-0.009, -0.002 %** | 0.035, 0.034 % | **Yes** |
| Q2. Middle, scatter over five recordings | 5.8 px | 3.4 px (0.58 times) | 4.7 px (0.80 times) | **Open** (yes: 0.5) |
| Q3. Focal length, scatter over five recordings | 17.4 px | 19.7 px (1.13 times) | 18.5 px (1.06 times) | **No** |
| Q4. AprilGrid minus checkerboard: the program's pictures / all pictures | -33.6 / -6.2 px | -36.5 / -10.2 px | -36.8 / -11.1 px | **No** |
| Q5. Misfit, all five | 0.7610 px | 0.7560 px, lower in all five | 0.7583 px, lower in all five | **Yes**; upside down 0.7709, higher in all five |

- **Q3 beside its noise:** the single focal lengths have errors of 2 to 21 px (blocks of 10 s), so part of that scatter is noise.
- **The two real step 1 recordings move apart,** not together. That is about 1.4 of their joint errors: no proof of harm, certainly no gain.

  | (fx + fy) / 2 | 165905 | 170211 | Apart |
  |---|---|---|---|
  | The program's pictures: file / measured | 2379.1 / 2372.5 | 2380.1 / 2381.0 | 1.0 / 8.5 px |
  | All pictures: file / measured | 2382.0 / 2374.3 | 2381.4 / 2381.1 | 0.6 / 6.8 px |

- **Q5 is mostly the width.** A board only narrower, without the slope, gives 0.7569: about four fifths of the gain. The ruler proves the trapezoid; the pictures support its direction (upside down is clearly worse) and only weakly its size.

"Print" (495 square) gives the file's lens exactly: pictures do not show a board's size.

## What the ruler's error does

| Bottom minus top | 1 - fx/fy | Middle, up/down (mean of five) | Misfit |
|---|---|---|---|
| 0 (file) | 0.20 % | 572 px | 0.7610 px |
| 1 mm | 0.10 % | 592 | 0.7558 |
| 1.5 mm | 0.05 % | 602 | **0.7552** |
| **2 mm** | -0.01 % | **612** | 0.7560 |
| 2.5 mm | -0.05 % | 621 | 0.7581 |
| 3 mm | -0.10 % | 631 | 0.7616 |

- **One millimetre moves the middle by 20 px.** With 0.5 mm of doubt it is known to about 10 px, no better.
- **Sideways:** half a millimetre on the right side moves the middle by 3 to 10 px across, and takes Q2 from 0.58 to 0.80, the edge of a no.
- The pictures fit best at 1 to 1.5 mm, a little under the ruler; the differences are small.
- **Q1 alone says nothing about the trapezoid:** a board 495 wide and 496 high closes fx and fy as well (0.010, 0.018 %). The middle does not move with it (573 px). It takes the slope of the sides.

## What this means

- **The calibration in use since 12-24 is not from this board** but from the checkerboard (200117: 2410.0, 2416.5; middle 914, 599), which nobody has measured. So the checkerboard is the board to measure now. (Done the same evening: [result](checkerboard_measured_result.md).)
- **The calibration before it (170211, in use from 12-23 to 12-24)** has its middle at 937, 581 px; with the measured board 938, 617. 36 px are about 0.9 degrees up or down (*calculated*). The sideways term p1 goes from -26 to +2 (times 10⁻⁴), so it was probably false.
  That 612 to 617 is right is not shown. The checkerboard gives 616 with all pictures, 599 with the program's own.
- **The focal length:** 2379.6 px, the mean of the program's two runs, becomes 2376.8 with the measured board. The mean hardly moves; the two move apart (above).

## A claim of mine to limit

On 12-25 I told the managing session that "most of step 1's scatter on the rig comes from the boards, not from the lens". After this trial: **not shown for the focal length, open for the middle.**

## What stays unexplained

- **The checkerboard has the same 0.27 % between fx and fy** (0.29 % with all pictures), and nobody has measured that board. Either it is off as well, or the camera or the model is, and the AprilGrid closes by chance.
  **Prediction, before anyone measures:** between its outermost inner corners (nominal 480 x 420 mm) the long side is **1.3 mm short** against the short side (478.7 with 420.0). 0.7 mm or more: the board explains it. 0.3 mm or less, or too long: it does not, and Q1 is worth less. Between: open.
- The focal length's scatter: 2331 to 2381 px over the five recordings. The three step 2 recordings, made for another purpose, lie lower (2331 to 2356) than the two of step 1 (2374, 2381).
- The checkerboard's 2413 against 2388 px by which pictures count (KI-63).
- Most of the AprilGrid's misfit: 0.57 px in the program's pictures against 0.22 on the checkerboard. The shape takes away 1 %.
- The board's slant (diagonals not measured) and whether it is flat now.

## If mscal were to take such a board (proposal, nothing built)

**Recommendation: do not build it now.** The focal length does not gain, and the middle becomes only as good as the ruler: 20 px for each millimetre. A true board is worth more: stiff plate, both widths, both heights and both diagonals within 0.3 mm. Until then the ruler shows which boards to avoid.

If it is wanted all the same:

- **To give:** four sides **and two diagonals**; four sides leave the slant open. Not a table of 144 corners: nobody can measure it better with a ruler.
- **To change:** the target's description (YAML, JSON, one optional field), its corner positions and outline (`target.cpp`), the board shape check and the flattened tag spacing search in step 1, the GUI's board fields and picture, and what a run says about its board. A new version of the stored form, with the old one still read.
- **Size:** small in code, about five source files; the larger part is tests and the rule for judging it. A second board description is also a new way to enter something wrong: upside down it is worse than no measurement.
- **Cheaper, and useful for every board:** a hint in step 1 when fx and fy differ by more than about 0.1 %: "measure the board's sides". Not tested on enough recordings.
