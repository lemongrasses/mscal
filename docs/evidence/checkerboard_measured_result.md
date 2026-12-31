# Step 1 on the rig's checkerboard with the board as the owner measured it: the result

Written 2026-12-31, 18:22. Rule: [checkerboard_measured_rule.md](checkerboard_measured_rule.md), committed 18:19:06 before the first run. Rig recordings, a **research solve, not the program**.

## In short

- **With both boards as measured, the focal lengths stay apart: 33 px** (it was 36). The boards' side lengths are not the reason.
- **The checkerboard is too short on its long side, and that is why fx and fy differ.** Ruler: 2 mm. The pictures ask for about 1.4 mm. The ruler's reading allows both.
- **The calibration in use hardly moves:** the mean focal length by 3 px, less than its error of 7; fy alone by 8 px; the middle by 2 px.

## The questions

| | File 480 | Measured 478 | By the rule |
|---|---|---|---|
| Qa. Checkerboard minus AprilGrid, both as measured: the program's pictures / all pictures | +33.6 / +6.2 px (both files) | **+33.2 / +11.8 px** | **No** |
| Qb. Distance of the two middles | 30.2 px (AprilGrid as measured) | 28.2 px, 0.93 times | **No** |
| Qc1. fx against fy | 0.269 % | -0.137 %; +0.016 % at 478.75 | **Yes**, within the ruler's reading |
| Qc2. By which pictures count (KI-63) | 25.4 px | 20.5 px, 0.809 times | **No**, by a hair (limit 0.8) |
| Qd. Misfit against the file's board: P24, A24, A11 | | -3.2, -2.1, -2.9 % | **Yes** |

Against the AprilGrid's measured board, the checkerboard with its *file* is +36.4 / +10.2 px away. At 477 to 479 mm Qa stays between 31.8 and 34.8 px, so no reading of the ruler changes the answer.

**12-11, shown beside, not judged:** the gap is +47.4 / +45.0 px with both files and **+44.4 / +43.2 px** with both boards as measured.

Qc2 has two parts, and the board touches only the second:

| 12-24 | File | Measured 478 |
|---|---|---|
| Leaving out the worst fitting pictures, against all (L24 minus A24) | 15.6 px | 15.9 px |
| The program's 36 pictures against those that are left (P24 minus L24) | 9.7 px | 4.6 px |

## The calibration in use (200117), the program's pictures

| Long side | fx | fy | Middle | fx below fy | Misfit |
|---|---|---|---|---|---|
| 480 (file) | 2410.0 | 2416.5 | 913.9, 599.4 | 0.269 % | 0.2218 px |
| 478.5 | 2411.2 | 2410.4 | 915.7, 599.5 | -0.035 % | 0.2129 |
| **478 (measured)** | **2411.7** | **2408.4** | **916.2, 599.6** | -0.137 % | 0.2147 |
| 477.5 | 2412.2 | 2406.4 | 916.6, 599.6 | -0.239 % | 0.2187 |

Half a millimetre shorter: fx +0.5, fy -2.0, their mean -0.7 to -0.8 px; the middle 0.5 px. Error of the mean from blocks of 10 s: 7 px.

**Added 2026-12-31, 21:10: the program itself gives 2413.8 / 2410.5, middle 917.0, 602.9** (real recording, on the PC, not on the Jetson). The table
is for the 36 pictures the calibration in use was made from. With the measured board the program leaves out
one more of them (3464), by its limit of 3 times the median misfit. With a limit of 3.2, tried afterwards, it stays in, and the program gives
2411.7 / 2408.4, middle 916.1, 599.6, as the table. So one picture moves the focal length by 2 px and the middle by 3 px.

## What the pictures themselves ask for (looked at afterwards, not in the rule)

| | fx = fy at | Least misfit at |
|---|---|---|
| 12-24, the program's / all pictures | 478.67 / 478.56 mm | 478.63 / 478.69 mm |
| 12-11, the program's / with the held-out ones | 478.60 / 478.60 mm | 478.29 / 478.26 mm |

The misfit does not know that fx should equal fy, and finds nearly the same length. This speaks for **square pixels**, to about 0.1 %, and so for the AprilGrid's fx against fy having closed for the right reason. How sharp the least misfit is was not worked out, and the two rows of each day share pictures. 478.6 was the prediction (478.7), 0.6 mm from the ruler.

## Not explained

- **The gap between the two boards.** On 12-24 it is 33 px, and 12 px with all pictures, about one error (11). **On 12-11 it is 44 and 43 px:** there it does not hang on which pictures count.
- **The 16 px from leaving out the worst fitting pictures (KI-63).** With the program's rule the research solve leaves out about 200 of 3425, the steepest views. The measured sides change nothing in that.
- **The same board on two days:** 12-11 minus 12-24 is 11 px (the program's pictures) and 31 px (all), 14 and 39 with the file. That the lens stood the same on both days is not known.
- Not measured: slant and flatness. Pictures hinted at a bend of about 1 mm, and with a free shape the checkerboard came down to 2375 px on 12-24 (all pictures) but only to 2403 on 12-11. **So flatness is the next thing to measure, with the straight edge.** Whether it closes the gap is not shown.

## Checks and faults

- Control: file's board, the program's pictures: the program's result within 0.001 px, on both days.
- 12-11 with the held-out pictures stopped at first: a run stores no pose for them. The script now finds it (commit after the rule, no question or limit changed); all other runs had finished before.
- With about 200 pictures left out (row L24 of the rule): 2403.5 px with the file, 2405.4 measured, +25.8 and +27.7 to the AprilGrid. Which pictures are left out changes a little with the board (184 to 287), so its misfits are not compared.
- A11 is 159 of the 162 pictures with the board: the program had rejected 3, which the run does not store. The rule's "none left out" is not quite kept there.
- 194728 left out, as the rule says.

## A checkerboard with two square sizes in mscal: proposal, not built

**I would build it, small and without hurry.** It takes away the 0.27 % between fx and fy that this board puts into every recording, but it does **not** mend the focal length, and must not be announced as if it did. With the board and the lens as measured, step 2 would put the board about 0.3 % nearer, 9 mm at 2.5 m (*calculated*; what step 2 makes of it was not tried).

- **Description:** two sizes, along the columns and along the rows, in `targets::Checkerboard`. The owner types what the ruler says: long and short side between the outermost inner corners; the program divides.
- **Code:** `target.cpp` (corner places, outline, check, both readers), `board_shape.cpp` (extent), the board's picture and the board fields in the GUI. Kalibr's file already has `rowSpacingMeters` and `colSpacingMeters`; today unequal ones are refused. Corner search, steps 2 and 3 take the places from `object_point` and need no change of their own (*read in the code, not tried*).
- **Stored forms:** the board's description, inside task settings, runs and the live page's settings. **Their versions (task, run, workspace) go up**, with the old ones still read. AGENTS.md asks for it, and nothing less is safe: leaving out `square_size_m` stops an older engine, but an older GUI's board fields would put in 30 mm and could store it without a word (`widgets.cpp`, `set_value`), and would do the same with a new type name. Square boards keep their present fields.
- **Tests:** old form read and written unchanged; unequal sizes through file, store and back; a drawn board 478 x 420 gives the right lens.
- **Not in it:** trapezoid, bend, sets of boards.
