# The rule: step 1 on the rig's checkerboard with the board as the owner measured it

**Closed 2026-12-31, 18:19, before any run.** Nothing below is changed after the first run; results get their own file. Before it: [the AprilGrid](aprilgrid_measured_result.md).

## The measurement (owner, 2026-12-31)

Between the outermost inner corners: long side **478 mm**, short side **420 mm**, "symmetric". Nominal 480 x 420. Whole millimetres; how many readings is not known. "Symmetric" is read as: no trapezoid (the managing session's reading).
The owner did not know the prediction. Prediction: long side 1.3 mm short against the short one, 0.7 mm or more = yes. **2 mm: yes.**

- With half a millimetre on each side it is about 1 to 3 mm short. 2 mm is 0.42 %, more than the 0.27 % between fx and fy.
- Not measured: diagonals, flatness. Assumed: straight lines, evenly spaced corners.

## Boards (long side; the short side stays 420)

**file** 480; **measured** 478; for the ruler 477, 477.5, 478.5, 479; 478.7 (what was predicted). A short side read wrong by 0.5 mm does the same as a long side wrong by 0.57, apart from the size.

## Recordings and solve

The research solve of the AprilGrid's trial (`research/own_calib/measured_board.py`), **not the program**. Same control: file's board, the program's pictures, the program's result within 0.5 px, else nothing counts.

| Name | Recording | Pictures |
|---|---|---|
| **P24** | 200117 of 12-24, **the calibration in use** | the 36 the program kept |
| A24 | the same | all with the board, none left out |
| L24 | the same | all, then once more without those over 3 times the middle misfit (the program's rule) |
| P11 | 12-11, adopted 12-16 | the 127 the program kept |
| A11 | the same | those and the held-out ones, none left out |

194728 of 12-24 is left out: it gave 2644 px, no usable calibration, known before. AprilGrid with its measured board, from the trial before: 2376.8 px (P) and 2377.7 px (A), middle 939.4, 615.5 (P).
Focal length: (fx + fy) / 2.

## Questions and limits

| | Question | Yes | No |
|---|---|---|---|
| **Qa** | With both boards as measured, do the two boards' focal lengths meet? P24 against the AprilGrid's P | at most 10 px apart, and A24 against A at most 10 px too | P more than 24 px apart |
| Qb | Does the middle of the calibration in use come to the AprilGrid's (P24, distance in the picture)? | at most half of the distance with the file's board | more than 0.8 times |
| Qc1 | Does fx against fy close? P24 | at most 0.05 % with a long side between 477.25 and 478.75 mm (both sides' reading error, together) | more than 0.10 % over that whole range |
| Qc2 | Does it matter less which pictures count (KI-63)? P24 minus A24 | at most half of the file's difference | more than 0.8 times |
| Qd | Do the pictures fit better? P24, A24 and A11 | misfit lower than with the file in all three | not lower in two or more |

Between: open. **"The boards explain why the two focal lengths differ" needs a yes in Qa.** P11 and A11 are shown beside; they decide only Qd.

## Known when the limits were set

- **Expected for Qa: no.** On the AprilGrid a width 0.2 % smaller moved the mean by 2 to 5 px; twice that is not 36.
- Qc1 follows from the arithmetic almost alone. At 478 mm fx should come out about 0.15 % above fy.
- With its shape left free the checkerboard gave 2375 to 2376 px (all pictures, 12-24) and 2403 (12-11), and was bent by about 1 mm (KI-63).
- P24 has an error of about 7.5 px and A24 of 13 px from blocks of 10 s. **So 10 px in Qa is about one error.**
