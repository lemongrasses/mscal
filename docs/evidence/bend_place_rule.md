# The rule: does what looks like a bent checkerboard go with the board, or with the place in the picture?

**Closed 2027-01-01, 05:03, before any fault was made up and before any bend by groups was solved.** Nothing below changes afterwards. Before it: [the bend is refuted](board_bend_result.md), and the pictures ask for a hollow board all the same.
The owner, asked: "試試看吧 有想法的話，不行也有個依據。" (try it; if it does not work, that is a basis too). Research solve, **not the program**: `research/own_calib/place.py`.

**Run before:** one test of the script. Two different bends put on 12-24's poses without noise came back exactly.
**Looked at before:** where the board is, how far and how steep, on 12-24. No bend by groups. Known: by tilt the bends were 0.18 mm (12-24) and 0.23 mm (12-11) apart. **I expect "open".**

## What is solved

- One common lens (fx, fy, middle, k1, k2, p1, p2), every picture's pose, and **two bends** of three numbers. Sides as measured, 478 x 420.
- 12-24, all stored pictures, without those that fit worst by the program's rule (about 3270 stay). 12-11 the same way with its about 155, **shown beside, it decides nothing**.
- **Split 1, by place:** distance of the board's middle from the middle of the picture, at the median.
- **Split 2, by distance** from camera to board, at the median. The one further look that was allowed.
- In both, the larger group of each 5 degrees of tilt (all over 60 as one) is thinned evenly in time until the two are equal. That costs a bit over a third of the pictures.
- **Seen already:** by distance, the far half has no picture over 30 degrees and 7 between 25 and 30. So split 2 has almost no steep views. By place, the far half has 40 over 30 degrees.
- Two bends are compared over the board with the tilt taken off, root mean square, as in the rule before. The bend found has a size of about 0.5 mm that way, not 1.
- Error: from blocks of 10 s.
- The worst pictures are left out by a solve with **one** bend. That leans towards "alike".

## The answers

| | Condition |
|---|---|
| **Open**, asked first | the block error of either bend is over 0.15 mm |
| **Different** | otherwise, 0.25 mm or more apart |
| **Alike** | otherwise, at most 0.15 mm apart |
| **Open** | otherwise |

## Step 1: can the trial tell anything? Made-up corners, 12-24's poses

Each fault is put on a **flat** board, as small as gives the bend found. Then it is solved once at that size, without noise.
It **can look like the bend** if its bend is within 0.25 mm of the one found **and** it leaves no more misfit than the real corners do. Otherwise it is out as the only cause (calculated), and it does not count below.

| | Fault | Has to come out, split 1 | Split 2 |
|---|---|---|---|
| – | no fault, flat board | alike | alike |
| a | lens or sensor askew (8 numbers: terms of second and fourth order without symmetry) | different | shown |
| a2 | any smooth error by place in the picture (24 numbers, second to fourth order) | different | shown |
| b | rays not through one point (2 numbers) | shown | different |
| c | distortion that changes with distance (2 numbers) | shown | different |
| e | the refining window: a pull along the change of scale, by the window's size (1 number) | alike | shown |
| f | uneven print: third order in the plane (8 numbers) | alike | alike |
| g | a real bend, as control | alike | alike |

- Blur (d) is not made up: I have no model for it that would not be my own guess.
- Noise: what the solve with one bend leaves over on the real pictures, each 10 s with a sign by chance. Ten draws. So this step uses the real one-bend result, but no split of it.
- **A split can tell** if the right answer comes in at least 8 of 10 draws for no fault, for g **and** for each fault with an answer in its column that can look like it, with at least one "different" among them.
  **If not, that split is not run on the real corners.** That is the result then.
- If neither a nor a2 can look like the bend, split 1 is not run: a smooth lens error by place is then out as the only cause (calculated).

## Step 2: the real corners, only for a split that can tell

**Above the table:** an answer rules out a fault only if that fault gave the **opposite** answer in at least 8 of 10 draws in step 1. Every other fault stays possible, whatever the table says.

| | Different | Alike |
|---|---|---|
| **By place** | an error of the lens that depends on the place in the picture. (e), (f) and a bend are out as the only cause | no such error as the main cause. Left: window, blur, print, or (b), (c) |
| **By distance** | not the print and not a bend. (b) or (c), or an error that is fixed in pixels, which looks larger in mm from farther away | print, or something else that goes with the board |

- "Open" says nothing about any candidate.
- No answer changes the calibration in use, or says which focal length is right.
