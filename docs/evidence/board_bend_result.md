# Do the boards' bends explain the gap between their focal lengths? The result

Written 2026-12-31, 18:37. Rule: [board_bend_rule.md](board_bend_rule.md), committed 18:36:02 before the first run. Rig recordings, a **research solve, not the program**.

## In short

- **By the rule: open. "The bend explains the gap" is not shown.** Two of four gaps miss the limit of 10 px, by 1 and 2 px.
- **With the program's pictures most of the gap goes away:** from 33 to 3 px (12-24) and from 44 to 11 px (12-11). My expectation, a plain "no", was wrong. **With all pictures of 12-24 it does not shrink, it changes sign:** +12 to -12 px.
- **About 12 px of every step come from the AprilGrid's bend, which rests on little.** The checkerboard's bend alone closes 12-24 but only half of 12-11.
- **If the checkerboard's bend is real, the focal length in use (2410) is too long:** by 25 px with the program's pictures, by 11 to 33 px depending on which pictures count.
- With all pictures this largely repeats 12-25 (2399 and 2377 px, then 2403 and 2375). New are the effect on the program's own pictures, and that three bend numbers do what eleven did.

## The questions

| | Boards flat | Bend solved | By the rule |
|---|---|---|---|
| **Q1.** Gap, 12-24: the program's / all pictures | +33.3 / +11.8 px | **-3.3 / -12.0 px** | **Open** (10 px asked in all four) |
| Q1. Gap, 12-11: the same | +44.5 / +43.2 px | **+10.9 / +9.9 px** | |
| Q2. Leaving out the worst fitting pictures, 12-24 | +15.9 px | +11.5 px, 0.72 times | **Open** (0.5 asked) |
| Q3. The checkerboard's bend on the two days | | 0.19 mm apart | **Open** (0.15 asked, 0.25 is a no) |
| Q4a. The bend with k3 free as well | | the same within 0.001 mm | **Yes** |
| Q4b. The bend from pictures under against over 25 degrees | | 0.18 (12-24), 0.23 mm (12-11) | **Open** |

The gap in parts (*looked at afterwards, not in the rule*), the program's / all pictures:

| | Both flat | Only the checkerboard bent | Both bent |
|---|---|---|---|
| 12-24 | +33.3 / +11.8 px | +8.5 / -0.7 px | -3.3 / -12.0 px |
| 12-11 | +44.5 / +43.2 px | +22.6 / +21.3 px | +10.9 / +9.9 px |

## Focal lengths, (fx + fy) / 2

| Recording | Flat, the program's / all | Bend solved, the program's / all |
|---|---|---|
| Checkerboard 12-24 (**in use**) | 2410.0 ± 7 / 2389.5 ± 11 | **2385.3 ± 3** / 2377.0 ± 5 |
| Checkerboard 12-11 | 2421.2 ± 5 / 2420.9 ± 5 | 2399.4 ± 7 / 2399.0 ± 7 |
| AprilGrid 165905 | 2372.5 ± 2 / 2374.3 ± 2 | 2387.0 ± 2 / 2388.9 ± 1 |
| AprilGrid 170211 | 2381.0 ± 6 / 2381.1 ± 3 | 2390.2 ± 3 / 2389.2 ± 2 |

- The two AprilGrid recordings now agree within 3 px (8 before).
- On the checkerboard the misfit falls by a quarter to a third. **On the AprilGrid by less than 1 %,** though its bend moves the focal length by 8 to 15 px. So the AprilGrid's part rests on little.

## The bends found, for the straight edge

Seen from the printed side, both ends balanced, mm:

| Checkerboard, long side level | 12-24 | 12-11 |
|---|---|---|
| Long side | **1.1 to 1.2 in the middle** | 0.8 in the middle |
| Short side | 0.6 at the ends | 0.4 at the ends |
| Diagonal top right to bottom left | **1.6 in the middle** | 1.5 in the middle |
| Diagonal top left to bottom right | 0.4 to 0.6 at the ends | 0.7 at the ends |

| AprilGrid, tags 30 to 35 on top | 165905 | 170211 |
|---|---|---|
| Side to side | 0.6 at the ends | 0.3 to 0.4 at the ends |
| Top to bottom | 0.2 at the ends | 0.2 to 0.3 at the ends |
| Diagonal tag 0 to top right | 1.2 at the ends | 0.9 at the ends |
| The other diagonal | 0.5 at the ends | 0.2 to 0.3 at the ends |

**What the straight edge has to show on the checkerboard** (the rule, with the values of 12-24):

- **The result stands:** long side 0.6 mm or more *in the middle*, and that first diagonal 0.8 mm or more *in the middle*.
- **Refuted:** either under 0.3 or 0.4 mm, or a gap at the *ends* by more than 0.3 mm.
- Between: open.
- **It can settle the checkerboard's bend only.** It does not turn Q1 or Q3 into a yes, and says nothing about the AprilGrid's 12 px. For those: the AprilGrid's diagonal from tag 0 to the top right as well. That one is not judged by the rule.
- The AprilGrid's bends here are about twice those of 12-25 (0.2 to 0.4 and 0.5 to 0.6 mm), which went to the managing session before the trial. The earlier ones are the prediction the owner's words are compared with.
- For scale: 1 mm along the long side, with the rest of the shape in proportion, is about 23 px (12-24) to 27 px (12-11) with the program's pictures.

## Not explained

- **Mild and steep pictures of the checkerboard still give focal lengths 23 px apart,** and the other way round on the two days (steep minus mild: -23 on 12-24, +23 on 12-11). A smooth bend and this lens are not the whole story.
- The checkerboard's two days stay 14 px (the program's) and 22 px (all) apart, 11 and 31 before.
- The middle on 12-24, the program's pictures: 919 px. All other rows give 928 to 942.
- fx stays 0.12 % above fy on the checkerboard: at 478 mm the ruler's reading is about 0.6 mm too short for the pictures, as before.
- Q4 rules out k3 only. Other lens or corner errors that look like a bend are not ruled out.
- **B2 of idea 6** (two cameras, one public board) stays missed. The rig's sides have nothing to do with it.

## Faults

- The two AprilGrid runs were mixed up at first: 170211's pictures ran under the name 165905, and 170211 did not start. Found by comparing with the program's stored lens before judging. The label was put right, 165905 run anew, nothing else changed. Every AprilGrid number above is from after that.
- **My made-up check was read too widely.** It gave 11 px for such a bend, on the poses of all pictures, and all pictures did give 12. The rule then said the gap would need three to four times the bend. With the 36 pictures the program keeps the same bend is worth 25 px.

## What follows

- **Do not change the calibration in use now.** The result is open and there is no proof from outside.
- If the straight edge confirms the checkerboard's bend: record step 1 with a flat board, or have the bend solved or typed in. That is a later decision.
