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
