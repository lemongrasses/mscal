# Picture points, version 2: the surface follows the rings

Written 2026-12-24 and closed before the first run. The part down to "Cost" is the draft as the managing session accepted it (sha256 dba421a07bad6d243c4469ee3d43ffbfb24af39683fe05308f9bd647baae24e2), except this heading. The last part was added before closing.

## What changes, what stays
- **Now:** the 8 LiDAR points nearest to a pixel, within 25 px.
- **Version 2:** points from the **three rings nearest to the pixel**, at least one above and one below it; from each ring the 4 points nearest sideways. No pixel number is left. Reach: 2 ring spacings up or down; sideways 1 ring spacing or 3 columns, whichever is more. Fewer than three rings: no surface there.
- Why three: two pieces of parallel rings always lie in one plane, also when they are on two different things (kerb and road). Only a third ring can show that it is one flat surface.
- **Stays:** the flatness, one-ring and edge-on limits, hidden points, matches, registration, weights, scales, all checks and their limits.

## Where the numbers come from
- Fixed before Koide's result: 8 points / 25 px, all limits, "one ring is not a surface", and the calculation that 25 px is too short there (75 px between rings).
- After it: the wish for a version 2 and the three-ring rule. The numbers 3 rings and 4 points come from geometry (3 rings to test a plane, 4 points for a direction along a ring), not from trying. Known from Koide's result: "wide" had only 10 far points and its bags differ by 2.10 / 13.2.
- Koide's recording is not used to choose anything and is not run again: it cannot judge.

## Rings in the rig's picture (calculated: 1920 x 1200, 2400 px, 43.6 x 28.1 deg, level, 1024 columns)
| | Between rings | Rings in the picture | Gap at 10 m | Points within 25 px now (8 needed) |
|---|---|---|---|---|
| OS0-32 | 122 px | 10 | 51 cm | 1 |
| OS0-64 | 60 px | 20 | 25 cm | 2 |
| OS0-128 | 30 px | 40 | 12 cm | 4 to 5 |
| OS1-32 | 61 px | 20 | 25 cm | 2 |
| OS1-64 | 30 px | 40 | 12 cm | 4 to 5 |
| OS1-128 | 15 px | 80 | 6 cm | 9 |
Rings that hit only sky count for nothing, so the useful number is smaller. OS2 is left out unless the owner has one.
Three rings of an OS0-32 span about 1 m at 10 m: only large walls and the ground will do. **I expect it to fail there.**

## Step 1: synthetic, in this geometry, before any real data
- 10 standing places (as in STANDING.md, x 1), seeds 1 to 10, the six LiDARs above, version 1 and 2: 120 runs.
- Version 2 again with LiDAR motion errors of 0.02 deg / 0.5 cm and 0.05 deg / 1 cm: 120 runs.
- The four scenes that must be refused, OS0-32 and OS1-128, seeds 1 to 4, version 2: 32 runs.
- The old 600 px scenes with five places and moving, version 2: 24 runs.
- First: does the scene's texture still have detail at 2400 px? If not it is made finer and said so.
- **Passes, per LiDAR:** right (0.5 deg / 10 cm) in at least 9 of 10 and at least 8 of those accepted, without added motion error; no wrong result accepted anywhere; all must-be-refused scenes refused; the old scenes 24 of 24 right.
- A LiDAR that misses is named "not for this LiDAR". If none passes, or a wrong one is accepted: stop, no KITTI.

## Step 2: KITTI 0005 and 0035, only after step 1
- The 68 fits of run c, corrected reader, version 2, once. **Rule unchanged:** whole drive, left, within 0.5 deg and 10 cm on BOTH; otherwise it stops. Meeting it does not open the held-out drives; that stays the manager's word.
- It is the third look at these two drives. KITTI's rings are about 7 px apart, so the ring spacing is not KITTI's problem: **I do not expect the miss on 0035 to go away.**

## Cost
PC on 8 threads: step 1 about 1.5 to 2.5 h (estimate from the standing runs, larger pictures), step 2 about 10 min (measured before: 9). One suite if it is committed, about 6 min.

## Added before closing

- **Code:** `surface_rings.py` (version 2; `surface.py` is version 1, unchanged, both selectable) and `rings_synth.py`. It ran once on seed 11, OS1-64, to find faults; seed 11 goes into no table and no setting was changed after it. That one was right, so I know that OS1-64 can work.
- **"Nearest" is literal:** the three nearest rings, within the reach; if all three lie on one side of the pixel there is no surface. "Sideways" is along the picture's rows, so camera and LiDAR must stand about level to each other.
- **The scene is not changed.** At 2400 px it gives 366 to 625 matches per pair of pictures, at 600 px 308 to 666 (seed 11).
- **Accepted** = none of the four checks of PICTURE_POINTS.md refuses: too little; halves (places 1-5 against 6-10; 0.3 deg / 5 cm); four other starts (0.3 deg / 5 cm); near and far (200 usable points on each side of 10 m). STANDING.md had used the halves only.
- **"No wrong result accepted"** counts every run, also those with motion errors.
- **For the question where to stand, information only:** rings that carry a surface, per place; how far the usable points are and what they lie on (ground, walls, things); and four more fits that may use only the ground, all but the ground, all but the walls, only the things.
- Order: OS1, then OS0 with the scenes to refuse and the old scenes.
- **Step 2** runs only if step 1 passes for at least one LiDAR. On KITTI two ring spacings are about 14 px, less than the 25 px of version 1, so the look asks whether version 2 still meets on 0005 what version 1 met. Both versions are reported side by side.
  Whatever comes out: nothing is changed afterwards, the held-out drives stay closed, stage C's verdict stays, nothing goes into the product. If version 2 is worse there: "version 2 for sparse rings only, not shown on real data".
- A version 3 would need a new list.
