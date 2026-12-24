# The test for hidden points, new version (KI-45)

Written 2026-12-24 and closed before the first counted run. Accepted by the managing session with the limits below. Synthetic only; KITTI is not run without its word.

## What changes
- **Old** (`visible()` in `nid.py`, stays selectable): a point is dropped when it lies clearly behind the nearest point in the cells of 8 px around it. Ground seen at a flat angle hides itself.
- **New** (`hidden_rings.py`): neighbouring returns of the LiDAR (next column on the ring, next ring in the column) are joined to triangles. A point is dropped when a triangle lies in front of it on the camera's line of sight, by more than the same margin (3 % and 10 cm).
- One new number: neighbours are not joined when the line between them runs within **2 deg** of the beam. From geometry: ground seen from 1.8 m height is that flat only beyond about 50 m. No second value is tried.
- **At a jump the surface in front goes on for one ring spacing, sideways for one column,** because its true edge lies somewhere in that gap. It goes on in its own slope. Not beyond the first and last ring. Added before closing, see below.
- One empty column on a ring is bridged, no empty ring.
- Known weak points: a thin post between two rings hides nothing; at small jumps a surface is joined that is not there.
- Everything else stays: surfaces, matches, registration, scales, checks.

## Step 1: against the truth
- `hidden_truth.py`, table and verdict `hidden_table.py`. Seeds 21 to 30, ten places each, at the known mounting. Cameras: 600 px (1280 x 720) and 2400 px (1920 x 1200). OS1 with 32, 64, 128 lines, OS0 with 64, 128.
- **Truth:** a ray from the camera to the point through the scene itself. Hidden: something else is in front by more than the margin. So a point hidden by less counts as visible.
- **Edge:** a neighbour in the grid lies on another thing and is nearer or farther by more than the margin, or gives no return. Edge points are counted on their own, not under ground, wall or things.
- **Passes if, for every LiDAR and at both cameras:**
  - visible ground and visible wall dropped: at most 5 % in each of 0-5, 5-10, 10-20, 20-40 m
  - visible edge points dropped: at most 20 %, 0 to 40 m together
  - hidden points passed: at most 10 %
  - the share of the ground kept with the rig's camera and an OS1 does not fall, per line count (hidden ground is counted too)
- Reported, not judged: the old test's figures in every band, and what share of the points that pass is truly hidden
- A row with fewer than 200 points is shown, not judged. Things are shown, not judged.
- If it misses: stop, KI-45 stays open.

## Changed before closing, 2026-12-24

- **The design without the longer surface was tried on seed 11** (in no table): visible points dropped 0.0 to 0.1 %, hidden points passed 35 to 72 %. The points that got through lay within about one spacing of the last return. The managing session was asked and allowed the addition, with one try on seed 11.
- **Taken out by the managing session's decision:** the clause "hidden points passed not more than 2 percentage points above the old test". The old test passes 0 % in places because it drops nearly everything, which is the fault under repair, so the clause compared against the defect. The session had seen the trial numbers of the design without the addition by then, and asked instead of changing it.
- **The one try with the addition, seed 11:** visible ground dropped 0.6 to 2.6 %, wall 0.2 to 2.3 %, edges 7.5 to 11.6 %. Hidden points passed 0.0 to 1.2 % with 64 and 128 lines over 45 deg and 128 over 90 deg; 9.1 to 9.2 % (600 px) and **16.5 to 16.7 % (2400 px)** with OS1-32 and OS0-64, over the limit. The ground kept by the rig's camera went from 98.4 / 97.5 / 89.7 to **92.6 / 94.4** / 94.9 % for OS1-32 / 64 / 128.
- **So I expect step 1 to miss.** Why the sparse LiDARs let more through: their rings are 1.4 deg apart, and at that distance the 2 deg rule still joins a jump of several metres (4.4 to 8.4 m in one case looked at), so no edge is seen there. That is the design, not a coding fault. The 2 deg stay.

## Step 2: the synthetic fits again, only if step 1 passes
- `hidden_fits.py`: the scenes to refuse (32 runs), the old 600 px scenes (24), OS1 without added motion error for versions 1 and 2 of the picture points (60), all with the new test.
- Passes if: all 32 refused; no wrong result accepted anywhere; the old scenes 24 of 24 right; no LiDAR that works now stops working (right in at least 9 of 10 and at least 8 accepted: version 1 with OS1-128, version 2 with OS1-32, 64, 128).
- One fit is timed first.

## What stays, whatever comes out
Earlier results stay as written, stage C's verdict stays, the held-out drives stay closed, nothing goes into the product.
