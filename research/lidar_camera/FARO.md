# NID on a dense survey scan: one place, a pose made by hand

Written 2026-12-24 and closed before the first fit. **For information only.** The question: does NID work at all on a dense cloud? It decides whether "make the Ouster cloud dense by moving it, then NID" stays a route worth keeping beside the picture points.

## Data
Koide et al., one FARO scan (3 628 411 points with intensity, one station) and one picture, 3200 x 2400, with its lens values. Zenodo, Kenji Koide, CC BY 4.0. No camera pose comes with it. Nothing of it is in this repository, the picked points neither.

## The pose made by hand
- 20 points picked by eye in a drawing of the scan and in the picture with the lens distortion taken out: 7 crossings of wall joints, 6 ends of joints, 4 corners of a pillar, 2 plates, 1 socket. 24 were tried first; 7 of them were left out, 4 new ones tried and 3 of these kept (crossings), because the same thing could not be seen clearly in both. This was decided from the enlarged pictures; no pose had been fitted.
- The 3-D point is the ray of the drawing times the middle depth of the scan points around it. All lie 10 to 16 m away, so shift and turn are hard to tell apart; the check below shows how hard.
- 10 points give the pose (numbers 0 2 3 4 8 11 13 14 18 19), spread over the picture; the other 10 are held back.
- **How good the comparison is:** the distance in the picture at the held-back points, and the difference between this pose and one from the held-back half alone. If the two halves differ by more than 0.25 deg or 5 cm, the report says that the hand-made pose is too weak for a limit of 0.5 deg / 10 cm.
- No point is moved, dropped or added after the first fit.

## NID
- `nid.py` as it is, all settings unchanged, all points. The picture is made three times smaller (focal length 747 px), because the settings, in pixels, were made for pictures of about that focal length.
- Intensity equalised over the whole scan: one laser.
- 20 starts, each 2 deg and 10 cm away from the hand-made pose, directions at random, seed (24, i).
- **Counts as back:** within 0.5 deg and 10 cm of the hand-made pose. The shift is the distance between the two camera places.
- Information: one more fit from the hand-made pose itself; NID's value there and at each end.

## What may be said
It is one place and a comparison made by hand, so it gives **no verdict on the method**. The report says only "NID came back to the hand-made pose from n of 20 starts on a dense scan", and how far off. Nothing is changed and run again afterwards.
