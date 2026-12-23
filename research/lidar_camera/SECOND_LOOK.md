# Second look on building drives, after a correction of the reader; the verdict of 12-24 is not changed by it

Written 2026-12-24, after the results of runs b and c, before this one ran. Public data against KITTI's reference, building only.

**The one change: the scans are not untwisted.** KITTI's points are already corrected for the car's motion, so `kitti.py` had done it a second time. Evidence (`seam.py`, no calibration in it): a scan held as measured must jump by speed × turn time, here 38 to 65 cm,
where it begins and ends. Looked for every 15° around the car, the median jump is 0.0 to 0.3 cm at every line with at least 30 places (23 of 24 lines on 0005, 24 of 24 on 0035).

- `second_look.py` runs the scripts of runs b and c as they are (`kitti_run.py b`, `surface_kitti.py`), with that change in the reader and nothing else. Lists, scans, starts, limits and rule: STAGE_C.md and PICTURE_POINTS.md.
- **What is known beforehand:** the whole-drive results, because the control "not untwisted" was this reading: NID 7.42° / 396.0 cm (0005) and 0.38° / 7.6 cm (0035); picture points 0.17° / 2.8 cm and 0.17° / 16.6 cm. So neither method is inside on both, and the verdict stays.
  They must come out the same again; that is the check of this script.
- New are the right camera, halves, stretches, far starts, turns, "car's motion" and "late" (all points moved by the car's motion in 17 ms).
- The fit called "not untwisted" is now the same as the main one. It is left in and counted nowhere.
- It is a second look at the same data: better numbers here are no new evidence that a method is good.
