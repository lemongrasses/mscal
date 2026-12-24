# Koide's Ouster recording: what it may decide, written before any fit

Written 2026-12-24. Seen before writing: headers, intrinsics, the LiDAR's own motion (scan against scan), three small pictures. No fit of LiDAR to camera, no overlay. Data: CC BY 4.0, Kenji Koide, zenodo.7777354.

## It cannot decide the method

| Criterion of ADR-0010, section 7 (unchanged) | On this recording |
|---|---|
| Against a reference, 0.5° / 10 cm | **not testable,** there is no reference |
| Camera to camera, 0.3° / 5 cm | **not testable,** one camera |
| Two halves, 0.3° / 5 cm | testable: bag 1 against bag 2 |
| Wrong results put in that pass, at most 1 in 20 | only a count for information: without a reference we do not know that our own answer is right |
| Right results refused, at most 1 in 5 | **not testable,** needs a reference |

- **Standing places: 4,** two per bag, 18 and 20 cm and 11° apart. STANDING.md asked for 8 or more, really apart. With 5 places the halves refused 15 of 20 right results there. Here a half is one bag with 2 places.
- **So a refusal is the expected outcome, also if the method were right,** and it would not show whether the places are too few or the method fails.
- Between the stands the rig is moved by hand. Those pictures cannot be used as standing ones: picture and scan are on different clocks with an unknown offset (at 15°/s, 10 ms are 0.15°).

## What it can show

- Whether the methods run at all on a real 32-line Ouster and a real 5-megapixel camera while standing.
- Whether two recordings of the same rig, with nothing in common but the rig, give the same answer.
- A wide difference between the bags speaks against using the method with so few places. Agreement speaks for repeatability, not for being right: both bags share the intrinsics and any error of one way.

## The runs (only on the managing session's word)

- **Frames:** 4, one scan and one picture from the middle of each stand. NID and picture points as in the repo, no setting changed. The scans are not corrected for motion. Picture points: the pair of stands within each bag; no pair across the bags.
- **Start value:** no reference, so at least 8 points picked by hand in bag 1's first picture and scan, and a pose from them. It is written down and hashed before the first fit, and is not a result.
- **Per method:** all 4 places; bag 1; bag 2; four other starts (2°, 10 cm); five far starts (5°, 20 cm); near and far.
- **Refused** when: the bags differ by more than 0.3° or 5 cm; another start ends more than 0.3° or 5 cm away; near or far is "not known" (limits of the earlier lists); too few points.
- **Reported, not counted:** NID against picture points; the 72 put in, only if the own answer is not refused.

## What we will say, fixed now

| Outcome | Words |
|---|---|
| Any check refuses | "Refused on this recording; undecided whether the places are too few or the method fails" |
| All checks pass | "Not refused on this recording." **Not** "passed", and no accuracy is claimed |

In both cases: the verdict of stage C stays, KITTI's held-out drives stay closed, nothing goes into the product, and a recording of a standing rig with 10 or more places is still needed.

## Added before the first fit, 2026-12-24

- **Start value:** 11 points picked by hand (`picks.py`), a pose from them, off by 2 to 35 px. It is the start of the main fits; the far starts are 5° and 20 cm around it.
- **Left out:** a denser cloud from the moving part. Its LiDAR motion cannot be shown here to be good to 0.05° / 1 cm.
- **For information only, one run more of the picture points, "wide":** the search for a surface around a pixel reaches 61 px in place of 25 px. Reason, *calculated*: neighbouring rings are about 3° apart, about 75 px in this camera; 25 px was set on a camera of 600 px focal length,
  and the same angle here is 61 px. With 25 px the 8 nearest points may all lie on one ring, which the method rejects, so "too few points" is likely. "Wide" takes no part in the words above, whatever it gives, and no other value is tried.
- A method that gives no answer in one of the fits is "refused" and reported as "no answer".
- This file is closed with the first fit.
