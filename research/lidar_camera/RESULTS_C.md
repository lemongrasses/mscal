# Stage C, runs a and b: results (public data against KITTI's reference, building only, NID alone)

Run 2026-12-24, 01:49 to 01:57, by the lists in STAGE_C.md, written before the runs. Errors are degrees / centimetres from KITTI's own reference. Numbers and drive names only; nothing of KITTI's data is stored here.

## Verdict

**NID misses the rule (0.5° and 10 cm for the whole drive, left camera) on both drives.** A miss stays a miss, also the narrow one. The second method (picture points) had not been tried at this point. The held-out drives stay closed.

| Whole drive, left camera | 0005 | 0035 |
|---|---|---|
| **The rule** | **3.54 / 56.4, missed** | **0.51 / 13.3, missed** |

## Correction of 2026-12-24, after run c: the scans had been corrected twice

**What was wrong.** STAGE_C.md and `kitti.py` "untwist" every scan with the car's own motion. KITTI's `_extract` points are already corrected for it, so runs a and b did it a second time (without effect where the car stands, as in the board room).
**Evidence:** `seam.py`, no calibration in it. A scan held as measured must jump by speed × turn time, 38 to 65 cm here, where it begins and ends. Looked for every 15°, the median jump is at most 0.3 cm at every line with at least 30 places (23 of 24 lines on 0005, 24 of 24 on 0035).
**What is right:** the line "not untwisted", listed below as a control, was the right reading: 7.42 / 396.0 on 0005, 0.38 / 7.6 on 0035. **The verdict stays: NID misses the rule on 0005 by far.**
The numbers below are left as they were. Two passages are struck, with the right one beside them. The whole list, repeated with the right reading, is in RESULTS_C2.md.

## The moment of the picture

A first look read the 17 ms between the laser's forward moment and the picture's time stamp as driving time. KITTI's readme says that the cameras are triggered when the laser looks exactly forward, so the stamp is probably late. The main runs follow the readme; this was fixed before any fit.
The control "late" is the other reading.

## Run a: the board room, only to see that it runs

| Drive | Left | Right |
|---|---|---|
| 2011_09_26_0119 | 0.20 / 2.3 | 0.26 / 3.5 |
| 2011_09_28_0225 | 0.31 / 5.4 | 0.31 / 6.8 |
| 2011_09_29_0108 | 0.18 / 1.8 | 0.12 / 1.9 |
| 2011_09_30_0072 | 0.45 / 7.9 | 0.20 / 5.8 |
| 2011_10_03_0058 | 0.29 / 4.0 | 0.24 / 4.2 |

Nothing is concluded from it: the starts came from the reference, everything is 5 to 8 m away, and the room is full of checkerboards.

## Run b: the two street drives, 33 fits each

| | 0005 | 0035 | Limit |
|---|---|---|---|
| Whole drive, right camera | 7.46 / 167.2 | 0.51 / 12.8 | 0.5 / 10 |
| Left to right against KITTI's stereo step | 6.95 / 117.8, missed | 0.09 / 3.4, met | 0.3 / 5 |
| Halves against each other | 3.08 / 40.1, missed | 0.58 / 29.5, missed | 0.3 / 5 |
| First half, second half | 2.99 / 33.3, 0.14 / 7.4 | 0.32 / 12.5, 0.49 / 18.0 | |
| Stretches within 0.5 / 10 | 0 of 20 | 4 of 20 | |
| Whole left, pixels off at 5 / 10 / 20 / 50 m | 50 / 38 / 47 / 56 | 15 / 3 / 4 / 8 | |

Stretches (bold = within 0.5 / 10):

| Stretch | 0005 left | 0005 right | 0035 left | 0035 right |
|---|---|---|---|---|
| 1 | 3.45 / 28.4 | 3.66 / 29.6 | 4.74 / 90.8 | 1.29 / 19.9 |
| 2 | 3.11 / 22.8 | 12.04 / 78.2 | 0.53 / 31.4 | 0.49 / 21.8 |
| 3 | 14.37 / 189.7 | 15.40 / 83.5 | **0.45 / 8.6** | 0.41 / 10.7 |
| 4 | 4.56 / 63.3 | 13.89 / 147.2 | **0.48 / 6.5** | **0.31 / 9.8** |
| 5 | 1.17 / 33.5 | 3.15 / 33.2 | 0.78 / 26.4 | 0.78 / 26.7 |
| 6 | 1.96 / 14.8 | 1.07 / 14.1 | 4.82 / 196.1 | 2.24 / 97.1 |
| 7 | 0.98 / 15.8 | 2.84 / 17.2 | 0.55 / 40.6 | **0.39 / 6.6** |
| 8 | 1.85 / 13.5 | 2.44 / 13.4 | 0.54 / 40.1 | 2.21 / 77.9 |
| 9 | 1.15 / 64.9 | 0.61 / 66.9 | 0.40 / 14.7 | 0.47 / 18.6 |
| 10 | 2.82 / 33.9 | 3.21 / 40.3 | 2.12 / 56.3 | 1.02 / 29.5 |

Outside the rule, left camera. **Lines inside the limit here do not count and are not picked:**

| | 0005 | 0035 |
|---|---|---|
| Far starts (5°, 20 cm) | 9.99 / 573.9, 6.64 / 334.8, 4.62 / 103.6, 6.29 / 280.7, 3.78 / 68.3 | 0.37 / 6.9, 1.74 / 86.2, 7.17 / 42.2, 0.41 / 7.5, 0.52 / 11.1 |
| Control "late" (picture 17 ms after the forward moment) | 5.44 / 330.0 | 0.35 / 10.6 |
| ~~Control "not untwisted"~~ *Corrected 2026-12-24: the right reading of the scans* | 7.42 / 396.0 | 0.38 / 7.6 |
| Turning left, turning right | 3.22 / 23.6, 0.07 / 8.3 | 0.41 / 14.2, 0.09 / 3.8 |
| Left against right turns (0.3 / 5) | 3.26 / 29.2, refused | 0.36 / 13.0, refused |

- The reach of the synthetic scene (5°, 20 cm) does not hold here: 0 of 5 and 2 of 5.
- "Time offset not known" was needed on neither drive.
- **Would a run have noticed?** Yes for the two whole-drive results: the halves refuse both. The other fits were not put through the checks. Run d (the 72 put in, the wrong inputs) is left out for NID: section 7 counts nothing when the own answer is refused.
- **Could the car's motion explain the miss?** ~~0005: no sign of it, all three readings are wrong by degrees. 0035: possibly, they lie 7.6 to 13.3 cm off; but other starts scatter more than that, so it cannot be told apart.~~ The car never stands on either drive (1.3 to 6.5 m/s). The owner's rig will stand still.
  *Corrected 2026-12-24:* the reader's mistake can explain a part on 0035: the main fit lies inside without it (0.38 / 7.6) and outside with it (0.51 / 13.3). Being inside is not firm, though: with the right reading all five far starts end outside, four of them at 0.45 to 0.53 / 12.0 to 13.9. On 0005 NID is wrong by degrees either way.

## After the results: why

**Made after the figures above were known, not in the list, and it changes no verdict.** Left camera, the 20 scans of the whole drive.

| Cost (NID, 1 = no relation) | 0005 | 0035 |
|---|---|---|
| At KITTI's reference | 0.9912 | 0.9917 |
| At the whole-drive answer | 0.9910 | 0.9913 |
| Lowest of the five far starts | 0.9880 (3.78 / 68.3) | 0.9912 (0.37 / 6.9) |
| A fit begun at the reference | 0.9875, ends 8.71 / 87.1 | 0.9912, ends 0.46 / 11.4 |

- **It is the measure, not the search:** on 0005 the reference does not have the lowest cost, and a fit begun there walks away.
- The cost is nearly 1 on the streets. The fits in the board room ended at 0.949 to 0.958, those on the synthetic scene ("64 lines") at 0.967. Intensity and brightness hardly go together here. Shadows, leaves, sunlight and single thin scans are candidates; none was tested.
- NID is left as it is. A later change would have to be named and counted, and only held-out drives could judge it.
