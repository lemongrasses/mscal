# Picture points, version 2: results

Run 2026-12-24 by RINGS.md, which is here as it was closed. Degrees / centimetres. Synthetic unless a line says KITTI. "Right": an answer within 0.5 / 10 of the known one. "Accepted": right, and none of the four checks refuses.

## Verdict

**In this synthetic scene version 2 works for five of the six LiDARs. OS0-32: "not for this LiDAR"** (no result accepted, 8 of 10 right). The rule was: right in at least 9 of 10, at least 8 of them accepted.

| | OS1-32 | OS1-64 | OS1-128 | OS0-32 | OS0-64 | OS0-128 |
|---|---|---|---|---|---|---|
| Version 1 | no | no | works | no | no | no |
| Version 2 | works | works | works | **no** | works, just | works |

- **No wrong result was accepted** in 296 synthetic runs.
- **On KITTI version 2 is worse than version 1 on 0005 and as wrong on 0035:** "version 2 for sparse rings only, not shown on real data". Version 1 stays the one for dense rings.
- Stage C's verdict stays, the held-out drives stay closed, nothing goes into the product.

## Step 1: ten standing places, the rig's camera, seeds 1 to 10

Without added error in the LiDAR's motion:

| | v1: right / accepted | v2: right / accepted | v2: error, median | v2: error, largest | v2: one fit |
|---|---|---|---|---|---|
| OS1-32 | 0 / 0 | 10 / 9 | 0.04 / 0.8 | 0.08 / 1.3 | 9 s |
| OS1-64 | 0 / 0 | 10 / 10 | 0.02 / 0.4 | 0.08 / 0.9 | 14 s |
| OS1-128 | 10 / 9 | 10 / 10 | 0.01 / 0.3 | 0.04 / 1.2 | 26 s |
| OS0-32 | 0 / 0 | **8 / 0** | 0.12 / 5.7 | 0.62 / 26.8 | 6 s |
| OS0-64 | 0 / 0 | 10 / 8 | 0.03 / 0.5 | 0.08 / 2.3 | 9 s |
| OS0-128 | 0 / 0 | 10 / 10 | 0.02 / 0.4 | 0.05 / 1.1 | 14 s |

With added error in the LiDAR's motion (version 2, right / accepted, largest error):

| | 0.02° / 0.5 cm | 0.05° / 1 cm |
|---|---|---|
| OS1-32 | 10 / 2, 0.15 / 7.3 | 7 / 0, 0.49 / 23.2 |
| OS1-64 | 10 / 2, 0.16 / 5.8 | 8 / 0, 0.47 / 13.6 |
| OS1-128 | 10 / 2, 0.18 / 5.2 | 8 / 0, 0.50 / 12.3 |
| OS0-32 | 7 / 0, 0.72 / 51.4 | 2 / 0, 0.99 / 30.2 |
| OS0-64 | 10 / 2, 0.14 / 9.1 | 7 / 0, 0.45 / 24.8 |
| OS0-128 | 10 / 2, 0.22 / 4.1 | 7 / 0, 0.53 / 12.7 |

**From 20 rings in the picture on, the motion of the LiDAR between the places decides, not the number of rings.** The halves refuse most results with the smaller added error and all with the larger one, right ones too.

**The scenes that must be refused:** 32 of 32 refused. **The old 600 px scenes:** 24 of 24 right (largest error 0.19 / 2.3); 9 accepted: 3 of 16 with five places, 6 of 8 moving. Version 1 had 8 of 8 moving.

## Which rings help, and where to stand (information, version 2)

| | Rings in the picture | Rings that carry a surface, median (fewest) | Usable points nearer than 10 m, median (fewest) |
|---|---|---|---|
| OS1-32 | 20 | 18 (12) | 668 (140) |
| OS1-64 | 39 | 37.5 (29) | 864 (259) |
| OS1-128 | 79 | 73 (55) | 909 (275) |
| OS0-32 | 9 | 8 (4) | 90 (7) |
| OS0-64 | 20 | 19 (12) | 708 (168) |
| OS0-128 | 40 | 37.5 (30) | 850 (251) |

- With an OS1, half of the usable points lie at about 40 m, on the far wall. Usable points nearer than 10 m are the scarce ones; the check needs 200.
- The answer does not hang on one kind of surface **in this scene, with an OS1:** only ground, no ground, no walls, only things: right 10 of 10 each time, largest errors 0.17° and 4.3 cm. **With OS0-32 the ground carried nothing** (0 of 10 right with the ground alone, 5 of 10 with things alone): its answer hangs on the far walls, which is probably why its shift is poor.
- To stand: ground and some things nearer than 10 m in the camera's view, something flat behind them, camera and LiDAR about level. The scene is an easy one: this says what is too little, not what is enough.

## Step 2: KITTI 0005 and 0035, real recordings against KITTI's reference

The third look at the same two drives. Both versions with the corrected reader.

| | 0005, v1 | 0005, v2 | 0035, v1 | 0035, v2 |
|---|---|---|---|---|
| Whole drive, left (the rule: 0.5 / 10) | 0.17 / 2.8 | 0.21 / 4.5, met | 0.17 / 16.6 | **0.15 / 15.6, missed** |
| Whole drive, right | 0.21 / 3.9 | 0.23 / 4.4 | 0.18 / 15.4 | 0.15 / 15.0 |
| Left to right against stereo (0.3 / 5) | 0.05 / 1.1 | 0.04 / 0.4 | 0.05 / 3.8 | 0.06 / 3.3 |
| Halves (0.3 / 5) | 0.18 / 2.4 | **0.33 / 6.7** | **0.51 / 19.6** | **0.42 / 20.1** |
| Left against right turns (0.3 / 5) | **0.21 / 10.5** | **0.33 / 11.9** | **0.34 / 17.6** | **0.23 / 25.6** |
| Stretches within 0.5 / 10, of 20 | 13 | 8 | 5 | 5 |
| Far starts within 0.5 / 10, of 5 | 5 | 5 | 0 | 0 |
| Usable points | 23394 | 7508 | 43834 | 15268 |

Bold: outside its limit. One stretch of 0035 ran away with version 2 (5.32 / 220). As the rule file expected, the miss on 0035 did not go away.

## Notes, 2026-12-24

- **Order.** OS1, the scenes to refuse, the old scenes, KITTI, OS0. The rule file says OS1, then OS0 with the other scenes, then KITTI. Changed by the managing session's word while OS1 ran, because the owner's LiDAR is an OS1. No setting depended on it. So OS0 is information.
- **A fault in the runner, not in the method.** The runner stopped when a pair of places could not be registered (scene "far", OS0-32: nothing in reach of the LiDAR). 8 of the 32 scenes to refuse did not run at first: **"far" with OS0-32, seeds 1 to 4, and "no_texture" with OS0-32, seeds 1 to 4.** The second four were only behind the first in the queue. Now such a pair is left out and counted; the 8 were then run and are refused. In "far" with OS0-32 all 45 pairs were lost; in the 120 OS0 runs, made with the changed runner, none.
- **sha256 of `rings_synth.py`:** before 9c7c1016beaffd6dafe9578f38a601aedf166da178d1ed5a99700b7eec09d14e, after 5c8308f8d7b9b50cd34c5993a7698e549188695db2410e86438992ae9f712de3, which is the file here. RINGS.md 31c918f5392ed3e06255350028f1e3a1babcbf170d4c415070616ceb76c6ceec, `surface_rings.py` b6aff307f2645ba134c7015055084802e1ff6275bab9dbb0e1d00f80e8c3fab1, `rings_kitti.py` 98801b626d24bba0eeabc52ff07cd40da426536fd6241d1598cadf24ed00c10c.
- **All OS1 runs were made before this change and were not run again.** None would have gone differently: the old runner stopped at the first pair it could not register, and no OS1 run of these 120 stopped.
- **On a real recording a program must SAY which pair of places it left out and how many remain.** Losing pairs silently is not acceptable in a product.
- **These numbers rest on a test for hidden points that has a fault** (KI-45, found after all runs): it drops surfaces seen at a flat angle, above all the ground. With the rig's camera and an OS1 little is lost (80 to 98 % of the ground kept); with an OS0 it was not counted. On KITTI and in the old 600 px scenes only 24 to 32 % of the ground was kept, for both versions. Whether a result would change is not known. Table: RESULTS_FARO.md.
