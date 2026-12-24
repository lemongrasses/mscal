# S1, can a standing LiDAR settle the camera's focal length? Results

Run 2026-12-24 by FOCAL.md, which is here as it was closed. **Synthetic only.** Camera 1920 x 1200, true focal length 2400 px, told 2448 px (2 % long). Ten standing places, ten recordings (seeds 101 to 110) for each LiDAR.

## Verdict

**Passed, for all three LiDARs.** In this simulated scene, pictures and scans from ten standing places find the focal length and the place along the view, although the program is told a focal length that is 2 % too long.

| Recordings of 10 that meet both limits (place along the view 10 mm, focal length 0.3 %) | OS1-32 | OS1-64 | OS1-128 |
|---|---|---|---|
| **Focal length unknown, no added error (8 needed)** | **10** | **10** | **10** |
| Focal length unknown, 0.02° / 0.5 cm added to the LiDAR's motion | 8 | 7 | 7 |

- **For 64 and 128 lines the rule's sentence holds: "only if the LiDAR's motion is better than 0.02° / 0.5 cm".** With 32 lines it is 8 of 10, just not under the limit; that is one recording more, no real difference.
- With the added error the focal length itself is still within 0.14 % in all 30. What misses is the place along the view, by up to 20 mm. It misses as often with the true focal length held (5, 6 and 5 of 10 within 10 mm), so it is the LiDAR's motion that does it, not the additional unknown.
- **The loop of the three results must not be used to judge the focal length:** held 2 % long, it drags the place along the view by 764 mm (the limit was 10 mm).

## The numbers

Along the view: error of the camera's place seen from the LiDAR, the way the camera looks; + is forward. Middle size, then from lowest to highest of the ten.

| | | Along the view [mm] | Focal length, off by [%] | Whole error, middle | Halves refuse |
|---|---|---|---|---|---|
| **Unknown** | OS1-32 | 1.8 (-3.4 to +1.6) | -0.005 to +0.018 | 0.03° / 0.5 cm | 0 |
| | OS1-64 | 0.9 (-4.9 to +0.9) | -0.001 to +0.023 | 0.02° / 0.3 cm | 0 |
| | OS1-128 | 1.6 (-4.4 to +1.6) | -0.003 to +0.014 | 0.01° / 0.4 cm | 0 |
| **Unknown, with added error** | OS1-32 | 6.6 (-12.3 to +11.3) | -0.073 to +0.120 | 0.12° / 2.0 cm | 9 |
| | OS1-64 | 6.9 (-19.7 to +10.4) | -0.084 to +0.140 | 0.11° / 1.8 cm | 5 |
| | OS1-128 | 7.7 (-17.9 to +10.9) | -0.083 to +0.127 | 0.10° / 2.0 cm | 4 |
| **Held 2 % long** | OS1-32 | 764 (-775 to -753) | +2 | 0.08° / 76.9 cm | 10 |
| | OS1-64 | 764 (-772 to -741) | +2 | 0.09° / 76.8 cm | **9** |
| | OS1-128 | 766 (-771 to -745) | +2 | 0.09° / 77.0 cm | 10 |
| Held 2 % long, with added error | all three | 756 to 761 (-793 to -732) | +2 | 0.20 to 0.24° / 77 cm | 10 each |
| True one held | OS1-32 | 0.6 (-2.8 to +3.5) | 0 | 0.03° / 0.5 cm | 0 |
| | OS1-64 | 0.8 (-0.8 to +2.3) | 0 | 0.02° / 0.3 cm | 0 |
| | OS1-128 | 1.0 (-1.7 to +1.5) | 0 | 0.02° / 0.3 cm | 0 |
| True one held, with added error | all three | 8.3 to 10.6 (-15 to +24) | 0 | 0.09 to 0.12° / 2.1 to 2.3 cm | 7, 7, 6 |

Halves: places 1 to 5 against 6 to 10, limits 0.3° and 5 cm.

## Two things to know about the held, wrong focal length

- **Its fit looks right.** The middle distance between a found and a predicted picture point is 0.54 to 0.63 px, against 0.46 to 0.56 px with the true focal length. The fit settles on what is farthest, the wall 40 m away, moves the camera back by about 2 % of that distance and gives up the near things.
  So the 764 mm belong to this scene. On seed 11, the trial, it had settled on things about 15 m away and was 29 to 30 cm off, with 2 px left over.
- **The halves do not always see it.** One result of 30 was not refused by its halves (OS1-64, seed 101): 75 cm off, the halves 0.13° and 4.9 cm apart. The other three checks of the method are not part of this trial.

## What it says, and what not

- It is possible, and the focal length as one more unknown costs nothing here: no answer got worse by it.
- **The scene is an easy one:** the principal point is right, there is no distortion, no blur, and things stand near and far. One thing is wrong, not four as on a real lens. A pass says that it is possible, not that the rig will do it.
- For the size of the question on the rig (*rig*, step 1): 2378 px (AprilGrid, recorded 2026-12-23), 2410 px (checkerboard, 2026-12-24) and 2424 px (checkerboard, 2026-12-11) lie 0.6 to 1.9 % apart. That is several times what is missed here even with the added error.
- How well a standing OS1 sees its own motion between places is not known, and the place hangs on it.
- If the rig's recording gives a focal length, camera + IMU is calculated again with it as a pair. It is no reason for a joint solve (ADR-0011).

## How it ran

- First start 18:37:17. Stopped at 19:26:05 for the full CI of the project, with 98 of the 180 rows done. Started again at 20:14:41 from the finished recordings and ended at 20:53:38. The second start was a new process, because a time limit of the shell would have ended the first one at 20:37.
  What was in progress was calculated again. The 98 rows were kept and are the same to the last digit in the final files. No row was run twice for a better one, none crashed, no scan pair was lost. No result was looked at before all 180 rows were there.
- FOCAL.md (sha256 b5e30e59...) and focal.py (4363fc4e...) were closed at 18:37; they and the seven files they use had the same sums at the restart and at the end.
- The trial on seed 11 ran with one thread for each process, the counted rows with 22. That may change last digits, nothing else.
- Held at the true focal length `focal.py` is `surface.solve` to the last digit (`focal.py same`).

    python3 focal.py run OUT.jsonl CACHE --part 0 8     (and 1 to 7)
    python3 focal.py table OUT.jsonl
