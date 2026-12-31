# Fast turns and drift in an open place: results of step 2, 2026-12-31

> **Not on `next`, and too good as first written.** "Now" below means the program of the branch `work/lidar-imu-open-place` (25eb9a5), which is kept. On a recording not used here it later lost the path in a fast turn, and one path here is tilted (last section). It does not land: [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

**In one line: with `surroundings` the path now follows the robot through every fast turn, without the gyro. One line of the rule is missed as written (length against the wheels, 3.5 and 3.8 % instead of 2 %); an independent method says the wheels are short.**

Rule: `FAST_TURNS.md`, committed before the change. Real recordings: the owner's, not in the repository. 082925 and 083557 were not run.

## What was changed (`surroundings` only)
- A. In the first pass a scan that does not fit the one before it is matched with the last ten placed scans, starting from the last good motion.
- B. A scan joins the map only when the rig has moved 0.35 m or turned 12 deg since the last one that joined, or while the map holds fewer than ten.

| Line | Kind | Before (step 1) | Now | Holds |
|---|---|---|---|---|
| F1 turn on the spot, 60 deg/s | synthetic | 75 of 75 placed and **104 deg wrong** | 75 of 75, 0.94 cm, 0.026 deg | yes |
| F2 counted steps more than 1 deg off, 083152 / 085837 | real | 2 / not run | 0 / 0 | yes |
| F3 fast steps that count | real | 3 of 235 / not run | 235 of 235 / 304 of 304 | yes |
| F4 worst drift over 10 s | real | path lost | 0.40 / 0.32 deg, under the limit by 0.39 / 0.38 | yes |
| F5 length against the wheels on straight parts | real | - | 1.035 / 1.038 | **no** (2 % allowed) |
| F6 usual way; room after A | synthetic, real | - | same path files byte for byte | yes |
| F7 13 tests there were, time in the room | synthetic | 42 s | all pass, 37 s | yes |

Over the whole recordings the heading ends 0.15 deg off after 1175 deg of turning, and 0.53 deg after 1430.
All 954 and all 2249 scans are placed. Both runs are refused (one axis only, gravity, halves), as they should be: a robot on flat ground turns about one axis. No run passed with a wrong result.

**F5.** The vehicle session's scratch odometry, which shares no code with ours, reads 1.035 of the wheels on both recordings. So the wheels are probably 3.5 % short. That was learnt after the rule was written, so the line stays missed.

## What was tried
- Drift on 085837, 10 s from the drive-off, as it was after A: 2.11 deg. A narrower gate: 2.55. A wide gate that narrows: 2.07. Cells beside the point's own: 1.74.
- **A stricter weight, or thinner cells: the path stands still.** 0.38 m of an 8.6 m drive with 199 of 199 scans placed and 0.90 of the points fitting. So the pull is towards no motion: scans from nearly the same spot carry the same rings, and rings lie best on each other when nothing has moved.
- Planes only where the points spread well in two directions: cures the drift, but a robot that stands sees only its own rings and nothing is placed.
- Key scans alone: 0.44. With at least 20 in the map 0.63, with 15 0.34, with 10 0.22. Spacing of 0.2, 0.35 or 0.5 m: 0.26, 0.22, 0.16. Chosen: 0.35 m and ten; no fine choice.
- Is the start handed back? Started from paths 10 and 20 % wrong in heading, 083152's turns come out within 0.1 deg of the gyro all the same.

## Not good, not known
- An outdoor run takes about twice as long: 94 s instead of 40 s for 20 s of recording; 368 s for 95 s and 1019 s for 225 s (three runs side by side).
- Chosen on these two recordings, so they are no judge. That is step 3: the nine conditions with new seeds, Hilti, and the two recordings held back.
- In the made-up place a LiDAR turned by 10 deg in its mount at scan 3 is now followed and counted (it was left out before). The path is right, the LiDAR did turn; only the gyro can tell.

## Corrected 1 January 2027
"0.53 deg after 1430" is the heading only, and so are F2 and F4. The path of 085837 also tilts by about 1.5 deg at 25 s, when the robot drives off, and stays tilted. The check against the gyro found it; see `RESULTS_JUDGE_OPEN_PLACE.md`. F4 as written does hold; that the path is right there does not.
