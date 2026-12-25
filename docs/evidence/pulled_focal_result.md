# Result: combining step 1's focal length with the accelerometer's misses its rule

Written 2026-12-25, 20:50. Rule: [pulled_focal_rule.md](pulled_focal_rule.md), closed and committed 19:11:26 (695f360).
**Part 1 missed, so the trial ends here. Not proposed for the program. Part 2 on the rig is not needed any more.**

## Part 1, simulated: 480 sessions, 40 sets of faults

| Group | Given 1 % off, share of today's error | Given right, more than today (RMS) | Given right, 95 % of the sessions | |
|---|---|---|---|---|
| Rig, strong (128) | 0.62 (limit 0.7) | **+2.2 mm** (2) | **+8.9 mm** (6) | **missed** |
| Rig, weak (192) | 0.89 (1) | +1.3 mm (2.5) | +8.0 mm (8) | holds |
| Public (160) | 0.25 (0.4) | 0.0 mm (0.5) | +1.7 mm (2) | holds |
| *New alone:* new2, rig | 0.67 (0.7) | **+3.2 mm** (2) | **+12.4 mm** (6) | **missed** |
| *New alone:* tum2_ref | 0.21 (0.4) | −0.6 mm (0.5) | +0.7 mm (2) | holds |
| *New alone:* euroc_imu_r | 0.28 (0.4) | +0.5 mm (0.5) | **+2.3 mm** (2) | **missed** |

The camera's place, off by (RMS, mm), today's way and the candidate:

| | Given 1 % off | Given right | Worst session |
|---|---|---|---|
| Rig, strong | 21.1 → 13.2 | 9.4 → 11.6 | 35 → 39 |
| Rig, weak | 23.2 → 20.8 | 10.9 → 12.2 | 42 → 44 |
| Public | 9.6 → 2.4 | 2.1 → 2.1 | 14 → 6 |

- Every session gave a result; 11 of 480 did not settle and count as they are.
- **The development run was too kind:** 12 sets of faults and strong movements already known gave +0.9 and +4.7 mm where the judge gives +2.2 and +8.9.

## Shown, without a vote

- **By how far step 1 is off** (rig, strong; 0.5 and 2 % calculated by a straight line): 0 %: 9.4 → 11.6 mm. 0.5 %: 13.3 → 12.0. 1 %: 21.1 → 13.2. 2 %: 39.0 → 17.1. So it helps from about 0.5 % on and harms below. A step 1 that is good to 0.5 % does not need it.
- **Two strong recordings of one day** end 4.9 mm apart (middle; 95 %: 13.9), with step 1's focal length held 3.6 (9.3).
- **The form planned at first, without the lens share,** is up to 118 mm off here; the accelerometer's focal length alone up to 174. Both stay dropped.
- **Real public recordings, one each** (published lens given 1 % too short, right, 1 % too long; off by, mm): EuRoC 4.1, 4.4, 5.4; TUM 1.3, 1.4, 2.1; TUM 3 1.6, 1.9, 2.6. With the right lens held: 6.9, 1.5, 1.7.

## What stays true

- **Where the accelerometer's focal length can be trusted is now known.** On weak recordings a middle 10 px off and a first distortion value 0.015 off move it by 1 to 5 %, and its stated error does not show it.
- **The way to a better place on the rig is a better step 1.** 1 % of focal length costs about 20 mm there; no second opinion from step 2 made that good without a price.

## A start that failed

The first start (19:11:26 to 19:11:31) ran a copy of the scripts that did not find a module, and computed nothing. The judged run is the second, 19:11:45 to 20:50:10, with the committed scripts.

Raw results are kept outside the repository. Evidence: simulated; the public recordings are real, with published answers.
