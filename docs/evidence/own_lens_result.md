# Idea 6, lens and board shape from all pictures: the judged run

Written 2026-12-25, 18:08. [The rule](own_lens_rule.md) was closed at 17:47 and stood on `next` (b985360) before the first result was read. Public recordings (dataset replay) and simulation; no rig recording.

## Verdict: it FAILS its rule

**One part decided it, B2:** two cameras looking at the same board at the same time do not find the same board shape closely enough. They differ by 0.2514 mm; from 0.25 mm on, the rule says "invented". A near thing, but the limit was set beforehand and stays.
The own lens is not proposed as program code.

| Part | Asked | Found | By the rule |
|---|---|---|---|
| A. Flat board, simulated | invented at most 0.12 mm | 0.09 to 0.11 mm (mean over seeds), worst seed 0.13 | **Open** |
| | focal length off at most 0.08 % | at most 0.035 % | |
| B1. TUM-VI, 14 lenses, focal length | scatter at most 0.7 times today's | 0.271 % against 0.367 %: 0.74 | **No difference shown** |
| B1. Middle | the same | 0.290 px against 0.333: 0.87 | **No difference shown** |
| B2. One board, two cameras | at most 0.15 mm apart | 0.2514 mm, the shape itself 0.49 mm | **Invented** |
| B3. EuRoC camera 1, two boards | within 0.25 % and 2 px | 0.51 % and 1.1 px; today 5.8 % and 7.4 px | **Open** |
| C1. TUM-VI, six places, mean distance | at most 0.5 mm more than today's best | published 2.14 against 1.38 mm; Basalt 1.56 against 1.25 | **Open** |
| C2. EuRoC camera 1, places with the two lenses | closer than today | 5.8 mm apart; today 24.5, 26.0, 62.2 | **Better** |

- **The board's shape did not earn its place.** Against "flat", the focal length scatters 0.73 times as much, the middle 1.15 times (allowed: 1.1).
- **C1, all three of today's ways** (published, Basalt): standard 1.76, 1.78; refined 1.38, 1.25; gyro attitude 2.31, 2.61 mm. On good recordings with a good lens today's refined form is the best there is.
- **Weaker than planned:** at 512 px the tags are too small to be read in most pictures. The seven recordings gave 38 to 202 boards, most of them in part. So "all pictures" was often hardly more than today's 50. Seen only after the rule was closed; nothing was changed.

## What it means for the rig

- The rule leaves the rig to the ruler (D) and to the next recording (E). Both predictions stand as written. *(2026-12-31: D is a **yes**, +2 mm by ruler. What it does to step 1: [result](aprilgrid_measured_result.md); the focal length is not explained.)* **Even two yeses there do not lift the verdict on public data.**
- B2 speaks against reading the shape in detail: about half of what is found there is not the board. The rig's trapezoid (0.4 mm) is larger than that difference, and not proven by it.

## Found on the way: a lens 6 % wrong passes step 1

EuRoC `cam_checkerboard`, camera 1 (932 pictures with the board). Today's program, **default settings, held-out check on: 485.8 px, "passed"**, held-out error 0.13 px, no check failed. The AprilGrid gives 459.7 px for the same camera, the published calibration of Basalt 458.9.

**Corrected 2026-12-25, 18:21: neither of the two suspects below is the cause. It is a third distortion term, k3,** which the own lens has and today's program has only as a setting that is off. Details: [KI-63](../known-issues.md).
**That also takes back part of the table above:** in B3 and C2 the own lens was compared with a program without k3. How much of its lead is left against the program with k3 was not measured; probably little. The verdict does not change.

*As first written:*

- With all pictures and the board as in its file: 462.9 px; with its shape 461.6.
- So here it is the choice of about 50 pictures, or the sideways terms, or both. **Not separated yet.**
- The held-out pictures come from the same recording and share its fault. This is [KI-59](../known-issues.md) with a number to it.
- Raising `max_views` is no quick cure: with 200 and 400 pictures the checkerboard was not solved within 10 minutes.

## After the verdict: seen, not judged

- C2 with the focal length found by the accelerometer: the two places 0.45 mm apart instead of 5.8, 2.5 mm from Basalt's. On TUM-VI 2.21 (published) and 1.30 mm (Basalt).
- That is trial 1's matter. **But the judges are now open for it too.** The only untouched judge left is the rig's next recording, or public recordings not on this computer.
