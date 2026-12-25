# Rule: does solving step 1 again show a wrong focal length?

Closed 2026-12-25, 18:31, before any judge below was computed. Not changed afterwards. Research only; the reason is [KI-63](../known-issues.md).
Scripts: `research/own_calib/again.py` (sha256 9ab1f0a0a3ce83b5…) and `lens.py` (cb2fc43864543939…).

## The check

Step 1 is solved again on the pictures it kept, in two other ways. **It warns when either focal length differs by more than 0.4 %** (about 10 px of 2400, about 1 cm in step 2 by KI-59).

| | Solved again with | Meant to show |
|---|---|---|
| (a) | k3 | a lens that needs k3 |
| (c) | the board's shape free (eleven numbers) | a board that is not flat |

- (a) only for `pinhole-radtan`. The fisheye model has no such second form here.
- A solve that gives no number counts as a warning.
- The warning would say "the focal length depends on how it is solved", not "the lens is wrong", and not which value is right.

**Dropped before this rule, on development data: (b), solving with the pictures the program leaves out.** In simulation it warned on 17 of 58 right lenses when some pictures were truly bad, and on none of 24 wrong ones from a bent board.

## Right and wrong

By the difference of the program's default focal length (mean of fx and fy) to the known or published one, never by the check itself:
**right** up to 0.4 %, **wrong** from 0.8 %. Between them: shown, not counted.
Both misses count: **silent on a wrong lens, and a warning on a right one.**

## Judges

**1. Simulated, the answer is known.** `again.py sim any <movement> 1000 100`, on five real movements: i170211, euroc_cam_april_r, euroc_imu_r (not used for this question), euroc_cam_checker_r and cb_24 (used, with other seeds). 500 cases.
By chance: a k3 lens in half, a board that is not flat in half (with a dent that the eleven numbers cannot express), smeared pictures in a third, corners of 0.08 to 0.4 px.

**2. Real, TUM calib-cam2 to 8, 512 px, both cameras,** against TUM's published lens. Labels fixed now, from the default results:

| Label | Recordings |
|---|---|
| right | c2_l −0.24 %, c2_r −0.36, c8_l +0.18, c8_r −0.04 |
| wrong | c3_r −1.05, c4_l −0.83, c4_r −1.02, c6_r −0.89 |
| between | c3_l −0.71, c5_l −0.70, c5_r −0.78, c6_l −0.69, c7_l −0.72, c7_r −0.65 |

- These test only (c), as the lens is a fisheye. Two cameras and one board, so **not 14 independent cases**.
- Not touched for KI-63. Idea 6 has used them: that a free board brought TUM's focal lengths closer together was known.

**3. Real, EuRoC imu_april solved as a step 1 recording, both cameras,** default settings, against EuRoC's published 457.98 and 456.86 px. Its label comes from the default result by the limits above. The recording is new here; the two lenses are not.

## Verdict

| Part | Passes when |
|---|---|
| Simulated | at most 5 % of the wrong ones silent **and** at most 10 % of the right ones warned; at least 50 of each |
| Real, TUM | at most 1 of 4 wrong ones silent **and** at most 1 of 4 right ones warned |
| Real, EuRoC | no miss |

**The check passes only if all three pass.** Any one missed: not proposed for the program in this form.
Also shown, without a vote: (a) and (c) each alone, each movement, the size of c for "between".

## Open whatever comes out

- **A wrong lens that needs k3, on a real recording not used before: there is none.** EuRoC's four camera recordings are development data. Our own checkerboard set (smoke_002) passes with +8.5 %, and +2.4 % with k3, in [our tables](benchmark_tables.md), so it is known and only shown; its reference comes from the same pictures.
- The rig has no known truth: its recordings are shown, not judged.
- KITTI has one picture per camera; the converted Hilti recordings here have no camera.

## Development results the limits were set beside

160 simulated cases of the kind "any" (seeds 0 to 39, four movements): 8 of 97 right ones warned, 2 of 37 wrong ones silent. So the simulated part is expected to be close.

## What should happen to `distortion_monotonic`

**Nothing. The proposal is to leave it as it is.**
- It fails EuRoC's k3 lenses because they fold back inside the picture, in its outermost corners: at 425 to 443 px of 456 to 460. That is a true statement, and the owner's decision of 2026-11-04.
- *Tried on development data with the real program, 2026-12-25:* with an area of use declared just inside the fold (420 to 440 px) all three k3 results **pass** every required check. 0.1 to 0.7 % of the picture is lost.
- So the way out exists already: k3 on, and a slightly smaller area of use. The warning should name both.
- The wrong lens that passes is what the new check is for. A warning alone would still let it pass; **whether it should block is the owner's decision.**
