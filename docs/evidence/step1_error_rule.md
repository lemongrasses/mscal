# Proposed rule: an honest error for step 1's focal length

**PROPOSED 2026-12-25, 20:55, not closed. Nothing has been judged.** Research only, from [KI-63](../known-issues.md). Script: `research/own_calib/step1_error.py` (cf7188d3f4dd…).

## The question

Step 1 states 2 px where about 10 would be honest. It takes every corner as independent and the model as right.
**The candidate:** the pictures are grouped into blocks of 10 s; how differently the blocks pull on the focal length gives a second error, widened when there are few blocks. The candidate is both together (root of the sum of squares). The focal length itself does not change.

## Development data (all of it seen)

| Differences that lie within 2 errors | Stated | Candidate |
|---|---|---|
| Two halves of one recording, 27 recordings | 14 | **24** |
| TUM, two recordings of one camera, left / right | 16 / 6 of 21 | 17 / **15** of 21 |
| EuRoC with k3, two recordings | 1 of 4 | 4 of 4 |
| EuRoC without k3 (the wrong lens) | 1 of 6 | 4 of 6 |
| Rig, four recordings, two boards, three days | 1 of 6 | 4 of 6 |
| Simulated, lens or board wrong by chance (200) | 55 % | 78 % |
| Simulated, all right (200) | 96 % | 98 % |

- The rig's checkerboard of 12-24: 1.8 px stated, 15.6 by the candidate. The AprilGrids of 12-23: 2.6 and 5.
- **What it cannot see:** a fault that all pictures share. In a simulation with a board bent by about 1 mm, the block error held the truth in 1 of 5 cases on one of the rig's movements. So it is more honest, not a proof.
- Seen only for 10 s blocks; 5 and 20 s give much the same.

## Judges, proposed

**1. Simulated:** `step1_error.py sim`, kinds `any` and `plain`, seeds 2000 to 2099, on i170211, euroc_cam_april_r and euroc_imu_r (not used for this question), cb_24 and euroc_cam_checker_r: 500 cases each.
**2. Real:** the rig's next two step 1 recordings with the same board on one day. **If the owner downloads UMA-VI:** its uEye recordings too, against the published values, both cameras.

| | Passes when |
|---|---|
| `any` | the truth is within 2 errors in at least 75 %, **and** at least 15 points more often than with the stated error |
| `plain` | at least 95 %, **and** the error is at most twice the stated one (middle), so that a good recording is not made to look bad |
| Rig, two recordings | their difference is within 2 errors of the candidate |
| UMA-VI, if there | in both cameras the published value within 2 errors of the candidate |

- Simulation missed: it ends there. Simulation held and no real judge yet: open.
- One pair on the rig is a weak judge: it can show a fault, hardly a success.
- No real recording at hand is unopened for this question.

## If it passes

The program would show this error in place of today's, in px. No check changes: `focal_std_ratio` is advisory with a limit of 1 %. The code would come after the manager's yes.
