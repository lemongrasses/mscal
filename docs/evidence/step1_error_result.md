# Result so far: an honest error for step 1's focal length

Written 2026-12-25, 20:57. Rule: [step1_error_rule.md](step1_error_rule.md), fa16d47, committed 20:56:13 and pushed before the run.
**The simulated part holds. No real judge yet, so by the rule the verdict is OPEN.** Nothing goes into the program on this alone.

## Simulated part: 1000 cases, seeds 2000 to 2099, 20:56:35 to 20:56:58

| | Needed | Got | |
|---|---|---|---|
| Lens or board wrong by chance (`any`, 500): truth within 2 errors | at least 75 % | 417, **83.4 %** | holds |
| the same, against the stated error (275, 55.0 %) | at least 15 points more | **28 points more** | holds |
| All right (`plain`, 500): truth within 2 errors | at least 95 % | 493, **98.6 %** | holds |
| the same, size against the stated error (middle) | at most 2 times | **1.4 times** | holds |

Every case gave a number; none was smaller than the stated error.

| Movement, 100 cases each | `any`: stated | `any`: candidate | `plain`: stated | `plain`: candidate |
|---|---|---|---|---|
| i170211 (new) | 58 % | 78 % | 98 % | 100 % |
| euroc_cam_april_r (new) | 48 % | 85 % | 96 % | 98 % |
| euroc_imu_r (new) | 53 % | 91 % | 95 % | 97 % |
| cb_24 | 62 % | 82 % | 93 % | 99 % |
| euroc_cam_checker_r | 54 % | 81 % | 94 % | 99 % |

## What it does not say

- **It is still too small in 1 of 6 cases with a wrong lens or board;** two honest errors would hold 95 %. A fault that all pictures share stays unseen.
- The faults are simulated, with the size and mix I chose.

## Still needed

The rig's next two step 1 recordings with the same board on one day. If the owner allows the download, UMA-VI as well.

Raw results are kept outside the repository. Evidence: simulated.
