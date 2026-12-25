# Result: solving step 1 again does not show a wrong focal length well enough

Written 2026-12-25, 18:33. Rule: [solve_again_rule.md](solve_again_rule.md), closed before the judges. **All three parts missed. The check is not proposed for the program.**

| Part | Needed | Got | |
|---|---|---|---|
| Simulated, wrong ones silent | at most 5 % | 6 of 127, 4.7 % | met |
| Simulated, right ones warned | at most 10 % | 32 of 301, **10.6 %** | **missed** |
| Real, TUM, wrong ones silent | at most 1 of 4 | **4 of 4** | **missed** |
| Real, TUM, right ones warned | at most 1 of 4 | 0 of 4 | met |
| Real, EuRoC imu_april | no miss | left camera +1.15 %, wrong: warned (c 0.43 %). Right camera +0.12 %, right: **warned** (c 0.62 %) | **missed** |

## When it was computed

- **All judged solves ran after the rule's commit (18:31:48).** By the files' times: simulation 18:31:58 to 18:32:21, TUM to 18:32:23, EuRoC through the program 18:32:23 to 18:32:48, its free-board solve by 18:33:03. Four processes at once; one simulated case takes a fraction of a second.
- **Before it:** 880 simulated cases on development seeds (0 to 39; the judged ones are 1000 to 1099), 18:29 to 18:31, and trials on development recordings.
- **Seen of the judges before it:** TUM's default focal lengths, which gave the labels in the rule. Idea 6 had also solved the same TUM recordings with a free board, but on all pictures and with another lens form; the rule names this only in general. The check's own numbers had not been computed on any judge. imu_april had been used as a step 2 recording, not solved as step 1.

## Shown, without a vote

- **Each way alone, simulated:**

  | | Right ones warned, of 301 | Wrong ones silent, of 127 |
  |---|---|---|
  | (a) k3 | 6 | 81 |
  | (b) the left-out pictures (dropped before) | 23 | 105 |
  | (c) free board | 29 | 21 |

- **TUM, between:** (c) moves by 0.02 to 0.27 %, silent on all six.
- **EuRoC imu_april, (a):** −0.25 and +0.33 %, under the limit both times.
- **Rig, development data:** the checkerboard of 12-24 warns ((c) −0.64 %), both AprilGrids of 12-23 do not (+0.09, +0.12 %).

## What it means

- **TUM's focal length is not shown wrong by our own pictures.** Freeing the board hardly moves it. Either the cause is one that no second solve can see, or the published value is the one that is off.
- **The labels on TUM are weaker than the rule took them.** TUM publishes two lenses, 512 and 1024 px; halved, they differ by 0.30 and 0.42 % ([table](benchmark_tables.md)). Against the 1024 one, none of the four would be "wrong". I should have checked that before closing the rule. The verdict stays: the other two parts missed as well.
- **Seen afterwards, so it proves nothing:** nearly all false alarms come from EuRoC's movements (wide lens). On the rig's two movements 2 of 121 right ones were warned and 1 of 53 wrong ones was silent. A check for lenses like the rig's would need its own rule and a new judge: the rig's next step 1 recording, with the board measured by a straight edge.

## `distortion_monotonic`

Leave it as it is. The reasons are in the rule. For a lens that needs k3: k3 on, and an area of use declared just inside the fold.

Raw results are kept outside the repository. Evidence: simulated, public recordings with a published lens, rig recordings without a known truth.
