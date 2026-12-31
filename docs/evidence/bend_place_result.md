# Does what looks like a bent checkerboard go with the place in the picture? The result

Written 2027-01-01, 05:07. Rule: [bend_place_rule.md](bend_place_rule.md), committed 05:03:19, before the first run. Research solve, **not the program**: `research/own_calib/place.py`.

## In short

- **Split 1, by place in the picture: answered before it was needed.** No lens error that goes smoothly with the place in the picture, second to fourth order, can look like the bend.
  By the rule it is **out as the only cause** (*calculated*), and the split was not run on the real corners.
- **Split 2, by distance: cannot tell, not run.** Neither fault that hangs on the distance looks like the bend, so there was nothing it could have found.
- **Out as the only cause as well,** in the forms made up here: rays not through one point, distortion that changes with the distance, the refining window, an uneven print of third order.
- **What it is stays unknown.** The calibration in use stays, and the gap between the boards stays unexplained. My expectation was "open"; it did not get that far.
- All of it is calculated on the poses of **12-24 only**. On 12-11 even the bend leaves 0.289 px, so the same condition would say much less there.

## The numbers

12-24, 3267 pictures (worst fitting ones left out). One bend solved: [-1.01, 1.10, 0.79], 0.59 mm over the board. It leaves 0.136 px of misfit; a flat board on the same pictures leaves 0.204.

To look like the bend a fault has to come within 0.25 mm of it **and** leave at most 0.136 px. Poses and lens of 12-24, every fourth picture, flat board, no noise.

| | Fault | By the rule: the smallest fault | Added afterwards: the best fitting mix | Looks like it? |
|---|---|---|---|---|
| a | lens or sensor askew | no usable solve (see Faults) | part of a2; alone at least 1.3 px (linear) | **no** |
| a2 | smooth lens error by place, second to fourth order, 24 numbers | 0.07 mm off, leaves 0.46 px | 0.25 mm off, leaves 0.23 to 0.24 px (linear), 0.31 to 0.33 solved | **no**, misfit |
| b | rays not through one point, 2 numbers | 0.53 mm off, 0.84 px | the same | **no**, both |
| c | distortion by distance, 2 numbers | 0.64 mm off, 0.92 px | the same | **no**, both |
| e | refining window | 0.53 mm off, 0.08 px, and the pull would have to be 33 px | the same | **no**, shape |
| f | uneven print, third order | 0.01 mm off, 0.45 px | 0.25 mm off, 0.24 px | **no**, misfit |
| g | a real bend, control | 0.00 mm off, 0.00 px | 0.25 mm off, 0.00 px | yes, by construction |

- The control fits because the solve frees exactly its three numbers. It tests the script and is **no** evidence for a real bend.
- The two numbers of (b) and of (c) grow with the distance from the middle of the picture, second and fourth order.

- The ten draws with noise were not run: without one "different" fault in either split, no outcome of them could have opened the way.
- 12-11 was not run either.

## What is left

- **A mixture.** Each fault was tried alone. As a part of the cause none of them is excluded.
- **Blur** (d), which was not made up, and lens or corner errors that are not smooth, or smooth but of higher order. Of those only k3 was looked at ([Q4a](board_bend_result.md)).
- **An uneven print of other forms.** Second order was free in the solve of 12-25 and the hollow stayed; third order is here. The two were never tried together.
- **The board bent otherwise in the recordings than under the straight edge.** The recordings are of 12-11 and 12-24, the straight edge of 12-31, and how the board was held is not known.
  The refutation stands by its rule; this is a limit of it, named there already.
- If the board really was as the straight edge says, a fault would have to give more than the bend found, not less.

## Faults

- **The rule was not strict enough at one place.** It takes the *smallest* fault that gives the bend. Another mix of the same fault may be larger and still leave less misfit, so "cannot look like it" did not follow
  safely. Seen after the first run; the last column but one was added for it (`place.py least`). The verdicts stay the same.
- For (a) the solve ran away: the mix needed is so large (21 px and more) that the solve no longer holds. Its "no" rests on (a2), which contains all its terms, and on the linear answer.
- For (a2) the largest mixes (142 px) broke the solve too. The range in the table is over how heavily a large fault is counted.
- `place.py least` first asked for the bend exactly instead of within 0.25 mm. That form was replaced; no fault but the control passed there either.
- The first version of the script did not start. Put right before the rule was closed.
