# Does step 1 give the lens that Kalibr gave on the same pictures? The result

Written 2027-01-01, 05:22. Rule: [kalibr_comparison_rule.md](kalibr_comparison_rule.md), committed 05:18:40 before any lens was solved. *Reference-tool comparison*, dataset replay. Script: `research/own_calib/kalibr.py`.

## In short

- **By the rule: it differs.** On the same recording the program's focal length is **0.69 % (11 px) shorter** than Kalibr's, and the middle lies 7.5 px lower. fx / fy, the middle sideways and the distortion agree. I had expected "agrees".
- **By the rule this cannot be laid on the program,** and the cause is open. The board as told moves the focal length by more than the "agrees" limit (0.25 % for a spacing of 0.3 instead of 0.3030), and what Kalibr was told is not known.
- **But the recording hardly tells the two lenses apart.** On all 1792 pictures Kalibr's leaves 0.779 px and the program's 0.777. From blocks of 10 s the focal length is known to 9 px only, about the size of the difference.
- **Probably more important, seen afterwards and not in the rule: the board seems bent, and then both are too short by about 4 %.** The program's own board check says so on both recordings: middle 3.4 and 3.3 mm towards the camera.
  With the bend solved as well the focal length is **1659 and 1654 px** instead of 1584 to 1595: Kalibr's would be 3.8 % short, the program's 4.5 % (recording 1). *Not proven,* see below.
- Step 1 **passed** on both recordings, with that warning as its only failed line. It is advisory.

## The three lenses

| | Pictures | fx, fy | Mean | Middle | k1, k2 | p1, p2 |
|---|---|---|---|---|---|---|
| **Kalibr**, recording 1 | not known | 1593.62, 1597.11 | **1595.4** | 645.2, 523.5 | -0.099, 0.119 | -0.0044, -0.0001 |
| **Program**, recording 1 | 50 | 1582.85, 1585.84 | **1584.3** | 647.2, 531.0 | -0.110, 0.143 | -0.0034, 0.0001 |
| **Research**, recording 1 | 1789 of 1792 | 1584.52, 1587.43 | **1586.0** | 646.3, 527.9 | -0.106, 0.121 | -0.0037, -0.0001 |
| Program, recording 2 | 50 | 1593.09, 1596.15 | 1594.6 | 645.2, 527.3 | -0.101, 0.116 | -0.0036, -0.0009 |
| Research, recording 2 | 1163 of 1164 | 1592.25, 1595.30 | 1593.8 | 644.6, 526.6 | -0.098, 0.102 | -0.0038, -0.0009 |

## Judged, recording 1

| | Kalibr → program (**decides**) | Kalibr → research | Research → program |
|---|---|---|---|
| Focal length | **-0.69 ± 0.31 %, differs** | -0.59 ± 0.22 %, differs | -0.10 ± 0.22 %, open |
| fx / fy | +0.03 %, agrees | +0.04 %, agrees | -0.01 %, agrees |
| Middle, x | +1.9 ± 1.8 px, agrees | +1.1 ± 1.2 px, agrees | +0.9 ± 1.2 px, agrees |
| Middle, y | **+7.5 ± 1.2 px, differs** | +4.4 ± 0.9 px, open | +3.1 ± 0.9 px, open |
| Distortion | 0.11 px, agrees | 0.09 px, agrees | 0.04 px, agrees |
| **Together** | **differs** | **differs** | **open** |

- **The rule names no cause,** since research against program is open: the error of the focal length (0.22 against 0.2 %) and the middle in y (3.1 against 3 px) are both just over their limits.
- **The program's own choice of pictures is not it:** all pictures together give nearly the same lens, and twenty other even choices of 50 give 1580 to 1593 px (spread 3.5), none Kalibr's 1595.4.
- **Open are** Kalibr's choice of pictures (it need not be even, and by the blocks of 10 s which stretch counts can move the focal length by the whole difference), its corners, which were never compared, and the board it was told.
- **k3 is not the cause here:** free, it moves the focal length by 0.02 %. The rig's case of KI-63 is not seen either: leaving out the worst fitting pictures moves it by 0.04 px.
- **Spacing:** with 0.3 instead of 0.3030 the focal length is 3.9 px shorter still, and the misfit grows from 0.78 to 0.89 px. So 0.3030 fits these pictures better. Had Kalibr been told 0.3, its value should come out shorter, not longer, so that would not explain the difference.
- **Recording 2** (shown): the program gives 1594.6 px, 0.05 % from Kalibr's. Its own two results lie 0.65 % apart. So on this data the program differs from itself by as much as from Kalibr.
- The checks on the way held: my solve on the program's pictures gives the program's lens to every digit shown, no board was left out by the corner search, print decided as 2 bits and separated.

## Afterwards: the board's shape

*Not in the rule. Research solve, all pictures.* Three numbers for the bend free, then all eleven (bend, and unevenness in the plane):

| | Board flat | Bend free | Eleven free |
|---|---|---|---|
| Recording 1 | 1586.0 ± 9 px | **1658.8 ± 3** | 1657.8 ± 1 |
| Recording 2 | 1593.8 ± 6 px | **1654.4 ± 4** | 1658.5 ± 2 |
| Apart | 7.8 px | 4.4 px | 0.7 px |
| Misfit, recording 1 / 2 | 0.781 / 0.801 px | 0.733 / 0.736 | 0.717 / 0.720 |

- **With all eleven free the middle of the picture moves too,** from y 527 to 554 and 550 px, far more than the 7.5 px between the tools.
- **The bend:** middle 3.8 mm towards the camera along the rows and 2.1 mm along the columns, alike on both recordings within 0.05 mm (errors 0.1 to 0.3).
- **It looks like the rig's AprilGrid** (the owner has only one). The eleven numbers make this board 1.8 and 1.5 mm narrower at tags 30 to 35 than at the other end; the owner's ruler found
  [2 mm on the rig's board](aprilgrid_measured_result.md), on the same side. fx / fy is 0.18 to 0.19 % off with a flat even board, on the rig 0.20. Likely, not proven.
- **For the bend:** two recordings give the same bend and then nearly the same focal length, and the block error on recording 1 falls to a third. The program's check says the same, but from the same pictures, and it was misled on the checkerboard in the same way. The rig's AprilGrid was
  seen bent the same way on 2026-12-11 (7.0 and 2.4 mm by the check, here 3.3 and 1.6), and its middle did stand out when the owner looked on 2026-12-23 ([KI-23](../known-issues.md)). It was pressed back since, so today's board cannot confirm it.
- **Against it:** the same kind of solve gave a bend for the checkerboard which [the owner's straight edge refuted](board_bend_result.md). There it was 1 mm, here nearly 4. The misfit falls by only 6 to 10 %, and 0.72 px stay unexplained;
  the rig's AprilGrid leaves as much (0.76), its checkerboard 0.14. Recordings minutes apart share such a cause, so their agreement is no independent proof.
- **mscal's own two corner styles make no difference:** searched as not separated, the flat board gives 1586.0 px on recording 1, the same. Bend and focal length also stay (1659.4 and 1656.7).

## What it means for KI-63

- **Two tools within 1 % of each other are no proof that the value is right.** Both take the board as flat. If it is bent as the pictures say, both are about 4 % short, some six times their difference.
- **Step 1 states 0.27 % for its focal length (4 px); blocks say 0.7 % for the same 50 pictures (11 px),** and a bent board would be 4 %.
- **Here a check did notice something:** `board_shape` is the only one, and it is advisory, so the calibration passes all the same. That is a question for the owner or the managing session, not decided here.
- Nothing is changed by this: no setting, no calibration.

**What would settle it:** one recording of that camera with a board known to be flat (the same lens, not refocused).

## Faults

- **The script did not follow the rule at one place.** It answered "open" for any error over the "agrees" limit, before asking for "differs". The first run therefore called the focal length "open". The rule's text counts; corrected and run again, all
  numbers the same. The deciding verdict, Kalibr against the program, was "differs" both times (first by the middle alone). **Two others changed from "open" to "differs":** Kalibr against the research solve, and the program's recording 1 against 2.
- Kalibr's share of the error is an assumption, as the rule says. The focal length passes "more than twice the error" narrowly (0.69 against 0.61).
- That Kalibr's file belongs to recording 1 is known from its name only.
- Step 1's code is that of 71f3914; it is unchanged on `next` (compared). The other binary was used so that nothing had to be built.
