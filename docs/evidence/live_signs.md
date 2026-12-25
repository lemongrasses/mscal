# What the signs of step 2 rest on: part of the board, too near, light to spare

2026-12-25. Step 2 (camera + IMU) while it is collected. The page marks the edge of the picture that the board goes over, says "only part of the
board", and asks for the board in the middle when that happens often. It says "too near: step back" when the picture has no room for the guide's circle beside the
board, and it hints at light to spare when the exposure can be shorter. **None of this is a check**: no limit, bar, note or verdict reads it. It has not been used on the rig yet.

Rig recordings are of the owner's rig (one board of 6 x 6 tags, one lens, 1920 x 1200), replayed on a PC. Public recording: EuRoC `imu_april`.

## Why part of an AprilGrid is not enough: two thirds

A flat board seen in part has two attitudes that explain the picture nearly as well, and the wrong one is taken now and then. Share of the pictures whose
attitude is off by over 1 deg, by the corners found of 144 (rig recordings; counted by the research session, `research/camera_imu/e76_flips.py`;
all corners found, with no area of use applied):

| corners | 174713 | 203607 | 204223 |
|---|---|---|---|
| 12 to 31 | 79 % of 167 | 89 % of 161 | 75 % of 72 |
| 32 to 47 | 44 % of 124 | 69 % of 52 | 65 % of 51 |
| 48 to 95 | 26 % of 798 | 39 % of 337 | 29 % of 379 |
| 96 to 143 | 1 % of 1501 | 0 % of 406 | 1 % of 578 |
| all 144 | 0 % of 3112 | 0 % of 859 | 0 % of 1386 |

From 96 on no picture is off by over 3 deg. So the line is 96 of 144, two thirds. It depends also on which part is missing, not only on how much. **As a line
for a sign it is fine; as a limit in a check it would need its own test.**

A checkerboard is found whole or not at all; nothing marks a cut one yet.

## What the pictures show, and how often the page would ask

The corners as the live view finds them, about five pictures a second (EuRoC half as many). *Cut*: under two thirds were read, under two thirds lie in the picture, and the board goes
over an edge. *Gone*: no board, less than a second after it went over an edge. The advice comes when over a quarter of the last ten seconds' pictures are cut or
gone, ten pictures at least, and goes when that is under a tenth.

| recording | all | two thirds or more | cut | in view, not read | gone | no board | the advice stands | comes |
|---|---|---|---|---|---|---|---|---|
| rig 12-22 15:35 | 45 % | 17 % | 8 % | 5 % | 8 % | 17 % | 47 % of the time | 1.4 times a minute |
| rig 12-22 16:51 | 32 % | 24 % | 3 % | 9 % | 7 % | 24 % | 25 % | 1.5 |
| rig 12-23 17:08 | 66 % | 19 % | 10 % | 3 % | 3 % | 0 % | 28 % | 1.2 |
| rig 12-23 17:47 | 45 % | 24 % | 10 % | 12 % | 6 % | 3 % | 29 % | 1.0 |
| rig 12-24 20:36 | 34 % | 17 % | 17 % | 6 % | 17 % | 8 % | 68 % | 1.4 |
| rig 12-24 20:42 | 46 % | 18 % | 10 % | 11 % | 7 % | 7 % | 44 % | 0.8 |
| EuRoC `imu_april` | 43 % | 46 % | 3 % | 6 % | 2 % | 1 % | 14 % | 0.8 |

- None of the rig's six passed; EuRoC's passes, and is asked for 14 % of the time too. So the advice is no sign of a recording that fails.
- The limits (a quarter, a tenth, ten seconds) were chosen on four of these recordings and are not tuned. Five seconds, or other shares, change how long the advice stands, not
  which recordings have it.
- Where the rest of the board lies comes from a flat fit through the corners that were read. Tried on pictures that show all of it, with only some of the tags
  used: two tags place the board's outer corners to 4 % of its width on the rig and to 21 % through EuRoC's wide lens (95 pictures of 100); more tags do better.

## Too near: is there room for the guide's circle

The guide asks for a circle of 6.5 deg with the whole board in the picture. **Room** is half of what the picture has beside the board when the board is in its middle, up and down or left
and right, whichever is less, in degrees through the camera calibration in use. It depends on how large the board is in the picture, not on where it is there. So it holds for another
lens and another board too.

| | room | on the rig | |
|---|---|---|---|
| The circle | 6.5 deg | 1.88 m | no hand is that steady |
| The sign comes under | 7.5 deg | 2.18 m | middle value of the last five seconds, five pictures at least |
| The sign goes from | 7.8 deg | 2.28 m | |
| The page's distance, before the start and beside the sign | 8.3 deg | 2.48 m, said as 2.5 | the circle and 1.8 deg for the hand; said to 10 cm |

7.5 and 8.3 are two numbers on purpose: who stands where the page says must not see the sign, and one step nearer is no reason for it. **As a line for a sign it is fine; as a limit in a
check it would need its own test.** Nothing is said without a camera calibration, or where the board's size is not known (several checkerboards).

What the distance does to the board in the picture, for the rig's lens and board and the guide's circle with an unsteady hand (geometry, no pictures: a hand unsteady by 0.8 deg;
the research session, `research/camera_imu/e85_movements.py`, in [the rig's recordings of 12-24](rig_recordings_20261224.md)):

| from | 1.83 m | 2.07 m | 2.3 m | 2.5 m |
|---|---|---|---|---|
| pictures with the whole board | 86 % | 95 % | 99 % | 100 % |

The recordings, replayed through the program's own session with the calibration of 12-24 in use (EuRoC with the published one), every fourth picture (EuRoC every eighth). Room and distance as the
page would show them, middle value of the pictures with 12 corners or more; the sign in so many of these:

| recording | pictures | with 12 corners | room | from | the sign stands |
|---|---|---|---|---|---|
| rig 12-22 15:35 | 1047 | 783 | 6.7 deg | 1.95 m | 99 % |
| rig 12-22 16:51 | 601 | 412 | 7.5 deg | 2.18 m | 49 % |
| rig 12-23 17:08 | 457 | 445 | 6.9 deg | 1.98 m | 99 % |
| rig 12-23 17:47 | 1527 | 1388 | 6.9 deg | 1.99 m | 88 % |
| rig 12-24 20:36 | 620 | 462 | 6.3 deg | 1.83 m | 98 % |
| rig 12-24 20:42 | 709 | 607 | 7.1 deg | 2.05 m | 99 % |
| EuRoC `imu_april` | 180 | 176 | 12.6 deg | 1.06 m | never |

- The rig's six were made from too near by this line, one of them (12-22 16:51) about half of the time. None of the six passed. That does not show that the distance was the reason: there is none
  from further away to compare with.
- The distance is worked out from how large the board is in the picture. For the last three recordings it is within 4 cm of what the research session got by solving for the
  camera's place (1.95, 1.83, 2.06 m).

## What was compared and tested

- The program against the analysis above, picture by picture, 450 pictures of two rig recordings: the same corners, shares, edges, cut and advice.
- Synthetic tests: `test_board_in_picture` (each edge, a corner, upside down, a covered half, gone for a second, the ten seconds), `test_guide_circle` (the room, the
  distance for several lenses and boards, when the sign comes and goes), `CollectVerdictTest` (the advice changes and nothing else; "too near" changes nothing), `CollectViewEdges`,
  `CollectViewSize`, and with a scripted camera through the page `GuiSimple.ABoardThatIsCutAgainAndAgainIsToStayInThePicture` and `GuiSimple.TooNearIsSaidUntilTheCircleHasRoom`.
- Not seen: the page on the rig's screen, and whether a person turns the rig better with it.

## Light to spare: a hint, and why it is not an alarm

*At the limit*: of the found board's white in the 960 px preview, half or more is at 250 or more of 255 (white: what is lighter than halfway between the board's dark and its
light, inside the hull of its corners). The hint comes when over half of the last 50 pictures with the board are at the limit, ten at least, and goes when under a
quarter are. Step 2 only: there the rig turns, and a shorter exposure blurs less.

What a shorter exposure is good for:
- Calculated: at 35 deg/s and about 2400 px each millisecond of exposure is 1.5 px of blur ([the recipe](step2_recipe.md)).
- Measured by the research session: boards surely inside the picture are found less often the faster their image moves, by its rule in 4 of 7 recordings of the
  rig ([what to say when the board is lost](turning_words.md)).
- **Not shown: that the exposure made any recording fail.**

| recording | white, middle value | pictures at the limit | the hint stands | corners inside the printed tag |
|---|---|---|---|---|
| rig 12-22 15:35 | 211 | 0 % | never | 0.10 % of a tag's side |
| rig 12-22 16:44 | 231 | 15 % | 37 % of the time | not measured |
| rig 12-22 16:51 | 253 | 64 % | 74 % | 0.49 % |
| rig 12-23 17:08 | 255 | 85 % | 98 % | 0.66 % |
| rig 12-23 17:47 | 255 | 96 % | 99 % | 0.89 % |
| rig 12-24 20:36 | 255 | 93 % | 99 % | 0.82 % |
| rig 12-24 20:42 | 255 | 97 % | 96 % | 0.75 % |
| EuRoC `imu_april` | 255 | 100 % | 98 % | **none** (-0.03 %) |
| EuRoC `cam_april` | 255 | 98 % | (step 1) | not measured |

- **EuRoC's two recordings are at the limit nearly all the time, and pass.** So a white at the limit does not make a recording fail, and the page does not say so. It says that
  there is light to spare.
- Nor does it move the corners by itself. On the rig they lie further inside the tags where the white is at the limit; on EuRoC, at the limit as well, they do not. (A
  tag's side against the distance between the same corner of its two neighbours, in pictures with all tags. The rig is searched with separated corners, EuRoC without. The
  research session finds 0.15 to 0.17 % on EuRoC in two other ways.)
- An alarm "too bright" was the first idea and was dropped for the first reason.
- 200 to 230 as the good range is the research session's advice, not a measured optimum.
