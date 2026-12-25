# The board is lost in fast turning: what should the program say?

*Dataset replay of the rig's own recordings, plus what earlier runs already showed. Asked for by the managing session on 2026-12-25, 14:15. No code is changed here.*

## The rule for the second look, written 2026-12-25, 14:19, before it was run

The first look (`e88_lost_in_fast.py`, 14:16) carried the camera's attitude by the gyro through the pictures without a board, and counted the board as inside or cut with a margin of 10 px. But the outline carried that way is off by 57 to 133 px in one of ten pictures, so near the edge it says nothing. The second look:

1. **Three bands.** "Inside" is further from the edge than the recording's own error (nine tenths of the pictures **in fast turning** that show the whole board lie within it), "out" is beyond the edge by more than it, the rest is undecided, and so are pictures nobody can carry to.
2. **A cause is named for a recording only if it has more than half of all pictures lost in fast turning, with the undecided ones counted against it.** Otherwise "both or not known".
3. **Blur** is not what "inside" means. It is supported for a recording only if, for boards surely inside, the share found falls with the speed of the board's **image** (px/s, mean of its four corners): at least 30 points lower in the fastest group than in the slowest, and nowhere more than 10 points higher in a group than in the next slower one. Groups with fewer than 20 pictures are left out. Turning about the view axis moves the middle of the board little, so rad/s alone cannot show it.

"Fast" is the program's own limit, 0.52 rad/s (`kFastTurn`). The first look used 0.6, so its shares are not those the page would have seen.

## What came out (14:20)

`e88_lost_in_fast.py` on the stored corners, all pictures of each recording. The page looks at fewer pictures live, so its own counts may differ.

| Recording | Lost in fast turning | Surely out | Surely inside | Undecided, not known | Named by the rule | Blur by the rule |
|---|---|---|---|---|---|---|
| 12-22, 153555 | 788 of 1193, 66 % | 282 | 374 | 132 | neither | supported |
| 12-22, 164403 | 673 of 1062, 63 % | 66 | 470 | 137 | **inside** | not supported, see below |
| 12-22, 165134 | 278 of 751, 37 % | 76 | 83 | 119 | neither | supported |
| 12-23, 170834 | 34 of 623, 5 % | 21 | 3 | 10 | **out of the picture** | not supported |
| 12-23, 174713 | 219 of 1642, 13 % | 138 | 64 | 17 | **out of the picture** | not supported |
| 12-24, 203607 | 480 of 1145, 42 % | 251 | 61 | 168 | **out of the picture** | supported |
| 12-24, 204223 | 291 of 985, 30 % | 60 | 135 | 96 | neither | supported |

Of boards surely inside the picture, so many of 100 were found, by the speed of the board's image:

| px/s | 153555 | 164403 | 165134 | 170834 | 174713 | 203607 | 204223 |
|---|---|---|---|---|---|---|---|
| under 250 | 100 | 100 | 100 | 100 | 100 | 100 | 100 |
| 250 to 500 | 100 | 88 | 100 | 100 | 100 | 100 | 100 |
| 500 to 1000 | 99 | 44 | 100 | 100 | 99 | 100 | 100 |
| 1000 to 1500 | 75 | 12 | 97 | 100 | 95 | 100 | 99 |
| 1500 to 2500 | 10 | 4 | 78 | 98 | 92 | 88 | 84 |
| over 2500 | 6 | 23 (of 31) | 10 | 100 (of 27) | 76 | 27 | 27 |

- **Both causes are real, and which one it is differs from recording to recording.** The page cannot know it from "fast and lost" alone.
- 164403 misses the rule for blur because its last group (31 pictures) lies 19 points above the one before. That stays a miss. Up to 2500 px/s it falls more steeply than any other.
- The outline carried by the gyro is off by 36 to 153 px in one of ten pictures. That is why up to 43 of 100 lost ones (165134) stay undecided or not known.
- The page's sentence comes at a third lost: by these counts in 153555, 164403, 165134 and 203607, not in 204223.
- The first look at 14:16 used 0.6 rad/s and a margin of 10 px. Its shares are replaced by these.

### Does slower turning cure "the motion and the IMU's agree too little"?

`e72_why.py away`, today's method, limit 0.9. Pictures are left out **afterwards**; that is not the same as a recording turned more slowly. 174713 is not in the table, its run was stopped to leave the PC to another measurement; its whole boards gave 0.999 instead of 0.855 on 12-23.

| Correlation | 153555 | 164403 | 165134 | 170834 | 203607 | 204223 |
|---|---|---|---|---|---|---|
| all pictures | 0.805 | 0.870 | 0.915 | 0.968 | 0.796 | 0.834 |
| without turning over 1 rad/s | 0.619 | 0.656 | 0.723 | 0.868 | 0.553 | 0.695 |
| only whole boards | 0.999 | 0.890 | 0.997 | 1.000 | 1.000 | 0.999 |

- **Nothing here speaks for "more slowly": it got worse in all six.**
- **"The whole board in the picture" is supported in five of six.** In 164403 random draws of as many pictures do as well; there most of the fast turning was lost inside the picture, and only 0.06 rad/s of turning was left.

## Calculated: what a smaller turn does

At 2400 px, board of 0.50 m at 2.5 m, swung like a pendulum. "Strength" is what the 0.20 rad/s are asked of, when each axis gets a third of the time and no picture is lost.

| Turn | Fastest moment | Board's image | Strength |
|---|---|---|---|
| 15 deg to each side in 2.0 s (about as on 12-24) | 0.82 rad/s | 1970 px/s | 0.34 |
| **6.5 deg in 1.2 s** | 0.59 | 1430 | **0.24** |
| 6.5 deg in 1.5 s | 0.48 | 1140 | 0.19 |
| 6.5 deg in 1.8 s | 0.40 | 950 | 0.16 |
| Sideways tilt, 15 deg in 2.7 s | 0.61 | 210 at the board's corner | 0.25 |

- **A smaller turn at a quick pace helps with both causes at once:** the board stays in the picture, and its image moves more slowly than with the wide swing.
- **Smaller and also slower is too weak.** One axis after the other already misses 0.20 at 1.5 s; only the circle, which turns about two axes at once, has room for 1.5 s.
- **"For longer" cures nothing:** the strength is an average over the time, not a sum.
- **The sideways tilt is not a case for "slower" or "less far":** it hardly moves the image and does not take the board out of the picture.

## The sentences

| Where | Now | Proposed | Rests on |
|---|---|---|---|
| Page, boards lost in fast turning; nodding or left-right (`Ask::TurnSlower`) | "Turn the rig back and forth more slowly, and for longer, about the IMU's y axis: nod it up and down." | **"Turn less far, but keep it quick: there and back in a little over a second, with the whole board in the picture."** With the axis and "nod it up and down" as now | measured: out of the picture named in 3 of 7, blur supported in 4 of 7; calculated: helps with both, and slower is too weak |
| The same, when the axis still missing is the sideways tilt (on the rig the IMU's x axis) | the same | the sentence for "more" as it is (`Ask::TurnMore`), never "slower" | calculated |
| The same, in the guide, for afterwards | "A shorter exposure helps most" | **"If the board is lost although all of it is in the picture: press Stop, set a shorter exposure in the camera's driver, and collect again."** | measured: 12-22 lost most boards inside, blur supported in 2 of 3; calculated: 1.5 px of blur for each ms at 35 deg/s. "Helps most" is not shown |
| Agreement too low: after collecting, on the page's note, in the result's advice, in the guide | "turn more slowly and keep the whole board in the picture" | **"Keep the whole board in the picture all the time: turn less far, or step back."** | measured in recordings (table above); that a new recording made so passes is only reasoned |

- **Why the exposure is second on the page:** it needs Stop and the driver; a smaller turn can be tried at once. In the recipe, before the recording, it stays first.
- **"Step back"** is for boards of this size: 2.5 m is the recipe's distance. From further away one px of focal length moves the camera's place more.
- **The moving picture** beside the sentence should turn less far instead of slower, 6.5 deg to each side in 1.2 s.
- **Later, if wanted:** the page could tell the two causes apart by where the board was in the last picture that showed it, and then ask for the shorter exposure at once. Not needed for these sentences.
- **Nobody has tried these sentences on the rig.**
