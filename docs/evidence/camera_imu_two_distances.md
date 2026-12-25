# Does step 2 settle the focal length better from two distances? The rule

*Simulation only. Written on 2026-12-25, 13:39, before the program for it was changed or run. Asked for by the managing session.*

## Why it could

If the focal length is wrong by a share, the distance along the view is wrong by the same share, and the camera's place takes all of it: distance / focal length, about 1 mm per px from 2.5 m ([derived and seen](rig_recordings_20261224.md)). From one distance, a wrong focal length and a wrong place look alike; only the push tells them apart. From two distances the same wrong focal length gives two different places. So half of the time from nearer and half from further away should tell them apart.

## What is compared

| | Movement |
|---|---|
| **One** | the guide's circle and roll with push, 120 s, all from 2.3 m |
| **Two** | the same, 60 s from 2.0 m, then 60 s from 2.8 m, the walk between them left out |
| *Guide, for information* | the same, all from 2.5 m |

- `e22_recipe.py`: corners made from the true movement, the rig's camera, lost pictures as in recording 3, the smooth error of 0.18 px that gives the rig's turning error, push of 10 cm to each side as in the guide.
- **Changed for this:** the board is cut by the picture's edge only, not at random in half of the pictures. From 2.0 m the circle of 6.5 deg cuts it now and then, and that is part of the price.
- The same 20 sessions (seeds) for each, so they are compared in pairs. The board's size is known.
- Two things each: (a) the true focal length given, (b) one that is 1 % too long given. The gyro attitude method finds the focal length by the accelerometer.

**Settled when the program was written, 14:16, still before its first run:**
- With One and Guide the pictures of the same 6 s in the middle are left out as well, in which Two walks, so that all have as many.
- "Checks" are those of the gyro attitude method, which finds the focal length: turning 0.2, correlation 0.9, scale 0.97 to 1.03, halves 1 deg / 5 ms / 20 mm. With Two the halves are also the two distances. Those of today's method are shown beside them, without deciding.
- "The focal length found" is the given one divided by one plus the share found, which says by how much the given one is too long. *(Written first as "times"; put right after the first session at 14:15, whose control showed it: 5 px with the true one given, 53 with the 1 % too long one. With the right sign -5 and -4.)* Its error is counted against the true one, in px of 2400.
- Sessions 100 to 119, which no earlier run used. The first one is timed; it stays in the count, as nothing can be changed after it.

## What decides

**"Two distances are better" only if all hold:**
1. the focal length found lies nearer to the truth with Two in at least 15 of the 20 sessions (by chance that happens in 2 of 100 cases);
2. its typical error (RMS) with Two is at most 0.7 times that with One;
3. the lever arm with the focal length found is not worse with Two (RMS at most 1.05 times);
4. as many sessions as with One, or more, meet the checks for turning, correlation, scale and halves with the true focal length.

- 1 or 2 missed: **not shown to be better**, and the guide stays with one distance. 1 and 2 met but 3 or 4 missed: said as it is, no change of the guide proposed.
- If with One the focal length is found to better than 4 px already, there is little to gain, and that is said first.
- The check of the method: with (a) and (b) the focal length found must agree within 0.1 % in the middle of the sessions, for each movement. If not, nothing is decided.

**Beforehand I expect** Two to be better by about a third. The real recordings already changed their distance by 20 to 34 cm (standard deviation), and there the accelerometer gave the focal length to 5 to 7 px.

**What it cannot say:** whether the accelerometer's own scale is right, which goes into the focal length one to one; what blur and corners found too far inside do at two distances.

One session is timed first and reported before the rest is run. Not before the suite of KI-57.

## What came out (12-25, 14:46)

*Simulation. 60 sessions, 14:38 to 14:46; judged by `e89_two_distances_judge.py`, written while they ran and before any of their numbers was read.*

**Said first, as the rule asks: from one distance the focal length is already found to 2.9 px (RMS), so there is little to gain.**

**By the rule: not shown to be better. The guide and the recipe stay with one distance.**

| | One, 2.3 m | Two, 2.0 and 2.8 m | *Guide, 2.5 m* |
|---|---|---|---|
| Error of the focal length found: middle; RMS; largest | -1.6; **2.9**; 4.9 px | +0.1; **2.0**; 4.5 px | *-1.8; 3.2; 5.4 px* |
| The same with a 1 % too long one given (control) | -1.3; 2.8 | +0.2; 1.9 | *-1.5; 3.0* |
| Camera's place, RMS, with the focal length found | 3.5 mm | 2.4 mm | *4.0 mm* |
| Camera's place, RMS, true focal length held | 1.5 mm | 1.5 mm | *1.6 mm* |
| Camera's place, RMS, 1 % too long one held | 22.1 mm | 22.5 mm | *24.0 mm* |
| Sessions that meet the checks looked at: true; 1 % too long | 20; **20** | 20; **20** | *20; 20* |
| Halves apart, middle: true; 1 % too long | 1.9; 2.0 mm | 2.1; **8.7** mm | *2.0; 2.1 mm* |

| Condition | Asked | Found | Met |
|---|---|---|---|
| 1. nearer to the truth with Two | at least 15 of 20 | 14 | **no** |
| 2. RMS against One | at most 0.70 | 0.67 | yes |
| 3. place against One | at most 1.05 | 0.68 | yes |
| 4. sessions that meet the checks looked at | not fewer than 20 | 20 | yes |
| Control | within 0.1 % | 0.007 to 0.013 % | yes |

- It missed by one session, and the typical error is a third smaller, as expected beforehand. That is a lead, not a result; the limits stay.
- **A focal length 1 % too long puts the camera 22 to 24 mm off, and no check notices it.** That is the more important number ([KI-59](../known-issues.md)). In detail, by the gyro attitude method:
  - turning, correlation, scale and halves pass in all 60 sessions, with the right focal length and with the wrong one; so does gravity in the 12 sessions in which it was read afterwards (15:06). Two distances show the error a little, the halves lie 9 instead of 2 mm apart, but the check allows 20.
  - Another required check of the program, `residual_rms`, was **not** among those counted here. In the 12 sessions it is 0.105 to 0.127 rad/s where 0.05 is allowed, with the right focal length as with the wrong one (at most 2 % more). So none of these sessions would pass as a whole; the simulated corners jump more
    from picture to picture than the rig's (0.02 to 0.03 there). It does not see the focal length either.
  - Today's method is worse off: 9 to 13 mm with the right one, 47 to 54 mm with the wrong one. Its scale check fails in 58 of 60 sessions already with the right one; the 1 % moves its scale by 0.01.
- The accelerometer finds that 1 % (24 px) in every session, whichever movement, when the board's size is held. So the way to notice it is the focal length by the accelerometer, not a second distance.
- **What the simulation leaves out** weighs more than what it shows: here the accelerometer's scale is right and the corners' errors are drawn anew in every picture. On the rig a scale 0.1 % off is 2.4 px, and corners found too far inside the tags pull all pictures the same way. The three real recordings gave 5 to 7 px.
