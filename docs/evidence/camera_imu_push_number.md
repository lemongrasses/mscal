# "Hardly moved": a number for each direction with gravity taken out

Research by the camera + IMU method session, asked for by the managing session on 2026-12-23. No program code. **Plan and limits, written at 22:00 on 2026-12-23 before any number was calculated**; results are added below them. Known by then: only how many pictures and samples each recording has.

## The question

The page's note "The rig was turned but hardly moved" hangs on `accel_dynamic_rms`: the root mean square of |a| minus gravity while the board is in view, limit 0.2 m/s2. It decides the note only, never ENOUGH or a check. A push at right angles to gravity changes |a| only at second order: by the managing session's and gui-polish's calculation, 20 cm each way in 2 s reads 1.40 m/s2 up and down, and 0.07 forward or to the side (KI-40).

## The number

For each IMU sample in view: the accelerometer, turned by the integrated gyro (bias taken off) into axes that stand still for a window of 10 s, minus the window's mean. The mean is gravity, as a push goes back and forth; it is taken over **all** samples, also where the board is lost, or a push cut in half would be taken for gravity. Turned back, averaged over 0.2 s, and given as a root mean square, over the samples in view, along three directions of the **camera**: forward (its view), sideways, up and down.

- **Attitude from the gyro, not from the board.** It needs no board and no camera calibration, has a value at every sample and also where the board is lost in a fast push. The gyro's bias is known from the rotation solve that the page makes anyway. Its weak point is drift: 0.01 deg/s left over is 0.1 deg in 10 s, or 0.02 m/s2 of gravity leaking in. The board's attitude serves as the control.
- What it is not: turning the rig about a point away from the IMU moves the IMU too, and counts as movement. That is right physically, but it is not a push, and it may well be **larger** than one: circling by 6.5 deg at 35 deg/s about a point 26 cm away gives about 0.6 m/s2, the guide's push, spread over the time in view, about 0.5. So P1 asks first whether the number can tell the two apart at all.
- Times: 12-22 number 1 and 170834 have an IMU stamp that stands still. Their samples are timed by an even count (10 ms), not by their bunched arrivals. The other three have their own stamps.

## What I doubt before any number

In the equations the lever arm hangs on how fast the *turning* changes, not on pushes; a push feeds the scale (and focal length). So the number may say truly whether the rig was moved, and still say nothing of the lever arm's spread. The test must be able to show that, so turning is judged beside it.

## Tests and limits

**P1, simulated** (known motion, the rig's IMU rate and noise, the rig held level and tilted by 30 deg). Pushes are along the **camera's** axes.
- *P1a, is it right:* 20 cm each way in 2 s along each direction in turn. Limits: the pushed direction reads 1.40 +- 10 %; the others under 0.10; standing still under 0.05. Shown beside it: today's number.
- *P1b, can it carry the note:* turning only (the guide's circling and rolling, no push), about the IMU itself, about a point 10 cm and one 26 cm away; and the guide's whole recipe with its push, 26 cm. **If turning only reads as much as the recipe with its push in the direction of the push (at least 80 % of it), there is no limit to propose: the number cannot say "turned but hardly moved".** Then this ends here and is reported; no other number is invented to save it without a new plan.

**P2, real recordings, only after P1a and P1b** (three of 12-22, two of 12-23, the corners the program found, calibration in use). Limit: gyro and board as source of the attitude differ by at most 0.05 m/s2 or 10 % in each direction, whichever is larger. Shown: each direction's number for each recording, and today's.

If P1b ends it, the numbers of the five recordings are still shown, as was asked, and decide nothing.

**P3, does it tell good pushing from poor? Only after P2.** Every recording is cut into pieces of 30 s; a last piece under 20 s is left out. That gives 6, 7, 3, 3 and 10 pieces (12-22 numbers 1 to 3, 170834, 174713). Two recordings have too few for a sign of their own: they count in the ranks of all pieces, and are shown, but signs and thresholds are judged on the three long ones. A piece without a lever arm is ranked as the worst, and the count is given: leaving it out would flatter the number. For each piece, with gyro attitude: the numbers for three directions; the turning (its smallest direction, as the rule's); the lever arm's distance from that of the *rest* of the same recording; and how much worse the piece's lever arm predicts the accelerometer of the *other* recordings of the same day (the mean, where there are two) than each one's own best. "It predicts" only if **all** hold for the smallest or the sum of the three directions:

| | Limit |
|---|---|
| a. Rank correlation with the distance, all pieces, ranks taken within each recording | -0.5 or stronger, and under 1 in 200 of 10000 shufflings within the recordings as strong (two numbers are tried, so 1 in 100 for both together) |
| b. The same sign in the three long recordings | all three |
| c. With the turning's ranks taken out | still -0.3 or stronger |
| d. With the prediction of the other recording instead of the distance | -0.3 or stronger |

All other combinations are shown and decide nothing.

**d can only refute if it can see.** In the CAD question this prediction could hardly tell nine calibrations apart. So first, on these recordings, the smallest displacement of the camera that it notices is worked out (`e47_held.py`). If the pieces' middle distance is below that, d is **undecided**; P3 then does not hold, and that is no evidence that pushing does not matter.

**The limit for the note.** If P3 holds: the value that best parts the pieces, found without one long recording and tried on that one, three times; it is proposed only if in all three the pieces above it have at most half the median distance of those below it. If a tried recording has no piece on one side, that is a miss, not a pass. If P3 does not hold: **no limit is proposed as a sign of a good result.** Then only what the note says literally can be judged, moved or not moved, and the proposal is a value between standing still or turning only (simulated) and the push the guide asks for, named as such.

**What it cannot show.** Five recordings, one rig, one person or few; pieces of one recording are not independent. 174713 does not count by the choice rule and is used here for its motion only. Nothing here chooses a calibration or changes a verdict.
