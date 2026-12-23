# A correlation check that a few wrong poses do not decide (KI-42)

Research by the camera + IMU method session, asked for by the managing session so that the owner can be asked a yes or no. **Plan and limits, written at 22:09 on 2026-12-23 before any number of a new measure was calculated.** No program code; the mandatory check (at least 0.9) is not touched, and no recording is made to count.

Known beforehand: the table in KI-42 (without the worst 1 % of pairs, picked by the difference of the turning *speeds*, the rig's five read 0.93 to 0.99; with the gyro 1 s beside its time 0.31 to 0.60). So for the rig's five the outcome of the first measure is nearly known. That is why the limit is not fixed on them.

## The measures

All use the program's pairs of neighbouring pictures (at most 1.6 picture intervals apart), its turning speeds, and its search for the time shift (+-0.1 s).

| | |
|---|---|
| **M0, present** | the correlation of the two turning speeds at the best shift; every pair counts the same |
| **M1, left out** | at M0's shift the rotation is solved as the program does; of the pairs which that solve leaves out (over three times the middle difference, at least 0.02 rad/s) the worst are left out of the correlation, **at most 1 %** of all pairs; then the shift is searched once more without them |
| **M2, weighed** | each pair weighs 1 / (1 + (s / 0.05 rad/s)^2), s being the uncertainty of its turning speed from the corners of its two pictures at 0.5 px. 0.05 rad/s is the program's own limit for the residual of the turning. What the gyro says plays no part in the weights |
| **M3, both** | M2's weights and M1's leaving out |

1 %, 0.5 px and 0.05 rad/s are fixed here and not tuned.

## What must pass, what must fail

**The limit is fixed on set A, tried on set B, and only then read on the rig's five.**

- **Set A:** EuRoC `imu_april`; TUM-VI `calib-imu1` and `calib-imu2` (1024 px); simulated: the guide's recipe with the whole board in view, and one in which the board is cut by the picture's edge for part of the time (corner noise 0.3 px, the rig's IMU noise), three seeds each.
- **Set B:** TUM-VI `calib-imu3` and `calib-imu4`; three more seeds of each simulated kind.

**Must pass:** all of them as they are.

**Must fail,** each made from every one of them:

| | |
|---|---|
| F1 | the gyro of another recording of the same set, laid over its time |
| F2 | the gyro beside its time by 0.3, 1 and 3 s |
| F3 | the gyro's clock jumps by 0.1 s in the middle; and by 0.2 s |
| F4 | hardly any turning: only the 10 s stretch in which the rig turned least |
| F5 | 10 % of the pictures with a pose that is 10 to 60 deg off (random axis) |

**Looked for as well, no limit:**
- *How small an error of time each measure still fails.* A steady shift inside +-0.1 s is **found** by the search and is no error, for the present check either. So: the smallest steady shift beyond the search window, and the smallest jump in the middle, that fail (5, 10, 20, 50, 100, 200, 300 ms).
- *How many wrong poses each measure bears:* 0.1, 0.3, 1, 2, 5 % of the pictures.
- *Turning about one axis only.* The turning speeds agree there, so **no** correlation can fail it. It is the job of another mandatory check (turning in the smallest direction, at least 0.2 rad/s). Whether that one fails it is shown.
- *A tag read with a wrong number (KI-36)*: in one picture and in 10 %; the pose solved again with it, and the program's gate of 3 px applied. If the gate takes the pictures out, that is said.

## The rule for the limit L of a measure

L is the smallest hundredth above everything that must fail in set A, **but never under 0.90**: the new check may not be looser in its number than today's.

A measure is **worth proposing** if
1. every recording of set A that must pass reads at least L;
2. in set B everything that must pass does so, and everything that must fail does so, with that L;
3. it fails at least as many of the must-fail cases of A and B as M0 at 0.90;
4. the smallest jump of the clock that it fails is at most one step of the list larger than M0's.

If more than one is worth proposing, the one with the larger distance between the lowest that must pass and the highest that must fail in set B is named; if they are within 0.02, M1, as the simplest to explain. If none is, that is the answer.

**Then the rig's five are read with it,** and nothing follows for them: 174713 does not count by the rule in force.

## Expected

M1 bears 1 % and breaks between 1 and 2 %. M2 helps where small pieces are the trouble (the rig), not against wrong poses of whole boards (F5's small shares), so M3 is the likeliest. F4 is the danger: with little turning, noise decides, and the weights change what counts as noise. For the time errors I expect no loss: leaving out 1 % cannot hide an error that touches every pair.
