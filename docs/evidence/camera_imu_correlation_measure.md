# A correlation check that a few wrong poses do not decide (KI-42)

Research by the camera + IMU method session, asked for by the managing session so that the owner can be asked a yes or no. **Plan and limits, written at 22:09 on 2026-12-23 before any number of a new measure was calculated.** No program code; the mandatory check (at least 0.9) is not touched, and no recording is made to count.

Known beforehand: the table in KI-42 (without the worst 1 % of pairs, picked by the difference of the turning *speeds*, the rig's five read 0.93 to 0.99; with the gyro 1 s beside its time 0.31 to 0.60). So for the rig's five the outcome of the first measure is nearly known. That is why the limit is not fixed on them.

**Changed at 22:12, still before any number was calculated,** after a second reading found that the first version (commit cd78aaa) would have decided the outcome by its own rule:
1. *The limit L* was to lie above **everything** in the must-fail list. That list holds errors of time so small (a jump of 0.1 s is 0.05 s on each side after the search) that no comparison of turning speeds need notice them. L would then be near 1 and every measure would fail. Now L lies above those that **today's check fails**; what today's check passes as well is counted openly.
2. *Some bad cases need not be bad.* The same simulated motion with other noise is not "another recording"; a motion that repeats can fit itself again 1 s later; a quiet stretch of a lively recording may turn plenty. Each is now defined so that it is truly bad.
3. *The benefit was not asked for.* A measure no better than today's could have been "worth proposing".
4. Small: one wrong picture spoils **two** pairs, so 1 % of the pairs is 0.5 % of the pictures.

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

- **Set A:** EuRoC `imu_april`; TUM-VI `calib-imu1` and `calib-imu2` (1024 px); simulated: the guide's recipe with the whole board in view, and one in which the board is cut by the picture's edge for part of the time (corner noise 0.3 px, the rig's IMU noise), three seeds each. Each seed is **another motion** (strokes, periods and phases drawn anew, periods that do not fit into each other, so that it never repeats), and its poses come from noisy corners put through a pose solve, not from noise added to the attitude.
- **Set B:** TUM-VI `calib-imu3` and `calib-imu4`; three more seeds of each simulated kind.

**Must pass:** all of them as they are. The public ones are used with the reference calibration of their camera, not our own.

**Must fail,** each made from every one of them:

| | |
|---|---|
| F1 | the gyro of another recording of the same set, laid over its time |
| F2 | the gyro beside its time by 0.3, 1 and 3 s |
| F3 | the gyro's clock jumps by 0.1 s in the middle; and by 0.2 s |
| F4 | hardly any turning: the 10 s stretch in which the rig turned least, **where that is under the 0.2 rad/s of the other mandatory check**; else "not applicable"; and one simulated for each seed, held nearly still (under 0.05 rad/s) |
| F5 | 10 % of the pictures with a pose that is 10 to 60 deg off (random axis) |

**Looked for as well, no limit:**
- *How small an error of time each measure still fails.* A steady shift inside +-0.1 s is **found** by the search and is no error, for the present check either. So: the smallest steady shift beyond the search window, and the smallest jump in the middle, that fail (5, 10, 20, 50, 100, 200, 300 ms).
- *How many wrong poses each measure bears:* 0.1, 0.25, 0.5, 1, 2, 5 % of the pictures, turned by 10 to 60 deg, and **one single picture turned by 30 deg**.
- *Turning about one axis only.* The turning speeds agree there, so **no** correlation can fail it. It is the job of another mandatory check (turning in the smallest direction, at least 0.2 rad/s). Whether that one fails it is shown.
- *A tag read with a wrong number (KI-36)*: in one picture and in 10 %; the pose solved again with it, and the program's gate of 3 px applied. If the gate takes the pictures out, that is said.

## The rule for the limit L of a measure

L is the smallest hundredth above every case of set A that must fail **and that M0 fails at 0.90**, **but never under 0.90**: the new check may not be looser in its number than today's. Must-fail cases that M0 passes are listed one by one as "today's check does not catch it either".

A measure is **worth proposing** if
1. every recording of set A that must pass reads at least L;
2. in set B, with that L, everything that must pass does so, and it fails every must-fail case that M0 fails;
3. it fails at least as many of the must-fail cases of A and B as M0 at 0.90;
4. the smallest jump of the clock that it fails is at most one step of the list larger than M0's;
5. **it brings what KI-42 asks for:** in the recordings of sets A and B, at least one of these is passed by it and failed by M0 in the majority of the recordings where M0 fails it: one single picture turned by 30 deg; or the simulated recording with the board cut by the edge, as it is. If M0 fails neither anywhere, the public and simulated recordings do not show the trouble, and that is the answer (**not shown**, nothing is proposed).

If more than one is worth proposing, the one with the larger distance between the lowest that must pass and the highest that must fail in set B is named; if they are within 0.02, M1, as the simplest to explain. If none is, that is the answer.

**Then the rig's five are read with it,** and nothing follows for them: 174713 does not count by the rule in force.

## Details the script settles (`e65_measures.py`, 22:16, before it was run)

- "One single picture turned by 30 deg": 21 pictures drawn one after the other, the middle of the 21 results counts.
- s is taken along the direction of the turning, from the two pictures' corners by the plain least-squares pose.
- Simulated motion: sums of three strokes per axis with periods of 0.7 to 1.7 s, about all three axes (up to 6, 6 and 13 deg), board at 1.9 m (whole) or 1.5 m with an aim that wanders by up to 13 deg sideways and 9 deg up and down (cut); chosen by the turning (0.19 to 0.33 rad/s in the smallest direction; two of the twelve, the cut ones 1 and 5, are just under the 0.2 of the other check) and by how much of the board is seen, before any correlation was calculated; whole tags only, at least four; the rig's camera values, 20 pictures/s, 100 gyro samples/s with 0.002 rad/s noise, camera 12 ms beside the gyro, two minutes.
- The four measures are written again in Python. **M0 must agree with the program's own number to 0.001 on the public dumps,** or nothing else is run.
- The gyro of "another recording" is the next one's in the set, public with public, simulated with simulated.

## Expected

By reasoning only. M1 should win the single wrong picture (two pairs, under 1 % of any recording with over 200 pairs), and break between 0.5 and 1 % wrong pictures. M2 should win the board cut by the edge, if that is a trouble of small pieces, and not the wrong pose of a whole board, as its corners look good. So M3 is the likeliest. F4 is the danger: with little turning, noise decides, and the weights change what counts as noise. For the errors of time I expect no loss: leaving out 1 % cannot hide an error that touches every pair. The rig's five are read by a separate command, only after L is written here and committed.

## Set A and the limit (23:17, 2026-12-23; dataset replay and simulation; written before set B was run and before the rig's five were read)

**By the rule the limit is 0.90 for all three measures:** the highest must-fail case that today's check fails reads 0.888 with each of them (the board cut by the edge, seed 1, clock jump of 0.1 s).

| 9 recordings, 77 must-fail cases | M0 (today) | M1 left out | M2 weighed | M3 both |
|---|---|---|---|---|
| Must pass: passed; the lowest | 9; 0.992 | 9; 0.992 | 9; 0.995 | 9; 0.995 |
| Must fail: failed | 63 | 63, the same | 63, the same | 63, the same |
| One picture turned by 30 deg: passed | **2** | **9** | 3 | **9** |
| 0.5 % wrong pictures: passed | 0 | 9 | 0 | 9 |
| 1 % wrong pictures: passed | 0 | 0 | 0 | 0 |

- The 14 cases that today's check does not catch either: all 8 quiet stretches cut from real or simulated motion (the turning speeds agree there; too little turning is another check's job), and 6 jumps of the clock by 0.1 or 0.2 s in slowly turning recordings.
- The board cut by the edge does not trouble today's check here (0.992 to 0.997). So the simulation does **not** show the rig's trouble with small pieces; only the single wrong picture shows a benefit.

## Set B (23:40, 2026-12-23; dataset replay and simulation; written before the rig's five were read): by the rule NONE of the three is worth proposing

| 8 recordings, 69 must-fail cases, limit 0.90 | M0 (today) | M1 left out | M2 weighed | M3 both |
|---|---|---|---|---|
| Must pass: passed; the lowest | 8; 0.992 | 8; 0.992 | 8; 0.994 | 8; 0.994 |
| Must fail: failed | 59 | **58** | 59 | **57** |
| One picture turned by 30 deg: passed | **0** | **8** | 0 | **8** |
| 0.5 % wrong pictures: passed | 0 | 7 | 0 | 8 |
| 1 % wrong pictures: passed | 0 | 0 | 0 | 0 |

| Condition | M1 | M2 | M3 |
|---|---|---|---|
| 1. All of set A that must pass | met | met | met |
| 2. Set B: fails all that today's check fails | **missed**, 1 of 59 passes | met | **missed**, 2 of 59 pass |
| 3. Fails at least as many as today's | **missed**, 121 of 122 | met, 122 | **missed**, 120 |
| 4. Smallest clock jump failed, at most a step larger | met | met | met |
| 5. Brings what KI-42 asks for | **met**, 15 of the 15 that today's check fails | **missed**, 1 of 15 | **met**, 15 of 15 |

- **The miss is small and of one kind:** a clock jump of 0.2 s in the middle of TUM-VI `calib-imu4` (M1 0.905, M3 0.907; today's 0.898) and, for M3, of `calib-imu3` (0.901; today's 0.890). Leaving out the worst pairs lifts such a case by about 0.01. My expectation "no loss for errors of time" was wrong by that much. Today's check passes jumps of the same size itself in two of set A's recordings.
- With a limit of 0.91 M1 and M3 would have met every condition. **That is seen afterwards and proves nothing:** a limit moved after the numbers needs recordings that neither set held.
- The weights alone (M2) do not help against a wrong pose of a whole board.

## The rig's five, read last (23:42, 2026-12-23; real-hardware recordings, calibration in use): INFORMATION ONLY

None of the measures is proposed, so nothing follows from this table. 174713 does not count, by the rule in force.

| | M0 (today) | M1 | M2 | M3 |
|---|---|---|---|---|
| 12-22, 1 | 0.805 | 0.930 | 0.937 | 0.969 |
| 12-22, 2 | 0.870 | 0.933 | 0.942 | 0.966 |
| 12-22, 3 | 0.915 | 0.955 | 0.979 | 0.987 |
| 12-23, 170834 | 0.968 | 0.990 | 0.986 | 0.994 |
| 12-23, 174713 | 0.871 | 0.962 | 0.954 | 0.984 |

- M1's outcome was nearly known beforehand (KI-42). M2's was not: it never looks at the gyro for its weights and still reads over 0.93 on all five. That fits the finding that small pieces of the board are the trouble on the rig. Neither set A nor set B holds such a trouble, so no test here covers it.
- **One axis only:** the turning speeds agree (0.997 to 1.000 in the 15 recordings that hold such a stretch), as expected. The other mandatory check reads 0.05 to 0.19 there, under its 0.2, and fails every one.
- **A tag read with a wrong number (KI-36):** the pose's gate of 3 px takes out every such picture, in one or in 10 % of the pictures. The correlation never sees them.

## In one line

With M1 (at most 1 % of the pairs left out) and the limit 0.90, 121 of 146 must-fail cases fail (today's check: 122), one single wrong picture no longer fails a good recording (today it fails 15 of the 17, with M1 none), and the rig's five read 0.93 to 0.99 (today 0.81 to 0.97). **By the rule written before, that one lost case means: not proposed.** What is lost: a clock jump of 0.2 s that today's check catches only just.

**If it is taken up again:** a plan with the limit 0.91 fixed beforehand, on recordings that neither set held, with simulated recordings that show the rig's trouble with small pieces.

