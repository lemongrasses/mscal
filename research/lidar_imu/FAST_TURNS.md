# Step 2: fast turns and drift in an open place (KI-52, KI-65), `surroundings` only

> **Not on `next`.** The change this rule is for is only on the branch `work/lidar-imu-open-place` (25eb9a5), which is kept. It was judged with the rest and does not land: [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

Written 2026-12-31 17:46, before the program was changed for it. A miss stays a miss; no limit of the program is changed.

## Known before (real recordings, development; the start put in from outside for diagnosis only)
- The first pass, traced inside the program: 0 of 98 and 0 of 199 pairs good. It compares with one scan (share 0.15 and 0.21, 0.30 needed). Every later pass starts from "no motion".
- 083152, 20 s with the first fast turns (over 200 deg): given a right start, 200 of 200 scans placed and the heading within 0.07 deg of the gyro. Given a start 10 or 20 % wrong in heading, the same
  within 0.1 deg; 30 % wrong in length, within 0.5 deg. So the start is needed, need not be exact, and is not handed back.
- 085837, 10 s of slow driving: 1.8 deg of heading lost and 2 % of length, WITH a right start. The usual way loses 4.5 deg and 15 %, though its slope over the whole recording is 1.0006: a slope hides a slow drift.
  The vehicle session's scratch odometry stays within 0.05 deg there. So a second fault is in our matching.

## Parts, one change at a time
- A. The first pass tries the scan before, as today; where that fails, the last ten scans it has placed, starting from its own last good motion. No gyro.
- B. The drift. Candidates, each tried alone: a gate that narrows; cells looked up beside the point's own; key scans instead of every scan in the map (a robot that stands puts in the same rings again and again);
  a stricter weight. What helps is kept, what does not is named.
- C. Several headings to start from, only if A is not enough. D. A start from the gyro, only if C is not enough, then with a wrong start, and the check against the gyro is then no longer independent.

## Yardsticks
- Turning: the ig2's gyro. The Ouster's own gyro reads 0.4 % less over 200 deg, so 0.5 % of the turning is allowed for.
- Length: the wheels, only where the robot turns slower than 5 deg/s (four wheels slip in turns).
- Development on 083152 and 085837 only. 082925 and 083557 are not run with any trial; they are for step 3.

## Judged, whole recordings
- F1 made-up open place, 32 lines, turn on the spot from rest to 60 deg/s and back: at least 95 % placed, at most 5 cm and 0.5 deg from the truth. Before the change it must fail.
- F2 steps from scan to scan that COUNT and are more than 1 deg off the gyro: none.
- F3 fast steps (more than 2 deg): at least 95 % count.
- F4 heading: over any 10 s of counted scans at most 0.5 deg + 0.5 % of the turning off the gyro.
- F5 length where the wheels can be trusted: within 2 %.
- F6 the usual way: the same path byte for byte. A simulated room, where the scan before is always enough: the same byte for byte after A.
- F7 all tests there are pass unchanged; time at most 1.10 of today's on the simulated room.
- A whole run that passes its checks with a wrong result stops the work and is the first line of the report.
Step 2 holds when F1 to F7 hold on 083152 and 085837. The nine conditions, Hilti and the two recordings held back come in step 3. Nothing lands before the check against the gyro.
