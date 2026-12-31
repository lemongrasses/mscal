# Step 1: a start for `surroundings` where one scan is not enough (KI number at landing)

> **Not on `next`.** The change this rule is for is only on the branch `work/lidar-imu-open-place` (c410591), which is kept. It was judged with the rest and does not land: [RESULTS_JUDGE_OPEN_PLACE.md](RESULTS_JUDGE_OPEN_PLACE.md).

Written 2026-12-31 17:07:21, before the program was changed or run for it. A miss stays a miss; no limit is lowered (share 0.30, rms 0.08 m, gate 0.15 m stay).

## Known before (counts outside the program, nothing fitted)
- One scan of 32 lines outdoors puts 17-24 % on flat cells, ten put 45 % (vehicle session). The map holds one scan until one is placed.
- NEW, forward_share.py, up to 8 scans of each kind, all five recordings: the FIRST pass fails too. It compares a scan with the one before it, and even
  started at the gyro's turn its share is 0.13-0.29, never 0.30. On failure it keeps its prediction, which was never anything but "no motion".
  So every later pass starts from no motion. Step 1 cannot cure that; it is step 2.
- zero_steps.py: 429 steps written as < 30 % of the gyro's; 402 are failed scans, 27 accepted ones (share mostly just over 0.30).
- Made-up open place (open_place.py; 32 x 512, flat ground, eight boxes, sky): one scan 0.13-0.22, ten 0.67-0.72.
  A scan turned about the vertical by 3 to 90 deg still finds 0.40-0.45, nearly all on the ground. The share cannot see such a slip on open flat ground.

## The change (map_pass, growing pass only)
1. Until a scan has been placed the map holds the last 10 scans, not the last one, each carried on with the motion of the pass before. Older ones leave.
2. A scan placed while the map holds ONE scan: everything as today, to the last digit.
3. Otherwise the start is closed by the first placed scan, on approval. When 10 scans have been placed (or the recording ends), all start scans leave
   the map and are walked through backwards, the newest first, each matched with the map of later scans only and carried on from the scan after it.
   Placed: it counts and joins the map. Not placed: failed for good. So no start scan vouches for itself or for another one unseen.
4. Same share, rms and gate as everywhere.

## Judged
Made-up (new test, truth known; the rig starts at rest, then up to about 0.3 deg and 2 cm a scan):
- M1 today's program places 0 scans (the test fails).
- M2 changed: at least 95 % placed; placed poses at most 5 cm and 0.5 deg from the truth, seen from the middle scan.
- M3 a foreign scan as scan 0, and one as scan 2, with many and with few points: each counted as failed; at least 95 % of the others placed; M2's limits.
- M4 from scan 3 on the place is turned about the vertical (34 deg; 10 deg): the step across is counted as failed.
  PREDICTED TO MISS (see the 0.40-0.45 above). It would miss at any other place in a recording too, so it is no fault of the start; but until now nothing
  started in such a place. If it misses: said so in the report, and I propose that nothing lands before the check against the gyro (step 4) stands.
- M5 every test there is stays as it is and passes; one simulated room recording and OdometryFollowsTheTrueMotion give the same path to the last digit.
Real (no truth but that the robot stands: wheels and gyro):
- R1 073327: at least 205 of 215 placed (first and last sweep are not whole); placed poses within 5 cm and 0.3 deg of their middle. The step's refusal (no turning) is right.
- R2 first 8 s of 083152, 082925, 083557, 085837, all standing: at least 90 % placed, same limits.
Reported, not judged:
- 085837 from 24.4 s for 10 s: a start while driving. Prediction: may fail, the first pass gives no motion.
- 083152 whole. Prediction: starts, then loses the first fast turn; a wrong turn may count as placed on the ground's share. It must be refused by the checks; wrong and passed = stop.
- time against today on the simulated room.
Step 1 holds when M1, M2, M3, M5, R1, R2 hold. The four starts are all at rest: a start in motion is covered by the made-up test only up to its slow speed.
