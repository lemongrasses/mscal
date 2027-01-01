# Round 2, piece 3: the path is lost in a fast reversal (KI-65), `surroundings` only

> **Not on `next`.** The change this rule is for is only on the branch `work/lidar-imu-open-place-2` (23d23cb), which is kept. It was judged with the rest and does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

Written 2027-01-01, before the program was changed for it. A miss stays a miss; share 0.30, rms 0.08 m, gate 0.15 m, the gyro's three limits and the 10 deg and 0.5 m of `FALSE_SCAN.md` are not loosened.

## Known before (*real, development:* 083557, OS1-32, a robot that turns from +64 to -63 deg/s within 0.6 s while it drives)
- The rate changes by at most 2.9 deg from one scan to the next. So the prediction is not far off, and it is not the reversal as such that is too fast.
- **One registration goes wrong:** at 140.9 s the first pass places a scan 6 deg off (share 0.31, limit 0.30). Before that the share had fallen from 0.63 to 0.48 within a second. The next one fails.
- **Then there is no way back:** a failed scan carries the motion before on, here the old turning, and each of the following scans begins 9 deg off. Share 0.15 to 0.28 from then on, to the end of the recording.
- The first pass also moves too little there: 0.05 m a scan where the last pass says 0.17 m.

## The change: tried in this order, each alone first
- **A. The planes of the second try are weighted as in piece 1:** a cell that is narrow pulls less. The first pass has such cells too, and it is the pass that goes wrong.
- **B. A way back:** where neither try places a scan, the second try begins again from other headings, 5 and 10 deg to either side about the LiDAR's upright axis; the one with the largest share counts, if it holds the limits. After a loss 10 deg reaches what is needed here.
- C. Only if neither is enough: the second try with the cells of the map passes (0.8, 0.4, 0.2 m) in place of its own of 0.6 m.
No gyro: a start taken from the gyro would make the check against the gyro worthless.

## Judged
| | Line |
|---|---|
| R1 | *real*, 083557 whole: at least 95 % of the scans placed; F2 to F4 of `FAST_TURNS.md` hold; the gyro check's three rows inside their limits |
| R2 | *real*, 085837, 082925, 083152, 073327 whole: every scan placed as before, F2 to F4 hold, gyro's rows inside, and the largest tilt of 085837 in the 30 s after the drive-off not above the 0.35 deg of piece 1 |
| R3 | *synthetic*, false scans: `foreign` and `blocked`, seeds 9131 and 9132, three LiDARs, both turnings (24 recordings): every false scan counts as failed, no wrong result passes. B gives a false scan more chances, so this is the line that can stop it |
| R4 | *synthetic*, the room of T4 (seeds 9101, 9102): no result more than 1 mm farther off than before; time at most 1.10 of `next`'s |
| R5 | *synthetic*, a test in the repository: an open place, 32 lines, a turn on the spot that reverses from +64 to -63 deg/s within 0.6 s. If it does not fail before the change, that is said |
083557 is a recording that the change is made on. Whether it holds elsewhere only the two unseen recordings of the judge can say.

## Added 07:56, after the trials and before the judge (*real, development*, 083557)
- **A alone is enough on the whole recording:** 1726 of 1726 scans, share at the reversal 0.54 to 0.70 where it was 0.31. B alone finds back but leaves a step of 5.7 deg; with A it does nothing. **So A goes in, B and C do not:** B would give a false scan more chances for no gain.
- **But the loss hangs by a hair.** The same stretch cut out from 84 s on is followed without A too, and so is the first pass from six other starts (110 to 130 s), with and without A. One loss in eight without A, none in eight with it: that alone shows little.
- What A does change throughout: the first pass travels 50.0 m instead of 40.1, and 65.6 instead of 53.9 (the last pass: 78.8 and 109.9). So it moved half as far as it should and now moves about 60 %. Its turning is as good as before (0.43 and 0.44 deg a step, before 0.48 and 0.42), its largest single error rather larger (2.8 and 2.3 deg, before 2.4 and 1.3).
- R5's made-up reversal does not fail before the change: 95 of 95 scans, 0.71 cm. The test guards only.
- **Another fault, older, not of this piece:** where a recording begins while the robot drives and turns, the growing map can fail as a whole and there is no result (3 of 6 such starts lose scans or everything without A, 2 of 6 with it; the program before piece 2 the same in the two tried). It goes into KI-65.

## Judged 07:55 to 08:31: R1, R2 (but for the tilt, read next), R4 and R5 as told below; **R3 is missed**
- *Synthetic:* step 2, seed 9132, `foreign`, all three LiDARs: **no result at all**, where the program before piece 2 gives one (refused, 5.4 mm off). `blocked` 180 of 180, the other nine `foreign` 90 of 90. No wrong result passes.
- **The fault is piece 2's, not this piece's.** The first scan is a false one and the second happens to fit it, turned by 31 deg. From then on 31 deg a scan is "the motion before", and the new limit refuses every true scan to the end.

## Added 08:36, (f), before the next
- **(f) the limit of `FALSE_SCAN.md` holds in the first pass only once the motion is known:** two steps in a row that were both placed and agree within the limit. Until then both tries are free, as before piece 2, and the one before is asked first. From then on it holds as it did.
- **R3b,** in place of R3, seeds never used: `foreign` with 9133 to 9136 (24 recordings) and `blocked` with 9133 and 9134 (12 recordings): every recording gives a result, every false scan counts as failed, no wrong result passes, and with `foreign` no more than 5 true scans fail in any.
- With the final program again: R1, R2, R4's places, seed 9132, and of piece 2 S1, the four development twins and the recording that missed S3. New unit test: a false first scan that the second one fits.
