# Round 2, piece 2: a false scan placed by the second try (KI-65), results

> **Not on `next`.** The program below is that of the branch `work/lidar-imu-open-place-2` (ec9b6c9), which is kept. It does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

2027-01-01, rule: `FALSE_SCAN.md` with its additions (a) to (e), each written before it was tried. **The false scans are found: at the end none of the 480 false scans of the last judge is placed, nor one of the 672 of the harder set. The first judge missed S3 by two scans of 300; one more step was added and judged on new seeds.**

**Corrected the same day:** the program of this piece has a fault that its judge did not show. If the first scan is a false one and the second happens to fit it, all others are refused and there is no result. Found and mended in piece 3, see `RESULTS_FAST_REVERSAL.md`, (f).

## What is in the program (`surroundings` only)
- First pass: a scan is taken only if it lies at most 10 deg and 0.5 m from where the motion before would put it, whichever try finds it; before any scan has been placed the first try is free. After a failed scan 20 deg and 1 m, never more.
- After a failed scan the last ten placed scans are asked first, the failed one only if they say nothing.
- Growing map: a scan that the first pass could not place is held to the same limit. One that it did place may be put right by more.
- After the growing map a scan placed between two failed ones counts as failed.
- Share 0.30, rms 0.08 m, gate 0.15 m and the gyro's limits are untouched. Everything new refuses more, except the order of asking.

## Judged
| | Result | |
|---|---|---|
| S1 *synthetic*, seed 351 | ten of ten found, no true scan failed (215 before), passes, 4.8 mm off | HOLDS |
| S2 *synthetic*, every tenth scan false, new seeds 9113 to 9116, 12 recordings, 672 false scans | none placed at the end, no true scan failed, 1.2 to 5.4 mm off; all refused, for too many failed scans | HOLDS, with (a) to (d) |
| S3 *synthetic*, seeds 9121 and 9122 | `foreign` 120 of 120, `blocked` **178 of 180**, no wrong result passes | **MISSED**, with (a) to (d) |
| S3b *synthetic*, in its place, new seeds 9123 to 9126 | `foreign` 120 of 120, `blocked` 360 of 360, no wrong result passes, at most 11.2 mm off | HOLDS, with (e) |
| S4 no harm | *real* 082925, 083152, 073327 and *synthetic* the eight of T4: the same to the last digit written. *Real* 085837: within 1e-8 of the trial program of piece 1, all 2249 placed; it was not run with the committed one | HOLDS; 085837 as said |
| S5 test | before: both false scans placed, or 43 others failed, path up to 2.1 m off; after: both failed, no other, 0.4 mm | HOLDS |

S2 was not run again with (e); the four development twins (9111, 9112), S1 and the recording that missed S3 were: no false scan placed, 0 to 2 true ones failed.
The development set before and after: 65, 443, 488 and 524 of 544 true scans failed, now none; 27 to 392 mm off in the three that gave a result, now 2.5 to 5.6 mm in all four.

## Still so
- **After a covered stretch of 1.5 s most scans after it are lost** (172 to 421 of about 580), before and after this piece, while the rig turns by hand. Such a run is refused; it is not wrong, it is unusable. Piece 3's way back may help; it is not judged there.
- 083557 is still lost at 141 s (1416 of 1726 scans).
- The limits of 10 deg and 0.5 m were set on these recordings. A rig that changes its turning by more than 100 deg/s from one scan to the next at 10 Hz loses scans by it.
