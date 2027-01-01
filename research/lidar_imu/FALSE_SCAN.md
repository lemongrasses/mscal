# Round 2, piece 2: a false scan placed by the second try (KI-65), `surroundings` only

> **Not on `next`.** The change this rule is for is only on the branch `work/lidar-imu-open-place-2` (ec9b6c9), which is kept. It was judged with the rest and does not land: [RESULTS_JUDGE_ROUND_2.md](RESULTS_JUDGE_ROUND_2.md).

Written 2027-01-01, before the program was changed for it. A miss stays a miss; share 0.30, rms 0.08 m, gate 0.15 m and the gyro's three limits are not touched.

## Known before (development)
- The first pass compares a scan with the one before; where that fails, with the last ten placed ones (the second try). A scan of another room fits those now and then, turned and shifted far from where it should be. In the judged case (step 3, 32 lines, seed 351) scan 380 did.
- **One such scan ruins all that follow:** its false motion is carried on as the prediction. In that case 215 of 590 true scans failed.
- *Synthetic,* a harder set, made for this: every tenth scan is of another room, 32 lines, 60 s, step 2 and step 3, seeds 9111 and 9112. The first pass places 13 of 224 false scans; at the end 65, 443, 488 and 524 of 544 true scans fail.
- **How far a scan lies from where the motion before it would put it.** False scans, 14 with the one of seed 351: 14.6 to 65 deg, and one of 8 deg after another false one. True scans: *real,* four drives, at most 4.4 deg and 0.18 m (one of them has a fast reversal in which the path is lost);
  *synthetic,* quick turning by hand, 99 of 100 under 5.4 deg, at most 6.2 deg and 0.41 m where no false scan had spoiled the path before (12 and 35 deg where one had).

## The change
**A scan that only the second try places is taken only if it lies at most 10 deg and 0.5 m from where the motion before would put it.** Otherwise it counts as failed and the motion before is carried on, as for any failed scan.
This is a new limit, it refuses more, and it is set between the two groups above. The first try stays as it is. The start is meant too: there "the motion before" is none.
If this alone is not enough, tried next, alone and named: a scan placed by the second try must be confirmed by the next one.

## Judged
| | Line |
|---|---|
| S1 | *synthetic*, the recording of seed 351: all ten false scans count as failed, and of the true ones at most 5 fail |
| S2 | *synthetic*, every tenth scan false, seeds never used: 9113 to 9116, step 2 and step 3, 32 lines (8 recordings, 448 false scans), and 9113 with 64 and 128 lines (4 recordings): at the end no false scan is placed, and in each recording at most 5 % of the true ones fail |
| S3 | *synthetic*, `faults.py`'s own `foreign` and `blocked`, seeds 9121 and 9122, three LiDARs, both turnings (24 recordings): every false scan counts as failed, no wrong result passes |
| S4 | no harm: *real,* 085837, 082925, 083152, 073327 whole, and *synthetic,* the room of T4 (seeds 9101, 9102): the same path as before to the last digit |
| S5 | a test in the repository that fails before the change |
083557 may change after 141 s, where it is lost anyway; that is said, not judged.

## Added 05:59, after the first trial on the development set and before the next
- *Synthetic:* the recording of seed 351 is mended (no false scan placed, no true one failed). The harder set is not: 452, 488, 0 and 524 true scans of 544 still fail, and where 0 fail the path is wrong all the same (the gyro's rows refuse it).
- **The first try places false scans too** (6 of the 7 that are left; 26 to 65 deg off, one 8 deg after another false one). That is older than the second try. And a true scan that follows a failed one is compared with the failed one first; if that is a false scan, whatever fits there is a false motion.
- **Next, named here:** (a) the first try is held to the same 10 deg and 0.5 m, once any scan has been placed (before that nothing is known about the motion, and a rig may start while it turns). (b) After a failed scan the last ten placed scans are asked first, the failed scan itself only if they say nothing;
  it is still asked, because after a longer gap two true scans that fit each other are all there is. The usual way keeps its first pass as it is. The judged lines stay; S1 to S5 are run once, with whatever is in the program then.

## Added 06:06, after (a) and (b) and before the next
- *Synthetic, development:* with (a) and (b) no false scan of the harder set is placed in any pass and at the end all true ones are (four recordings, 2 to 13 mm off instead of 27 to 419).
- The new test of S5 found one more way in: a scan of the same room, turned by 20 deg, is refused by the first pass, but the growing map turns it back by 10 to 19 deg and takes it; the path beside it bends by 58 mm. **(c) the same 10 deg and 0.5 m hold in the passes against a map,** counted from where the scan was put to begin with.

## Added 06:08, (c) corrected
- *Synthetic, development:* (c) as written loses 380 of 544 true scans in one of the four recordings and 9 in another. Where the first pass has lost its way for a moment, the scans after that fit one another but lie 12 to 15 deg off, and the growing map put them right. The limit forbade it.
- **(c) now: only a scan that the first pass could not place is held to the limit in the growing map.** One that it did place may be put right by more. In the last two passes a scan that has failed before stays failed anyway.

## Added 06:13, (d)
- *Synthetic, development:* the recording that loses 380 true scans loses its way at one true scan. It follows a false one in quick circling, the motion before is two scans old there, and it lies 10.5 deg from where that would put it.
- **(d) after a scan that failed the limit is twice as wide, 20 deg and 1 m, and never wider,** however many have failed: true scans lie at most 6.2 deg off after one step, so about twice that after two. In a longer run of false scans a wider one would let them in.

## Judged with (a) to (d), 06:13 to 06:26: S1 and S2 hold, **S3 is missed**
- S1: ten of ten, no true scan failed. S2, 12 recordings, 672 false scans: none placed at the end, no true one failed. S3: `foreign` 120 of 120; **`blocked` 178 of 180:** two scans of a covered stretch of 15 (step 2, 128 lines, seed 9122) are placed. Refused, by the gyro's rows among others. S4 was stopped, because the program changes once more.
- Before the change the first pass placed 8 of these 15 too, so the weakness is old; the growing map then refused them all.

## Added 06:32, (e), before the next
- Both are placed alone, with a failed scan on either side, and only just (share 0.35 and 0.39). **(e) after the growing map a scan that is placed between two failed ones counts as failed.** Nothing is lost by it: a step needs two placed scans side by side.
- **S3b,** in place of S3, seeds never used: `blocked` with 9123 to 9126 (24 recordings, 360 false scans) and `foreign` with 9123 and 9124 (12 recordings, 120): every false scan counts as failed, no wrong result passes. S1, S2's development twins (9111, 9112), S4 and S5 with the final program. S2 is not run again unless one of these changes.
