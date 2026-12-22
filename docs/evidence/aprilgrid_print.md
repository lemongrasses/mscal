# How an AprilGrid is printed: decided by the fit of its corners (KI-17)

2026-12-22. Every number here was measured on this PC with `mscal-bench-print` (`apps/bench/bench_print.cpp`, in no package) on
recordings, or by a simulation where that is said. No hardware was used.

## The question

The small black squares of a Kalibr board touch the corners of the tags. The tags can be searched in two ways:

- **not separated**: the picture as it is; the corners are then refined in the picture (`cornerSubPix`);
- **separated**: black is made one pixel thinner before the search; a corner is where the edges of its tag cross.

The user can state which (`separate_corners` 0 or 1, in Settings: "Small black squares"). Otherwise the program decides, once for a run, from
20 pictures. While collecting it decides from one picture every half second. Until now *separated* was taken when it read at least twice
the tags. That number says little about how exact the corners are: a rig recording was calculated with the wrong one, and its
camera + IMU correlation was 0.54 instead of 0.95 (`camera_imu_live.md`).

## The rule now

One rule for the run, the collecting view and the check of the recording (`decide_print`):

1. For each block of 2 x 2 neighbouring tags in a picture: the RMS distance [px] of its 16 corners from the best flat-board mapping.
2. The typical value of each way is the geometric mean over the blocks that **both** find. The lower one wins.
3. If one way finds at most a twentieth of the blocks of the other, there is nothing to compare: the one that finds the board.
4. With fewer than 4 blocks to go by: the old rule.
5. The width of the tag border (1 or 2 bits) is the one that reads more tags, both ways of searching counted together. Counted for the
   chosen way alone, the second live recording was read as 1 bit, by 120 tags to 119; over the whole recording that loses a tenth of the tags.

What is stated is never decided: a board with both stated is not probed. Every new result says which was used and whether it was stated or
decided (page, `mscal collect`, viewer, report, `camchain-imucam.yaml`).

## Recordings

Not separated : separated. "Right" for the rig is *separated*, for EuRoC *not separated*: known from the calibrations made with both,
not from the makers of the boards.

| Recording | Right | Tags, 20 pictures | Fit [px], 20 pictures | Fit [px], while collecting | Old rule: run / collecting | Now | Random draws of 20 pictures right, of 500: now (old rule) |
|---|---|---|---|---|---|---|---|
| Rig 2026-12-11 19:24 | separated | 171 : 356 | 0.768 : 0.670 | 0.735 : 0.643 | right / **wrong** | right / right | 487 (77) |
| Rig 2026-12-16 | separated | 494 : 696 | 0.592 : 0.462 | 0.567 : 0.420 | **wrong** / **wrong** | right / right | 500 (0) |
| Rig 2026-12-22, first live | separated | 232 : 525 | 0.597 : 0.328 | 0.568 : 0.286 | right / **wrong** | right / right | 500 (9) |
| Rig 2026-12-22, second live | separated | 96 : 119 | 0.550 : 0.225 | 0.654 : 0.382 | **wrong** / **wrong** | right / right | 500 (1) |
| Rig 2026-12-22, third live | separated | 481 : 436 | 0.666 : 0.498 | 0.656 : 0.501 | **wrong** / **wrong** | right / right | 494 (0) |
| EuRoC `cam_april` | not separated | 243 : 265 | 0.572 : 0.742 | 0.500 : 0.685 | right / right | right / right | 500 (494) |
| EuRoC `imu_april` | not separated | 659 : 61 | 0.261 : 0.508 | 0.357 : 0.610 | right / right | right / right | 500 (500) |

"While collecting" is worked out from the recording: one picture every 0.5 s, large ones searched at half size. The border came out as 2 bits,
which is right, in all 500 draws of each of these seven.

The program itself, replaying in real time (`mscal collect camera --replay`, once each): the recording of 2026-12-16 was searched and
calculated with *separated*, `cam_april` with *not separated*, and both results say so.

TUM-VI, 1024 px (5 recordings): not separated finds no tag at all; right before and now.

**TUM-VI, 512 px (12 recordings): better, not solved.** The tags are so small that few are read either way, and not separated almost never
finds two beside each other. The run now takes *separated* on `cam2`, `imu1` and `imu2` too, where the old rule did not; on `cam1`, `cam8`,
`imu3` and `imu4` it still does not (20 pictures show 0 to 2 blocks). There the board should be stated.

## How far this can be trusted

- **Little evidence.** Seven recordings, but two boards and two cameras where both ways can be compared; the five rig recordings are one board.
- **The measure was chosen on these recordings.** The median, the first choice, was wrong in 13 % of the draws of the 19:24 recording; the
  geometric mean replaced it because it did better here (2.6 % wrong). So the last column is optimistic. The second live recording
  was not used for that choice, but the counting of the border was changed because of it.
- **The nearest case is 19:24** (0.77 : 0.67 px). It is overexposed.
- A single picture agrees with the whole recording in 64 to 100 % of the pictures. That is why the collecting view goes on counting.

**Simulation** (rendered board of 3 x 3 tags, known corners, tags of 20 to 50 px, three amounts of blur, three gaps between tag and square,
normal and overexposed; one common shift of all corners removed). Both ways found tags in 42 of 72 cases, and the lower fit was also the smaller
true error in 39. One of the three others is a tie (0.377 : 0.374 px); two are overexposed boards with tags of 40 px, where the rule takes 1.2 px
instead of 0.7 px. Which way is better depends on the size and sharpness of the tags in the picture, not on the board alone: tags of 20 px
were never found separated.

## Cost

2 to 4 ms for a picture of the rig, on top of the searches that were made before too (measured while other programs ran).

## Found on the way, not changed

With *separated*, all corners are off by about the same half pixel in x and in y (simulation: 0.70 px in all). See KI-18 (taken out since 2026-12-23).
