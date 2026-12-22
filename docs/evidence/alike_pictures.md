# Which of several alike pictures is taken: the first, or the best (KI-15)

2026-12-22. Camera intrinsics. Recordings replayed on this PC with a comparison tool, `mscal-bench-choice`, that is not on main; no hardware.
Measured unless marked as read from the code or as a guess.

## The question

The program takes a still picture when its pose differs enough from every picture taken before, and refuses the later ones that are like it.
So of several alike pictures it keeps the first, also when a later one is sharper or reaches further into a corner. Would keeping the best
one help a recording that stops short of a corner?

## What was compared

All rules take the same number of pictures.

- **A**: as the program does: the first of alike.
- **B**: the best of alike by sharpness (within 10 % of the sharpest), then most corners, then furthest out. **B25**: the same with 25 %.
- **C**: B, but reach, area and tilt may not become less than with A.
- **D**: sharp, then furthest out, then most corners.

Seven recordings, each rule at 3 to 5 picture steps (every 2nd, 3rd ... picture), each with a run and a validation of its own. Median over the
steps, in the order A / B / B25 / C / D. "Common pictures" are still pictures that no rule took, the same for all rules. Validator 1.2.

| recording | passed | second furthest picture, px (needed) | error, common pictures, px | the same, outer area, px |
|---|---|---|---|---|
| rig 2026-12-11 19:16, checkerboard | 0 of 5, all rules | 931/883/931/931/883 (932) | .64/.64/.66/.64/.64 | .80/.80/.76/.79/.80 |
| rig 2026-12-11 19:24, AprilGrid | 0 of 5, all rules | 1052/1052/1052/1063/1078 (932) | .97/.97/.96/.97/.97 | 1.34/1.30/1.31/1.33/1.31 |
| rig 2026-12-16, AprilGrid, print stated | 0/2/1/4/2 of 5 | 1068/1038/1042/1068/1038 (932) | .82/.83/.82/.83/.83 | 1.30/1.27/1.28/1.32/1.28 |
| EuRoC `cam_april` | 5 of 5, all rules | 396, all rules | .62, all rules | .96/.95/.95/.95/.95 |
| EuRoC `cam_checkerboard` | 5 of 5, all rules | 404/408/408/406/408 (366) | .27/.24/.24/.24/.24 | .49/.34/.31/.33/.34 |
| TUM-VI 512, print stated | 0 of 3, all rules | 206/223/223/206/226 (298) | .10, all rules | not measurable |
| TUM-VI 1024 | 1 of 3, all rules | 572/581/572/578/577 | .26, all rules | .58/.57/.56/.57/.58 |

On TUM-VI (4 pictures a second) the test for stillness was off: it compares with the picture 0.25 s before and refuses too much.

## The rule stays as it is

- **It does not help where help is needed.** 19:16 stops at the same corner under every rule, and B even reaches 48 px less there.
- No recording that passes with A fails with another rule. Where B and C pass and A does not (2026-12-16), it is by a little more tilt
  (3.5° with A, 4.8° with B, 5.4° with C, limit 5°). The error is the same, and the focal length stays 9 to 10 % below that of
  the 162-picture result, passed or not. A rule that turns this "failed" into "passed" would not mend the calibration.
- The one gain, the outer area of `cam_checkerboard` (0.49 to 0.34 px), comes with a camera model further from the EuRoC reference (3.5 to
  4.7 px, the ranges overlap).
- "Most corners" works against pictures at the edge: an AprilGrid cut off by the edge shows fewer corners and reaches further.
- Sharpness hardly changes: the test for stillness has already refused most of the blur.
- What is chosen after Stop can reach less than what was taken while collecting (19:16: 881 px after 889 with B). C prevents that and is
  slow: up to 197 s for one recording.

## What helps instead: visit each corner more than once

Still pictures that reach far enough, and the separate visits to a corner they come from (a new visit after 2 s without one):

| recording | far enough | visits | corners |
|---|---|---|---|
| rig 2026-12-11 19:16 | 9 of 850 | 1 | bottom left |
| TUM-VI 1024 | 2 of 435 | 1 | top left |
| rig 2026-12-11 19:24 | 239 of 461 | 13 | all four |
| rig 2026-12-16 | 92 of 734 | 11 | all four |
| EuRoC `cam_april` | 71 of 129 | 6 | three |
| EuRoC `cam_checkerboard` | 122 of 677 | 7 | all four |

The four with six visits or more have no problem of reach; the two with one visit do. Six recordings are not a proof. From this came the
page's request to visit each corner twice, tilted another way (`docs/adr/0008`), and the rules in [corner_reach.md](corner_reach.md): the
check counts one hold of the board once, and ENOUGH needs two visits. That document also has the reason for the second rule: the
pictures the page takes are never "alike", so the check alone would not stop ENOUGH on one visit.

## Not tested

A live camera, the Jetson, a recording with clear motion blur, and fisheye lenses while collecting.
