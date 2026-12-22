# The first live camera + IMU recording, and what followed (2026-12-22)

The owner recorded camera + IMU live on the rig (build 1935a33). The page said NOT ENOUGH; calculated anyway, the result failed.
This file says why, what was changed, and what is only proposed. Types of evidence, named with each number:

- **Rig**: the owner's live recording (209 s, 4188 pictures of 1920x1200, IMU 100 Hz), looked at offline on the development PC.
- **Replay**: the same recording played to the page's engine again on the PC.
- **Public**: EuRoC `imu_april`, TUM-VI `calib-imu1` (512 px), with their published references.
- **Simulated clocks**: pictures and motion from EuRoC, the clocks and delays made by `mscal record --simulate-clock`.
- **Synthetic**: made by a program from a known answer.

## Why it failed (Rig)

1. **Fast turning lost the board.** Of the pictures, 69 % have no board at 30 to 45 deg/s, 77 % at 45 to 60, 62 % at 60 to 90. In 450 of the 1299
   pictures without one, the whole board should have been in view, and 449 of those were faster than 20 deg/s. Looked at by eye (16
   pictures) it is motion blur. Other detector settings found at most 10 of 200.
2. **What was left turns too little.** The weakest direction, in rad/s, where 0.20 is needed: 0.285 over all pictures (4188), 0.155 where the
   board was found (2889), 0.142 in pairs of pictures (2713), 0.114 in the pairs the run kept (1997).
3. **The pictures' arrival times were late unevenly**: usually by 3 ms, 1 in 100 by 38 ms or more. By those times the two halves of the
   recording disagree by 16 ms. This is what was changed; see below.
4. **Partly seen boards spoil the distance.** The trajectory comes out 0.14 times its size. With only the poses from at least 60, 100 or
   130 corners (own stamps): correlation 0.977, 0.994, 0.998; scale 0.72, 0.89, 0.93; the halves' lever arms 11 to 13 mm apart instead
   of 220. The turning is then still 0.09 to 0.10.

The page's advice in the replay, "faster about y", was the wrong one for this cause: faster turning loses the board.
A gap of 0.70 s in the pictures is in the camera's stamps too, while the IMU ran on: most likely lost before mscal's listener.

## Each stream timed by its own stamps (camera_imu 1.4, camera_imu_rotation 1.3)

What it does and when stamps are used: `docs/timing.md`. This recording came from ROS topics, so the stamps are the header stamps of the
drivers; whose clock the camera driver takes them from is not known. The IMU's stood still (no satellite time), so only
the camera changes here.

| Rig recording 2026-12-22 | by arrival (1.3.1; 1.4 with `stream_times` = `arrival` gives the same) | camera by its ROS stamp (1.4) | limit |
|---|---|---|---|
| correlation | 0.742 | 0.801 | 0.9 |
| residual, turning | 0.040 rad/s | 0.020 rad/s | 0.05 |
| halves differ, time | 16.1 ms | 1.0 ms | 5 |
| halves differ, rotation | 1.30 deg | 1.03 deg | 1.0 |
| halves differ, lever arm | 233 mm | 220 mm | 20 |
| weakest turning | 0.114 rad/s | 0.107 rad/s | 0.20 |
| outcome | failed | **failed** | |

It mends the timing, not the recording: causes 1, 2 and 4 remain, and no limit was changed. The time shift moves from
-23.6 to -12.5 ms. A part of that is what it means: it now counts from the camera's shortest delay instead of its usual one (3 ms by the median);
the IMU is on its usual delay in both. The rest is not explained; the estimate by arrival was poor (halves 16 ms apart).

With a known answer (Simulated clocks; distance from EuRoC's reference; calculated directly from EuRoC: 0.309 deg, 9.4 mm, correlation
0.9938, -0.16 ms):

| Camera clock, delay / IMU clock, delay | timed by | rotation | lever arm | time shift (true: -25.2) | correlation | halves, time |
|---|---|---|---|---|---|---|
| +30 ppm, 30 + about 2 ms / -20 ppm, 5 + about 1 ms | own | 0.308 deg | 9.4 mm | -25.2 ms | 0.9938 | 0.3 ms |
| | arrival | 0.264 deg | 8.8 mm | -25.8 ms | 0.9929 | 1.0 ms |
| +30 ppm, 30 + about 15 ms / -20 ppm, 5 + about 4 ms | own | 0.306 deg | 9.7 mm | -25.3 ms | 0.9938 | 0.2 ms |
| | arrival | 0.628 deg | 10.0 mm | -35.1 ms | 0.8718, fails | 4.0 ms |
| +150 ppm, 30 + about 4 ms / -100 ppm, 5 + about 1 ms | own | 0.298 deg | 9.7 mm | -25.2 ms | 0.9938 | 0.2 ms |
| | arrival | 0.231 deg | 8.9 mm | -27.2 ms | 0.9894, residual fails | 1.7 ms |

By their own clocks the result is the one without any delay, whatever the delay. (True shift: EuRoC's own -0.16 ms and the two delays.)
The differences in rotation and lever arm between 0.2 and 0.3 deg, 9 and 10 mm, are within what this method repeats to.

Unchanged where there is no choice: EuRoC, TUM-VI and the rig recording of 2026-12-16 (converted from a bag, so its times are the
bag's) give identical `camera_imu` results, statistics and checks before and after, to the last digit; `camera_imu_rotation` does on
EuRoC. (Before: the build of 1935a33. Up to 7021103 neither readers nor algorithms changed.)

### Which line

A clock is mapped by a line; the question is through which points. Synthetic: a clock off by up to 50 ppm, 20 Hz, 200 trials (60 at 600 s).
Worst error of a time in ms after the constant part, median (90th percentile):

| Delay | Length | least squares | the same, outliers out | earliest of each 5 s | **earliest, middle slope** |
|---|---|---|---|---|---|
| now and then late | 210 s | 0.18 (0.47) | 0.04 (0.09) | 0.02 (0.28) | **0.01 (0.02)** |
| busy towards the end | 210 s | 6.81 (7.22) | 2.40 (2.65) | 0.48 (0.67) | **0.27 (0.37)** |
| busy stretches | 60 s | 2.79 (6.20) | 0.58 (5.14) | 0.91 (3.02) | **0.04 (2.82)** |
| busy stretches | 210 s | 1.53 (3.64) | 0.33 (1.94) | 0.62 (1.54) | **0.02 (0.10)** |
| handed over in bursts | 210 s | 0.04 (0.09) | 0.04 (0.09) | 0.10 (0.28) | 0.09 (0.22) |
| the shortest delay itself grows by 5 ms | 210 s | 3.44 (3.61) | 3.42 (3.57) | 3.26 (3.43) | 2.65 (2.91) |

Chosen: the middle (Theil-Sen) slope between the earliest arrivals. No line helps when the shortest delay itself changes; the arrival times
are wrong by the same amount then. The rig camera's stamps came out at 1.5 +- 0.5 ppm against the computer; another line gave about 12, so that
number says little about the clock.

Synthetic tests: `StreamTimes.*` (a clock that stands still, starts in the middle, says 1970 at first, is set by 1 s, 0.2 s or 20 ms, forwards and back, misses a
stamp, runs at another pace, is less even than the arrivals; samples lost) and
`CameraImuAreaTest.EachStreamIsTimedByItsOwnClockWhereThatRuns` (from recording to validation, with an edited stamps file).

## Proposed, not built

**Weigh or refuse partly seen boards.** Cause 4: a pose from few corners in one part of the board is worse than its share. Asking for a
minimum of corners would mend the scale here, but it takes turning away, and it changes the method for every recording: it needs a
study on the public data first.

**How the AprilGrid is printed** (KI-17). *Built since, slightly changed: `aprilgrid_print.md` has the rule and newer numbers.* The rule then: separated corners when that print shows at least twice the tags. The proposal: the
print whose corners fit a flat patch better (median in px, lower is better), and the number of tags only when one of the two finds
almost none.

| Recording | separated corners | tags, not separated : separated | the same while collecting | fit, not separated / separated |
|---|---|---|---|---|
| Rig 2026-12-16 | yes | 494 : 696, **wrong** | 5062 : 6102, **wrong** | 0.61 / 0.46 |
| Rig 2026-12-11 19:24 | yes | 171 : 356 | 2662 : 4407, **wrong** | 0.69 / 0.56 |
| EuRoC `imu_april` | no | 659 : 61 | 4603 : 489 | 0.43 / 0.63 |
| EuRoC `cam_april` | no | 243 : 265 | 1852 : 1876 (wrong over the first 8 pictures) | 0.50 / 0.79 |
| TUM-VI `calib-imu1` | yes | 0 : 698 | 0 : 3673 | cannot be compared |

"While collecting" was worked out offline: one picture every 0.5 s, large ones at half size. "Yes" for the two rig rows rests on both showing the same
board. Five recordings of three boards are little evidence.

With the right print the recording of 2026-12-16 gives a correlation of 0.953 instead of 0.54.
