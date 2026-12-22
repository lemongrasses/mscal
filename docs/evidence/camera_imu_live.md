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

## Recordings 2 and 3 of the same day (Rig)

Three recordings by the owner, the same board and rig. All were calculated again on the PC with camera_imu 1.4 (1.5 on recording 3: the
same numbers) and the board's print as separated corners, which 1.5 finds by itself. **All three fail; none can be rescued by processing.**

| | 1 (15:35, 210 s) | 2 (16:44, 307 s) | 3 (16:51, 120 s) | limit |
|---|---|---|---|---|
| timed by | camera's stamps, IMU by arrival | camera by arrival (its stamps jump), IMU's stamps | both by their stamps | |
| weakest turning, rad/s | 0.107 | 0.055 | 0.122 | 0.20 |
| correlation | 0.801 | 0.863 | 0.917 | 0.9 |
| pairs of pictures kept / looked at | 1937 / 2732 | 70 % of 2193 | 1215 / 1637 | |
| lever arm of the halves apart | 220 mm | 235 mm | 667 mm | 20 |
| outcome | failed | **failed** | **failed** | |

In recording 2 the rig stood still from 240 s to the end. In recording 3 the weakest direction was 0.273 rad/s over all pictures, 0.185 where the
board was found, 0.173 in pairs, 0.122 in the pairs kept: turned enough, but lost on the way. Of all neighbouring pictures, the share
that the run keeps, by turning speed:

| deg/s | 5-10 | 10-15 | 15-20 | 20-25 | 25-30 | 30-35 | 35-40 | 40-45 | 45-50 |
|---|---|---|---|---|---|---|---|---|---|
| recording 1 | 76 % | 67 % | 53 % | 30 % | 17 % | 13 % | 8 % | 6 % | 12 % |
| recording 2 | 53 % | 20 % | 4 % | 3 % | 1 % | 1 % | 2 % | 6 % | 11 % |
| recording 3 | 79 % | 79 % | 70 % | 56 % | 59 % | 46 % | 34 % | 28 % | 10 % |

The turning that is checked is a mean over the pairs kept. The slow moments of every swing are kept and the fast ones lost, so losses do
not only cost pictures, they lower the mean.

## The page counts turning as the run does

Before, the page counted the gyro around every picture with the board. The run counts pairs of neighbouring pictures that both have a
pose, without the gyro's bias and without the pairs that disagree with the gyro. The page now does that with the run's own functions
(`target_pose`, `camera_rates`, `estimate_shift`, `estimate_rotation`); it looks at neighbouring pictures two at a time and counts again once a second.

**After Stop** every picture is looked at, and the number is the run's: 0.122 / 0.283 / 0.459 on recording 3, 1637 pairs, 1215 kept, in both; the
same on recordings 1 and on EuRoC (0.476). On the PC this takes 39, 81 and 7 s. Only when a first look at about 240 pictures gives less than
1/2.5 of the limit does it stop there: such a sample came out between 0.48 and 1.79 of the whole (rig and EuRoC, 60 choices of the pictures each). It stops there
too when the camera has no calibration in force: that is never ENOUGH. `mscal review camera-imu
--every N` does the same: from a sample it can say "enough" or far too little, and looks at every picture before it says "not enough" otherwise.

The pairs of such a sample lie at uneven distances (`neighbouring_pairs`). At even ones a rig that swings in step with them seems to stand still: a synthetic bag turned at 0.5 Hz and looked at once a
second gave 0.176 rad/s where the run measures 0.491 (`e2e_convert_rosbag2` found it, in e343598). By arithmetic, a swing at 0.1 to 2.5 Hz comes out at 0.00 to 1.41 of
what it is at even distances, and at 0.73 to 1.21 at uneven ones.

**While collecting** a sample of the pairs is there, timed by arrival. The number shown is the measured one less two standard errors (from
leaving out an eighth at a time), and at least 15 % less (`kLiveErrors`, `kLiveLeast`). Tested by cutting the recordings into windows of 30 s and more, a pair looked at
every 0.1 to 0.6 s, shown by arrival against the run by its own times:

| Recording | windows | measured / run, lowest and highest | shown / run, median | shown above the run | highest |
|---|---|---|---|---|---|
| Rig 1 | 696 | 0.65 to 1.33 | 0.78 to 0.90 | 2.4 % | 1.12 |
| Rig 2 | 1000 | 0.48 to 1.70 | 0.72 to 0.86 | 2.4 % | 1.14 |
| Rig 3 | 352 | 0.50 to 1.41 | 0.68 to 0.87 | 0.3 % | 1.16 |
| EuRoC `imu_april` | 191 | 0.76 to 1.14 | 0.78 to 0.85 | 0 % | 0.92 |

- **ENOUGH where the run fails:** at the limit of 0.20, none in 190 windows that showed 0.20 or more. But all of those are EuRoC; the rig's
  never got that far. With other limits put in its place (0.05 to 0.40) it was 5 of 3966. These are not spread evenly: where a recording only just
  reaches the limit, few windows show it and more of those are wrong (recording 1 at 0.12: 2 of 4; recording 3 at 0.15: 1 of 7; recording 2 at 0.05: 2 of 30).
  So it is unlikely in all, not impossible, and likeliest when the turning only just suffices; the check after Stop is exact.
- **How much later:** on EuRoC from the start, the run would pass 0.20 at 12 s and the page says it at 22 s; for other limits 2 to 14 s later. A
  recording needs about 0.24 rad/s in the run's measure before the page says 0.20. With the limit put at 0.10 the rig's recordings 1 and 3 had 0.114 and 0.138 in the run's measure when
  the page first said it. In both cases the 60 s are still to be filled.

**Played through the page's engine** (Replay, in real time, PC): recordings 1, 2 and 3 never say ENOUGH, and are "not" after Stop, as the run. EuRoC: ENOUGH
at 60 s, when the time is full, and after Stop. Counting again takes at most 24 ms while collecting, once a second (1437 poses, PC); not measured on the Jetson.

Not covered:

- **Without the camera's calibration** there are no poses. The page then never says ENOUGH and asks for the camera step first.
- LiDAR + IMU has no pictures; its turning is counted as before.

## Pictures that do not follow the IMU (KI-19)

Turning is counted from pairs that agree with the gyro, and "agree" is measured against the usual pair. If none belongs, none is left out, and the
turning alone said ENOUGH. A synthetic bag with unrelated pictures: 0.491 rad/s in the run, correlation -0.15. So the page now also judges how well the
turning speeds of the two go together (the run's `correlation_peak`), once the turning is enough; with little turning the number says nothing.

- **After Stop** with the run's own limit (0.9, or the task's), its times and its pictures: the same number.
- **While collecting** from 0.5. The times are those of arrival then, which lowers the number: recording 3 has 0.852 by arrival over the whole and 0.917 in the run.

Dataset replay, offline from the recordings' board poses, by arrival, 30 % of the pairs looked at, judged from 60 s on. "Moved": the IMU's data shifted by
12 s or more, so that nothing belongs together.

| Recording | in the run | matched: lowest / middle | moved: highest where the turning counts as enough | moved: turning alone would be enough |
|---|---|---|---|---|
| Rig 1 | 0.801 | 0.62 / 0.77 | 0.22 | 54 % |
| Rig 2 | 0.863 | 0.81 / 0.88 | 0.04 | 4 % |
| Rig 3 | 0.917 | 0.75 / 0.87 | 0.28 | 37 % |
| EuRoC `imu_april` | 0.996 | 0.995 / 0.996 | 0.30 | 100 % |

**Between 0.5 and 0.9** the page can say ENOUGH and take it back after Stop. Below 0.8 ENOUGH carries a note that says so and what to do. How often it
would show, with 15, 30 and 60 % of the pairs looked at (if the turning were enough: in the rig's three recordings it never was):

| Recording | in the run | below 0.80 | below 0.85 |
|---|---|---|---|
| Rig 1 | 0.801, fails | 57 / 79 / 95 % | 87 / 98 / 100 % |
| Rig 2 | 0.863, fails | 2 / 0 / 0 % | 13 / 22 / 6 % |
| Rig 3 | 0.917, passes this check | 17 / 10 / 0 % | 40 / 43 / 40 % |
| EuRoC `imu_april` | 0.996, passes | 0 % | 0 % |

Both values rest on three recordings of one rig and one of EuRoC. The note misses recordings like number 2, and on one that passes this check it showed in 0 to 17 % of the
moments. The sensors' own stamps while collecting narrow this, not end it (KI-21, last section).

## Which turn it is on the rig

The page names the turn it asks for (nod, left and right, sideways tilt) and shows a small moving camera (ADR-0008). The rotation between the IMU
and the camera comes out of the count above; it is used for the name only, not for the verdict and not for the result. While collecting, a turn is
named when all of these hold (`count_pairs`, `name_turns`):

- at least 50 pairs of neighbouring pictures, and at least 0.05 rad/s about a second axis: one axis alone does not fix the rotation;
- the rotation is known to 5 deg, from leaving out an eighth of the pairs at a time. Once named it stays until that is worse than 10 deg;
- the IMU's axis lies within 25 deg of one of the camera's axes, and the camera within 35 deg of upright by the mean of the accelerometer.

The limits are chosen, not derived. Dataset replays through the page's engine, in real time, on the PC under load, IMU axes x / y / z:

| Recording | first named | named | |
|---|---|---|---|
| Rig 1 | 6 s | tilt / nod / left and right | stays |
| Rig 2 | 58 s | the same | gone from 60 to 69 s, then stays to the end (306 s). With one limit of 5 deg instead of two it went 7 times |
| Rig 3 | 20 to 60 s | the same | stays. Six replays: which pictures the live check gets to differs, and with it the second |
| EuRoC `imu_april` | 4 s | nod / tilt / left and right | stays; the IMU is mounted differently |

No replay ever showed another name in between, and the rig's are what its owner says. In a synthetic test the names go when the pictures stop belonging to the IMU's motion.

**Limit:** leaving pairs out shows how much they disagree, not whether all of them are wrong together. In that test, once most pairs did not belong,
the error came out small again and one axis got a name. The page refuses such a recording once the turning is enough (KI-19, above).

**What the moving picture costs** (PC under load, window drawn off-screen, page thread, share of one core): no camera pictures 0.4 to 0.5 % without it and
2.0 to 2.1 % with it; five camera pictures a second 6.9 to 7.1 % and 8.7 to 9.7 %. Not measured on the Jetson.

## How to turn the rig (worked out, not tried on the rig)

Synthetic: a rig held by hand is moved by a program (speed +-25 %, 0.8 deg and 2 cm of unsteadiness, 3 % of the time at rest), pictures are lost by turning speed as in the
recordings above, noise is put on the poses, and the run's own functions calculate it. The turning noise is recording 3's (residual 0.028 rad/s). The noise of the
place is twice (three times) 1 mm sideways and 2 mm in depth. 20 sessions each, at 2.5 m from the board, 35 deg/s at the fastest. The limits are the run's:

| Motion | losses of | weakest turning, middle (lowest) | scale, middle (needs 0.97 to 1.03) | halves' lever arms (20 mm) | all these checks met |
|---|---|---|---|---|---|
| **circle 10 s, tilt 7 s with a push, 120 s** | recording 3 | 0.255 (0.242) | 0.995 | 12 mm | **19 of 20** (16 with three times the noise) |
| the same, 90 s | recording 3 | 0.252 (0.238) | 0.997 | 14 mm | 19 (11) |
| the same, 90 s, push of 10 cm | recording 3 | 0.252 (0.238) | 0.987 | 14 mm | 19 (9) |
| the same, 90 s, at 30 deg/s | recording 3 | 0.227 (0.212) | 0.995 | 14 mm | 18 (10), but ENOUGH in 4 of 20 only |
| one axis at a time, 5 s each, always with a push, 90 s | recording 3 | 0.201 (0.190) | 0.998 | 10 mm | 13 (11), never ENOUGH |
| circle 55 s, then tilt 35 s, no push | recording 3 | 0.256 (0.238) | **0.315** | 14 mm | **0** |
| **circle and tilt with a push, 120 s** | recording 1 | 0.207 (0.183) | 0.997 | 21 mm | 8, never ENOUGH |

- **Circle**: nodding and turning left-right at once, so that the camera's view draws a circle. It keeps one speed and turns about two axes all the time, where a
  swing stops twice each time and the slow pictures are the ones that are kept. One axis at a time does not reach the limit with room to spare.
- **Push**: moving forward and back by 20 cm to each side. Without a movement of its own the place of the camera changes so little that noise decides the scale, and
  `trajectory_scale` fails whatever the turning. The page does not count this.
- **Losses decide.** With recording 1's losses the same motion mostly fails. Only less blur helps, so a shorter exposure comes first.
- Steady circling was expected to blur the time offset, which is found from changes of the speed. By hand it did not: correlation 0.99, halves within 2.7 ms.

The simulation does not make boards that are partly seen, real blur, or a camera clock that runs unevenly. It says which motion is better, not that the next recording passes.

How far the camera (1920x1200) can turn with the whole board (0.50 m) in view, from its place:

| Distance | nodding | left-right | one tag bit |
|---|---|---|---|
| 1.5 m | +-4.4 deg | +-12.1 deg | 10.7 px |
| 2.0 m | +-6.7 deg | +-14.5 deg | 8.0 px |
| 2.5 m | +-8.2 deg | +-15.9 deg | 6.4 px |
| 3.0 m | +-9.1 deg | +-16.8 deg | 5.3 px |

So 6.5 deg at 2.5 m leaves about 1.7 deg for aiming; at 2 m nothing is left. The rig's recordings were made at about 2 m; that the board is found as well at 2.5 m is not tested.

## Proposed, not built

None of these is in this version (the owner froze its scope on 2026-12-22).

**Fit the distance's scale the other way round** (KI-20). The scale of the trajectory is fitted with the noisy side as the known one, which pulls it towards 0. With the two
sides exchanged: recording 1 1.02 +- 0.03 instead of 0.157, EuRoC 1.001 instead of 0.996, EuRoC with 10 mm of noise added 1.003 instead of 0.970. Recording 3 gives 1.07 to 1.10 where 1 is
right, not explained, so it is not ready. To show first: TUM-VI, and a synthetic answer with noise on both sides.

**A turning check that rest does not lower.** The mean falls while the rig stands still, though nothing measured before is lost: the page can only say "keep turning until you press
Stop". A sum over time, or the uncertainty of the rotation itself, would not fall. It changes the check for every recording.

**Count the rig's own movement on the page.** The scale needs it (above), and the page only notes a rig that hardly moves at all.

**Time both streams by their own stamps while collecting** (KI-21): built 2026-12-23, last section.

**LiDAR + IMU and IMU noise by the streams' own stamps.** Not tried on the rig.

**A measure of the rig's own movement, to warn that `trajectory_scale` will fail.** Looked for, not found. Tried: how much the length of the measured
acceleration varies, as the page has it already, and the same over means of 0.5 s. In 192 simulated sessions of 120 s (no push to 20 cm along the view or
10 cm sideways, two ways of turning, two noises, the losses of recordings 1 and 3) the scale passed in 65. The best limit sorted 73 % and 76 % of the sessions rightly;
"always fails" sorts 66 %. A push along the view hardly changes that length, as it is at right angles to gravity: turning in circles, 0.16 m/s² without a push, scale 0.16 to 0.38,
and 0.18 with 20 cm, scale 0.99 to 1.00. The rig's recordings, which fail, have 0.31, 0.21 and 0.36. Not tried: how far the camera moves by the board's poses.

**Results that remember the stamps.** A dataset's fingerprint does not cover `device_stamps.csv`; a run's record has the file's checksum, but nothing compares it.

**Weigh or refuse partly seen boards.** Cause 4: a pose from few corners in one part of the board is worse than its share. Asking for a
minimum of corners would mend the scale here, but it takes turning away, and it changes the method for every recording: it needs a
study on the public data first. Recording 3 with poses from at least 12, 60, 100 or 130 corners: correlation 0.917, 0.983, 0.992, 0.997; the halves' lever arms 667, 51, 72, 69 mm
apart; scale 0.15, 0.77, 0.83, 0.87. Better, and still failed.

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

## The sensors' own stamps while collecting (KI-21, built 2026-12-23 for the next version)

The page times camera and IMU as the run does (`docs/timing.md`), so that both count the same thing. First what the replays of the built version show, then the design as it was
written before.

### Replays of the built version

Evidence type: recorded data replayed on the PC, not the rig and not the Jetson. `mscal collect --replay` could not show this then (KI-28), so a test program handed on each sample with the
arrival time and the stamp it was recorded with. "Before" and "after" looked at exactly the same pictures: every one, or one in three (as when one search takes 150 ms).

**The page's correlation**, once a second from 60 s on: middle value, and how often below the run's 0.9.

| Recording | in the run | every picture: before | after | one in three: before | after |
|---|---|---|---|---|---|
| Rig 1 | 0.801 | 0.794, 100 % | 0.854, 96 % | 0.903, 34 % | 0.918, 19 % |
| Rig 2 | 0.863 | 0.869, 96 % | 0.869, 84 % | 0.926, 0 % | 0.926, 0 % |
| Rig 3 | 0.917 | 0.855, 95 % | 0.913, 5 % | 0.914, 8 % | 0.910, 12 % |
| EuRoC `imu_april` | 0.996 | 0.993, 0 % | 0.993, 0 % | 0.993, 0 % | 0.993, 0 % |

With every picture the page comes to the run's number on recording 3, where both stamps run. With one in three it says more than the run does, before and after: the
stamps do not cure that. So the page cannot take over the run's 0.9 (KI-19 stays open).

**ENOUGH** is said at the same moments before and after: never in the rig's recordings, which turn too little, and from 60.0 s to the end on EuRoC, which has no stamps
of its own and is equal in every number. The check after Stop agrees each time. So no recording shows yet how ENOUGH behaves on the sensors' own stamps.

**What times each stream**, the same in the replay through the page's engine in real time:

| Recording | Camera | IMU |
|---|---|---|
| Rig 1 | own stamps from 10 s to the end; a jump suspected for about 1 s, three or four times (52 s, 154 to 159 s), never believed | arrival: the stamps stand still |
| Rig 2 | own stamps from 10 s; a jump suspected at 90 s; arrival from 101 s to the end | own stamps from 10 s |
| Rig 3 | own stamps from 10 s | own stamps from 10 s |
| EuRoC | arrival: no stamps | arrival: no stamps |

No stream went back and forth. At the end each stream is timed as the check after Stop times it.

**Half simulated:** EuRoC's pictures and IMU, delivered as late as recording 3's samples came (camera up to 74 ms, IMU up to 34 ms), with EuRoC's own times as the stamps. Known answer: 0.993, as
without the delays. By arrival 0.78 at 60 s, by the stamps 0.993. ENOUGH at 60 s in both. The camera's clock set forward by 0.3 s at 40 s: suspected at 41 s, arrival from 51 s. At 65 s, after
ENOUGH was said: suspected at 66 s, and ENOUGH stays until the recording
ends at 72 s. By the rule the check after Stop would time that camera by arrival, where the page's number is 0.80, so it would probably say no; the check was not run on it. Set forward by 2 s: arrival at once.

**CPU of one count** (once a second, one thread, recording 3 on the PC; another session's calculations ran at nice 19):

| Pictures looked at | at 60 s: before | after | at the end: before | after | whole recording, 120 s: before | after |
|---|---|---|---|---|---|---|
| every one | 20 ms | 24 ms | 32 ms | 38 ms | 1.5 s | 2.5 s |
| one in three | 2 ms | 4 ms | 4 ms | 7 ms | 0.16 s | 0.39 s |

So at most 4 % of one core at 120 s. It grows with the length: up to 87 ms, near 9 %, in the 306 s of recording 2, with other replays running beside it. Part of the difference: the count
before was skipped while no new picture with the board had come, the new one hardly ever is. Not measured on the Jetson.


### Design, as written before it was built

**What it would bring.** Dataset replay, offline from the recordings' board poses, judged every 10 s from 60 s on, with 15 / 30 / 60 % of the pairs looked at. "Own" uses the line
of the whole recording, so it is the best that can be reached. A stream whose stamps cannot be used stays on arrival in both.

| Recording | timed by own stamps | correlation, all pairs: arrival, own | middle: arrival | middle: own | below 0.9: arrival | below 0.9: own |
|---|---|---|---|---|---|---|
| Rig 1 | camera | 0.753, 0.801 | 0.79 / 0.76 / 0.74 | 0.82 / 0.81 / 0.80 | 95 / 100 / 100 % | 89 / 99 / 100 % |
| Rig 2 | IMU | 0.864, 0.863 | 0.89 / 0.88 / 0.88 | 0.90 / 0.88 / 0.88 | 59 / 75 / 83 % | 51 / 77 / 89 % |
| Rig 3 | both | 0.852, 0.917 | 0.87 / 0.87 / 0.86 | 0.92 / 0.91 / 0.92 | 73 / 77 / 90 % | 20 / 23 / 7 % |

So the page's number comes close to the run's where both stamps run. It does not become the run's verdict: recording 3 passes with 0.917 and would still be below 0.9 in 7 to 23 % of
the moments, and recording 2 fails with 0.863 and would be above 0.9 in up to half of them. The check after Stop stays the one that counts.

**What changes**

- Every sample that arrives leaves its pair (arrival, own stamp), also the pictures nobody looks at: the line needs the earliest arrivals.
- Once a second, before the turning is counted, the rule and the line of `stream_times.cpp` run over all pairs so far. One implementation, for memory and for files, so that at Stop the
  page's line is the run's. Cost for 100 Hz IMU, rule and line together, PC under load: 0.9 ms at 120 s, 1.4 ms at 180 s.
- The arrival time stays the key of everything kept. Poses, IMU samples, the counts of gaps and of fast turning are timed from it when they are counted; today they are added up once
  and never again. The turning is counted again when a line moves, not only when a pose is added.
- The status says for each stream what times it, and why not its own stamps; page and `mscal collect` say the same.
- The recording and its files do not change. Nor do the run and the check after Stop.

**What can go wrong**

| Case | Seen | Answer |
|---|---|---|
| Stamps stand still | Rig 1, IMU: the rule says so from the first second | arrival, at once |
| Stamps begin to run later (satellite time comes) | Synthetic only | the run refuses the whole stream; so does the page, until the next Start |
| A real jump | Rig 2, camera: the rule says so from 90 s on, and stays with it | arrival for the whole stream, also for what came before, as the run |
| A jump that is none | Rig 1, camera: "jumps" at 52 s for 1 s, at 154 s for 3 s and at 158 s for 1 s, though the whole recording has none. The rule compares 10 s before with 10 s after, and the 10 s after are not there yet | believe a jump only when it has been reported for 10 s; the other faults at once |
| The line moves | see below | count again; no number is judged before 10 s |
| One stream on its line, the other on arrival | Rig 1 and 2 | the time shift moves by how much the usual delay is above the shortest, about 3 ms (rig 1, camera) and 9 ms (rig 2, IMU); it is searched within 100 ms, and the page does not show it |
| Switching back and forth | follows from the false jump | the number, ENOUGH and the names of the turns would come and go; hence the 10 s, and the names keep their own margin |
| The shortest delay itself changes | Synthetic | no line helps, nor does arrival; as in the run |

How far the line of the first seconds is from the line of the whole recording, at its start and at that moment, larger of the two (Dataset replay, ms):

| Stream | 3 s | 5 s | 10 s | 20 s | 30 s | 60 s |
|---|---|---|---|---|---|---|
| Rig 1, camera | 2.2 | 0.7 | 0.4 | 0.2 | 0.2 | 0.2 |
| Rig 2, IMU | 0.6 | 0.5 | 0.3 | 1.6 | 0.7 | 0.2 |
| Rig 3, camera | 1.3 | 1.4 | 0.8 | 0.8 | 0.5 | 0.0 |
| Rig 3, IMU | 1.7 | 1.3 | 0.8 | 0.9 | 0.9 | 0.1 |

Small against what it takes away: single samples came up to 74 ms (rig 3, camera) and 33 ms (rig 2, IMU) later than the earliest.

**How it would be tested**

1. Synthetic: at Stop, line and reason from memory equal those from the files, to the nanosecond.
2. Synthetic, a device that is replayed with stamps that stand still, start late, jump by 20 ms, 0.2 s and 1 s, forwards and back, drift, and come in bursts: what times the stream at each second, and
   that a false jump does not switch it.
3. Synthetic: late arrivals with a known answer: the page's correlation and turning within a stated distance of the run's.
4. Synthetic: unrelated pictures (KI-19) are still refused, with both kinds of times.
5. Dataset replay, rig 1 to 3 and EuRoC through the page's engine: number and names over time against the run; EuRoC, which has no stamps of its own, unchanged.
6. CPU of the whole count on the PC, and on the Jetson before it goes there: not measured.

**To decide after that, by the numbers of 5, not before:** the 0.5 from which pictures count as related, the 0.8 below which ENOUGH carries a note, and the 15 % by which the turning is
lowered. All three were set for arrival times. Where a stream stays on arrival they have to stay. Refusing below 0.9 while collecting would hold back ENOUGH on recordings like number 3.
Then also the words: ENOUGH with "Press Compute." above a note that the check will probably refuse it (KI-19).
