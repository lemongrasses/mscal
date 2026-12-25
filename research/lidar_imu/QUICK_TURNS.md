# KI-52: does the LiDAR + IMU step pass wrong results, and after which turning?

Rule closed on 2026-12-25, before the first counted row. Synthetic only. One counted run that shows it, with its rule written first, before any cure is judged.

## The question

One simulated recording with the quick turning of step 2 gave a result that passed every check and was 89 mm off. Is that usual or chance, does it depend on the number of lines, and does the turning that step 3 asks for show it too?

## The rule

**60 recordings, each made and calculated once:** two ways of turning, OS1 with 32, 64 and 128 lines (1024 columns, 10 Hz, range noise 2 cm), seeds 201 to 210. The three LiDARs of a seed see the same motion in the same room with the same IMU data.
- *Step 2:* the turning of step 2 as [the guide](../../docs/guide/collect.md#how-to-turn-the-rig-in-step-2) has it, two minutes. Circling 10 s, 6.5° to each side, once round in 1.2 s; then 7 s of tilting sideways with the push of 20 cm; and again.
  While it circles, the LiDAR swings about a point 0.54 m away.
- *Step 3:* "turning the rig back and forth about every axis and starting and stopping the turns", one minute. The guide names no speed. Here one axis after the other, 44° from end to end in about 1.5 s, a rest of 0.1 to 0.4 s at each end.
  That is little more than the least turning that the program accepts (0.2 rad/s about every axis). The rig turns about the operator, 0.48 m from the LiDAR, and that point strays by 5 cm (rms, along each axis). The highest speed is about the same as in step 2; it changes direction far less often.

**Program:** `mscal` built from commit 1be17bb (step `lidar_imu.odometry_alignment` 1.3.1, checks `lidar_imu.checks` 1.2.0), sha256 `596bbcc6d806b061…`, every setting as it comes, on the command line: import, run, validate.

**Words**
- *Passes:* the program's own outcome is "passed", so every Mandatory and Required check at its usual limit.
- *Wrong:* the LiDAR's mounting is off by more than 1° **or** 3 cm, **or** its time by more than 5 ms. These are the limits that the program itself sets between the two halves of a recording.

**Verdict,** for each LiDAR and each way of turning by itself
- At least 2 of 10 pass **and** are wrong: *shown.* One: *seen once.* None: *not seen.*
- KI-52 stands if it is shown for at least one LiDAR with the turning of step 2. Otherwise its entry is corrected to "one recording, not confirmed".
- For step 3 the sentence says how it was turned, and the first line that fits is taken:
  1. None of the ten passes: *"the checks refuse this way of turning, right or wrong".* How many were wrong is said beside it.
  2. One or more pass and are wrong, and in at least one of these the path is also *too wide*: *"step 3 has it too".* If the path is not too wide in any of them: *"passes wrong results for another reason".*
  3. Some are wrong and every one of these is refused: *"the checks hold it".*
  4. None is wrong: *"not seen with swings of 44° in 1.5 s".*
- *Too wide:* the LiDAR's path turns, or moves, more than 2 % too much, as the mean of the three axes.
- A recording that is refused only because it turned too little (`rotational_excitation`, `angular_acceleration_excitation`) says nothing about this fault. It is named and does not count as held by the checks.

**Reported, in no verdict:** the middle and the largest error; right results that are refused, and by which check; how much the LiDAR's path turns and moves against the true one, and turns against the gyro, for each axis; whether the simulated points lie on the simulated walls.

## Part 2: is the explanation right?

The explanation: the program straightens a sweep along straight lines between its scan poses, so quick swings come out too wide. *Calculated* for the circle (0.83 Hz in both directions, 0.1 s a sweep) this makes turning and moving 2.3 % too large where all directions of the sweep weigh the same.
**That alone does not give the 7 and 23 % seen.** Two more parts are needed: the turning is wrong most in the middle of the sweep, which here looks backwards, so floor and walls there are shifted and the shift, which grows with their distance, goes into the place; and the passes have not settled.

Step 2, 64 lines, seeds 201 to 203, each against the same recording of part 1. "Too wide" is the mean of the excess to the right and down.

| Changed | Written before | Why |
|---|---|---|
| Five passes instead of three | still more than 3 cm off, in all three | the straight line stays; only the settling gets better |
| 20 sweeps a second, each in 0.05 s | too wide by a third of before or less, in all three | the straight line's part goes with the square of the sweep's time |
| Scans that take no time | too wide by a fifth of before or less, and less than 1.5 cm off, in all three | nothing to straighten |

The first and the last were written after a development row of the same length (see below), the second after a short one of 40 s.

*The explanation holds* if the last two come out as written. If the scans that take no time are wrong as well, the cause is another one, and the entry says so.

## For all rows

No row is repeated or left out. After a crash it is reported and only the missing rows are run. A recording without a result counts as not passed and is named.

## What I know already

All of it from development seed 9001, in no table, or from recordings used for other work before.

| Seed 9001 | Off | Program | Too wide, right and down |
|---|---|---|---|
| Step 2, 64 lines | 89 mm, 0.12°, +2.9 ms | **passed**, scale 0.974 | 7 and 23 % |
| the same, 128 lines | 96 mm | **passed** | |
| the same, one minute | 101 mm | refused, by the scale alone (0.962, limit 0.97) | |
| the same, one minute, five passes | 67 mm | refused | |
| the same, two minutes, five passes | 65 mm | refused, by gravity | |
| the same, two minutes, scans that take no time | 7 mm | passed | 0.5 and 2.6 % |
| Step 2, 64 lines, 40 s, 20 sweeps a second | 48 mm | refused, by gravity | 2.3 and 5.7 % |
| Step 3, 64 lines, turning point strays 2 cm | 17 mm | refused, scale 0.44 | 0.3 and -1.3 % |
| the same, 4, 5, 8 and 12 cm | 31, 29, 30, 48 mm | refused: scale 0.69, 0.79, 0.91, then gravity | 0.1 and -3 % |

- **Step 2, what moves the place:** the LiDAR's path swings too wide, and the distance to the IMU takes that up. The program's own estimator is within 0.5 mm when it gets the true path.
- **Step 3, why it is refused:** whoever turns a rig about a point that stays where it is learns nothing about the scale of the path; the scale and the mounting change together. With the path's errors of a few millimetres the scale then comes out far below 1. The first draft had 2 cm of straying. Nothing could have passed with that, so it has 5 cm now; that a person strays by 5 cm is a guess.
- **A first trial of a cure** (scans referred to the middle of the sweep, a curve instead of straight lines) turns right within 1 % on the same recording and is still 31 mm off, passed. So the straight line is not the whole cause, and turning alone does not tell.
- **Real recordings** (public, Hilti 2021, LiDAR carried by hand, results of version 1.2.0 made for other work): the LiDAR's path turns 3.2 to 4.4 % more than each of three gyros says in one, 1.4 to 2.0 % in the other. The straight line's fault is likely there too.
- *Calculated:* straightening each scan along a straight line between two scan poses makes the circle of step 2 2.3 % too large and the swings of step 3 0.4 %.
- **So I expect** nearly all of step 2 to be wrong, by 5 to 12 cm, and roughly half of these to pass, because their scale lies on both sides of the limit. For step 3 I expect 1.5 to 5 cm, some wrong, and nearly every one refused, right or wrong, by the scale or by gravity.
- The room is an easy one: flat walls 2 to 6 m away, a floor, a ceiling, ten boxes. Nobody walks through it.
