# Camera + IMU: today's method and "gyro attitude" side by side

**Begun 2026-12-23, not finished.** The owner chooses between the two methods from this document, after new recordings. It does not choose. Today's method (`camera_imu.accel_lever_arm` 1.6.0) is the
default; "gyro attitude" (`camera_imu.gyro_attitude`) is a candidate, chosen by its name only. Its numbers here are from version 1.0.0 unless a table says 1.1.0.

## Both methods in the program, on the same recordings (2026-12-23)

Same program, same pictures, same intrinsics (published ones; the simulated ones exact). "Refined" is today's method with `refine=ceres`. Nearest to the truth or reference in bold.

| Recording (evidence) | Method | Distance from the truth or reference | Halves | Shift | Scale |
|---|---|---|---|---|---|
| Simulated, 640 x 480, 40 s (truth 12.00 ms) | today | 0.013 deg, **2.8 mm** | 0.12 deg, 7.6 mm | 11.69 ms | 0.998 |
| | today, refined | 0.008 deg, 4.5 mm | 0.01 deg, 5.8 mm | 11.94 ms | 0.998 |
| | gyro attitude | **0.005 deg**, 6.2 mm | 0.02 deg, 6.4 mm | 12.05 ms | 1.004 |
| The same with four IMU gaps of 0.3 s | today | 0.014 deg, **2.1 mm** | 0.15 deg, 7.9 mm | 11.69 ms | 1.000 |
| | today, refined | 0.016 deg, 4.9 mm | 0.01 deg, 6.2 mm | 11.93 ms | 1.000 |
| | gyro attitude | **0.003 deg**, 4.8 mm | 0.01 deg, 6.5 mm | 12.13 ms | 1.005 |
| EuRoC `imu_april` (dataset replay; reference from Kalibr) | today | 0.253 deg, 9.5 mm | 0.26 deg, 10.8 mm | -0.12 ms | 0.981 |
| | today, refined | **0.021 deg, 5.5 mm** | 0.31 deg, 10.7 mm | -0.01 ms | 0.981 |
| | gyro attitude | 0.158 deg, 6.0 mm | 0.10 deg, 2.3 mm | -0.45 ms | 1.000 |
| TUM-VI `calib-imu1` 1024 (dataset replay; reference from Kalibr) | today | **0.034 deg**, 2.9 mm | 0.02 deg, 6.9 mm | +0.21 ms | 1.002 |
| | today, refined | 0.043 deg, **2.4 mm** | 0.03 deg, 2.1 mm | +0.13 ms | 1.002 |
| | gyro attitude | 0.035 deg, 3.6 mm | 0.06 deg, 4.7 mm | +0.20 ms | 0.999 |
| Rig 3 (real recording, **no truth**) | today | - | 0.59 deg, 666 mm | -20.46 ms | 0.152 |
| | today, refined | - | 0.11 deg, 14.2 mm | -21.38 ms | 0.152 |
| | gyro attitude | - | 0.32 deg, 17.8 mm | -21.16 ms | 0.982 |

Built from (dev preset): today's method in both forms from b3361bd; "gyro attitude" from the state just before 125afb5, whose files under `src/` are those of 125afb5.

With the camera calibration that the program itself makes from the recording set (the program's dataset tests), distance from the reference:

| | today | today, refined | gyro attitude |
|---|---|---|---|
| EuRoC | 0.347 deg, 8.9 mm | **0.213 deg, 8.4 mm** | 0.360 deg, 8.6 mm |
| TUM-VI | 0.073 deg, **1.4 mm** | 0.076 deg, 1.6 mm | **0.065 deg**, 2.7 mm |

On EuRoC this calibration instead of the published one moves every method by 0.1 to 0.2 deg away from the reference. An earlier calibration of the same recording had its principal point 1.7 px beside the
published one, which is 0.2 deg; the present one was not compared. The rotation of today's method is that of its first step (`camera_imu_rotation`).

- **Rig 3 is accepted by none of them:** the turning is too small for the check that all share. Today's method fails four more checks, or two when refined, one of them advisory in both; the scale of the refined one is that of its start.
- Two more simulated recordings must fail (too few pictures; camera and IMU not at the same time): both methods refuse them, with the same message.
- One recording of each kind: differences of a millimetre or two between the methods are not established.

## What does not speak for "gyro attitude"

Points 1 to 3 are from the Python reference (`research/camera_imu/e36_bad_triples.py`), not from the program; all its cases are in
[the hand-over](camera_imu_gyro_attitude_handover.md), section 4 C.

1. **On TUM-VI today's method is nearer to the published reference**, by about 1 to 2.5 mm, in every case but the one with 4 px of noise. The cause is not known. (Dataset replay.)

   | TUM-VI, lever arm from the reference | today's method | gyro attitude |
   |---|---|---|
   | untouched (middle of published and own intrinsics) | **2.0 mm** | 3.1 mm |
   | 5 % wrong pictures | **0.9 mm** | 3.4 mm |
   | losses of rig 1 | **3.2 mm** | 4.2 mm |
   | both | **3.6 mm** | 4.4 mm |
   | 4 px of noise | 4.5 mm | **2.3 mm** |

2. **With wrong pictures and rig 1's losses together, its two halves on EuRoC disagree by 14.2 mm.** That is its worst case with a reference. An earlier form of the method, which left bad triples out,
   had 9.5 mm there; it was given up because a turn of 0.05 deg could move its lever arm by 6.2 mm (now 0.9 mm at most). Today's method has 37.8 mm in the same case. (Dataset replay, one case.)
3. **The test with bad data is small:** one kind of wrong picture (all corners 10 to 30 px off in one direction), one share (5 % of the pictures), 1 to 4 seeds or sessions per case. Other mistakes are not tried.

4. **On the two plain simulated recordings today's method finds the lever arm better**, 2.8 against 6.2 mm and 2.1 against 4.8 mm (table above). One motion, one set of noise; the cause is not looked into.
5. **On EuRoC the refined form of today's method is nearer** than "gyro attitude", most of all in the turning: 0.021 against 0.158 deg, and 0.213 against 0.360 with the program's own calibration.
6. **A rule that leaves pictures out is still in its first step, the turning:** a picture beyond 6 sigma does not count. In the program, with the rule and with weights only:

   | Recording | Pictures left out | Result without the rule |
   |---|---|---|
   | simulated, EuRoC, TUM-VI | 0 | the same, value for value |
   | simulated with IMU gaps | 0; in the first half some | the same; halves 6.51 -> 6.48 mm |
   | rig 3 | 43 of 1678 | moves by 0.032 deg, 1.0 mm, 0.007 ms; halves 17.8 -> 17.9 mm (limit 20); no verdict changes. Which is nearer to the truth is not known |

   "With the rule" was built as the first table says. "Without" is the same with this one line changed; it was never committed, and is 125afb5 after `git apply` of:

   ```diff
   --- a/src/algorithms/src/camera_imu/gyro_attitude.cpp
   +++ b/src/algorithms/src/camera_imu/gyro_attitude.cpp
   @@ -289,3 +289,3 @@
          for (std::size_t k = 0; k < n; ++k) {
   -        weight[k] = m[k] > 6 * f.sigma ? 0.0 : m[k] > 2 * f.sigma ? 2 * f.sigma / m[k] : 1.0;
   +        weight[k] = m[k] > 2 * f.sigma ? 2 * f.sigma / m[k] : 1.0;
            if (!std::isfinite(m[k])) weight[k] = 0;
   ```

   (That build also still had a small function that nothing used, removed before 125afb5; it cannot change a number.)

   Built again from this description on 2026-12-23 and run on rig 3: "with" and "without" each give what they gave before (219 values, 0 differ, apart from two ids that are new in every run); the two differ
   from each other in 61.

   > **UNDER RE-CHECK since 2026-12-23, 10:42. The decision below was opened again; the new run is through and its result stands under this rule: the 6 sigma rule comes out.** The two tables below were made with a simulated picture error of 0.5 px, the default of the script; the value the research chose for the
   > rig is 0.18 px. The pictures were about twice as wrong as the rig's (0.55 deg of turning error in the program, the rig has 0.20 to 0.25). The numbers hold for what was simulated, not for the rig's noise.
   > The run is made again with 0.18 px. **The rule for the decision, by the managing session, written at 10:42 before any number of the new run was seen:**
   >
   > - The run: `e37_six_sigma.py` with 0.18 px, seeds 1 to 10, 5 % and 15 % grossly wrong pictures (the board taken for one turned by 90 deg): 20 cases. The 1 % row and the case with all corners pushed are reported, not judged.
   > - **K1, use:** the lever arm is nearer to the truth with the rule in at least 15 of the 20 cases. (A tie counts as not nearer.)
   > - **K2, harm:** the largest step of the result when pictures cross the limit, one picture or 2 to 4 together, is at most a tenth of the error the clean recordings have at that noise, in turning and in lever arm.
   >   (Read as: the largest step of all ten seeds against a tenth of the middle clean error of the ten.)
   > - K1 and K2 hold: the rule stays. K1 does not hold: the rule comes out of the method (weights only). K1 holds and K2 does not: decided afterwards, and marked so.

   **Result of the run with 0.18 px (simulation, Python reference, seeds 1 to 10; judged 11:19 by the rule above): K1 does not hold.** Each cell: with the rule / weights only; bold: the lever arm is nearer with the rule.

   | Seed | No wrong picture | About 1 % wrong (not judged) | About 5 % wrong | About 15 % wrong |
   |---|---|---|---|---|
   | 1 | 0.139 deg, 2.60 mm | 0.141 / 0.145 deg; **2.84** / 2.86 mm | 0.129 / 0.122 deg; **3.58** / 3.62 mm | 0.144 / 0.200 deg; **2.81** / 3.20 mm |
   | 2 | 0.042 deg, 1.56 mm | 0.047 / 0.039 deg; 1.55 / 1.55 mm | 0.052 / 0.038 deg; **1.14** / 1.33 mm | 0.059 / 0.039 deg; **1.67** / 2.03 mm |
   | 3 | 0.011 deg, 2.00 mm | 0.015 / 0.014 deg; 1.98 / 1.94 mm | 0.016 / 0.015 deg; **1.93** / 2.05 mm | 0.023 / 0.098 deg; **2.22** / 2.84 mm |
   | 4 | 0.063 deg, 1.59 mm | 0.068 / 0.053 deg; **1.66** / 1.82 mm | 0.060 / 0.021 deg; **1.88** / 2.15 mm | 0.036 / 0.089 deg; **3.01** / 3.65 mm |
   | 5 | 0.035 deg, 1.54 mm | 0.036 / 0.047 deg; **1.59** / 1.62 mm | 0.031 / 0.005 deg; 1.55 / 1.47 mm | 0.058 / 0.028 deg; 2.57 / 2.50 mm |
   | 6 | 0.134 deg, 1.67 mm | 0.136 / 0.137 deg; 1.60 / 1.44 mm | 0.126 / 0.113 deg; 1.69 / 1.62 mm | 0.108 / 0.085 deg; **3.14** / 3.26 mm |
   | 7 | 0.075 deg, 1.79 mm | 0.079 / 0.073 deg; 1.86 / 1.86 mm | 0.077 / 0.103 deg; **2.11** / 2.35 mm | 0.085 / 0.174 deg; **2.50** / 4.11 mm |
   | 8 | 0.089 deg, 1.52 mm | 0.093 / 0.094 deg; **1.55** / 1.58 mm | 0.097 / 0.072 deg; 2.67 / 2.44 mm | 0.086 / 0.054 deg; 4.03 / 3.67 mm |
   | 9 | 0.051 deg, 1.28 mm | 0.059 / 0.052 deg; **1.24** / 1.31 mm | 0.075 / 0.069 deg; **1.55** / 1.71 mm | 0.044 / 0.085 deg; **3.32** / 3.49 mm |
   | 10 | 0.094 deg, 1.44 mm | 0.109 / 0.115 deg; **1.56** / 1.57 mm | 0.123 / 0.132 deg; 1.85 / 1.81 mm | 0.129 / 0.160 deg; **2.23** / 2.46 mm |

   - **K1: nearer with the rule in 14 of 20 cases; 15 were asked.** 6 of 10 at 5 %, 8 of 10 at 15 %. One case short is still short. In the turning, not part of K1, it is nearer in 8 of 20 (2 at 5 %, 6 at 15 %).
   - All corners pushed to one side (1, 5 and 15 %, not judged): the rule leaves nothing out, both are the same in all 30 cases.

   | Seed | Step, one picture crosses | Pictures left out, before -> after | Step, several cross |
   |---|---|---|---|
   | 1 | 0.0011 deg, 0.006 mm | 18 -> 23 | 0.0017 deg, 0.055 mm |
   | 2 | 0.0009 deg, 0.008 mm | 31 -> 36 | 0.0036 deg, 0.075 mm |
   | 3 | 0.0012 deg, 0.006 mm | 11 -> 14 | 0.0059 deg, 0.050 mm |
   | 4 | 0.0009 deg, 0.022 mm | 33 -> 38 | 0.0045 deg, 0.105 mm |
   | 5 | 0.0006 deg, 0.004 mm | 20 -> 28 | 0.0083 deg, 0.118 mm |
   | 6 | 0.0009 deg, 0.007 mm | 20 -> 22 | 0.0025 deg, 0.012 mm |
   | 7 | 0.0010 deg, 0.009 mm | 12 -> 15 | 0.0032 deg, 0.030 mm |
   | 8 | 0.0008 deg, 0.009 mm | 27 -> 33 | 0.0037 deg, 0.060 mm |
   | 9 | 0.0012 deg, 0.006 mm | 29 -> 36 | 0.0044 deg, 0.099 mm |
   | 10 | 0.0014 deg, 0.015 mm | 33 -> 35 | 0.0039 deg, 0.025 mm |

   - **K2: holds for the lever arm** (largest step 0.118 mm; a tenth of the middle clean error is 0.158 mm) **and not for the turning** (0.0083 deg against 0.0069). The largest step is one of 8 pictures at once; the test brought 2 to 8
     together, not 2 to 4 as K2 says. Of the steps of 2 to 4 pictures the largest is 0.0059 deg and 0.050 mm, inside the limit. With weights only: at most 0.0001 deg and 0.0012 mm.
   - **What follows, by the rule written before:** no use shown at the rig's noise, so the rule comes out of the method, as a versioned change with its tests. Done
     in version 1.1.0: the setting `leave_out_beyond_6_sigma`, off by default. 1.0.0 always had the rule. K2 does not matter for that.
   - **The rule is kept as a setting, and not for the 14 of 20.** The reason is the owner's word: keep the old one, do not cut it outright; different data may suit different algorithms. With the setting on, what 1.0.0 did can
     be run again on the owner's new recordings.

   The first run, with the wrong picture error (0.5 px), kept as it was. Tested in simulation, truth known, with the Python reference (`research/camera_imu/e37_six_sigma.py`, seeds 1 to 3, 120 s; the clean recordings are already 0.08 to 0.19 deg and 1.8 to 3.3 mm off,
   as every picture has an error of its own). The decision is below the tables.

   *Grossly wrong pictures.* The board taken for one turned by 90 deg, distance from the truth for seeds 1 / 2 / 3:

   | Wrong pictures | With the rule | Weights only |
   |---|---|---|
   | about 1 % | 0.189 / 0.105 / 0.066 deg; 3.76 / 2.10 / 1.80 mm | 0.200 / 0.089 / 0.077 deg; 3.76 / 2.03 / 1.75 mm |
   | about 5 % | 0.171 / 0.137 / 0.099 deg; 4.90 / 1.20 / 1.88 mm | 0.163 / 0.097 / 0.062 deg; 5.04 / 1.42 / 2.41 mm |
   | about 15 % | 0.206 / 0.154 / 0.096 deg; 3.33 / 1.70 / 2.37 mm | 0.327 / 0.106 / 0.155 deg; 4.32 / 2.44 / 3.92 mm |

   Weights alone do not break down. With 5 and 15 % wrong the lever arm is nearer with the rule in all six cases, by 0.1 to 1.6 mm; the turning is nearer with it in two of the six. All corners pushed
   10 to 30 px to one side: the rule leaves nothing out and both give the same.

   *The jump.* Pictures turned further and further until they cross 6 sigma (at about 0.5 deg here); the step of the result while the push grows by 0.001 deg:

   | | With the rule | Weights only |
   |---|---|---|
   | one picture crosses | 0.0018 to 0.0025 deg, 0.014 to 0.020 mm | under 0.00001 deg, 0.0001 mm |
   | 2 to 4 pictures cross together | 0.005 to 0.009 deg, 0.08 to 0.19 mm | at most 0.00003 deg, 0.0006 mm |

   So the rule does make the result jump, by far less than the error the result has anyway. Not tried: many pictures crossing at exactly the same moment, and short recordings, where one picture weighs more.

   **Decided 2026-12-23 by the managing session: the rule stays. (Open again since the same day, see UNDER RE-CHECK above; the numbers in this paragraph are those of the wrong picture error.)** Its jump (at most 0.009 deg and 0.19 mm in this simulation) is far below the error that is there anyway, and with 5 and 15 % wrong
   pictures the lever arm was nearer with it in six of six cases. This is unlike KI-31, where a third of the pictures goes by a tiny difference and a verdict turns. What was not tried stays open.

## What the tests of "gyro attitude" were predicted to give, and gave (synthetic and dataset replay, 2026-12-23)

The limits had been written before anything was built. Three predictions were missed, two on simulated data and one on EuRoC. For the simulated ones the Python reference on the very same data agrees with the program to 0.003 deg and 0.4 mm (not with IMU gaps: it
does not begin a new stretch there, and is 5.3 mm off against 1.1), so the predictions were wrong, not the calculation. For EuRoC see the table with the program's own calibration above. What is asked
now is a regression guard.

| Test | Predicted | Measured | Asked now |
|---|---|---|---|
| 0.3 px of noise, 40 % of the pictures lost, 3 seeds: rotation | under 0.1 deg | **0.116 deg: missed** | 0.2 deg |
| the same: lever arm, time shift | 5 mm, 0.3 ms | 1.54 mm, 0.028 ms | 3 mm, 0.1 ms |
| Turning of the axis between two samples taken into account: less rotation error | 25 % | **24.8 %: missed** | 15 % |
| the same: better agreement of gyro and pictures | not predicted | 37 % | 20 % |
| 5 % of the pictures wrong by 20 px: lever arm | 5 mm | 0.85 mm | 3 mm |
| the same: R_ci turned by 0.05 deg moves the lever arm by | under 1.5 mm | 0.61 mm (first 0.00: the test was empty, the turn did not reach the calculation) | 1.5 mm, and more than 0.01 |
| EuRoC, own camera calibration: from the reference | under 0.3 deg, 10 mm | **0.360 deg: missed**; 8.6 mm | 0.5 deg (as for today's method), 10 mm |
| TUM-VI, own camera calibration: from the reference | under 0.2 deg, 10 mm | 0.065 deg, 2.7 mm | 0.2 deg, 5 mm |

## What the numbers so far show for each method (written 2026-12-23, before the remaining runs)

Not a choice, and not final. "Program" is a result of the program, "research" one of the Python scripts ([the research](camera_imu_methods.md)), which the program has not repeated.

| | Speaks for it | Speaks against it |
|---|---|---|
| **Today** | Nearest lever arm on both plain simulated recordings (program), and on TUM-VI with the program's own calibration (program) | Rig 3: halves 666 mm apart, scale 0.15 (program). With pictures lost and noise like the rig's, 2.5 to 6.9 deg off on TUM-VI (research) |
| **Today, refined** | Nearest on EuRoC in turning and lever arm, with either calibration (program). Nearest lever arm on TUM-VI with the published one (program) | Uneven times: 49 cm on rig 2 by arrival, and it does not settle (research). Halves on EuRoC 10.7 mm apart (program) |
| **Gyro attitude** | Nearest turning on both simulated recordings; halves 2.3 mm apart on EuRoC, against 10.8 and 10.7 (program). Holds when pictures are lost and noisy: 0.07 to 0.11 deg on TUM-VI (research) | Lever arm a little over twice as far off as today's on the simulated recordings (program); further on TUM-VI (both). Time shift on EuRoC -0.45 ms where about 0 is expected (program). Never used by anyone yet |

Halves that agree do not prove a result right: an error that both halves share does not show in them.

## The remaining runs, fixed before any of them (2026-12-23)

Written down first, so that the results cannot choose what is shown. **Every run below is reported, whatever it gives**; one that fails or is refused is a row like the others, with its message.

| Recording | Methods | Compared with |
|---|---|---|
| TUM-VI `calib-imu1` to `calib-imu4`, 1024 px | today, refined, gyro attitude; published intrinsics | published reference |
| The same four at 512 px | the same | published reference |
| Rig 1, 2 and 3, all calculated anew | the same, as the program reads their times by itself, no setting per recording | no truth: halves, and the recordings with each other |
| The recipe of `docs/guide/collect.md`, simulated, 6 sessions | the same | the truth put in |
| All recordings of the first table, again | the same | as there, and with the first table |

- **One program for all:** the state of `next` at that time. Rig 3 is calculated anew too, as `next` has changed since. If a value of the first table changes, both are shown. (KI-28, the stamps in a replay,
  is not a reason: these runs open the recording itself and are no replay.)
- **Which times:** beside every rig number stands what timed the camera and the IMU, as the run itself records it: the stamps handed on by the ROS driver, the device's own, or the time of arrival, and
  why. For rig 3 in the first table it was the ROS driver's stamps for both, with every method.
- **Measures:** distance from the reference in turning, lever arm and time shift; halves; scale; the program's verdict and the checks that fail; seconds needed.
- **When one method is called nearer on TUM-VI:** only if it is in all four sequences at 1024 px. Otherwise "no difference shown". Either way the sizes stand beside the word, for every sequence, so that a reader sees how near it was. The 512 px pictures are the same recordings made smaller, so they are
  shown beside them and are not four more cases. All four come from one device with one reference: an error of that reference is in all of them.
- **On the recipe:** the same rule over the six sessions, each shown with its sizes. The sessions are number 11 to 16 of `e22_recipe.py`, not the research's first six (fixed 2026-12-23, before anything was drawn):
  the least errors of "gyro attitude" were chosen on sessions 1 to 5, and that would favour it. The push is the guide's, 20 cm forward and back, none to the side. The research had 26 mm for today's method and 1.8 mm for gyro attitude there, with corners made directly. The program
  starts from pictures, so pictures have to be drawn; what the drawing leaves out (blur, a rolling shutter, uneven times) will be said beside the result.
- **On the rig** nothing is called nearer to the truth. A failed check stays failed.
- No setting, limit or check is changed after a result is seen. If a fault in the program is found, it is reported, and the runs before and after are both kept.

## Results of the remaining runs (dataset replay, 2026-12-23)

Program: merge 38ebf08, whose product code is that of `next` fa50db1; dev preset. "Refined" is today's method with `refine=ceres`.

**The recordings of the first table, again:** no value changed, for any method (result, diagnostics and checks compared one by one; only the measured time differs).

**TUM-VI, 1024 px**, published intrinsics, distance from the published reference. The board is found in every picture.

| Sequence | Today | Today, refined | Gyro attitude |
|---|---|---|---|
| imu1, turning; lever arm | 0.034 deg; 2.9 mm | 0.043 deg; 2.4 mm | 0.035 deg; 3.6 mm |
| imu2 | 0.035 deg; 2.1 mm | 0.047 deg; 1.4 mm | 0.035 deg; 2.2 mm |
| imu3 | 0.049 deg; 1.4 mm | 0.016 deg; 1.9 mm | 0.018 deg; 3.9 mm |
| imu4 | 0.043 deg; 1.3 mm | 0.021 deg; 2.1 mm | 0.029 deg; 3.1 mm |
| Halves, lever arm, imu1 to 4 | 6.9 / 1.8 / 1.9 / 2.7 mm | 2.1 / 2.3 / 0.9 / 1.3 mm | 4.7 / 2.4 / 4.0 / 2.3 mm |
| Time shift, imu1 to 4 | 0.21 / 0.24 / 0.21 / 0.22 ms | 0.13 / 0.10 / 0.15 / 0.15 ms | 0.20 / 0.23 / 0.29 / 0.20 ms |

By the rule fixed before the runs:

- **Lever arm: today's method is nearer than gyro attitude**, in all four, by 0.7 / 0.1 / 2.5 / 1.8 mm. **The refined form is nearer than gyro attitude** too, in all four, by 1.2 / 0.9 / 2.0 / 1.1 mm. Between today's two
  forms no difference shown (2.9 and 2.4, 2.1 and 1.4, 1.4 and 1.9, 1.3 and 2.1 mm).
- **Turning: no difference shown** between any two (gyro attitude against today's: the same within 0.001 deg on imu1 and imu2, nearer by 0.031 and 0.014 deg on imu3 and imu4).
- No run has a check that fails. All stay inconclusive, as published intrinsics state no area of use.

**The same four at 512 px: no method gives a result that passes.**

| Sequence | Board found | Today | Today, refined | Gyro attitude |
|---|---|---|---|---|
| imu1 | 83 of 1038 pictures | failed (1) | failed (1) | failed (1) |
| imu2 | 109 of 1061 | 0.390 deg, 13.7 mm; does not pass | 0.207 deg, 2.2 mm; does not pass | failed (2) |
| imu3 | 288 of 972 | 1.158 deg, 11.7 mm; does not pass | 0.028 deg, 4.1 mm; does not pass | 0.147 deg, 6.7 mm; does not pass |
| imu4 | 217 of 879 | 1.771 deg, 39.4 mm; does not pass | 0.027 deg, 4.7 mm; does not pass | 0.134 deg, 6.6 mm; does not pass |

(1) "accelerometer fit failed: only 2 stretches of 1.0 s have camera poses and IMU data throughout (need >= 20)". (2) The same with 17 stretches.

It is the search for the board, not the methods: at 512 px it finds the board in 8 to 30 % of the pictures (the "Board found" column), at 1024 px in all of the same ones. The settings were the same and were not changed afterwards.
No method is called nearer here.

**Rig 1 to 3** (the owner's recordings of 2026-12-22, real, **no truth**; same program; calculated anew). **None of the three methods is accepted on any of them.** Nothing here says which is nearer to the truth.

| Recording, and what timed it | | Today | Today, refined | Gyro attitude |
|---|---|---|---|---|
| **Rig 1**: camera by the ROS driver's stamps; IMU by arrival, as its stamps stand still | Halves | 1.04 deg, 219 mm, 1.05 ms | 0.34 deg, 9.1 mm, 0.38 ms | 0.44 deg, 9.9 mm, 0.56 ms |
| | Shift; scale | -12.48 ms; 0.152 | -16.39 ms; 0.152 | -15.91 ms; 0.999 |
| | Checks that fail | turning, correlation, stated error, scale, halves (turning, lever arm) | turning, correlation, stated error, scale | turning, correlation |
| **Rig 2**: camera by arrival, as its stamps jump; IMU by the ROS driver's stamps | Halves | 1.92 deg, 232 mm, 8.51 ms | 2.40 deg, 525 mm, 8.38 ms | 0.17 deg, 15.2 mm, 0.59 ms |
| | Shift; scale | -32.13 ms; 0.168 | -32.41 ms; 0.168 | -28.75 ms; 0.976 |
| | Checks that fail | turning, correlation, stated error, scale, halves (all three) | the same, and gravity | turning, correlation |
| **Rig 3**: both by the ROS driver's stamps | Halves | 0.59 deg, 666 mm, 3.69 ms | 0.11 deg, 14.2 mm, 0.05 ms | 0.32 deg, 17.8 mm, 0.08 ms |
| | Shift; scale | -20.46 ms; 0.152 | -21.38 ms; 0.152 | -21.16 ms; 0.982 |
| | Checks that fail | turning, stated error, gravity, scale, halves (lever arm) | turning, stated error, scale | turning |

"Stated error" is `translation_std`, a check of today's method only and advisory: it decides nothing; the scale of the refined form is that of its start. The recordings against each other:

| | Today | Today, refined | Gyro attitude |
|---|---|---|---|
| Rig 1 and 2 | 0.79 deg, 225 mm | 0.84 deg, 419 mm | 0.29 deg, 9.7 mm |
| Rig 1 and 3 | 0.95 deg, 116 mm | 0.37 deg, 3.6 mm | 0.32 deg, 9.1 mm |
| Rig 2 and 3 | 0.93 deg, 336 mm | 0.71 deg, 421 mm | 0.18 deg, 14.8 mm |

- **Results that agree are not thereby right.** All three recordings share the camera's calibration, the board and its bend; an error of those is in all of them and does not show here.
- **Corners of tags that reach outside the picture (KI-35) are in all the rig numbers of this document.** Such a tag is still read, with its corners put just inside the picture: 435 of 9963 pictures of the rig's recordings, about 4 %
  (counted by another session over the rig's recordings together, not for each). All methods got these corners; whether it favours one is not known. The three recordings are to be calculated again with these tags left out and not, all methods, in one table.
- Rig 1 and 3: the refined form agrees best. Rig 2, whose pictures are timed by arrival: only gyro attitude agrees with the others.

**Beside a tape measure. A sanity check, no truth, and no ground for accepting a result; a failed check stays failed.** From two photos of the opened rig of 2026-12-22 the camera is at about (+7, +5, -3) cm from the
IMU, in the IMU's axes, each within about 2 cm. That was fixed before any of these runs. The results in the same frame (the camera's place in the IMU's axes, -R^T t of `T_cam_imu`), in cm, and the distance to the tape's point:

| | Today | Today, refined | Gyro attitude |
|---|---|---|---|
| Rig 1 | (-8.8, +4.0, -0.5); 16.1 cm | (+5.8, +4.9, -1.4); 2.0 cm | (+5.3, +5.0, -1.4); 2.4 cm |
| Rig 2 | (-31.0, +2.3, -3.8); 38.1 cm | (+47.7, +6.5, -1.5); 40.8 cm | (+6.1, +4.9, -1.9); 1.4 cm |
| Rig 3 | (+2.0, +8.1, -1.5); 6.1 cm | (+5.6, +5.0, -1.1); 2.4 cm | (+5.3, +5.9, -1.1); 2.7 cm |

The tape's own 2 cm on each axis are up to 3.5 cm together, so results that lie within that cannot be ranked by it.

**The simulated recipe: a first attempt that failed (2026-12-23), and why.** Session 11 failed with all three methods, "only 0 consecutive posed frame pairs (need >= 50)": the board was found in all 1651 pictures and
every pose was thrown out for its fit. The fault was in the drawing, not in the program: the rows of tags were numbered from the top, and Kalibr and the program number them from the bottom. The check made before had
compared the places of the corners only, 0.005 px off on average; it could not see which tag stands where. The drawing was put right (63de33d; `tests/unit/aprilgrid_scene.hpp` with SHA-256 8e308f44745f0cc9... is the file
the sessions below are drawn with), a test now asks that the board fits the program's own, and all six sessions are drawn anew. No setting of a method was changed.

**The six sessions were then made with the wrong picture error, 0.5 px instead of 0.18, and are not counted.** Same mistake as in the 6 sigma test above. It makes every picture about twice as wrong as the rig's and
favours "gyro attitude". They are made again with 0.18 px, the same numbers 11 to 16, and both sets will stand here. So that this is caught: before the results of a session are read, the difference between the
pictures' turning and the gyro's (`median_difference_deg`) is compared with the rig's 0.20 to 0.25 deg; outside 0.15 to 0.35 deg the session does not count. (Limit of my own, fixed at 10:42, before any of the new
sessions was looked at. The first set had 0.54 to 0.55.)

**The six sessions, 0.18 px (simulation, drawn pictures, truth known; 2026-12-23, 12:40 to 13:39). All six count.** Methods: program 38ebf08 (gyro attitude 1.0.0); drawing program 82db0ab. Distance from the truth, turning; lever arm:

| Session | Pictures | Today | Today, refined | Gyro attitude 1.0.0 | Turning difference; correlation |
|---|---|---|---|---|---|
| 11 | 1651 | 0.410 deg; 13.0 mm | 0.014 deg; 2.3 mm | 0.126 deg; 2.6 mm | 0.197 deg; 0.891 |
| 12 | 1568 | 0.360 deg; 14.5 mm | 0.007 deg; 2.6 mm | 0.015 deg; 1.2 mm | 0.206 deg; 0.895 |
| 13 | 1581 | 0.120 deg; 7.3 mm | 0.024 deg; 3.2 mm | 0.014 deg; 2.2 mm | 0.197 deg; 0.902 |
| 14 | 1644 | 0.248 deg; 15.4 mm | 0.031 deg; 2.0 mm | 0.057 deg; 1.9 mm | 0.198 deg; 0.893 |
| 15 | 1566 | 0.280 deg; 14.9 mm | 0.011 deg; 2.2 mm | 0.104 deg; 1.9 mm | 0.195 deg; 0.908 |
| 16 | 1747 | 0.359 deg; 13.9 mm | 0.020 deg; 2.3 mm | 0.033 deg; 0.5 mm | 0.202 deg; 0.893 |
| Middle | | 0.320 deg; 14.2 mm | 0.017 deg; 2.3 mm | 0.045 deg; 1.9 mm | |
| Time shift off by, middle (largest) | | 2.50 (7.04) ms | 0.04 (0.08) ms | 0.03 (0.07) ms | |
| Halves, lever arm, middle (largest) | | 15.7 (27.0) mm | 5.6 (9.9) mm | 2.4 (4.5) mm | |
| Seconds to calculate, middle, beside other work | | 27 | 215 | 32 | |

By the rule fixed before (nearer only if nearer in all six):

- **Gyro attitude and the refined form are each nearer than today's method**, in turning, lever arm and time shift. **Read the next paragraph with it: the simulation is too hard on today's method.**
- **Gyro attitude against the refined form: no difference shown.** Lever arm: gyro attitude nearer in 5 of 6, by 0.2 to 1.8 mm, and further by 0.3 mm in one. Turning: the refined form nearer in 5 of 6, by 0.01 to 0.11 deg.
- **No result passes, with any method.** `residual_rms` fails in all six (0.125 to 0.135 rad/s, limit 0.05), `correlation_peak` in four. Today's method fails up to three more, the refined form one or two more.

**What is wrong with this simulation, found after the results were read.** Each picture has an error of its own, independent of the picture before. On the rig neighbouring pictures err alike. The turning between two pictures against the gyro's,
middle of all pairs (from stored corners; session 13 of the set with cut tags, the only one whose pictures were kept):

| Pictures apart | 1 | 2 | 5 | 10 | 20 |
|---|---|---|---|---|---|
| Rig 1 | 0.047 deg | 0.063 | 0.100 | 0.146 | 0.227 |
| Rig 2 | 0.089 deg | 0.100 | 0.114 | 0.123 | 0.144 |
| Rig 3 | 0.071 deg | 0.105 | 0.185 | 0.257 | 0.266 |
| Simulated | **0.302 deg** | 0.302 | 0.318 | 0.314 | 0.321 |

From one picture to the next the simulation is 3 to 6 times worse than the rig. Today's method takes the turning from picture to picture, so this is expected to harm it, and the refined form and gyro attitude less; how much is not measured.
It is also why `residual_rms` fails here (on the rig 0.020 to 0.035). The two conditions for counting could not see it: one looks at each picture alone. **So the 14 mm of today's method are not to be read as what it would do on the rig with this recipe.**
The research's simulation (26 against 1.8 mm) and the test of the 6 sigma rule have the same independent errors.

*1.0.0 against 1.1.0.* The 6 sigma rule left out no picture in any of the six. Session 11 calculated again with 1.1.0 (e33b523): the same, value for value.

*Tags that reach outside the picture (KI-35), counted from the drawn poses:* none in sessions 11 and 13; 9 tags in 2 pictures in session 12, 9 in 2 in 14, 4 in 2 in 15, 9 in 3 in 16. Too few to say anything about KI-35. No tag at the picture's edge was left out in these runs.

*Three sets were made; only this one counts.* The first had the wrong picture error (0.5 px, above). The second had covers that cut tags inside their border (KI-34); it was stopped after session 13, before any method's result was read, as the correlation was
0.43 and 0.52. Since then a session counts only with a correlation of at least 0.75 as well (set by the managing session before this set was drawn). Sessions 11 to 13 are among sessions 10 to 13 of the research's test of the side push; nothing was chosen on them.

**1.1.0 on the recordings where the rule had acted** (e33b523 against 38ebf08; the corners at the picture's edge as before):

| Recording | Version | Lever arm, halves | Change of the result |
|---|---|---|---|
| Simulated with IMU gaps | 1.0.0 / 1.1.0 | 6.51 / 6.48 mm | none; only the first half changes |
| Rig 3 (no truth) | 1.0.0 / 1.1.0 | 17.80 / 17.88 mm | 0.032 deg, 1.0 mm, 0.007 ms. No verdict changes: the turning check fails with both |

For planning only, measured beside other work on the PC: 1.36 MB a picture, about 2.1 GB and 4.5 to 7 minutes of drawing a session.

## A second set of the six sessions, with errors that carry over: the rule, written before any picture is drawn (2026-12-23, 13:49; accepted by the managing session at 13:51 with three changes: the aim, the second draw, the room on the disk)

**Why there is one.** This set was added **after the results of the first set had been read**. The first set's pictures err independently of each other, the rig's do not, and that is expected to harm today's method most. It was noticed because
`residual_rms` failed in all six sessions, not because of which method was nearer. The first set stays in this document with its warning, whatever this one gives.

**1. The measurement**, one script for the rig and the simulation (`research/camera_imu/e38_neighbours.py`; its first lines say how):

- Corners: read from the pictures by the same search (`camimu_tool dump`, build of 2026-12-23 02:22; its corners still have the half pixel of KI-18, on both sides alike). Intrinsics: the rig's in use, the same file for both. Poses: the program's.
- Gyro: less its bias, straight between two samples, turned up in steps of at most 5 ms, over the two pictures' times plus the time shift.
- Pairs of pictures 1, 2, 5, 10 and 20 apart, at most 1.3 times the nominal time apart. No pair is left out as wrong. The number is the angle left between the two turnings, middle of all pairs.
- **One difference that cannot be avoided:** the calibration used (R_ci, bias, shift) is the truth for the simulation and the result of gyro attitude 1.0.0 for the rig, which has no truth. Checked on session 13 of the old set: with the truth and with the result
  the five numbers agree within 0.001 deg. With the shift moved by 2 or 6 ms to either side no number of rig 1 to 3 gets smaller by more than 0.005 deg (only on rig 2, to one side), so the
  shift in use is not what makes the rig's numbers.

**2. What "matches the rig" means.** The band is from the smallest to the largest of rig 1 to 3, not widened:

| Pictures apart | 1 | 2 | 5 | 10 | 20 |
|---|---|---|---|---|---|
| Rig 1 / 2 / 3, deg | 0.046 / 0.089 / 0.071 | 0.063 / 0.100 / 0.105 | 0.098 / 0.114 / 0.185 | 0.146 / 0.123 / 0.257 | 0.225 / 0.144 / 0.266 |
| **Band** | **0.046 to 0.089** | **0.063 to 0.105** | **0.098 to 0.185** | **0.123 to 0.257** | **0.144 to 0.266** |
| Aimed at: sqrt(smallest x largest) | 0.064 | 0.081 | 0.135 | 0.178 | 0.196 |

A session counts only if **all three** hold: all five numbers inside the band; middle turning difference 0.15 to 0.35 deg; correlation at least 0.75. All three are checked for each session before any method's result is read. 
The aim is the middle of the band in the log, not the middle of the three recordings: that one lies near the band's edge (0.100 with the limit at 0.105 for 2 apart), and a session would fall outside by a little for no reason of its own.

**One more draw.** A session that fails the band, and only the band, is drawn once more: same motion, IMU data, lost pictures, covers and grey noise, another seed for the part that follows the pose. That seed is 1000 + the number of the session, and
1100 + the number for the second draw. Whether the second counts is decided on the three conditions alone, before any method's result of that session is read; if it does not count either, the session does not count. Both draws are shown with their five numbers.
A session that fails the turning difference or the correlation is not drawn again.

**3. How the error is made.** Not noise that remembers. As before it is a smooth bend of the corners over the board (five terms for each axis), but its size now follows from **where the board is seen**, by a smooth random function fixed for each session:

- each of the ten terms is a sum of 64 waves, cos(w . q + phase), over the six numbers q of the pose: the camera's rotation against the board (3) and its place (3). w is drawn once for each session, normal, 1 / L for the rotation in degrees; 3 cm of place count as much as 1 deg;
- so the error carries over because the pose changes little from picture to picture, comes back when the pose comes back, and does not average out. That is how a bent board and a lens model that is slightly wrong behave;
- a small part of its own for each picture stays, as before.

Three numbers are tuned: A, the size of the part that follows the pose; L, over how many degrees it changes; F, the size of the part of its own.

*What the simulation then still does not have:* the rig's real bend and real lens error (the function is random, only its size and smoothness are matched); errors that grow with the turning speed (blur); a rolling shutter; uneven times; an error of the focal length or
of the board's size; tags outside the picture beyond the few that occur. The program calculates with the exact lens and board.

*And boards seen in part are far better than on the rig.* Turning from one picture to the next against the gyro's, middle, by the number of corners (of 144) in the poorer of the two pictures; "few" is 12 to 59, "whole" all 144 in both. Measured with the same script, simulated without any added error:

| | Rig 1 | Rig 2 | Rig 3 | Simulated, session 21 |
|---|---|---|---|---|
| Whole | 0.022 deg | 0.049 deg | 0.040 deg | 0.014 deg |
| Few | **1.34 deg** | **1.81 deg** | **1.41 deg** | 0.10 deg |

In the simulation a cover also comes and goes at random from picture to picture, half of the pictures have one; so a slow error, too, makes the pose jump.

**4. Tuning.** On session 21, which is not judged, on its first 600 pictures, drawn and read as all others. Only the five numbers are looked at; **no method is run**. Each round is one set of A, L and F; every round is recorded with its five numbers. The best is the one with
the smallest sum of squares of log(simulated / aimed at) among those inside the band. At most 10 rounds. Then all of session 21 is drawn and measured once: it must lie inside the band. After that the three numbers are not touched. **If no round lies inside, or the whole
session does not, nothing more is drawn** and it goes to the managing session with the numbers; noise that remembers is not used instead without a new rule.

**Added at 14:20, after round 4 of the tuning and before anything of sessions 11 to 16 was drawn**, decided by the managing session on the notice that the turning condition may fail although the band holds:

- After the tuning has ended, gyro attitude 1.0.0 is run **once** on the whole of session 21, and only two numbers are read: the middle turning difference and the correlation. Its calibration is not reported, and nothing is tuned on it.
- The turning condition (0.15 to 0.35 deg) is not loosened. Errors that change over many seconds are what the methods that work from the attitude feel, and the five numbers do not show them. A set with the band right and half the rig's turning difference would be unfair the
  other way round.
- If session 21 holds all three conditions, sessions 11 to 16 are drawn. If not, nothing of them is drawn; another set then needs an amendment accepted before any drawing.

**5. The same as in the first set:** program 38ebf08 (gyro attitude 1.0.0, no guard at the picture's edge) and the same settings; sessions 11 to 16 with the same motion, IMU data, lost pictures, covers and grey noise. The random numbers for the pose part come from a
generator of their own, so the others stay as they were. This is checked before drawing: poses, times and covers against the kept files of the first set, value for value; the IMU data against the first set's script. If the 6 sigma rule leaves pictures out, 1.1.0 is
calculated beside it as before; judged is 1.0.0.

*Room on the disk:* never more than three sessions' pictures at one time; those of a session are removed once its corners are read and checked and its runs are through. What was kept is said with the results.

**6. How it is judged.** As before: a method is nearer than another only if it is nearer in all six sessions, for turning, lever arm and time shift each by itself; otherwise "no difference shown". If fewer than six sessions count, nothing is called nearer. The sizes always stand
beside it. What this document will then say:

| Outcome, against today's method | What is written |
|---|---|
| Gyro attitude (or the refined form) nearer in all six | "Nearer also with errors like the rig's", with the new sizes. The first set's sizes are not quoted without its warning |
| No difference shown | "With errors like the rig's, today's method is as near as the others in this simulation; the first set's difference came from its independent errors" |
| Today's method nearer in all six | The same, and "today's method is nearer with the recipe"; it goes into the table of what does not speak for gyro attitude |
| Different for turning, lever arm and shift | Each is said by itself; none stands for the others |
| Gyro attitude against the refined form | Judged and written in the same way, whatever today's method does |

The results stay a simulation. They choose no method, change no limit, and a check that fails stays failed.

### How it went: stopped before sessions 11 to 16 (2026-12-23, 14:54)

**The tuning**, session 21, first 600 pictures; no method was run. Rule for the best: the smallest sum of squares of log(simulated / aimed at) among those inside the band.

| Round | A, px | L, deg | F, px | 1 | 2 | 5 | 10 | 20 apart, deg | Band | Sum |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.115 | 8 | 0.03 | 0.126 | 0.138 | 0.195 | 0.231 | 0.223 | outside | 0.961 |
| 2 | 0.115 | 14 | 0 | 0.137 | 0.134 | 0.160 | 0.183 | 0.200 | outside | 0.860 |
| 3 (no added error: the floor of the drawing) | 0 | 14 | 0 | 0.041 | 0.041 | 0.042 | 0.041 | 0.047 | outside | 6.212 |
| 4 | 0.078 | 8 | 0 | 0.086 | 0.094 | 0.124 | 0.155 | 0.155 | inside | 0.188 |
| 5 | 0.078 | 5 | 0 | 0.074 | 0.094 | 0.139 | 0.164 | 0.134 | outside | 0.193 |
| 6 | 0.088 | 6 | 0 | 0.088 | 0.102 | 0.148 | 0.184 | 0.164 | inside | 0.194 |
| 7 | 0.070 | 6 | 0 | 0.070 | 0.084 | 0.123 | 0.146 | 0.135 | outside | 0.194 |
| **8, taken** | 0.080 | 7 | 0 | 0.082 | 0.096 | 0.131 | 0.164 | 0.149 | inside | 0.171 |

**The whole of session 21 with round 8: it does not count, twice over.** The five numbers are 0.090, 0.097, 0.130, 0.152, 0.151: the first is outside the band (limit 0.089). The middle turning difference is **0.087 deg**, under the 0.15 asked. The correlation, 0.974, holds.
By the rule nothing of sessions 11 to 16 was drawn, and no limit was moved.

**Why the simulation does not become like the rig.** The same measurement over longer times, and how the boards seen in part come and go (stored data; looked at after the stop):

| | Rig 1 | Rig 2 | Rig 3 | Session 21, errors that follow the pose | Session 13, independent errors |
|---|---|---|---|---|---|
| 20 pictures apart (1 s) | 0.225 deg | 0.144 | 0.266 | 0.151 | 0.320 |
| 40 (2 s) | 0.295 deg | 0.227 | 0.313 | 0.142 | 0.318 |
| 80 (4 s) | 0.373 deg | 0.360 | 0.379 | 0.154 | 0.306 |
| 160 (8 s) | **0.430 deg** | **0.539** | **0.406** | **0.132** | 0.299 |
| Corners that come or go from one picture to the next, middle | 0 | 0 | 0 | **48** | 48 |
| Pictures without the whole board: share; how many follow each other, mean | 0.39; 4.8 | 0.37; 3.4 | 0.51; 8.9 | 0.47; 1.8 | 0.50; 1.8 |

- On the rig the error goes on growing over many seconds. An error that follows the pose cannot do that here, as the recipe comes back to the same poses about every second. What makes it grow on the rig is not known; pictures and gyro both are in this measure.
- In the simulation the cover changes with every picture, so an error that is the same on the board turns the pose by another amount each time.

**Decided by the managing session, 2026-12-23, 14:57: no second set and no amendment. It is closed.** This simulation cannot be made like the rig in these respects, with the numbers above. A drift of unknown cause, added until the numbers come out, would say nothing about the methods.
The first set keeps its warning. The comparison rests on the public recordings with a reference, on the rig, and on the owner's new recordings. What makes the error grow on the rig is looked at by itself: [the plan](camera_imu_error_growth.md).

## Rig 1 to 3 with tags at the picture's edge left out, and not (Rig, replay, **no truth**; 2026-12-23, 16:43)

**Made with program f408d09, not with `next`, and the edge value was set in every run** (`edge_margin_px` 4 or 0; read back from each run's record). In `next` it is off by default. "4 px" leaves out tags with a corner within 4 px of the picture's edge (KI-35); "0 px" keeps them.
Today's method 1.7.0, gyro attitude 1.2.0. The recordings were only read: 12870 files and folders listed before and after, the same names, sizes and times. The timing is as in the table of the rig above: rig 1's IMU and rig 2's camera by arrival, all else by the ROS driver's stamps.

**No result is accepted, with any method, at either value.**

| Recording | Method | Edge | Halves | Shift | Scale | From the tape's point | Checks that fail | Result moves, 4 against 0 px |
|---|---|---|---|---|---|---|---|---|
| **Rig 1** | Today | 4 px | 0.52 deg, 200.6 mm, 0.27 ms | -13.62 ms | 0.179 | 14.7 cm | turning, correlation, stated error, scale, halves (lever arm) | 0.222 deg, 14.1 mm, 1.13 ms |
| | | 0 px | 1.04 deg, 219.1 mm, 1.05 ms | -12.48 ms | 0.152 | 16.1 cm | the same, and halves (turning) | |
| | Refined | 4 px | 0.41 deg, 10.7 mm, 0.41 ms | -16.45 ms | 0.179 | 2.0 cm | turning, correlation, stated error, scale | 0.013 deg, 1.1 mm, 0.07 ms |
| | | 0 px | 0.34 deg, 9.1 mm, 0.38 ms | -16.39 ms | 0.152 | 2.0 cm | the same | |
| | Gyro attitude | 4 px | 0.42 deg, 12.5 mm, 0.56 ms | -15.91 ms | 0.999 | 2.4 cm | turning, correlation | 0.009 deg, 0.1 mm, 0.00 ms |
| | | 0 px | 0.44 deg, 9.9 mm, 0.56 ms | -15.91 ms | 0.999 | 2.4 cm | the same | |
| **Rig 2** | Today | 4 px | 1.56 deg, 223.0 mm, 8.07 ms | -32.50 ms | 0.181 | 37.9 cm | turning, correlation, stated error, scale, halves (all three) | 0.301 deg, 2.4 mm, 0.37 ms |
| | | 0 px | 1.92 deg, 232.4 mm, 8.51 ms | -32.13 ms | 0.168 | 38.1 cm | the same | |
| | Refined | 4 px | 2.36 deg, 518.2 mm, 8.49 ms | -33.65 ms | 0.181 | 28.3 cm | turning, correlation, stated error, scale, halves (all three) | **0.198 deg, 124.9 mm, 1.24 ms** |
| | | 0 px | 2.40 deg, 524.8 mm, 8.38 ms | -32.41 ms | 0.168 | 40.8 cm | the same, and gravity | |
| | Gyro attitude | 4 px | 0.11 deg, 13.7 mm, 1.63 ms | -30.00 ms | 0.977 | 1.3 cm | turning, correlation | 0.005 deg, 0.1 mm, 0.00 ms |
| | | 0 px | 0.14 deg, 13.7 mm, 1.63 ms | -30.00 ms | 0.977 | 1.3 cm | the same | |
| **Rig 3** | Today | 4 px | 0.82 deg, 685.4 mm, 3.83 ms | -20.38 ms | 0.147 | 6.2 cm | turning, stated error, gravity, scale, halves (lever arm) | 0.039 deg, 3.0 mm, 0.08 ms |
| | | 0 px | 0.59 deg, 665.6 mm, 3.69 ms | -20.46 ms | 0.152 | 6.1 cm | the same | |
| | Refined | 4 px | 0.11 deg, 14.4 mm, 0.05 ms | -21.38 ms | 0.147 | 2.4 cm | turning, stated error, scale | 0.005 deg, 0.3 mm, 0.01 ms |
| | | 0 px | 0.11 deg, 14.2 mm, 0.05 ms | -21.38 ms | 0.152 | 2.4 cm | the same | |
| | Gyro attitude | 4 px | 0.33 deg, 17.5 mm, 0.08 ms | -21.16 ms | 0.982 | 2.8 cm | turning | 0.052 deg, 0.1 mm, 0.01 ms |
| | | 0 px | 0.33 deg, 17.9 mm, 0.08 ms | -21.16 ms | 0.982 | 2.8 cm | the same | |

"Stated error" is advisory. The scale of the refined form is that of its start. The recordings against each other:

| | Today, 4 / 0 px | Refined, 4 / 0 px | Gyro attitude, 4 / 0 px |
|---|---|---|---|
| Rig 1 and 2 | 0.53 deg, 237 mm / 0.79 deg, 225 mm | 0.68 deg, 296 mm / 0.84 deg, 419 mm | 0.30 deg, 11.3 mm / 0.29 deg, 11.2 mm |
| Rig 1 and 3 | 0.93 deg, 102 mm / 0.95 deg, 116 mm | 0.38 deg, 3.7 mm / 0.37 deg, 3.6 mm | 0.30 deg, 10.1 mm / 0.33 deg, 10.0 mm |
| Rig 2 and 3 | 0.77 deg, 332 mm / 0.93 deg, 336 mm | 0.51 deg, 297 mm / 0.71 deg, 421 mm | 0.23 deg, 17.4 mm / 0.25 deg, 17.3 mm |

- **The edge tags do not decide anything here.** No recording passes by leaving them out, and the picture of the three methods is the same. Two checks change, both on results that fail anyway: the halves' turning of today's method on rig 1 (1.04 -> 0.52 deg, limit 1) and gravity of the refined form on rig 2.
- **Gyro attitude hardly feels them** (at most 0.052 deg, 0.1 mm). Nor does the refined form on rig 1 and 3 (1.1 mm). What moves much, today's method on rig 1 and the refined form on rig 2, are results that do not hold together anyway.
- Only 1 to 7 pictures a recording are lost by it. Which value is nearer to the truth is not known.
- **Against the older rig table** (1.6.0 and 1.0.0, edge tags kept): today's method in both forms is unchanged at 0 px. **Gyro attitude changed on rig 2 between 1.0.0 and 1.2.0:** time shift -28.75 -> -30.00 ms, the halves' time shifts 0.59 -> 1.63 ms apart, lever arm moved by 1.7 mm. Its three recordings are now
  within 17.4 mm of each other, before 14.8. Rig 1 moved by 0.1 mm, rig 3 by 1.0 mm. The cause is the 6 sigma rule, off since 1.1.0 (tested, next section). So on rig 2 its time shift depends by more than a millisecond on how doubtful pictures are treated.

### Is the 6 sigma rule why gyro attitude moved on rig 2? The test, written before it is run (2026-12-23, 16:44)

Rig 2, 0 px, program f408d09 (gyro attitude 1.2.0), only this method. First twice with the rule off, for how far the same settings repeat (not measured on rig 2 before), then once with `leave_out_beyond_6_sigma` on. **The rule is the cause** if, with it on, all three come back to what 1.0.0 gave:

| | 1.0.0 | 1.2.0, rule off | Back means within |
|---|---|---|---|
| Time shift | -28.75 ms | -30.00 ms | 0.05 ms |
| Halves' time shifts apart | 0.59 ms | 1.63 ms | 0.05 ms |
| Lever arm | - | 1.7 mm from 1.0.0's | 0.1 mm from 1.0.0's |

The limits are about a twentieth of what moved. If the repeats differ by more than a limit, nothing can be said. If one of the three does not come back, **the cause is open**, and no second guess follows. Whatever comes out, the rule stays off by default: that was decided in simulation under a rule of its own, and one rig recording without a truth does not open it again.

**Result (16:52): the rule is the cause.** All three came back exactly.

| Rig 2, 0 px | Time shift | Halves' time shifts apart | Lever arm from 1.0.0's | Pictures not used |
|---|---|---|---|---|
| 1.2.0, rule off, first and second run, and the table above | -30.0032 ms, all three | 1.6274 ms, all three | 1.75 mm, all three | 0 of 2418 |
| 1.2.0, rule on | -28.7466 ms | 0.5926 ms | 0.0000 mm | 207 of 2418 |
| 1.0.0 | -28.7466 ms | 0.5926 ms | - | 207 of 2418 |

The same settings repeat to every digit shown. On this recording the rule leaves out 9 % of the pictures, and the time shift hangs on them by 1.26 ms. Which value is nearer to the truth is not known: halves that agree better do not show it. The recordings were only read, the same listing before and after.

## For and against (written 2026-12-23, 15:08; rig numbers brought up to version 1.2.0 the same day; a draft until the owner's new recordings are in)

**No choice is made here.** It takes the place of the earlier table "What the numbers so far show", which is kept as it was. All numbers are the program's and stand in the tables above, unless "research" (Python) is written. "Distance" is from the truth or the published reference.

**What each did best, by kind of recording**

| Recording | Nearest | How sure |
|---|---|---|
| TUM-VI 1024 px, clean, steady times: lever arm | **Today, both forms**: 1.3 to 2.9 mm, gyro attitude 2.2 to 3.9 mm | Four of four, but one device and one reference; 0.1 to 2.5 mm |
| The same: turning | No difference shown | |
| EuRoC | **Today, refined**: 0.021 deg, 5.5 mm; gyro attitude 0.158 deg, 6.0 mm; today 0.253 deg, 9.5 mm | One recording. The turning speaks clearly, half a millimetre does not |
| Two plain simulated recordings: lever arm | **Today**: 2.8 and 2.1 mm; gyro attitude 6.2 and 4.8 mm | One motion, one set of noise |
| Six simulated sessions of the guide's recipe | Gyro attitude (0.045 deg, 1.9 mm) and today refined (0.017 deg, 2.3 mm): no difference shown between them. Today: 0.320 deg, 14.2 mm | Six of six against today's plain form, **in a simulation that is too hard on it** |
| Rig 1 to 3 | **Cannot be said: no truth.** None of the results is accepted | |
| 512 px, few boards found | None passes | |

**For and against each**

| | For | Against |
|---|---|---|
| **Today** | Nearest or near it on the clean recordings with a reference. The one used so far. Quick (27 s for a simulated session) | On all three rig recordings the halves are 219 to 666 mm apart and the scale is 0.15 to 0.17 where 1 is right; more checks fail than with gyro attitude. The least exact turning on EuRoC |
| **Today, refined** | Nearest on EuRoC. Not shown worse than gyro attitude in any recording with a reference, and nearer in the lever arm on TUM-VI. Rig 1 and rig 3 agree best with it: 3.6 mm | **Rig 2, timed by arrival: halves 525 mm apart**, 42 cm from the other two, 41 cm from the tape; leaving out a few tags at the edge moves it by 125 mm. The scale is that of its start, so the check fails on the rig. Slowest (215 s against 27 and 32). **Seen again in research on 2026-12-23:** rig 2 comes out 41 cm (2424 px) and 19 cm (2378 px) from the CAD stretch, because it hangs on its start, today's method; the two recordings of 2026-12-23 could not show this ([where](camera_imu_towards_cad.md)) |
| **Gyro attitude** | The only one that holds on all three rig recordings: halves 9.9 to 17.9 mm, scale 0.98 to 1.00, the three within 17.4 mm of each other, 1.3 to 2.8 cm from the tape. Fails only the checks on turning and correlation, which the recordings fail with all methods (correlation on rig 1 and 2) | Further than today's in the lever arm on TUM-VI (four of four) and on the plain simulated recordings (twice as far). Further than the refined form in turning on EuRoC. Time shift on EuRoC -0.45 ms where about 0 is expected; on rig 2 it moves by 1.3 ms with 9 % doubtful pictures in or out (the 6 sigma rule, off by default). New; its settings were tuned on some of the simulated data; never used by anyone yet |

**How far to trust it**

- **Agreeing is not being right.** Everything for gyro attitude on the rig is agreement: halves, recordings with each other, and a tape good to 2 cm. All rig recordings share one camera calibration and one board, which is probably bent.
- **The simulated sessions lean towards gyro attitude, probably in two ways.** (1) Their errors are independent from picture to picture, 0.30 deg against the rig's 0.05 to 0.09, and today's method works from neighbouring pictures.
  (2) On the rig the turning error **follows the net angle turned, not the time**, in all three recordings ([step 1](camera_imu_error_growth.md); Rig, replay): under 2 deg turned mostly below 0.1 deg, over 10 deg turned 0.4 to 1.7 deg. The simulated sessions hardly have this. Gyro attitude fits
  pictures up to 10 s apart to each other, so it meets these large errors; neighbouring pictures do not. **How much that harms its result on the rig is not measured.** This is reasoning, not a result.
- *Limits of step 1:* it names no cause. Few degrees turned mostly means that the rig stood still, so pose, lens, board, focal length and the turning itself are not kept apart. It speaks against a drifting gyro bias as the main reason. That rig 2's error also grows with the speed was read off afterwards.

**What would decide it: the owner's new recordings**, by [the rule proposed before them](camera_imu_choice_rule.md), if the owner accepts it. In short, by what is known now:

- Good recordings with steady times and enough turning that pass their checks with **today's refined form** would take away the main reason for a change: what speaks against it is above all rig 2, whose picture times were bad.
- If times are again uneven or pictures lost, and only gyro attitude keeps its halves together, that speaks for it.
- Both can stay side by side, for different recordings; the old one is not removed in either case.

## The new recordings (to be described here when they are on the PC)

Noted beforehand, 2026-12-23, 16:58, from the owner:

- **The board is not the same as before.** The AprilGrid's middle was bulging; the owner has pressed it back before recording. The recordings of 2026-12-11, 2026-12-16 and 2026-12-22 were made with the bulging board, the new ones with the flattened one. They are not to be compared as if nothing had changed. How much it bulged and
  how flat it is now has been asked and is not known yet.
- **Measured with a ruler:** 494 mm across and 495 mm down, from the first tag's outer edge to the last one's. The board's file gives 496 mm. Whether that was before or after pressing is not known yet. A ruler reads to about 1 mm there.

**Fixed before anything is computed (2026-12-23, 17:28; real-hardware recording; read from the workspace's records only, no recording opened):**

- **Recordings of 2026-12-23, by the owner with the installed 0.1.0:** two for the camera (names ending 165905, 2068 pictures, and 170211, 1687 pictures), one for camera + IMU (170834, 1825 pictures).
- **Program for the comparison:** `next` = cc513ba, default settings, tags at the picture's edge kept.
- **In use when step 2 was calculated:** `run_01MAH2FF4KXHKFAY7STQNYYZH7`, adopted 2026-12-23T09:07:59Z (17:07:59 here); the record of step 2 (`run_01MAH2T25753M9ZY7V64JWD6TC`, 17:13) names it as its input. fx 2377.61, fy 2382.52, cx 937.00, cy 581.17, radtan (-0.08465, 0.23925, -0.00260, -0.00010), 39 pictures, rms 0.808 px, held back 0.782 px.
  **It was made with the AprilGrid, not with the checkerboard:** its record has the target `aprilgrid`, 6 x 6, 0.066 m, spacing 0.30303, from the recording 170211.
- **So for the choice it is not used.** By section 6 of [the rule](camera_imu_choice_rule.md) calibrations from the AprilGrid are not used for the choice, and without a checkerboard result of that day it is the one with 2424 px: `run_01M9WDBR479B1TKFBTSYMX4CTY`, checkerboard, adopted 2026-12-16, in use until 17:07:59
  (fx 2423.73, fy 2430.31, cx 944.31, cy 619.04). The one the owner adopted is shown as extra rows, "not for the choice". It stays the one in use; nothing is changed there.
- **What was already known when this was written:** the result of today's method on the rig, with 0.1.0 and the AprilGrid calibration, was sent to this session with the message about the recordings: turning 0.219 and correlation 0.969 pass, scale 0.665 and the halves' lever arms 27.9 mm apart do not; IMU timed by arrival. So for this
  recording section 1 is not settled blind for today's method. Nothing is known of the two other methods.
- **One recording, and with uneven times: the rule does not apply** (it asks for two). What comes is information, not a choice.

**Section 6 of the rule and the camera calibration, settled before any recording of the day was read (17:29):** it says "the one in use when step 2 was recorded" and also "calibrations from the AprilGrid are not used for the choice". The one in use is an AprilGrid one, so the two pull apart. The managing session read it by the first at 17:29 and
withdrew that as a slip; the second holds. For the choice: the checkerboard calibration last in use before it, the one with 2424 px. The owner's adopted one: extra rows, "not for the choice". The reason: the AprilGrid was the board in doubt, and how flat it is after pressing is not measured.
If 165905 shows the checkerboard, it serves for the comparison of the two boards only; it has no run, nothing of it was adopted, and it does not change this. By the managing session; the owner may read it otherwise.

**What is expected, written before any of the recording is read (17:29).** Known by then: the result of today's method, that the IMU's stamps stood still, 10092 IMU samples, about 9 % of the pictures missing by the camera's stamps, pictures arriving in bursts (steps up to 0.41 s).

*a. The IMU's stamps.* Expected: one frozen value, not zero, from the first sample to the last, as on 2026-12-16 and on rig 1 of 2026-12-22 (on rig 2 and 3 that day they ran). Only what the file shows is reported.

*b. The scale of 0.665 and the halves 27.9 mm apart.* The candidates, and what would support each: *(Corrected after the runs: 0.665 is how far the scale is from 1, as the check states it; the scale itself is 0.335. The limits in the table stand as written, but "a third of what is missing" should be "about a seventh".)*

| Candidate | What is looked at | Supports it if |
|---|---|---|
| The way today's method fits the scale: the noisy side is taken as the exact one, which pulls it towards 0 (KI-20) | the scale by gyro attitude, which weighs the pictures' errors, on the same pictures and times | it is within 0.03 of 1 while today's is not |
| IMU timed by arrival | the steps between arrivals against 10 ms; then the IMU timed evenly by counting its samples (research script, an experiment, not the program's result) | today's scale moves towards 1 by at least 0.1 (a third of what is missing), or the halves come below 20 mm |
| Boards seen in part | only pictures with the whole board | the same |
| Pictures missing | the scale over stretches without a missing picture | the same |

Expected: the first is the main cause, gyro attitude's scale 0.97 to 1.03. The IMU's arrivals spread by some milliseconds with single jumps of tens; counting moves today's scale by less than 0.1 and brings the halves nearer together. More than one can hold. What moves the result is a lead, not a proof.

*c. The calibrations of step 1.* Known spread by the choice of pictures: 0.5 % in fx. So two calibrations are called different if fx differs by more than 1 %. The board's spacing 0.30303 against 0.3 "matters" if fx moves by more than 0.5 % or fx/fy by more than 0.1 %, same pictures.
Expected: it does not matter (under 0.1 % in fx), as a board a little smaller overall changes distances and not the focal length. The flattened AprilGrid is expected nearer to the checkerboard than the 9 to 12 % of before; the calibration the owner adopted is already known to be 1.9 % below 2424 px.
A comparison of the two boards on that day needs a checkerboard recording; whether 165905 is one is not known.

**Which recordings count (real-hardware recording, 17:33):** 170834 counts, as an **uneven** one: turning 0.217 (at least 0.2), correlation 0.967 (0.9), IMU without gaps 1.00 (0.5); camera by the driver's stamps, IMU by arrival as its stamp stands still. The board was found in 1780 of 1825 pictures.
It is the only recording of step 2, so nothing is chosen.

**a. The IMU's stamps (17:34; real-hardware recordings, stamps as recorded).** As expected: one frozen value from the first sample to the last.

| Recording | Samples | The IMU's own stamp | Steps between arrivals: 5 %, middle, 95 %, longest | Arrivals against an even count: spread, from, to |
|---|---|---|---|---|
| 2026-12-16 (from the bag) | 9139 | one value, 315964782 s | not looked at | not looked at |
| 2026-12-22, rig 1 | 21001 | one value, 315964782 s | 0.5, 14.7, 17.6, 42 ms | 4.6 ms, -9 to +32 |
| 2026-12-22, rig 2 | 30668 | runs, 10 ms steps, none over 20 ms | 0.5, 14.7, 17.7, 34 ms | 7.0 ms, -19 to +26 |
| 2026-12-22, rig 3 | 12010 | runs, 10 ms steps, none over 20 ms | 0.5, 14.7, 17.6, 35 ms | 6.9 ms, -19 to +27 |
| **2026-12-23** | 10092 | **one value, 315964782 s** | 0.5, 14.7, 17.6, 34 ms | 4.6 ms, -9 to +22 |

- The same value every time it stood still. As a time of a computer it is 18 s before 1980-01-06, 00:00, where GPS time begins; 18 s is the difference between GPS time and UTC. That is what the file shows; what the device does is not concluded from it.
- **The IMU's arrivals are bunched, but no more than on the other days:** a third of the steps are under 1 ms, the usual one is 15 ms, none is over 35 ms. The large jumps of up to 0.41 s are the camera's arrivals, and the camera is not timed by them. The samples come evenly at 10.000 ms on the average.

**A second reference beside the tape, defined before any distance from it is calculated (17:42). "CAD reference, IMU placement inferred, not confirmed by the owner"; since 2026-12-24: orientation confirmed by the owner 2026-12-24, place on the posts inferred.** Read from the owner's STEP file of the rig by the managing session's helper, not by this session. The camera and the IMU are not in the file: the camera's place
follows from its bracket (about 0.5 mm, if the rig was built like that), the IMU's is inferred from four empty posts that fit its evaluation board. The camera seen from the IMU's marked navigation centre, in the IMU's axes:

- sensor centre (+58.7, +60.1, -19.9) mm, 10 mm in front of the lens flange (+86.2, +60.1, -19.9) mm. The point the calibration finds lies somewhere between, as the lens is not known.
- **"Distance from the CAD stretch"** = the shortest distance from the result (the camera's place in the IMU's axes, -R^T t) to the straight line between these two points.
- If the sensing point is the middle of the module instead, the stretch lies 17 mm further back and 15.5 mm less to the side. So the reference itself is open by about 23 mm, and by 2.5 mm in z.

*Axes (added 2026-12-23, evening).* The helper expected the camera's axes, in the IMU's, at x = -Y, y = -Z, z = +X, for a camera hanging bottom-up whose picture is as the sensor gives it. The owner has told the managing session that the pictures in this data are turned over by them (told by the owner 2026-12-23; confirmed the same evening by the managing session from the camera driver's own files on the Jetson: `reverse_x` and `reverse_y` are both on, so the turn is 180 deg, made in the camera's pipeline). The camera is a Basler a2A1920-51gc, 3.45 um a pixel: 2424 px is 8.36 mm, 2377.6 px is 8.20 mm.
With a turn of 180 deg the expectation is x = +Y, y = +Z, z = +X, and that is what the rig's own runs of that day give within about 1 deg (from the managing session). The pixel format `bayer_bggr8` would fit a sensor with an RG pattern read out reversed both ways: a lead, not checked.
The accelerometer's z has a median of -9.5 m/s2 in 170834, so the IMU's z points down on the rig as it is held ("read from the IMU file", by the managing session). The positions do not change.

It changes nothing in the rule, whose reference stays the tape's point (+70, +50, -30) mm, 20 mm on each axis. No result is fitted to it, and it is not a truth.

### INFORMATION, NOT A CHOICE: the three methods on the one recording of 2026-12-23 (17:43)

Real-hardware recording, no truth. **One recording, with the IMU timed by arrival: the rule asks for two, so nothing is chosen from this table.** Program cc513ba, default settings (tags at the edge kept). The folder was only read: 5817 entries, the same before and after. Tape and CAD reference as defined above.

| Calibration | Method | Halves | Shift | Scale | Camera seen from the IMU, mm | From the tape's point | From the CAD stretch (*) | Checks that fail |
|---|---|---|---|---|---|---|---|---|
| **2424 px, checkerboard** | Today | 0.71 deg, 38.1 mm, 0.44 ms | -14.37 ms | 0.376 | (-90, +45, -1) | 162 mm | 150 mm | scale, halves (lever arm), stated error |
| | Refined | 0.16 deg, 11.8 mm, 0.92 ms | -13.87 ms | 0.376 | (+62, +53, -11) | 21 mm | 11 mm | scale (of its start), corner error 1.017 px (limit 1), stated error |
| | Gyro attitude | 0.51 deg, 9.9 mm, 0.11 ms | -13.22 ms | 0.969 | (+61, +52, -11) | 21 mm | 12 mm | **scale: 0.0314 from 1, limit 0.03** |
| 2378 px, AprilGrid, adopted by the owner: **not for the choice** | Today | 0.40 deg, 28.8 mm, 0.21 ms | -14.36 ms | 0.337 | (-43, +43, -20) | 114 mm | 103 mm | scale, halves (lever arm), stated error |
| | Refined | 0.15 deg, 9.0 mm, 0.93 ms | -13.87 ms | 0.337 | (+100, +51, -29) | 30 mm | 19 mm | scale (of its start), corner error 1.001 px (limit 1), stated error |
| | Gyro attitude | 0.35 deg, 8.7 mm, 0.15 ms | -13.22 ms | 0.974 | (+99, +49, -28) | 29 mm | 18 mm | none; not passed all the same ("inconclusive": a calibration put in from outside states no area of use) |

(*) CAD reference, IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred. "Stated error" is advisory.

- **With the calibration for the choice, no method passes.** Gyro attitude misses by 0.0014 in one check. A failure stays a failure.
- **Refined and gyro attitude agree with each other:** 1.8 mm and 0.17 to 0.21 deg, with either calibration. Today's plain form is 14 to 15 cm away from both. Agreeing is not being right.
- **The camera calibration moves the result far more than the method does:** from 2424 to 2378 px (1.9 %) the camera goes 38 mm forward along its view, with both methods. The tape and the CAD reference are both nearer to the results with 2424 px. That is a **lead** for 2424 px, not a proof: the tape is good to 20 mm on each axis and the CAD reference is itself open by about 23 mm.

**b. Why today's scale is far from 1 and the halves are apart (17:44; real-hardware recording 170834, 2424 px).** An experiment on stored corners, `research/camera_imu/e42_new_scale.py`: today's method by the research tool, gyro attitude by the Python reference. **Not results of the program.** Unchanged, the tool gives what the program gives,
or nearly (today's scale 0.375 against 0.376, halves 36.0 against 38.1 mm; gyro attitude 0.972 against 0.969, 5.9 against 9.9 mm).

| Pictures and times used | Pictures | Today: scale | Today: halves | Gyro attitude: scale | its halves | its spread (sigma) |
|---|---|---|---|---|---|---|
| As the program | 1780 | 0.375 | 36.0 mm | 0.972 | 5.9 mm | 1.61 |
| IMU timed evenly by counting | 1780 | 0.373 | 32.9 mm | 0.985 | 6.0 mm | **0.91** |
| **Whole boards only** | 1195 | **0.967** | 46.3 mm | 0.977 | 28.5 mm | 1.45 |
| Rows of at least 0.5 s without a missing picture | 1312 | 0.547 | 15.5 mm | 0.957 | 5.9 mm | 1.63 |
| Added afterwards: whole boards and counting | 1195 | 0.968 | 44.7 mm | 0.992 | 8.8 mm | 0.78 |

By the limits written before:

- **Boards seen in part: supported for the scale, strongly** (0.375 -> 0.967). Not for the halves, which get worse. The camera's place by today's method is still wrong with whole boards (-1 cm along the view, where the others have +6). So the scale check would be nearly met and the result still not usable.
- **IMU timed by arrival: not supported** for today's method (scale 0.002 further off, halves 33 mm). It does cost gyro attitude: counted evenly, its spread falls by nearly half, as on rig 1 of 2026-12-22.
- **Missing pictures: supported by the letter** (scale + 0.17, halves 15.5 mm). The rows have nearly the same share of boards seen in part (31 against 33 %), so that alone does not explain it; boards with under 60 corners are fewer (4.4 against 6.2 %). The second half's scale did not move (0.32). Weaker than the whole boards.
- **The way the scale is fitted (KI-20): not supported by the letter, by a hair.** Gyro attitude in the program has 0.969, 0.0014 outside the limit.
- **My expectation was wrong in its order:** I had put KI-20 first. The boards seen in part are the largest single cause that was tried. The two may be one thing: poses from part of a board are noisy, and noise is what pulls this scale towards 0. That is a **lead**; it was not separated.

**c. The calibrations of step 1: how it is done, before it is run (17:45).** Both recordings show the AprilGrid; there is no checkerboard of the day. The limits written before stay: different = over 1 % in fx; the spacing matters = over 0.5 % in fx or 0.1 % in fx/fy.

- Program cc513ba, default settings. 170211: the 49 pictures of the owner's run. 165905: the pictures the program picks with the spacing of the file. Then the same pictures with the spacing 0.3.
- Compared with the checkerboard of 2026-12-11: 2424 px (program, in use before) and 2420 px (the study of the two boards). Another day and the same camera; that the lens was not touched since is assumed.
- **How flat the board is now, as the pictures see it** (added now): `e31_board_shape.py`, as it was used before, on 170834, a recording of step 2. It called the bent board 2185 to 2294 px flat and 2397 to 2403 px with a free shape. Counted as "flat as far as this can see": edges within 2 mm of the middle
  (its control on EuRoC is 1 to 2.5 mm wrong), and the flat and the free focal length within 1 %. Expected: under 2 mm. A ruler or straightedge is the proof, not this.

**Result (17:55; real-hardware recordings of 2026-12-23, program cc513ba, camera_intrinsics 1.4.0).** For information; nothing is adopted or proposed for it.

| Recording, pictures | Spacing | fx | fy | fx/fy | Corner error |
|---|---|---|---|---|---|
| 170211, the owner's 49 | 0.30303 (file) | 2380.1 | 2385.1 | 0.99790 | 0.810 px |
| | 0.3 | 2377.7 | 2382.5 | 0.99797 | 0.949 px |
| 165905, the program's choice | 0.30303 | 2380.5 | 2385.2 | 0.99802 | 0.793 px |
| the same recording, the 70 pictures of that solve | 0.30303 | 2378.4 | 2383.3 | 0.99793 | 0.789 px |
| | 0.3 | 2376.0 | 2380.8 | 0.99800 | 0.923 px |

- **The spacing does not matter for the focal length:** -0.10 % in fx and 0.007 % in fx/fy, both times; the limits were 0.5 and 0.1 %.
- **The pictures fit the file's spacing better:** with 0.3 the corner error is 17 % larger, both times. That speaks for gaps in the proportion of the file, and so for a board that is a little smaller as a whole (494 to 495 mm by ruler) rather than one with narrower gaps. A lead; one tag's width would tell.
- **The flattened AprilGrid is much nearer to the checkerboard:** 1.8 to 2.0 % below 2424 px, before it was 9 to 12 %. **By the limit of 1 % they still differ.** The two recordings of the day agree with each other within 0.1 %.

*How flat it is, as the pictures of 170834 see it (three sets of 36 pictures):*

| | Flat: fx | Free shape: fx; edges against the middle, across / along | With tag size: fx; edges |
|---|---|---|---|
| 2026-12-22, rig 3, bent (calculated again for the sign) | 2186 to 2208 px | 2394 to 2403 px; -8.3 to -8.7 / -3.4 mm | 2389 to 2394 px; -6.8 to -6.9 / -1.7 to -2.1 mm |
| **2026-12-23, pressed flat** | 2393 to 2433 px | 2430 to 2500 px; -3.1 to -3.2 / -0.2 to +0.7 mm | 2430 to 2466 px; **-0.6 to -0.9** / +2.3 to +3.0 mm |

- **"Flat as far as this can see" is not met:** the edges are 3.2 mm behind the middle with the free shape (limit 2), and the flat and the free focal length are 1.8 % apart (limit 1). My expectation of under 2 mm was wrong by that model. With the tag size free, which fits much better (0.55 to 0.60 against 0.94 to 1.05 px), less than 1 mm is left across, and 2 to 3 mm along
  the other way, a size this fit may invent.
- **What can be said: most of the bulge across is gone** (by 5 to 6 mm in either model). How much is left, 1 or 3 mm, the pictures do not tell: the board was tilted by 7 deg in the middle and never over 15, and the focal lengths of the three sets scatter by 70 px.
- A rest of 1 to 3 mm could be what still separates 2380 from 2424 px: in simulation each mm makes fx about 1 % too short. A **lead**. A straightedge across the board and a checkerboard recording of the same day would settle it.

**d. Do refined and gyro attitude need boards seen in part left out? Written before it is run (17:56).** The question of the managing session is one for the next version: a setting that leaves such pictures out, or not. An experiment on the stored corners of 170834, 2424 px, `research/camera_imu/e43_whole_boards.py`: refined by the research tool,
gyro attitude by the Python reference. All 1780 pictures; the 1195 with the whole board; and as a control three random draws of 1195, as fewer pictures alone change a result too.

**Already known, so not blind:** gyro attitude with whole boards (table b): scale 0.977 instead of 0.972, halves **28.5 instead of 5.9 mm**. Not known: its place against the references, the control, and everything of refined.

| Called | If, with whole boards only |
|---|---|
| **Needs it** | a check that failed is met (scale within 0.03, for refined that of its start is not counted; halves 1 deg, 20 mm, 5 ms; corner error 1 px), or the camera's place moves by more than 20 mm; and no check that was met fails |
| **Does not need it** | no check that failed is met, and the place moves by less than 10 mm and 0.2 deg |
| **Is harmed** | a check that was met fails, and that in at most one of the three random draws |
| Open | anything else |

"Harmed" goes before the others. Expected: gyro attitude does not need it and is harmed in its halves, as its weighing already takes care of poor poses and it loses the pictures that show the largest turning. Refined does not need it: it works from the corners, where a board seen in part simply counts less; its place moves by under 10 mm.
Whatever comes out, the table of the three methods stays as it is. No result of the program is replaced by a filtered one, and a filtered pass is not a pass.

**Result of d (17:59; experiment on stored corners of a real-hardware recording, not results of the program; e43 as committed with this text, criteria from 49a6f26).**

| Method | Pictures | Halves | Scale | Corner error | From the tape's point / CAD stretch (*) | Moved from all pictures |
|---|---|---|---|---|---|---|
| Refined | all 1780 | 0.16 deg, 11.2 mm, 0.86 ms | 0.375 (start's) | 1.018 px | 20.2 / 11.2 mm | - |
| | **whole boards, 1195** | 0.18 deg, 18.9 mm, 1.06 ms | 0.967 (start's) | **0.901 px** | 20.5 / 10.8 mm | 0.096 deg, 5.9 mm |
| | random 1195, three draws | 0.19 to 0.22 deg, 10.8 to 14.7 mm, 0.82 to 1.11 ms | 0.329 to 0.634 (start's) | 1.013 to 1.017 px | 19.5 to 20.3 / 10.5 to 11.5 mm | 0.026 to 0.040 deg, 1.0 to 2.6 mm |
| Gyro attitude | all 1780 | 0.23 deg, 5.9 mm, 0.18 ms | 0.972 | - | 18.7 / 10.7 mm | - |
| | **whole boards, 1195** | 0.82 deg, **28.5 mm**, 0.16 ms | 0.977 | - | 18.6 / 12.0 mm | 0.083 deg, 1.7 mm |
| | random 1195, three draws | 0.25 to 0.39 deg, 5.8 to 9.6 mm, 0.01 to 0.27 ms | 0.969 to 0.976 | - | 17.9 to 19.6 / 10.4 to 11.1 mm | 0.007 to 0.119 deg, 0.4 to 1.4 mm |

(*) CAD reference, IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred.

- **Gyro attitude: harmed**, by the limits. Its halves go from 5.9 to 28.5 mm (limit 20), in none of the random draws. As expected. Its result over the whole recording hardly moves.
- **Refined: "needs it" by the letter**, against what I expected: the corner error falls from 1.018 to 0.901 px and so meets its limit of 1, in none of the random draws, and nothing that was met fails.
  **In substance that is weak:** its place moves by 5.9 mm only, no nearer to the tape's point and 0.4 mm to the CAD stretch, and its halves go from 11.2 to 18.9 mm, near the limit. Leaving out the pictures with the worst corners lowers the mean corner error by itself.
- **For the next version: no ground here to leave boards seen in part out by default.** One method is harmed, the other gains a check and not a better result; only today's plain form gains its scale, and its place stays wrong (b). One recording; a rule for all would need more.
- **A lead instead:** the corners of boards seen in part are worse. Why was not looked at. Tags cut by the picture's edge (KI-35), which are kept by default, are one candidate.

**e. Are the tags cut by the picture's edge why boards seen in part have worse corners? Written before it is run (17:59).** The three methods by the program (cc513ba) on 170834, 2424 px, with `edge_margin_px` 4, beside the rows without it. And directly, on the stored corners: the corner error of whole boards, and of boards seen in part before and after
the tags within 4 px of the edge are left out and the pose is solved again (`research/camera_imu/e44_cut_tags.py`). Given with it: how many pictures and tags the value removes. Known beforehand: with whole boards only, today's scale goes 0.375 -> 0.967 and refined's corner error 1.018 -> 0.901 px; on 2026-12-22 the value 4 hardly moved today's scale (0.152 -> 0.179 on rig 1).

| Called | If |
|---|---|
| **The cut tags are the cause** | all three: the middle corner error of boards seen in part comes at least half of the way to that of whole boards; today's scale rises by at least 0.30 (half of what whole boards gave); refined's corner error falls by at least 0.058 px (half) |
| **They are not** | today's scale rises by less than 0.10, and the corner error of boards seen in part comes less than a quarter of the way |
| Part of it | anything between |

Expected: they are not, or a small part. The table of the three methods stays as it is; the rows with the value 4 stand beside it as "edge 4". Whether the value becomes the default is the owner's decision and stays open.

**Result of e (18:04; real-hardware recording 170834): the cut tags are not the cause.** Criteria and script from f57fff3.

*What the value 4 removes:* 284 of 56930 tags, 0.5 %, in 262 of 1780 pictures (stored corners); in the program four pictures are no longer used (1776).

| Corner error of a picture (pose solved from those corners) | Pictures | Middle | 90 % below |
|---|---|---|---|
| Whole boards | 1195 | 0.79 px | 1.25 px |
| Boards seen in part, all tags | 585 | 1.14 px | 1.88 px |
| the same, cut tags left out | 585 | 1.10 px | 1.87 px |
| Boards seen in part that have no cut tag at all | 339 | **1.15 px** | 2.00 px |

| Program cc513ba, 2424 px | Halves | Shift | Scale | Corner error | From the tape's point / CAD stretch (*) | Checks that fail |
|---|---|---|---|---|---|---|
| Today, edge 0 | 0.71 deg, 38.1 mm, 0.44 ms | -14.37 ms | 0.376 | - | 162 / 150 mm | scale, halves (lever arm), stated error |
| Today, edge 4 | 0.64 deg, 21.3 mm, 0.44 ms | -13.78 ms | 0.399 | - | 175 / 163 mm | the same |
| Refined, edge 0 | 0.16 deg, 11.8 mm, 0.92 ms | -13.87 ms | 0.376 | 1.017 px | 21 / 11 mm | scale (of its start), corner error, stated error |
| Refined, edge 4 | 0.16 deg, 11.2 mm, 0.84 ms | -13.96 ms | 0.399 | 1.012 px | 21 / 11 mm | the same |
| Gyro attitude, edge 0 | 0.51 deg, 9.9 mm, 0.11 ms | -13.22 ms | 0.969 | - | 21 / 12 mm | scale (0.0314, limit 0.03) |
| Gyro attitude, edge 4 | 0.47 deg, 10.3 mm, 0.12 ms | -13.22 ms | 0.969 | - | 21 / 12 mm | scale (0.0305) |

(*) CAD reference, IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred. The rows with edge 0 are those of the table of the three methods, which stays as it is.

- **Both conditions for "they are not" are met:** today's scale rises by 0.023 (under 0.10), and the corner error of boards seen in part comes 11 % of the way to that of whole boards (under a quarter). As expected.
- The clearest sign: boards seen in part **without** any cut tag have corners as bad as the others.
- **For the default of the edge value (KI-35, the owner's decision, open):** on this recording it changes no check of any method. Today's halves gain (38 -> 21 mm) and still fail; its place gets no better.
- Why boards seen in part have worse corners stays **open**. No further guess is tried here.

### The second recording of step 2 of 2026-12-23: 174713

**Fixed before anything of it is computed (18:11; no result of the rig's own run is known to this session):**

- **Program:** `next` = 87dc65d. The first recording's rows were made with cc513ba. Between the two nothing under `src/` differs; the commits between are a converter script, the GUI, tests and guides.
- **Camera calibration for the choice:** the checkerboard one with 2424 px, as before. The one in use is still the owner's AprilGrid one, adopted 17:07:59 (the workspace's list of adoptions has no later entry): extra rows, "not for the choice".
- **Order:** which recordings count, then the three methods with both calibrations, then stop. Nothing is called a choice here. The owner has not answered yet whether the rule holds.

**Does it count? No (18:13; real-hardware recording, by `e41_which_count.py`, 2424 px, before any result was known).**

| | 174713 | Limit | |
|---|---|---|---|
| Turning about the weakest axis | 0.250 rad/s | 0.2 | passes, the most of any rig recording so far |
| **Correlation of camera and IMU** | **0.855** | 0.9 | **fails** |
| IMU without gaps | 1.00 | 0.5 | passes |
| Timed by | the driver's stamps, both: **steady**, the IMU's ran | | |
| Board found | 5706 of 6106 pictures (93 %) | none | |

So of the day's two recordings one counts, as uneven (170834), and this steady one does not. **There are not two of a kind; the rule chooses nothing.** The limit is not lowered. What follows of it is information.

**Why is the correlation of 174713 only 0.855? Written before it is looked at (18:13).** An experiment on stored corners, `research/camera_imu/e45_correlation.py`, 2424 px. **It explains the failure and does not make the recording count.** Known beforehand: with whole boards only the correlation of 170834 went from 0.967 to 1.000;
the halves of the rig's own run are 3.7 ms apart in time shift here, 0.2 ms on 170834 (told by the managing session as the reason for the question; nothing else of that run is known). About 20 pictures are missing, all after 170 s; the driver keeps "the latest picture only", a possible source of that, a lead.

| Candidate | What is looked at | It is the cause if |
|---|---|---|
| **Boards seen in part** | only pictures with the whole board; as a control three random draws of as many | the correlation is at least 0.9, and in no draw |
| **It is low in parts only** | ten stretches of 30 s, each by itself | at most three stretches are below 0.9, and the others together have at least 0.9 |
| **The time shift wanders** | the shift of each stretch | the shifts lie over 2 ms apart, and the correlation with each stretch at its own shift is at least 0.9 while with one shift for all it is not |
| **The missing pictures** | pairs of pictures within 1 s of a missing one, against the rest | without them the correlation is at least 0.9 |

More than one can hold. If none does, the cause is open. Expected: boards seen in part are the cause; a wandering shift of a few milliseconds is not, as it is short against turning that takes seconds; 20 missing pictures are too few.

**Result (18:18; experiment on stored corners of a real-hardware recording; criteria and script from d0060c3): by the letter none of the four is met, so the cause is open. Boards seen in part are a strong lead.** The tool gives 0.856, the program 0.855. It does not make the recording count.

| Candidate | Found | By the limits |
|---|---|---|
| Boards seen in part (45 % of the pictures) | whole boards only: **0.999** (3115 pictures, turning 0.210). Random draws of as many: 0.911, 0.923, 0.842 | **not met:** at least 0.9, but two of the three draws have that as well |
| Low in parts only | four of ten stretches under 0.9: 0.889 (from 120 s), **0.684 (180 s), 0.572 (210 s)**, 0.870 (270 s); the other six together 0.952 | **not met,** by one stretch: at most three were asked for |
| The time shift wanders | the stretches' shifts lie between -14.0 and -42.5 ms; with each at its own shift 0.857 | **not met:** it does not help at all |
| The missing pictures (20, in 8 places, from 174 s on) | without 1 s around them 0.860; within 0.718 | **not met** |

- **Why boards seen in part are still the strongest lead:** no draw comes near 0.999. The turning speed from two pictures differs from the gyro's by 0.055 rad/s at most in 99 % of the pairs of whole boards; in the other pairs that is 1.47 rad/s. So the low correlation comes from some badly wrong poses among them.
  The random draws gain too because fewer pictures also means fewer such poses. My control was not made for that, and my criterion is not changed afterwards.
- The worst minute, 180 to 240 s, has the fewest whole boards but one stretch (0.42 and 0.37), and most of the missing pictures.
- The shifts of single stretches say little where the correlation is poor.

### 174713 with the three methods: INFORMATION, NOT A CHOICE

**The recording does not count** (correlation 0.855, below 0.9; the choice rule). Real-hardware recording, replay by the program at 87dc65d, 18:13 to 18:50 on 2026-12-23; the recording's folder is unchanged. **Place, tape and CAD are left out on purpose:** these six results are variants 1 to 6 of [the CAD question](camera_imu_towards_cad.md) and are read off only after the number that decides there. **Added at 19:17, after it:** places, and distances to the CAD stretch (IMU's orientation confirmed by the owner 2026-12-24, place on the posts inferred) and the tape: today (-25, +51, -14), 84 / 96 mm, and with 2378 px (+4, +48, -30), 57 / 66; refined (+62, +51, -18), 9.5 / 14.4, and (+98, +49, -34), 21.2 / 27.9; gyro attitude (+60, +51, -16), 10.3 / 17.1, and (+97, +49, -33), 20.3 / 27.2.

| Calibration | Method | Halves: rotation, place, shift | Shift | Scale | Failed checks |
|---|---|---|---|---|---|
| 2424 px | today | 0.30 deg, **51.9 mm**, 5.56 ms | -23.61 ms | 0.603 | correlation 0.855 (mandatory); scale; halves in place and in shift; stated error 6.2 mm (advisory) |
| | refined | 0.04 deg, 4.4 mm, 0.02 ms | -21.65 ms | 0.603 (of its start) | correlation; scale (of its start); corner error 1.254 px; stated error (advisory) |
| | gyro attitude | 0.11 deg, 7.0 mm, 0.03 ms | -21.59 ms | 0.988 | **correlation only** |
| 2378 px, adopted | today | 0.30 deg, 25.4 mm, 3.07 ms | -22.54 ms | 0.604 | correlation 0.871 (mandatory); scale; halves in place; stated error 5.4 mm (advisory) |
| | refined | 0.06 deg, 3.1 mm, 0.01 ms | -21.74 ms | 0.604 (of its start) | correlation; scale (of its start); corner error 1.237 px; stated error (advisory) |
| | gyro attitude | 0.19 deg, 3.4 mm, 0.02 ms | -21.57 ms | 0.995 | **correlation only** |

Between the methods, with the same calibration: refined and gyro attitude are **3.0 mm and 0.14 deg** apart (2424 px), 1.4 mm and 0.15 deg (2378 px). Today's method is 85 to 93 mm and 0.3 to 0.4 deg from both.

- No method passes, and none can on this recording: the correlation is measured before any of them and is mandatory.
- Refined and gyro attitude agree with each other and with themselves. They use the same corners, calibration and IMU, so an error in those would not show in this agreement.
- Today's method fails here as on 170834: its scale is far from 1, and its halves are far apart.

## Still to be written

- The table "for and against" in its final form: a draft stands above.
- The owner's new recordings. The choice waits for them.
