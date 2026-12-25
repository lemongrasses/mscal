# KI-58: a better noise estimate in the refinement of camera + IMU: right in simulation, missed on real recordings, dropped

**In short (2026-12-25).** In simulation the new estimate finds the IMU's noise and makes the turning a quarter better. **On real recordings it missed its rule and is dropped:** on EuRoC the turning is off by 0.119 deg instead of 0.021, and on three of four TUM-VI recordings the time shift gets worse by more than allowed.
The program is unchanged and KI-58 stays open. There were two trials. The first judged nothing on real recordings because its own code gave up silently; the second, with that repaired and a rule of its own, is the one that counts. The change is kept as
[a patch](../../research/camera_imu/ki58_noise_estimate.patch); nothing builds it.

# The first trial

## The rule

*First written 2026-12-25, 14:43; condition 2 changed at 15:23, see there; **closed 2026-12-25, 15:23:29**, with `vi_refine.cpp` daeb88474eb1 and the judging script `research/camera_imu/e90_refine_noise_judge.py` d326b4724306 (sha256). After that nothing moves, and a miss is a miss. The new sessions and the public recordings were not run with the change before.*

**The suspected fault, from reading the code.** After each pass the IMU's noise is taken from what the fit left over, divided by three (turning) or six (speed and place) per link between two pictures. But every picture's attitude, place and speed is free. The pictures say much less about them than the IMU does, so the fit bends them to the IMU and leaves nearly nothing over. Dividing by the full number then gives a noise far too low, the next pass trusts the IMU even more, and so on.

**The one change to try.** Compare the sums of squares with what they would be after such a fit, not with their number. Three sums (corners, turning, speed and place) give three equations for the three noises (corners, gyro, accelerometer), solved together after each pass. What each noise adds to each sum is worked out by sending 24 random vectors through the solved system. Source of the idea: the textbook estimate of variance components (Helmert; Foerstner; Koch). Only the two noises of the IMU are taken from it. No limit, check, setting or stored field changes.

**What is compared**, all in the test's own simulation (40 s, 200 Hz, noise known):
- *today* = next, *proper* = the change, *held* = the noise fixed at its true value, the best that can be reached.
- **32 new sessions: seeds 9, 10, 11, ... 24 of the test `CameraImuRefine.SyntheticComparison`, each with both lenses (radtan and fisheye).** No earlier run used them. The 16 known ones (seeds 1 to 8) are shown and decide nothing.

**"Better" only if all hold:**
1. Noise: middle of the 32 within a factor of 2 of the truth, for gyro and accelerometer, and none off by more than 5. (Today, old sessions: gyro 8 to 180 times too low, accelerometer 2 to 12.)
2. Turning, typical error (RMS over the 32):
   - at most 1.1 times that of *held*, **and**
   - at most 0.9 times *today*'s, **and** below *today*'s in at least 95 of 100 redraws. A redraw takes 32 whole sessions out of the 32 with replacement, the same ones for both; 10 000 redraws, numpy's `default_rng(20261225)`.
3. Place and time shift: typical error at most 1.05 times *today*'s.
4. The noise-free test of KI-57 still passes.
5. EuRoC and TUM-VI (`calib-imu1`) against their published references, by the research tool as for KI-57: not worse than *today* by more than 0.01 deg, 0.5 mm or 0.05 ms.
6. Computing time at most 1.5 times *today*'s: the two sessions of seed 1, each program alone on the same cores, in turns, three times, middle value.

- **Condition 2 was changed at 15:23, before the rule was closed, with the managing session's yes, and after the known sessions had been seen.** It was "nearer than *today* in at least 12 of 16". On the known sessions the true noise itself is nearer in only 10 of 16: a count does not see by how much, and the gain lies in the few sessions that are far off today. Shown beside it without a condition: the middle errors, and in how many of the 32 the change and the true noise are nearer than *today*.
- If on the new sessions *today*'s turning is within 1.1 times *held*'s already, there is nothing to gain: said first, and the trial ends.
- 1 missed: the explanation is wrong or not enough; KI-58 stays open with that written down. 1 met but another missed: dropped, kept as a note.
- The rig's recordings are shown (how far the result moves, how far the halves lie apart) and decide nothing, as they have no reference.
- If a check's verdict changes on any recording, I stop and tell the managing session before anything else.

**Expected** (from the known sessions): turning about 0.75 times *today*'s, place hardly changed. On the public recordings I do not know: there the difference between pictures and IMU is not only noise, and an honest estimate may then trust the IMU less.

### The simulated gyro, checked before the rule is closed (12-25, 14:49 and 15:14)

Asked by the managing session: the test's scene makes its gyro from the turn over 0.2 ms by OpenCV's `Rodrigues`, which gives zero for a turn under 0.00001 rad, that is below 0.05 rad/s. A LiDAR + IMU scene (KI-60) reads zero that way.
- Counted with the same function in Python (OpenCV 4.5.4, the same version): **no row is zero**, neither of the 8001 rows of the 40 s with noise nor of the 1501 of the noise-free test. The slowest turning is 0.108 and 0.210 rad/s, so nothing comes near the limit. The rate is right to 4e-7 rad/s.
- The seed changes the noise only, not the movement, so the new sessions have none either.
- So the scene needs no correction for this. The noise-free test with a step ten times larger (1 ms to each side, 15:14) gives the same to the last digit shown: 0.0013 deg, 0.13 mm, 0.00 ms, bias 0.0003 m/s2.

### What was tried on the 16 known sessions before the rule was closed

| | Gyro noise too low by (middle; range) | Accelerometer noise too low by | Turning, place, shift (RMS) |
|---|---|---|---|
| Today | 19; 8 to 183 | 4.2; 2.1 to 11.5 | 0.0306 deg, 1.72 mm, 0.109 ms |
| First version (15:18): each noise's sum divided by what the fit leaves free of it | 1.3; 0.55 to 3.6 | 0.26; 0.10 to 0.9, that is too HIGH | **0.0372** deg, 1.63 mm, 0.063 ms |
| Second version (15:22): corners, gyro and accelerometer solved together from three equations | 1.05; 0.75 to 1.3 | 0.97; 0.90 to 1.1 | 0.0228 deg, 1.53 mm, 0.054 ms |
| Noise held at its true value | 1 | 1 | 0.0229 deg, 1.64 mm, 0.056 ms |

- **The first version failed.** The accelerometer's value hardly left its starting point in the four passes, because a sum that is mostly the pictures' noise says little about it when only its own factor is moved. The second takes that share out. Nothing else was changed.
- "Nearer than today in at least 12 of 16" (condition 2): the second version has 9, **and the true noise itself has 10.**

## What came out

### Simulation: 32 new sessions (15:23 to 15:37; synthetic, known answer)

| | Gyro noise too low by (middle; range) | Accelerometer noise too low by | Turning (RMS; middle) | Place (RMS) | Time shift (RMS) | Turning nearer than today |
|---|---|---|---|---|---|---|
| Today | 18.9; 6.3 to 101 | 4.6; 2.7 to 12.2 | 0.0195 deg; 0.0151 | 1.49 mm | 0.076 ms | |
| **The change** | **1.02**; 0.83 to 1.6 | **1.00**; 0.87 to 1.2 | **0.0145 deg**; 0.0118 | 1.29 mm | 0.063 ms | 22 of 32 |
| Noise held at its true value | 1 | 1 | 0.0145 deg; 0.0115 | 1.29 mm | 0.064 ms | 22 of 32 |

### Real recordings against published values (dataset replay, 15:39 to 15:41)

| | | Turning off by | Place off by | Time shift off by | Noise used at the end, gyro; accelerometer | In how many of the four passes the estimate ran |
|---|---|---|---|---|---|---|
| EuRoC | today | 0.021 deg | 5.6 mm | 0.04 ms | 8.3e-4; 4.1e-3 | |
| | the change | **0.056 deg** | 4.5 mm | 0.07 ms | 1.0e-3; 1.0e-2, **the starting values** | **none** |
| TUM-VI | today | 0.082 deg | 1.8 mm | 0.08 ms | 2.3e-4; 2.2e-3 | |
| | the change | 0.080 deg | 1.8 mm | **0.16 ms** | 3.2e-4; 8.2e-3 | **one**, by the values |

Noise in rad/s and m/s^2 per square root of Hz. Time shift: against 0, as for KI-57.

### By the rule

| Condition | Found | Met |
|---|---|---|
| 1. noise within 2 in the middle, never off by more than 5 | 1.02 and 1.00; at most 1.6 | yes |
| 2. turning at most 1.1 times the true noise's; 0.9 times today's; below it in 95 % of the redraws | 1.00; 0.75; 99.9 % | yes |
| 3. place and time shift at most 1.05 times today's | 0.87; 0.83 | yes |
| 4. noise-free test | passes, 0.06 mm | yes |
| 5. EuRoC and TUM-VI not worse by more than 0.01 deg, 0.5 mm, 0.05 ms | EuRoC turning **+0.036 deg**; TUM-VI time shift **+0.08 ms**; EuRoC's place 1.2 mm better | **no** |
| 6. computing time at most 1.5 times today's | 9.12 against 7.27 s, 1.25 | yes |

**1 met but another missed: by the rule the change is not taken over.** What the miss is worth is said under "The fault".

### The rig's recordings (dataset replay, no reference; shown, they decide nothing)

| Recording | The change moves the result by | Halves apart, place: today; the change | The estimate ran (whole; halves) |
|---|---|---|---|
| 170834 | 0.07 deg, 4.6 mm, 0.25 ms | 7.3; 10.1 mm | yes; yes, yes |
| 174713 | 0.04 deg, 2.0 mm, 0.13 ms | 2.4; 10.6 mm | **no**; yes, no |
| 203607 | 0.06 deg, 2.6 mm, 0.08 ms | 4.9; 6.4 mm | **no**; no, no |
| 204223 | 0.08 deg, 3.4 mm, 0.16 ms | 4.9; 12.2 mm | **no**; no, yes |

### The fault, found at 15:47 in these numbers

- Three of the four rig recordings and EuRoC end at exactly the values the refinement starts with, 1.0e-3 and 1.0e-2. When the new calculation cannot be done it says so, and the program goes on with the noise it has **without telling anyone**.
- **Likely cause** (from the code and by counting, not proven by a run): a picture without an IMU link to either neighbour. Nothing fixes its speed, so the equations have no single answer and the calculation gives up; the solver itself damps and goes on. Counted over the 18 runs here, six recordings, whole and in halves:

  | | Runs | Pictures without a link |
  |---|---|---|
  | never estimated | 8 | 1 to 9 |
  | estimated at least once | 3 | 1 |
  | estimated | 7 | 0 |

- The simulation has no such picture, so it could not show the fault. **Its result stands.**
- For a while (15:42 to 15:48) the miss was explained by errors of corners and stamps that are not noise. **That was wrong to say:** it explained starting values. These runs give no ground for it, nor against it.

### What is known, and what is not

- **Known** (*synthetic*): the cause is what KI-58 suspected. The sums were divided by their number although the fit takes nearly all of the noise up. Counted properly, the noise is right to a few per cent and the turning a quarter better.
- **Not known:** whether that helps on real recordings. A next try has to hold the speed of a picture without a link, count in how many passes the estimate ran, and not be judged where it did not.

## The second trial: the rule

*First written 2026-12-25, 15:49; **CLOSED 2026-12-25, 16:05:42**, with `vi_refine.cpp` 6693c0b44c1b and the judging scripts judge.py d326b4724306, judge2.py 9495e8ab3906, public2.py 3db441d1255d (sha256). After that nothing moves, and a miss is a miss. The first trial's verdict stays as it was: missed. This is a new trial with its own rule, because the first judged nothing on real recordings; decided by the managing session at 15:50.*

**The repair, inside the new estimate only.** The speed of a picture without an IMU link to either neighbour is left out of the equations of the estimate. The solver, its residuals, its settings and the order of the passes are not touched, and today's program does not contain the estimate at all. The estimate never falls back silently any more: every run says for each pass whether it was estimated or why not, the noise it goes on with, and how many such pictures there are. A run in which it did not run in every pass is shown as that and not as a number.

**Seen before this rule was closed:**
- the 32 simulated sessions, with the first trial's program;
- EuRoC and TUM-VI 1 with the broken one: EuRoC 0.056 deg, 4.5 mm, 0.07 ms without a single estimate; TUM-VI 1 0.080 deg, 1.8 mm, 0.16 ms with one of four;
- the halves of these two with the broken one. Where the estimate ran at least once the accelerometer's noise came out at 0.5e-2 to 2.3e-2, several times today's. How far these halves are from the references was not looked at;
- with the repaired program: the noise-free test, the known seeds 1 to 8 and the rig's four recordings, to try the repair. They decide nothing here. The estimate ran in every pass of all 12 rig runs, also with 2 to 9 pictures without a link, and seeds 1 to 8 come out the same to every printed digit. On the rig the accelerometer's noise comes out at 0.9e-2 to 1.6e-2 (today 0.03e-2 to 0.24e-2), the result moves by 0.02 to 0.09 deg and 4 to 6 mm, and **the two halves lie further apart in place in all four recordings** (7.3 to 10.1 mm, 2.4 to 4.9, 4.9 to 7.8, 4.9 to 8.5).

**Not seen with any version of this change:** TUM-VI 2, 3 and 4. EuRoC and TUM-VI 1 were not run with the repaired program.

**"Better" only if all hold:**
1. **It ran.** In every judged run, that is both starts of the 32 simulated sessions and the five recordings as a whole, the noise was estimated in all four passes, and the last pass does not lie at the estimate's lower stop (a tenth of the assumed variance). One run that does not is a miss.
2. **The simulation as before.** The 32 sessions (seeds 9 to 24, both lenses) come out as in the first trial: within 0.0001 deg, 0.01 mm and 0.01 ms, the last digits printed, and the noise within 1 %; they have no picture without a link. And the first trial's conditions 1 to 3 are worked out again from the new output by its unchanged script, and hold.
3. The noise-free test of KI-57 passes. Its noise is zero, so its estimate ends at the lower stop; that is right there and no miss.
4. **Recordings with published values: not worse than today by more than 0.01 deg, 0.5 mm or 0.05 ms, each of the five:** EuRoC, TUM-VI 1, 2, 3 and 4. The four of TUM-VI are recordings of one device and share one reference, so they are not four independent answers. The time shift is compared with 0, as before.
5. Computing time at most 1.5 times today's, measured as before: the two sessions of seed 1, each program alone on the same cores, in turns, three times, middle value.

- A miss is a miss: then the change is dropped, and KI-58 says that it was tested on real recordings and how it came out.
- All met: the result goes to the managing session, which decides about landing. It would be a new version of the algorithm, as the stored noise values and the results of `refine=ceres` change.
- Shown without a condition: the halves, the rig's recordings, and by how much each of the five gets better or worse.
- If a check's verdict changes on any recording, I stop and tell the managing session before anything else.

**Expected:** I do not know. On real recordings the estimate trusts the accelerometer 6 to 40 times less than today. The place may well get worse by that: the rig's halves point that way.

## The second trial: what came out (runs 16:05 to 16:17)

**Missed. The change is dropped.**

| Condition | Found | Met |
|---|---|---|
| 1. estimated in all passes, last one not at the lower stop | simulation 64 of 64 runs; recordings 4 of 5: **EuRoC ran in all four passes but ended at the stop** | **no** |
| 2. simulation as before, first trial's conditions 1 to 3 | 32 of 32 the same to every printed digit; all three hold | yes |
| 3. noise-free test | passes, 0.06 mm | yes |
| 4. five recordings not worse by more than 0.01 deg, 0.5 mm, 0.05 ms | one of five, TUM-VI 4, and that by 0.001 ms | **no** |
| 5. computing time at most 1.5 times today's | 17.1 against 7.9 s, 2.2 times | **no** |

Condition 5: other programs were loading the PC. The three values were 18.1, 17.1 and 9.1 s for the change and 7.8, 8.6 and 7.9 s for today; the first trial had measured 1.25 times. So 2.2 is not a good figure for the cost. It was not measured again, as it decides nothing any more.

*Dataset replay, against published values; today -> the change:*

| Recording | Turning off by, deg | Place off by, mm | Time shift off by, ms | Within the limits |
|---|---|---|---|---|
| EuRoC | 0.021 -> **0.119** | 5.6 -> 3.4 | 0.044 -> **0.103** | no; condition 1 missed as well |
| TUM-VI 1 | 0.082 -> 0.080 | 1.8 -> 1.4 | 0.076 -> **0.128** | no |
| TUM-VI 2 | 0.080 -> 0.076 | 1.1 -> 1.1 | 0.003 -> **0.108** | no |
| TUM-VI 3 | 0.051 -> 0.053 | 1.7 -> 1.2 | 0.074 -> **0.139** | no |
| TUM-VI 4 | 0.053 -> 0.054 | 1.5 -> 1.1 | 0.088 -> 0.136 | yes |

- The judging script prints EuRoC as "not estimated in every pass" and gives no difference. That label is wrong: it ran in every pass and ended at the stop. Its numbers were read from the stored output after the verdict.
- **The place is better on four of the five and the same on TUM-VI 2 (0.01 mm). I had expected it to get worse.**
- The time shift is compared with 0, as for KI-57. All five move away from it, by 0.05 to 0.10 ms.
- **The estimate does not settle on these recordings.** From pass to pass the accelerometer's noise jumps up and down: EuRoC 1.7e-2, 0.7e-2, 2.8e-2, 0.9e-2; the four of TUM-VI in the same way, by a factor of 1.2 to 3.3 at each step. In simulation and on the rig's whole recordings it settles after two or three passes. So the values after the fourth pass depend on where it stops.
- **Why it does not settle is not known.** That real errors are not pure noise, as the estimate assumes, is a possible reason and was not tested.
- The research tool does not run the program's checks, so whether a check's verdict would change was not looked at.
- The repair did what it should: pictures without a link no longer stop the estimate (EuRoC, TUM-VI 1 and three rig recordings have some).

### The rig's recordings with the repaired program (dataset replay, no reference; seen before the rule was closed)

| Recording | The change moves the result by | Halves apart, place: today; the change |
|---|---|---|
| 170834 | 0.07 deg, 4.6 mm, 0.25 ms | 7.3; 10.1 mm |
| 174713 | 0.02 deg, 5.1 mm, 0.17 ms | 2.4; 4.9 mm |
| 203607 | 0.04 deg, 3.9 mm, 0.11 ms | 4.9; 7.8 mm |
| 204223 | 0.09 deg, 5.6 mm, 0.17 ms | 4.9; 8.5 mm |

These replace the first trial's rig table, where the estimate had mostly not run.

Scripts: `research/camera_imu/e90_refine_noise_judge.py` (first trial's, unchanged), `e91_refine_noise_judge2.py`, `e92_refine_noise_public2.py` (exact copies; they expect their programs and outputs in `build/steps/ki58/`).
