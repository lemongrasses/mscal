# ADR-0012: A camera + IMU calibration of our own, put together from the parts that work

**Status:** Proposed, not decided. Stage 0 (inventory and ranked ideas), 2026-12-25. Nothing is built.
**Deciders:** Product/project owner (what the result is for), managing session (what may become program code), engineering (method)

## In short

- **The largest loss on the rig is not the solving. It is the camera's focal length from step 1,** which step 2 takes over as if it were exact. The same recording puts the camera 97 or 60 mm in front of the IMU, depending on which of two calibrations is used (*measured*). No check notices ([KI-59](../known-issues.md)).
- **Proposed: no new solver from nothing.** The gyro attitude method stays the base. Parts are added one at a time, each with its own switch, and each judged alone.
- **First part:** let the accelerometer have a say in the focal length. That brings the rig's recordings closer together. ~~On well calibrated public recordings it costs 1.6 to 2.4 mm.~~ **Wrong, corrected the same day: [see idea 1](#correction-2026-12-25-1720).** Trial 1 has to settle whether it is safe.
- **What works decides, not what is new.** On the rig there is no truth, so recordings can only be called **"consistent", not "right"**.

Labels: *measured* = on real recordings, by the scripts of this study; *documents* = measured earlier, in the file linked; *calculated*; *simulated*; *reasoned* = not tried. All of today's looks were **exploration without a rule, on development data**. They rank ideas and prove none.

## 1. What the methods do today, and where they lose

| | Today (`camera_imu.accel_lever_arm`) | Refined (the same, `refine=ceres`) | Gyro attitude (candidate) |
|---|---|---|---|
| **Pictures** | Corner search with the push-out of [KI-22](../known-issues.md); one pose per picture, every corner counts the same | Same corners, used directly | Same corners; the attitude comes from the gyro, only the place from the picture |
| **IMU** | Constant biases; the accelerometer's scale is solved for as a check only; both sensors of the IMU taken as simultaneous | Constant biases; scale taken as right; the same for the time | The same as refined |
| **Solving** | Turning first, then the arm from the poses' second differences. Camera values exact | One solve over all; camera values exact | Stretches of 10 s, then the arm from triples of pictures 0.5 s apart. Camera values exact; a wrong focal length is shown as a hint (`focal_and_board`), nothing is corrected |
| **On the rig** | Breaks down when the board is cut off. 203607: correlation 0.80, gravity 9.57, scale 0.91, arm 50 mm long (*[documents](../evidence/rig_recordings_20261224.md)*), where gyro attitude finds 84 with the same calibration (*measured*) | Needs a good start; went 19 to 41 cm wrong once (*[documents](0011-lidar-imu-camera-together.md)*) | Repeats best; states 0.3 to 0.5 mm where recordings differ by 5 to 23 mm (*[documents](0011-lidar-imu-camera-together.md)*) |

A fourth, the joint solve that also looks for the camera values, is research and **missed its rule** (*[documents](../evidence/rig_recordings_20261224.md)*).

**Where the accuracy goes on the rig, largest first:**

| Source | Size | |
|---|---|---|
| Focal length from step 1 | Three calibrations of one camera: 2380, 2413, 2427 px (mean of fx and fy). **Up to 37 mm along the view** on one recording; about 0.8 mm per px | *measured* |
| Middle of the picture from step 1 | The same three: 914 to 944 and 581 to 619 px. Two of them put the camera **16 and 17 mm** apart up and down, on two recordings | *measured*; that most of it is the middle: *reasoned* |
| The accelerometer's scale | Goes one to one into the distance: 0.1 % is 2 mm from 2 m. By gravity it reads 0.15 to 0.5 % too small on the rig, but only one of four recordings says the same in both halves | *calculated*; *measured* |
| Corners inside the tags | 0.2 to 0.7 px on the rig, under 0.1 on EuRoC and TUM-VI. Spoils the pictures with a piece of the board, and with them the correlation. **Under 1 mm** in the place of the gyro attitude method | *measured* |
| Accelerometer and gyro not simultaneous | On the rig the gyro lags by 2 to 4 ms: the place moves by **about 1 mm** (0.4 to 1.3). TUM-VI: 1.5 ms, 1.3 and 3.8 mm. EuRoC: nothing to be seen | *measured* |

**Found on the way, now [KI-62](../known-issues.md):** the corner search thins the picture with a square, so an edge that lies askew moves by more than one that lies straight, but the push-out is always the same. The corners' error then depends on how far the rig is rolled: 0.3 px between 0° and 45° on TUM-VI, about as much on the rig's older recordings, hardly anything on 174713, 203607 and 204223 (*measured*; why they differ is not known). Correcting it alone helps little.

## 2. The ideas, ranked by what they are worth on the rig

### 1. The focal length decided by step 1 and the accelerometer together

- **Changes:** the last step of the gyro attitude method gets the focal length as an unknown.
- **Fuses:** step 1, gyro attitude, and the focal length by the accelerometer. That last part is **not new**: it is variant 11 of [an earlier study](../evidence/camera_imu_towards_cad.md) and the hint in the program. New is that the result is used, and how step 1 still counts. Four ways are tried:
  *held* (today), *found* (the accelerometer alone), *pulled* (both, step 1 with its real scatter of about 1 % instead of the stated 0.1 %), and *corrected* (held, unless the two differ by more than they can by chance; then found). The last was thought of after the numbers below and has not been run.

| Off from the reference, or apart | Held | Found | Pulled |
|---|---|---|---|
| EuRoC | **5.9 mm** | 8.3 | 7.4 |
| TUM-VI, 1 and 3 | **5.0 and 3.9 mm** | 7.0 and 5.5 | 6.6 and 5.2 |
| 174713 with two calibrations, 2380 and 2427 px | 37 mm apart | **1** | 7 |
| 170834, the same | 38 mm apart | **0.5** | 15 |

| Rig, camera in front of the IMU (calibration, px) | Held | Found | Focal length found; first and second half |
|---|---|---|---|
| 12-22, number 3 (2380) | 102.6 mm | 91.9 mm | 2390 ± 5 px; 2387, 2396 |
| 12-23, 174713 (2380 / 2427) | 97.0 / 60.2 mm | 96.4 / 95.1 mm | 2381 / 2382 ± 4 px; 2382, 2377 / 2379, 2384 |
| 12-24, 204223 (2413) | 66.0 mm | 90.9 mm | 2383 ± 5 px; 2380, 2383 |
| *Halves do not agree:* 12-24, 203607 (2413) | *70.0 mm* | *95.2 mm* | *2380 ± 7 px; 2381, **2348*** |
| *Halves do not agree:* 12-23, 170834 (2380 / 2427) | *97.7 / 60.1 mm* | *106.6 / 107.1 mm* | *2369 ± 16 px; **2282**, 2375 / **2291**, 2375* |
| *Stated error over 0.6 %:* 12-22, numbers 1 and 2 (2380) | *92.5, 111.6 mm* | *89.1, 105.2 mm* | *2384 ± 17, 2387 ± 30 px; 2373, 2393 and 2394, 2386* |

#### Correction (2026-12-25, 17:20)

**The columns "Found" and "Pulled" of the first table, "Found" and "Focal length found" of the second, and the harm of 1.6 to 2.4 mm are wrong.** The formula behind them took a wrong focal length for a plain stretch along the view. That holds for a narrow lens only. The full one works the whole chain out a second time, with the focal length 0.4 % shorter, and repeats until nothing is left to correct.
The numbers above stay as they were, so that the change can be seen. These replace them (*measured*, development data, no rule):

| Off from the reference, or apart (mm) | Held | Found, as above | Found, full formula | Found, full formula, with tilt and delay |
|---|---|---|---|---|
| EuRoC | 5.9 | 8.3 | 13.9 | **4.0** |
| TUM-VI, 1 and 3 | 5.0, 3.9 | 7.0, 5.5 | 3.9, 3.7 | **1.5, 2.3** |
| 174713 with two calibrations, along the view | 37 | 1 | 9 | 8 |
| 170834, the same | 38 | 0.5 | 21 | 18 |

- **Delay** is the first part of idea 4. **Tilt is new:** every stretch of 10 s gets its attitude from the pictures. The accelerometer feels where down is, and may now correct that attitude. It does so by about 0.1 degrees, and about half of the unexplained error goes away. With both parts and the focal length held: 6.7 mm on EuRoC, 2.1 and 2.8 mm on TUM-VI.
- **So the harm on good public recordings is gone, but only together with the two other parts.** Alone, the found focal length is worse on EuRoC than was said.
- **On the rig it does less than was said.** Two calibrations of one recording end 8 and 18 mm apart along the view, not 1 and 0.5.
- **Found alone is not safe there.** With tilt and delay, every recording was started from six calibrations (174713 from two). The four stronger ones (174713, 203607, 204223, and 12-22 number 3) end between 2374 and 2400 px. The three weak ones (170834, and 12-22 numbers 1 and 2) end anywhere from 2375 to 2483 px, and state 4 to 8 px.
- **What follows for trial 1:** the candidate will be a mean of step 1 and the accelerometer, weighted by how far each really scatters. "Held", "found" and "corrected" stay as comparisons.
- **Trial 1 ended, 2026-12-25, 20:50: missed, not proposed.** It helps when step 1 is more than about 0.5 % off and harms below that. The weight planned here was replaced before the rule, as it did harm on weak recordings. [Rule](../evidence/pulled_focal_rule.md), [result](../evidence/pulled_focal_result.md).

#### Second correction (2026-12-25, 17:47)

**The last step of this study's copy still left out the worst triples. The program stopped doing that long ago,** because two answers millimetres apart can then both hold. All numbers above were made with it. Without it (*measured*, published lens, off from the published place, mm):

| | Today (gyro attitude) | Delay alone | Scale alone | Held, tilt and delay | Found alone | Found, tilt and delay |
|---|---|---|---|---|---|---|
| EuRoC | 5.9 | 5.8 | 6.2 | 6.7 | 12.6 | **4.1** |
| TUM-VI, 1 and 3 | **3.6 (not 5.0)**, 3.9 | 2.5, 2.6 | 2.8, 2.5 | 2.1, 2.8 | 2.3, 3.7 | **1.5, 2.3** |

- With the lens of its own step 1 the program does better still on TUM-VI 1: 1.4 mm (standard), 1.3 (refined), 2.7 (gyro attitude). **The gain there is small, if there is one.** The simulations of trial 1 were made with the cut-off too, and are not used until repeated.
- **EuRoC's reference is in doubt.** A second published calibration of the same rig (Basalt) puts camera 0 8.0 mm from the dataset's own place; on TUM-VI the two are 1.8 mm apart. So EuRoC cannot say which method is nearer.

- **Expected gain** *(as written before the correction)*: the three recordings whose halves agree lie within 6 mm with the focal length found, and 42 mm apart with it held at the calibrations used (*measured* on development data, corners by idea 3).
- **What speaks against it** *(as written before the correction; the first three sentences no longer hold)*: where the calibration is good it makes the place worse, by 1.6 to 2.4 mm. The accelerometer's focal length is 0.3 to 0.4 % beside the published one there, so it pays only where step 1 is off by more than that (*calculated*). Pulling does not cure it: it is a compromise on both sides. And a stated error of 7 px stands beside halves 32 px apart.
- **Cost:** small. One more unknown in a step that takes seconds.
- **Judged by:** simulation first. Then public recordings not used for it, with the focal length given 1 % too short, right, and 1 % too long: clearly nearer to the reference at ±1 %, **and a limit on the harm when it was right.** Which of the four ways is the candidate is written down before the run.

### 2. One solve that also finds the picture's middle, without trusting the board's perspective too much

- **Changes:** the joint solve gets the focal length from idea 1 and corners from idea 3, and is told that corner errors follow the pose. Today it takes them for chance, believes the perspective of the board far too much, and states 0.5 to 0.7 px for focal lengths that lie 29 px apart.
- **Fuses:** the research joint solve, step 1 and ideas 1 and 3.
- **Expected gain:** the middle repeats within 5 and 9 px instead of 30 and 38 (*measured* on three rig recordings, each solved alone on corners with the shrinking taken out), so perhaps a quarter of the 17 mm stays (*calculated*).
- **What speaks against it:** the focal length is not cured by better corners (2379, 2394, 2408 px), and on EuRoC the solve lands 1 % and 6 px beside the published values. Like the refinement of [KI-58](../known-issues.md), it takes the IMU's noise from what the fit leaves over. Whether that is the reason is the first thing to find out. Unless it is understood, the solve is not used.
- **Not a way:** the accelerometer. It tells the middle on the public recordings (within about 2 px), but on the rig two calibrations end up 57 px apart instead of 38 (*measured*).
- **Cost:** large, minutes per solve. **Judged by:** EuRoC first, as the known miss; then as idea 1, with the middle given 10 px beside.

### 3. The corners' error learned from the recording itself

- **Changes:** how far the corners lie inside is one number per recording, learned from its pictures of the whole board, without the IMU. A picture counts by how well its corners fix the board.
- **Fuses:** the uniform shift that the camera + IMU study tried, and the weights of its measure M2. Its rule for M2 on new recordings stays as it is.
- **Expected gain:** little in the place, under 1 mm. But recordings with the board partly cut off come nearer to being usable, and idea 2 rests on it. The one number alone lifts the correlation on all seven rig recordings: 174713 from 0.87 to 0.95, 204223 from 0.84 to 0.92, 203607 from 0.80 to 0.88. Three of the seven stay under 0.90, instead of five (*measured*, whole recordings).
- **A size of its own for every tag is no better** than the one number: higher on three, lower on four of the seven (*measured*). So the simple form is taken.
- **Cost:** small. **Judged by:** simulation with a known shift; public recordings must not get worse; then the next rig recording.

### 4. What is taken for granted about the IMU: its two sensors' timing, and the accelerometer's scale

Two unknowns more, each with its own switch and judged alone.

- **The time between accelerometer and gyro.** Nothing in our documents has it so far. On TUM-VI 2.6 mm from the reference instead of 5.0 and 3.9 (*measured*). On the rig the place moves by about 1 mm. On EuRoC nothing.
- **The accelerometer's scale, by the size of gravity,** which is known at every place on earth. On TUM-VI 4.1 and 2.5 mm instead of 5.0 and 3.9; on EuRoC 6.3 instead of 5.9. On the rig the recordings agree no better with it, and in two of four the halves lie over 1 % apart (*measured*).
  Gravity's direction must change a lot in the IMU for this. On 203607 and 204223 it stayed within 22° and 14°. **If the next recording is held like these two, it cannot judge this part.**
- **Cost:** very small. **Judged by:** the two TUM-VI recordings not yet opened for this, and EuRoC must not get worse.

### 5. One answer from all recordings and methods, with an uncertainty that holds

- **Changes:** results are joined by how far they really scatter: blocks of a recording left out, one recording against another, calibration against calibration. What the solver states about itself is not used.
- **Fuses:** all methods and all recordings. It is also what [ADR-0011](0011-lidar-imu-camera-together.md) needs for its level A.
- **Expected gain:** no better numbers, but honest ones: today's stated errors are ten times too small or more on the rig (*documents*).
- **Cost:** medium, mostly computing. **Judged by:** pieces of public recordings: the reference must lie within the stated range about as often as stated.

### 6. The lens and the board's true shape from all pictures of step 1 (added 2026-12-25)

- **Changes:** step 1 uses every picture instead of about 50, square pixels, no sideways distortion terms, and lets the board differ from its file by eleven numbers (longer one way, sides not square, bent).
- **Why:** on the rig the picture's middle found by today's step 1 moves by 20 to 45 px up and down between recordings. Without the sideways terms and with the board's shape, five recordings of three days and two boards agree within about 4 px (*measured*, development data).
- **What it does not explain:** the focal length. The checkerboard still gives 2376 px where the AprilGrid gives 2393.
- **What could prove it wrong:** a ruler. The shape found says how much wider the AprilGrid is at the bottom than at the top. *(2026-12-31: the ruler says +2 mm, predicted 1.6 to 1.7. The idea still fails its rule, and the shape does not explain the focal length: [result](../evidence/aprilgrid_measured_result.md).)*
- **Judged by:** [its own rule](../evidence/own_lens_rule.md). **Result (2026-12-25): it fails,** [by one part](../evidence/own_lens_result.md). Not proposed as program code.

**Order of the trials:** 6 first (changed on 2026-12-25), then 1, 4, 3, 5, and 2 last.

### Left out, and why

- *Gyro scale as an unknown:* comes out at 1 to 2 % across the view and nothing along it. That is the pictures' error, not the gyro's. Closed on 12-23 already ([documents](../evidence/camera_imu_error_growth.md)).
- *Counting blurred pictures less; the crossings between the tags instead of their corners:* tried by the camera + IMU study, no help or limits missed.
- *A new solver with a smooth curve for the path:* nothing here shows that the solving is what limits us (*reasoned*).

## 3. How it is judged

- **"Works"** means: on real recordings nearer to the reference than today's methods by a margin that the rule names, the halves of a recording agree, and it holds on recordings it was not developed on.
- **A rule for every judged run,** written and closed with its time before the run: which recordings, which numbers, which limits, what is a miss. A miss stays a miss.

| Data | Use |
|---|---|
| EuRoC `imu_april`, camera 0; TUM-VI `calib-imu1` and `calib-imu3`, camera 0 | Development. Seen for ideas 1 to 4 |
| TUM-VI `calib-imu2` and `calib-imu4`, camera 0 | **Judge.** Their turning, gyro scale and corners were looked at; no place, focal length or delay was calculated in this study. Both serve once per idea |
| Camera 1 of EuRoC and TUM-VI | **Judge,** not opened in this study. Its corners still have to be searched, which needs a small build |
| The rig's recordings of 12-22 to 12-24 | **Development data.** Shown, decide nothing |
| **The rig's next recording** (step 1 and step 2 by [the recipe](../evidence/step2_recipe.md)) | **The fair judge.** Until then results on the rig are **"consistent", not "right"** |

- **These judges are not strangers:** TUM-VI 2 and 4 share camera, IMU and reference with 1 and 3, and EuRoC's camera 1 shares the IMU with camera 0. For the parts of idea 4 a pass there shows that it repeats on that rig, not that it carries over to another one.
- "Nearer to the references" can only be shown on EuRoC and TUM-VI, also with their calibration spoilt on purpose. On the rig: pictures that took no part, halves, and one recording against another. The CAD drawing and the tape measure are shown and choose nothing.
- **The corners** are stored ones, from a search before [KI-18](../known-issues.md), so they lie half a pixel beside (*[documents](../evidence/camera_imu_comparison.md)*). It is taken off in every number above, except those of the joint solve and of the roll. Checked on 116 pictures of 203607 and 204223: today's program finds the same number of corners in every one.
  **Their positions are checked too** (2026-12-25): 203607 and TUM-VI 1 searched again with today's library give the same corners, each exactly half a pixel beside the stored one.
- A simulated IMU is checked before it is trusted ([KI-60](../known-issues.md)).

## 4. What becomes of it

- Research stays under `research/own_calib/`. **Only a part that has met its rule is proposed as program code,** as a new algorithm beside the present ones and as a candidate. None of those is changed or removed. The managing session is asked first.
- For the LiDAR later: ideas 4 and 5 do not need a camera. They fit the LiDAR + IMU step as they are (*reasoned*).

## Not known

- Whether the accelerometer's scale is the same along all three axes. On the rig it cannot be measured on six sides.
- Why the joint solve misses on EuRoC.
- Whether step 1 itself can be made to repeat better: now idea 6.
