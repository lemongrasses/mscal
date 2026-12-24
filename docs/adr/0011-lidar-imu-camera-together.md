# ADR-0011: LiDAR, IMU and camera calibrated together

**Status:** Proposed, not decided. Design note of 2026-12-24, written before anything was run for it. Added later the same day, and marked as added: the result of simulation S1, what has been built since, and a fault found in the LiDAR + IMU step.
**Deciders:** Product/project owner (recording, what the result is for), engineering (method)

## In short

- **Yes, all three can be solved together, and others have done it,** with boards and without. No published result that we could read shows by numbers against a known truth that it beats good results made pair by pair.
- **What we have is not ready to be joined.** The errors our three methods state are too small or incomplete, and there is no recording of the rig with its LiDAR yet.
- **Recommended:** first the check that the three results fit together (*added:* built since). Then one session on the rig, with a standing and a turning part. Then measure how well each pair repeats. Only then decide whether a joint solve is worth building.
- **Do not expect much for the camera's place from the IMU by averaging alone:** 10 mm directly and 20 mm by way of the LiDAR give about 9 mm together (*calculated*).
- **The largest doubt on the rig is along the camera's view:** there our result moves by 36 mm with the camera calibration used. The LiDAR may help to find the right focal length, but that needs LiDAR and camera only, **not** a joint solve. *Added:* in simulation it does find it (S1 in section 3, passed; an easy scene). On the rig it is not shown.
- **No way of solving replaces motion that was not made,** or a camera calibration that is wrong for all.

Labels: *paper* = the authors' own figure, not repeated by us; *calculated* = by the formula given; *synthetic* = our scene with a known answer; *public* = public recording against its published reference;
*rig* = real recording of the owner's rig, no truth known; *assumed* = a guess to calculate with.

## 1. Published ways

Read on 2026-12-24: the papers or pages linked, and the LICENSE file of each program. Nothing was run.

| | Board | Finds | Recording and motion | Shown with a spinning LiDAR of 32 to 128 lines | Accuracy (*paper*) | Licence, from the file |
|---|---|---|---|---|---|---|
| [Multical](https://github.com/zhixy/multical), IROS 2022 | Several AprilGrids, two reflecting tapes on one | Mounting and time offset of all; places of the boards. Camera intrinsics are given | About 90 s; each board seen together with another one by the same camera at least once | No: 16 lines (VLP-16) | Simulated: LiDAR 2.5 to 2.6 mm, 0.03°. Real, 33 recordings: they **repeat** to 3 mm (LiDAR) and about 1 mm (cameras); no truth | BSD 3-Clause; contains Kalibr's code with its own BSD-style text |
| [Mishra and Saripalli](https://arxiv.org/abs/2205.08701), 2022 | Checkerboard for the camera's two pairs, none for LiDAR + IMU | Mounting of both to the IMU, IMU biases. No time offset stated | "along all directions and about all axes"; length not stated | **Yes: Ouster, 128 lines, 10 Hz.** Basler 1600x1200, VN-300 | Camera + IMU only, and only beside two other methods; no truth. LiDAR: one picture | [Repository](https://github.com/unmannedlab/camera_imu_lidar_calibration): BSD 2-Clause; its instructions are "Coming soon" |
| [iKalibr](https://arxiv.org/abs/2407.11420), T-RO 2025 | None | Mounting and time offset of all, rolling shutter, biases. Intrinsics are given | 30 to 60 s, well excited motion, surroundings with structure | **Yes: VLP-32C, 32 lines** | Camera + IMU about 1 cm, 0.1°, 0.8 ms from **Kalibr**, not from a truth. LiDAR: how well it repeats | **Two texts in one file,** BSD-style and Apache 2.0, without saying which holds. Those of its four submodules were not read |
| [Lv et al.](https://arxiv.org/abs/2501.02821), 2025 | None | Mounting, camera intrinsics, time offset. **Not the height** | Vehicle, figures of eight, 120 s | No: four solid-state LiDARs | 0.08° and 1 cm without a common view; what it is measured against is not clear | No program named in the paper |
| [LVI-ExC](https://github.com/peterWon/LVI-ExC), ACM MM 2022 | None | Mounting, time offsets, path and map (from a search summary; the paper could not be opened) | Not read | Not known; its start command is for a VLP-16 | Not read | **No licence found;** its page thanks LI-Calib, which is GPL-3. Not to be used |

Beside these, LiDAR + IMU only: **OA-LICalib** and **LI-Calib** are **GPL-3** by their LICENSE files. **OpenCalib** (Apache 2.0) has tools for pairs, no joint solve that we saw.

**What the papers do and do not show about "together is better":**

- Mishra and Saripalli say so and show it with **one picture**: LiDAR points fall better on the board. The deviations they give (0.0862°, 0.0117°, 0.0589°; 1.7, 1.3, 2.7 mm) are the spread of the three rows of their table, checked by us. They are not the uncertainty of the joint result.
- Multical states that pairs one by one "may not be accurate enough". It compares itself with Kalibr on a camera and an IMU, where it is about equal, not with pairs that include a LiDAR.
- So the gain is plausible and **not proven** in what we could read.

**Which program could stand beside ours as a reference?** Multical has the clearest licence of those with a LiDAR, but needs several AprilGrids. iKalibr needs none, but its licence text first has to be cleared up.
Running either, on the PC only, needs the managing session's word. Nothing is copied from any of them: GPL or unlicensed code not at all, and from permissive code we would still write our own and name the source.

**Not read:** the review of such methods (PMC12431046), the two-step method (IEEE 10113826) and the LVI-ExC paper. Their sites refused or were down.

## 2. What it would be in mscal

### The loop

LiDAR to IMU, camera to IMU and camera to LiDAR form a triangle: two sides give the third. With all three measured there are six numbers too many (three angles, three distances), and one more for time if all offsets come from the same moving recording.

- **The loop says that something does not fit, not which side is wrong.**
- **A loop that closes is no proof.** An error that two sides share can cancel. A focal length that is too long can move both camera pairs the same way.

### What our three results say about their own error today

| Pair | Stated by the program | Good enough to weigh with? |
|---|---|---|
| Camera + IMU, today's method | One number, the largest for the place, from an unweighted fit. Nothing for the angles or the time | No |
| Camera + IMU, "gyro attitude" | Angles, place, time; "2 to 3 times too small on simulated recordings" | **No.** On the rig it states 0.3 to 0.5 mm (both recordings solved together), while the two recordings of 2026-12-23 differ by about 5 mm and earlier ones by up to 23 mm |
| LiDAR + IMU | One number, the largest for the place. Nothing for the angles or the time | No |
| LiDAR + camera, boards | The largest for the angles and for the place; "optimistic" | No. KI-2: a small stated error beside 16.6 cm from the reference |
| LiDAR + camera, picture points version 2 | Research; checks by halves | No |

**So the weights have to be measured,** from the spread between repeated recordings with the mounting untouched, for each pair and direction. Three recordings give a spread only very roughly: the true one can be half as large or several times larger. And no spread shows an error that all recordings share.
Requirement 4.12.13 stays: such a number may weigh, it never decides whether a result passes.

### Level A, loose: the three results joined

- Two mountings are looked for, LiDAR to IMU and camera to IMU. The third follows from them. Each measured pair pulls with its weight, taken from the measured spread.
- **Needs:** three passed results with one mounting. They may come from different recordings.
- **Time offsets are not joined across recordings.** On the rig the camera's was -13 ms in one and -22 ms in the other recording of 2026-12-23. A standing recording gives none.
- **Small work:** a few hundred lines, no new library (*our estimate*). **First the loop is looked at, then it is joined:** open by more than 1° or 4 cm, and there is **no** joint result, only the message that the three do not fit. The limits are fixed, not calculated from uncertainties. The join itself would hide such an error, because it spreads it over
  the three sides. The result also shows how far each pair was moved.

### Level B, tight: one motion, all measurements

One path of the rig; the board corners, the IMU's samples and the LiDAR's points all pull on it at once, with both mountings, both time offsets, IMU biases and gravity.

| Already here | What it could carry | What is missing |
|---|---|---|
| Refinement of camera + IMU (`camera_imu/vi_refine.cpp`, Ceres) | **The best base:** orientation, place and speed of the rig at every picture, corners, IMU between pictures, biases, gravity, time | The LiDAR. It also needs a good start: on the rig's second recording of 2026-12-22 it went 19 to 41 cm wrong from the start that today's method gave it |
| "Gyro attitude" (`camera_imu/gyro_attitude.cpp`) | **The start:** one turning from the gyro, to which the LiDAR's turning can be fitted like the camera's. It did not break down on that recording | It works in steps, so by itself it is no joint solve |
| LiDAR + IMU step (`lidar_imu/`) | LiDAR path, scans corrected for motion, flat pieces of the surroundings | Its path can be lost unnoticed (KI-38) and was once 1.8 % short (KI-4). To be cured first |
| Picture points version 2 (`research/lidar_camera/`) | A direct tie between picture and LiDAR | Research, standing places only, not shown on real data |
| Board planes (`lidar_camera/`) | The same tie from boards; the easiest to add | Needs three boards in one picture, standing |

- **A tight solve needs a stretch in which all three work at once.** From separate recordings it shares only the fixed mounting, and is then little more than level A with better weights.
- **Points at the time of the picture or a smooth curve?** Multical and iKalibr use a curve (B-spline), which gives every LiDAR point its own time. We would begin with what we have, poses at the pictures joined by the IMU, because the scans are already corrected for motion. A curve is the way out if that proves too coarse.
- **Large work,** many times level A, and it needs a scene with all three sensors to be tested at all.

### Where it would sit

| Layer | |
|---|---|
| algorithms | A kind of its own (three sensors) with its own validator. Shares the estimators of `camera_imu/` and `lidar_imu/`, whose behaviour stays as it is. OpenCV and Ceres stay inside |
| model, store | A slot of its own (kind + sensors) and a versioned result with two mountings; the third is worked out, never stored as measured. Sealed runs of the pairs are named as inputs, never edited |
| engine | Level A reads three results; the check of the loop is there already for it. The page draws, it does not calculate |
| build | Ceres is optional today. Level A must do without it; level B may need it and must say so when it is missing |

**Candidate only,** as every LiDAR result (owner, 2026-12-11). A joint result never takes the place of the camera + IMU result and never makes it a candidate. No method is removed. Rule 8 of [direction.md](../direction.md) holds: nothing here goes on
the simple page or into the program before the owner says so.

## 3. What it would improve on the rig, and what not

**There is no recording of the rig with its LiDAR.** Everything about the two LiDAR pairs on the rig is an expectation.

| Pair | Angles | Place | Time | Weak where |
|---|---|---|---|---|
| Camera + IMU | *Rig:* halves 0.1 to 0.4° | *Rig:* gyro attitude about 5 mm between two recordings of one day. **Along the view +61 or +97 mm,** by the camera calibration used (2424 or 2378 px) | *Rig:* halves within 1 ms | **Place along the view.** A lead, no decision: the accelerometer finds about 2389 px on both recordings, with the place at +86 mm. Also: board lost when turning fast |
| LiDAR + IMU | *Synthetic:* 0.007°. *Public:* 0.13° and 0.24° | *Synthetic:* 2 mm. *Public:* 17 and 22 mm, both runs **failed** their checks | *Synthetic:* 0.3 ms | Place, when turned too little; LiDAR path |
| LiDAR + camera, boards | *Synthetic:* 0.16°. *Public:* 1.72° mean | *Synthetic:* 6 mm. *Public:* 16.6 cm mean, boards all at 5 to 8 m | None, standing | Place, when all boards are equally far |
| LiDAR + camera, picture points version 2 | *Synthetic, OS1:* 0.01 to 0.04°. *Public:* 0.15 and 0.21° | *Synthetic, OS1:* 3 to 8 mm. *Public:* 4.5 and 15.6 cm, driving | None, standing | An error of 0.02° / 0.5 cm in the LiDAR's own motion spoils it |

Synthetic and public numbers are far apart in every row. The rig will lie somewhere between.

### What the other two pairs can add to the camera's place from the IMU

The way round: camera's place = LiDAR's place in the IMU's axes + camera's place seen from the LiDAR, turned into the IMU's axes. Its error is made of both places' errors, and the LiDAR + IMU angle error times the distance from camera to LiDAR
(*calculated:* 0.3° at 30 cm is 1.6 mm, 1° is 5 mm; the 30 cm are *assumed*). So the places count, not the angles.

*Calculated*, independent errors, best weights, 10 mm (*assumed*) for the direct way:

| LiDAR + IMU | LiDAR + camera | The way round | All together |
|---|---|---|---|
| 17 mm (as *public*) | 8 mm (as *synthetic*) | 19 mm | 8.8 mm |
| 17 mm | 45 mm (as the better *public* one) | 48 mm | 9.8 mm |
| 10 mm | 5 mm | 11 mm | 7.5 mm |
| 5 mm | 5 mm | 7 mm | 5.8 mm |

**To gain a fifth, the way round may be at most 1.33 times as uncertain as the direct one.** With what is public today it is not. The two other pairs gain more by the same sum: a weak LiDAR + camera place is held by the other two.

**Along the view it is different.** There the uncertainty is not chance but the focal length: 36 mm for 2 %. The LiDAR's distances do not depend on the lens. With near **and** far things in view, a wrong focal length and a wrong place look different, so the focal length could be one more unknown.
That is a matter of LiDAR + camera. If it works, the focal length is corrected and camera + IMU is calculated again as a pair; **it is no reason to build A or B.**
Two things may spoil it: the LiDAR + camera place may be dragged by the same focal length, and then the loop closes on a wrong answer; and a good camera calibration (step 1) would solve it with less work.

### Two simulations, with their rules written before. S1 has been run, S2 has not

**S1. Can the LiDAR settle the focal length?** The synthetic scene of ADR-0010, the rig's camera, OS1 with 32, 64 and 128 lines, ten standing places, seeds 101 to 110, focal length given 2 % too long. Picture points version 2 with the focal length held and with it as one more unknown;
each without added LiDAR motion error and with 0.02° / 0.5 cm.
- *Passed,* for each LiDAR by itself: with the focal length unknown and no added error, at least 8 of 10 have the place along the view within 10 mm **and** the focal length within 0.3 %. (0.3 % is 7 px, and 7.5 mm at a board 2.5 m away, *calculated*.)
- With the added error the same counts are reported. Under 8 of 10 the sentence is "only if the LiDAR's motion is better than 0.02° / 0.5 cm".
- *Reported:* how far a held, wrong focal length drags the place. If by more than 10 mm, the loop must not be used to judge the focal length.
- *Missed:* the focal length stays a matter for step 1.

**Result of S1 (added 2026-12-24, *synthetic*, [tables](../../research/lidar_camera/RESULTS_FOCAL.md)): passed, for all three LiDARs.** The rule above is as it was before the run.
- With the focal length unknown and no added error 10 of 10 recordings each meet both limits: the focal length within 0.03 %, the place along the view within 5 mm.
- With 0.02° / 0.5 cm added it is 8, 7 and 7 of 10 for 32, 64 and 128 lines. So for 64 and 128 lines: only if the LiDAR's motion is better than 0.02° / 0.5 cm.
- Held 2 % too long, the focal length drags the place by 76 cm in this scene. **So the loop must not be used to judge the focal length.**
- The scene is an easy one: right principal point, no distortion, no blur, near and far things. It shows that it is possible, not that the rig will do it.

**S2. Is tight better than loose?** Only after stage 4 below. One scene with board, walls, all three sensors, all raw data; seeds 1 to 10; clean, with the rig's losses by blur, and with uneven times. Compared on the same data: each pair alone, A, B.
- *Passed:* clean and with losses, the middle error of the camera's place is at least 30 % smaller with B than with the better of A and the pair alone; no other quantity is worse by more than 10 %; **no** result off by more than 1° or 2 cm is accepted in any of the 30 runs.
- *Missed:* B is not built.

### What no joint solve can give

- **Motion that was not made.** Driving on a flat floor: the height between the IMU and the others, and yaw only with much braking and curves (ADR-0009). Turning about one axis: nothing about the angle around it.
- **Proof that it is right.** Three results that fit each other can share an error. A ruler, the drawing or a reference is still needed. The drawing's IMU place is inferred and not confirmed by the owner.
- **A time offset for another recording.** It holds for the recording it was found in, as long as the clocks are not steady.
- **Good data from bad:** blurred pictures, IMU gaps, a bent board, a lost LiDAR path.

## 4. One session on the rig that serves all three

**One session, the mounting untouched, best one bag, with two parts that are cut apart afterwards.** They have to be cut: the checks take the *mean* turning and compare the two *halves*, so standing time in a turning recording makes both fail.

**Relation to the recording already asked for:** part A *is* that recording (10 places, 10 s each, back to place 1), unchanged. Part B is new and takes about three minutes more. If only part A is made, it still serves its purpose. **For the joint question both parts are needed three times,** because the weights come from how well each pair repeats; the first part A is the recording already asked for.

**Before**
1. Camera, LiDAR and IMU screwed tight; nothing is touched, refocused or loosened until the end. The camera calibration (step 1) belongs to this lens setting.
2. Camera at 1920x1200, 20 Hz, short fixed exposure, much light. LiDAR: write down model and lines; it must send the time and the ring of every point.
   *Added:* set the Ouster to a profile **with signal**. With `RNG15_RFL8_NIR8` the intensity of every point comes out as 0 ([recording guide](../guide/rig-recording.md#a-bag-with-a-lidar)). Picture points do not use it, but the comparison with picture brightness (NID) has nothing to work with then.
3. The board fixed 2.5 m from where part B is done; walls, corners and some things nearer than 10 m around.
4. **IMU stamps.** Without satellites they stand still. Start where the IMU has had satellite time if possible; if not, say so. Part A does not mind, the time offsets of part B do.

**Part A, standing (about 5 minutes)**
5. Stand still for 10 s. Move on to the next place, up to about 0.8 m to the side, and turn the rig a little about more than one axis. Ten places. Ground and near things in the picture.
6. Go back to place 1, as nearly as it goes, and stand another 10 s.

**Part B, turning (about 2.5 minutes)**
7. Stand in front of the board, still for 5 s, so that the cut is easy to find.
8. Two minutes of the turning in [the guide](../guide/collect.md#how-to-turn-the-rig-in-step-2): 10 s circling with the whole board in view, 7 s tilting sideways with a push forward and back, and again. No standing in between. Nobody walks close around the LiDAR.
9. Still for 5 s. Stop.

**For the joint question: A and B twice more each,** the mounting still untouched, the places of A not the same ones. Three are the least from which a spread can be told, and it is a rough one. About 25 minutes in all instead of 8. With one of each, the three pairs and the loop can still be looked at.

| Pair | From | |
|---|---|---|
| Camera + IMU | B | as step 2 |
| LiDAR + IMU | B | the same turning; walls and corners instead of the board |
| LiDAR + camera | A | picture points. The board method needs three boards in one picture; without them the rig's drawing is the only thing from outside |

**What stands in the way today**

- **mscal cannot listen to a LiDAR live.** *Changed:* when this note was written it could not read one from a ROS 2 bag either. Since 54053d7 `rosbag2_camera_imu.py --lidar` does, tested on synthetic bags and on another Ouster's recording, not on the rig's.
- **All three streams on the Jetson at once are not tested.** *Calculated:* pictures 46 MB/s (one byte a pixel); LiDAR 16, 31 or 63 MB/s for 32, 64 or 128 lines (1024 columns, 10 Hz, 48 bytes a point, *assumed*). Eight minutes are about 30 to 52 GB, 25 minutes 93 to 164 GB. A short trial of 30 s first, looked at for losses.
- **The turning of step 8 has not been tried on the rig,** and whether it also satisfies the LiDAR + IMU step's checks is not known.
- ***Added:* do not rely on part B for LiDAR + IMU yet.** On one simulated recording of that turning the step passed every check and was 9 cm off (KI-52). For camera + IMU this changes nothing.

## 5. Public data with all three sensors

Nothing was downloaded. "Loop by construction": the third side was worked out from the other two, so the published numbers always close and say nothing about it.

| | Sensors | Licence as stated | Size | Its reference | What it could decide |
|---|---|---|---|---|---|
| **Hilti 2021, two recordings, already on the PC** | Ouster OS0-64, Livox, five cameras, three IMUs; carried | CC BY-NC-SA 3.0 | 14 GB here | One file from the provider, one place per sensor, so **by construction**; method and accuracy not stated | Whether our three pairs fit **each other** on real data. LiDAR + IMU was tried on it (0.13°, 17 mm off, failed: turned too little). No board known, moving nearly all the time: LiDAR + camera is hard |
| [Oxford Spires](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset), calibration folder | Hesai QT64, three fisheye cameras 1440x1080 at 20 Hz, IMU 400 Hz; carried | CC BY-NC-SA 4.0 | **38.1 GB** (all: 1.3 TB) | Camera + IMU by Kalibr, camera + LiDAR by DiffCal with a checkerboard, from recordings of different days. LiDAR + IMU **by construction.** No accuracy stated | **The best new one:** real calibration recordings. Two pairs against a reference. Which sensors each recording holds was not visible |
| [FusionPortable](https://fusionportable.github.io/dataset/fusionportable/) | **Ouster OS1-128**, two cameras 1024x768 at 20 Hz, STIM300; carried among others | **Not stated** | Not stated | Kalibr; checkerboard; LiDAR + IMU not stated. No accuracy | Nearest to the rig, with calibration recordings. Not before the licence is known |
| [Hilti 2022](https://hilti-challenge.com/dataset-2022.html) | Hesai XT-32, five cameras (0.4 MP), IMU; carried | CC BY-NC-SA 3.0 | 327 GB; calibration bags not stated | Drawing and calibration file; accuracy not stated | A 32-line case with a board recording |
| [Newer College, multi-camera](https://ori-drs.github.io/newer-college-dataset/) | Ouster OS0-128, four cameras, two IMUs; carried | CC BY-NC-SA 4.0 | Not stated | Camera + IMU by Kalibr; the rest not stated | One pair only |
| [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) | Two OS1-16, two cameras, IMU; drone | CC BY-NC-SA 4.0 | 120 GB | Camera + IMU; LiDAR not documented | Little: 16 lines |
| [TIERS](https://github.com/TIERS/tiers-lidars-dataset) | OS1-64, OS1-128 and others; no camera + IMU calibration | MIT, "for academic purpose" | over 600 GB | LiDAR to LiDAR only | Nothing for this question |

**No public set was found whose three sides were measured independently and with a stated accuracy.** So public data can refute a joint solve, not prove it. The proof has to come from a scene with a known answer and from the rig with ruler and drawing.
All but TIERS and FusionPortable are non-commercial: internal evaluation only, never in the repository.

## 6. Recommendation

**Go in stages, and stop where a stage does not pass.** Level A only if the measured errors make it worth it, level B only if a simulation shows a gain. Limits are not changed after a run.

| Stage | What | Passed when | If not |
|---|---|---|---|
| **0** | The check of the loop. Information, never a verdict. *Added:* built (e365e63, 7522246), *synthetic* tests only (KI-49) | On made-up results with a known answer it closes to rounding; a turn of 1° or a shift of 2 cm put into any one side comes out as that size; its text says that it does not know which side is wrong | Not shown |
| **1** | Reading a LiDAR from a ROS 2 bag (**needed anyway**, a task of its own). *Added:* built (54053d7) | A synthetic bag with all three goes in and comes out with every point, ring and time unchanged | No rig data can be used |
| **2** | The session of section 4, A and B three times each; each pair by itself, by its own checks. The seven steps for part A stay as they are (`research/lidar_camera/RESULTS_WITNESS.md`) | All three pairs pass their own checks; part B three times within 1° and 2 cm for camera + IMU, 1° and 3 cm for LiDAR + IMU (the limits of their halves); part A three times within 0.3° and 5 cm (the limit of its halves) | Mend that pair. **No joint solve covers a pair that fails** |
| **3** | Read the loop and the spreads | The loop closes within 1° (chosen) and 4 cm (*calculated* from 2 and 3 cm for the two pairs with the IMU and an *assumed* 2 cm for the third), **and** the way round is at most 3 times as uncertain as the direct way in at least one direction. The factor is coarse on purpose: three recordings do not tell 1.33 from 2. With fewer than three of each part: "not known", and no level A | Stay with three pairs and the check of the loop |
| **4** | Level A, as a candidate | *Synthetic*, 20 seeds, known answer: with the spreads of stage 3 put in, the middle error of the camera's place at least 20 % smaller than the pair alone; one side wrong by 2° or by 8 cm gives **no** joint result in all 20 (well above the limits of 1° and 4 cm, so that chance does not decide) | Not built in |
| **5** | S2, then level B | The rule of S2; then on the rig: no worse than A in predicting the accelerometer on a recording it has not seen | A stays |

- **S1 stands beside these stages** and has been run (section 3). It decides about the focal length and not about A or B.
- **What the rig can show in stage 5 is limited.** That prediction sees 20 to 40 mm, mostly not 10 mm (*rig*, 2026-12-23). It can refute a joint solve, not prove a gain of a few millimetres. The proof of the gain is synthetic, and the report has to say so.
- **What would change this order:** if stage 2 finds the loop open by several centimetres while every pair passes, finding the wrong pair comes first and everything else waits.

**For the owner to decide, later and not now:** whether part B is added to the standing recording, whether both are made three times, and whether three boards can be set up once. *Changed:* the ROS 2 LiDAR converter and S1, which this note left to the managing session, are done.

## Alternatives

- **Build the tight solve now.** No: nothing to test it on, large, and its base goes wrong from a bad start on one of the rig's recordings.
- **Take over Multical or iKalibr.** No: ROS 1 programs with their own workflow, one licence is not clear, and mscal writes its own. As a reference beside ours, possibly.
- **Join the three with the errors stated today.** No: they are too small, so the pair that flatters itself most would win.
- **Only two pairs, the third worked out.** What anyone can do today, and right if one pair is poor. But then nothing notices an error.

## Not done and not known

- Apart from S1 nothing was run, so every gain here is *calculated* or the authors'.
- How well a standing OS1 sees its own motion between places, on which picture points hang; the distance between the rig's LiDAR and camera; whether the Jetson can record all three.
- The accuracy of LVI-ExC and of the two-step method, and what the review says about joint against pairwise.
- The size of single recordings of Oxford Spires and FusionPortable, and FusionPortable's licence.
- [datasets.md](../datasets.md) looked for data for another question (boards, KI-2 and KI-3) and stays as it is.
