# Known issues (open)

An issue stays here until its cause is found and fixed. "Could not reproduce" does not close one.

## Review 2026-12-11: what the existing data can still investigate

Data on the development PC: EuRoC, TUM-VI 512/1024 (with Kalibr references), five KITTI raw calibration drives
(with KITTI's references, which differ between days), Hilti 2021 UZH run 2 (Vicon prism) and LAB_Survey_2 (published
IMU ground truth). Not available: real rig recordings, near-and-far board scenes, the Koide set (download refused).

| Issue | Investigable with existing data? | What | Status |
|---|---|---|---|
| KI-4 odometry scale | **Yes** | LAB_Survey_2 ground truth had never been used | Corrected 2026-12-15: 1.8 % short on UZH, no scale error established on LAB (entry below; the 2026-12-11 numbers are withdrawn) |
| KI-3 vertical offset | **Partly** | Nine hypotheses tested on the five drives; the laser index is recoverable from the file order after all | Done 2026-12-15: point_to_plane is off, not the reference; source not found (entry below) |
| KI-2 one-depth boards | **Partly** | Layout metrics on synthetic scenes with a known answer | Done 2026-12-15: none is usable as a check, the spread of board distances least of all (entry below). The gain is reported as an Advisory figure since 2026-12-16; the accuracy problem stays open |
| KI-7 limitation (one-cell band) | No new question | The band errors are measured (cycle 2); the owner kept the band and the capture window now shows it | Closed for now (owner decision) |
| KI-7 downstream, LiDAR–camera | Yes | Apply the area of use as for camera–IMU | Done 2026-12-11 (addendum 5) |
| TUM-VI 512 camera–IMU (benchmark limitation, not a KI) | **Yes** | The detector finds too few consecutive frames at 512 px; the frames are there to improve detection on | Candidate after the above |

## KI-67 LiDAR + IMU with `odometry_map = surroundings`: an incomplete first scan shifts the time of every pose — open, found 2027-01-01
`surroundings_odometry()` took the middle of the sweep from the points of the first scan and used it for all scans (up to step 1.4.1). A recording that starts in the middle of a sweep has a short first scan, and then every pose was put away from the middle, where the assumed motion is least harmful. The usual way, `last_scans`, does not use this.

*Real, two drives with an OS1-32* whose first scans last 59 and 20 ms instead of 100: time offsets of 14.6 and 28.4 ms where the two IMUs' clocks agree within 1 ms, and a largest step against the gyro of 1.4 deg. Both were refused, not passed. The second one without its first scan, same program: 3.7 ms and 0.66 deg.
*Mended in step 1.4.2* (2027-01-01): the middle is the median of up to nine scans spread over the recording. *Synthetic:* with the first scan cut to 20 or 59 ms the result stays within 0.4 mm of the whole recording's, up to 9.4 mm before; whole recordings and the usual way come out as before.
*Real,* the two drives with the program of round 2 and this change: 4.7 and 3.6 ms.
**Still open by its own rule:** on one of the two the gyro check still refuses a good path, for a step of 1.25° at a bump. That is most likely another matter, the motion within a sweep, and was not followed further.
Also: after a first scan of 20 ms the largest step against the gyro was 2° in two right results of eight; the row only speaks here.
Numbers: [RESULTS_SWEEP_MIDDLE.md](../research/lidar_imu/RESULTS_SWEEP_MIDDLE.md), [RESULTS_JUDGE_ROUND_2.md](../research/lidar_imu/RESULTS_JUDGE_ROUND_2.md).

## KI-66 Two imports of the same folder at once: one fails with "is being recorded now", which is not true — open, found 2026-12-31

- **Seen** (command line, program of the branch for KI-65): two `mscal dataset import` of one folder, each into its own workspace, started at the same moment. One went through, the other ended with "... is being recorded now: import it when the recording has finished
  [dataset.recording]". Nobody was recording. Seen twice in one batch of 30 trial runs.
- **Meanwhile:** import it again; one after the other works. Nothing wrong is stored.
- **Cause not looked into.** Reading the message, the import takes a lock of its own on the folder for a recorder's. No fix yet.

## KI-65 LiDAR + IMU with `odometry_map = surroundings`: outdoors with 32 lines not one scan is placed, even when nothing moves — open, found 2026-12-31

- **Meanwhile:** the run says "only 0 registered scan pairs (need >= 50)" and gives no result, so nothing wrong comes out. The usual way (`last_scans`) does place the scans of such a recording.
- **Seen** (*real recordings*, a four-wheeled robot of the owner's in an open place outdoors, OS1-32 at 10 Hz, program of 958e645; not in the repository): five of five recordings of 21 to 225 s, 0 pairs each. In four the robot drives and stands,
  **in the fifth it stands still from beginning to end:** 0 of 215 scans, where `last_scans` places 212. So it is not quick turning, and not [KI-52](#ki-52-lidar--imu-with-quick-turning-a-result-can-pass-every-check-and-be-centimetres-off--open-found-2026-12-24-counted-2026-12-25).
- **Cause, from the code and a count** (the prediction was written before the count; *real recordings*, the map's cells rebuilt in a script): a scan counts as placed when 30 % of its points lie on a flat cell. As long as none has been placed the map starts again
  with the newest scan, so that a bad first scan does no harm. It then never holds more than one scan. One scan of 32 lines fills too few cells with the 10 points they need, so the next one is not placed either, and so on to the end:

  | Scans in the map | 1 | 3 | 5 | 10 | 100 |
  |---|---|---|---|---|---|
  | Points on a flat cell, standing recording, middle | 17 % | 30 % | 39 % | 45 % | 51 % |

  In the first seconds of the other four it is 18 to 22 % with one scan and 45 to 54 % with ten. The map would do; it is never let grow. The passes after it keep the failures, as they should.
- **Not shown:** that a mended start gives a right result on these recordings; they have quick turns too (KI-52). The mechanism was counted in the script, not traced inside the program. The simulated room of KI-52's trials, with 32 lines too, did not have the
  fault: walls are near there.
- **Work on it, NOT in this program** (2026-12-31; the code is only on the branch `work/lidar-imu-open-place`, which is kept; rules and results in `research/lidar_imu/`). Each rule was written before its change; no limit was lowered. This program still behaves as told above.
  - *The start* (`OPEN_PLACE.md`, `RESULTS_OPEN_PLACE.md`): until a scan has been placed the map holds the last ten; once ten have been placed, the ones before the first placed scan are matched again, backwards. *Synthetic*, an open place with 32 lines: 0 of 75 scans before, 75 of 75 after, within 0.11 cm.
    *Real*, the standing recording: 215 of 215 within 0.4 cm. In a room the path is the same to the last digit.
  - *Fast turns and drift* (`FAST_TURNS.md`, `RESULTS_FAST_TURNS.md`): the first pass compared each scan with one other scan only and not one of 297 pairs traced was good (*real*), so the later passes started from "no motion"; there it falls back on the last ten placed scans. And a map of every scan pulls the path towards standing still,
    because scans from one spot carry the same rings; there a scan joins only after 0.35 m or 12°. *Real*, the two recordings it was made on: all 954 and all 2249 scans placed, the heading 0.15° and 0.53° off the gyro after 1175° and 1430° of turning.
  - *A placed scan need not be right.* On flat ground a scan fits whichever way it is turned. *Synthetic:* with only the start mended a turn on the spot came out 104° wrong with every scan placed; *real:* a slow drive 3.7° off the gyro and 13 % too short, every scan placed. So a check against the gyro was built (`GYRO_CHECK.md`, KI-38).
- **Judged 2026-12-31: it does not land** (`JUDGE_OPEN_PLACE.md`, `RESULTS_JUDGE_OPEN_PLACE.md`). No wrong result passed. *Synthetic:* one of 300 false scans was placed; falling back on the last ten scans is the cause. *Real:* of two recordings never used before one is right throughout (1202 of 1202 scans, 0.7 cm
  off in the 5.58 m between its two standing places); in the other the path is lost at 141 s, where a fast turn reverses (+62 to -63°/s). In one of the two it was made on, the path tilts by 1.5° as the robot drives off: the "0.53°" above is the heading only and did not show it, the check against the gyro did.
- **Round 2, first piece, 2027-01-01: the tilt at the drive-off** (`DRIVE_OFF_TILT.md`, `RESULTS_DRIVE_OFF_TILT.md`; only on `work/lidar-imu-open-place-2`, which is kept). A cell with one ring in it has a plane that leans towards the LiDAR; such cells now pull less. *Real*, 085837: 1.4 to 1.5° that stayed before, 0.15° on average after,
  two of 300 scans over the rule's 0.3° (0.35° at most), so its line is missed by that much. The other drives and a simulated room are as good as before.
- **Second piece, 2027-01-01: false scans** (`FALSE_SCAN.md`, `RESULTS_FALSE_SCAN.md`; only on `work/lidar-imu-open-place-2`, which is kept). A scan that fits only far from where the motion puts it (10°, 0.5 m) is refused. *Synthetic:* the judge's missed scan is found; with every tenth scan false none of 672 is placed and no true one is lost.
  In covered stretches two of 180 still got in; after one more step none of 360 on new seeds. Real drives are the same to the last digit written. Still so: after a covered stretch of 1.5 s most scans are lost, and the run is refused.
- **Third piece, 2027-01-01: the fast reversal** (`FAST_REVERSAL.md`, `RESULTS_FAST_REVERSAL.md`; only on `work/lidar-imu-open-place-2`, which is kept). *Real*, 083557: 1726 of 1726 scans placed, 1416 before, the gyro check inside its limits. The change was made on this recording and the loss hung by a hair, so only unseen recordings can confirm it. A fault of the second piece was mended on the way:
  a false first scan could shut out all others.
- **Not mended there:** a recording that begins while the robot drives and turns can lose scans or give no result at all (*real*, 2 of 6 cuts of 083557). Meanwhile: begin standing. Nothing wrong comes out of the cases without a result.
- **Judged 2027-01-01: it does not land** (`JUDGE_ROUND_2.md`, `RESULTS_JUDGE_ROUND_2.md`). No wrong result passed. *Synthetic*, new seeds: everything holds. *Real*, two drives never used before: every scan but one of 7779 is placed, but the heading is 0.9 and 1.0° over its line in 10 s. Both begin with an incomplete scan, and that brought out [KI-67](#ki-67-lidar--imu-with-odometry_map--surroundings-an-incomplete-first-scan-shifts-the-time-of-every-pose--open-found-2027-01-01); part of the miss was the judging tool's.
- **Next:** another judge with real recordings not seen before, with KI-67 mended.

## KI-64 A thermal camera's 16-bit pictures show no board in the live path and the capture window — open, found 2026-12-31

- **Cause:** 16-bit values are made 8-bit by a division by 256 (`src/data/src/pixel_format.cpp`, `to_8bit`). A thermal camera often gives hundredths of a kelvin: 3 K between a board's squares are 300 steps, and one grey level after it.
- **Evidence (synthetic):** made-up 160 x 120 pictures of a checkerboard with 3 K, divided by 256 beforehand: step 1 found no board in 8 of 8 recordings; with a stretch it found it. A recording with the 16-bit pictures
  themselves, read by the program: no board either (`tests/e2e/test_convert_rosbag2.py`). The live path and the capture window were not run with such pictures; that they do the same is read from the code.
- **Way out today, for bags only:** `rosbag2_camera_imu.py --stretch TOPIC` (1.7) writes each picture in 8 bit by a straight line of its own.
- **Open:** the same stretch, stated with the recording, for the live view, the capture window and recordings made by mscal itself. Which board such a camera needs: `docs/evidence/thermal_intrinsics.md`.

## KI-63 Step 1 passes a focal length that is wrong, by about 6 % on a public recording, and states a far too small error — open, found 2026-12-25

- **Who is touched:** every camera calibration, and through it step 2, which takes the focal length as exact and does not notice either ([KI-59](#ki-59-camera--imu-a-focal-length-1--wrong-puts-the-camera-centimetres-off-and-no-check-notices-it--open-counted-2026-12-25)).
- **Seen, two cases with two different causes** (program 2b8044b, dataset replay):

  | Recording | Result | Verdict of step 1 | What speaks against it |
  |---|---|---|---|
  | EuRoC `cam_checkerboard`, right camera | **485.8 px** | **passed**, held-out error 0.13 px | 459.7 px with the AprilGrid, 458.9 published (Basalt) |
  | Rig, checkerboard 12-24 | 2401 to 2408 px (fx and fy averaged), by how many pictures it uses | passed | with its worst fitting pictures left in: 2386 to 2391; AprilGrid of 12-23: 2380 to 2384 |

- **Cause on EuRoC: a missing distortion term (k3).** With the setting `estimate_k3` on, the same 50 pictures give 462.8 px and the held-out error halves, 0.13 to 0.06 px. More pictures do not help (478.9 px with all 932), leaving out the sideways terms neither (476.6; both by a research solve).
  - **But the better lens then fails** (`distortion_monotonic`), while the wrong one passes. The same with the AprilGrid, on both cameras. (The left camera's checkerboard run with k3 did not start, a fault of my script.)
  - **There is a way out today** (tried 2026-12-25, 18:28, real program): with k3 on and the area of use declared just inside the fold (420 to 440 px instead of the whole picture), three of these k3 results pass every required check. 0.1 to 0.7 % of the picture is lost. So the check is right and stays as it is.
  - That k3 matters on this lens was known ([evidence](evidence/camera_intrinsics.md)). New is that the wrong result passes every check.
- **Cause on the rig: which pictures count, not k3** (k3 moves the focal length by less than 1 px on all three recordings).
  - The program leaves out pictures that fit more than 3 times worse than the middle one. Here that is 5 %, mostly between 164 and 189 s. ~~There the rig moved twice as fast.~~ (wrong, see the correction) **They move the focal length by 10 to 20 px** (research solve; on the program's own pictures it gives the program's result to 0.1 px).
  - Which of the two values is right is not known. An honest error is about ±10 px (blocks of 10 s); the rig stated 0.09 %, 2 px, for its 2410 px.
  - On the AprilGrid recordings the same rule moves less than 1 px.
  - **Corrected 2026-12-25, 18:25: they are the steepest views of the board, not fast ones.** Below 20 degrees of tilt at most 1 % is left out, beyond 25 degrees 34 to 45 %. In the picture they move more slowly than the rest (47 against 155 px/s), and the misfit does not grow with speed. In two of the five stretches there are other pictures of nearly the same pose, seconds away: they show the same misfit pattern (0.95 alike), about half as large. For the other three there are none to compare. So at least a good part of it is no chance error: the program's model (flat board, this lens) does not fit steep views, and the rule then leaves them out, though they say much about the focal length.
  - **The checkerboard is probably not flat** (*calculated from pictures, not measured by ruler*). Solved for on its own, the shape comes out much alike on 12-11 and 12-24. At the edges, out of the plane: 0.8 and 1.2 mm along x, 0.5 and 0.8 mm the other way along y, and a twist of 1.3 and 1.1 mm at the corners; in the plane 0.35 mm shorter in x and longer in y. Both days used the same camera, so an error of the lens model could take part in this. With the shape, the steep views of 12-11 fit much better (0.46 to 0.61 px, then 0.24); on 12-24 about half of their misfit stays, not explained. The program's own check already says much the same on 12-24 (-1.0 ± 0.5 and +0.6 ± 0.5 mm, twist +0.8 mm) and stays quiet, because its limit is 3 mm; [KI-23](#ki-23-a-bent-board-gives-a-wrong-focal-length--a-check-says-so-since-2026-12-23-open-until-the-ruler-found-2026-12-22) had it as probably twisted by about 1 mm.
  - **The shape does not settle the focal length.** With it, 12-11 gives 2403 ± 6 px and 12-24 2375 ± 5; without it 2427 and 2388. The two days stay about 28 px apart, not explained. On 12-11 the program left out only 3 of 162 pictures, so the rule is not the reason for its 2424 px.
  - **Measured 2026-12-31: the AprilGrid is a trapezoid,** 2 mm wider at the bottom than at the top (owner, ruler). It moves the middle of the picture by about 40 px, 20 px for each millimetre, and accounts for the 0.2 % between fx and fy on that board if the pixels are square. **It does not explain the focal length:** the gap to the checkerboard stays. Research solve: [result](evidence/aprilgrid_measured_result.md).
  - **Measured the same evening: the checkerboard is 478 x 420 mm** instead of 480 x 420. That accounts for the 0.27 % between fx and fy within the ruler's reading; the calibration in use would move by 3 px (fy by 8). **The two boards stay 33 px apart (12-24; 44 px with the recording of 12-11).** Leaving out the worst fitting pictures still moves 16 px, as before; which 36 of the others the program takes moves 5 px (10 before). Slant and flatness are not measured. Research solve: [result](evidence/checkerboard_measured_result.md).
  - **With the bend solved as well (2026-12-31), the gap fell with the program's pictures from 33 to 3 px (12-24) and from 44 to 11 px (12-11), for a wrong reason.** With all pictures of 12-24 it only changed sign (+12 to -12), and by its rule the trial was open. The pictures asked for a checkerboard that is hollow by about 1 mm along its long side. **The owner's straight edge says the opposite (2027-01-01): its two short edges lie a little behind the middle.** So by its rule the bend is refuted, and what the pictures show is something else, not known. (Made up one at a time the same day, a lens error by place of second to fourth order, the refining window and an uneven print of third order each fail to look like it, *calculated* on 12-24: [result](evidence/bend_place_result.md). A mixture, blur, other forms, or a board bent otherwise in the recordings is not excluded.) The gaps stand unexplained. A real bend that way makes the focal length too short, *calculated* 19 to 27 px for each millimetre; its size is not known. "Probably not flat" above holds, but not the shape given there. Research solve: [result](evidence/board_bend_result.md).
- **Against Kalibr on the owner's recording of 2026-04-24** (another camera, AprilGrid; 2027-01-01, *reference-tool comparison*): step 1 gives 1584 px, Kalibr 1595 on the same recording; **by its rule they differ** (0.69 %). A second recording minutes later gives 1595 with step 1. Both step 1 runs pass. By the rule this cannot be laid on the program; the cause is open, and the recording itself gives the focal length only to about 9 px.
  - Seen afterwards, not proven: the board seems bent by nearly 4 mm, and with that solved both recordings give 1654 to 1659 px. Then **both tools are about 4 % short**. k3 plays no part. The only check that fired is `board_shape`, which is advisory. [Result](evidence/kalibr_comparison_result.md).
- **A second point against Kalibr** (the owner's recording of 2021, 640 x 480, AprilGrid, 19 s; 2027-01-01, *reference-tool comparison*): 440.0 against 436.2 px, **open** by its rule (0.86 ± 0.77 %). Step 1 does not pass it: the tilt spread in the weakest direction is 4.87° where 5° is asked. `board_shape` reads
  -0.2 ± 0.5 mm. [Result](evidence/kalibr_camera_imu_result.md), with step 2 beside it.
- **Why no check sees it:** the held-out pictures come from the same recording and share its fault. The stated error takes corners as independent, and the model as right.
- **Tried 2026-12-25, 18:32: a check that solves again** with k3 and with the board's shape free, and warns when the focal length moves by more than 0.4 %. **It missed its rule** (warned on right lenses, silent on wrong ones) and is not proposed: [result](evidence/solve_again_result.md).
- **Raising `max_views` is no cure.** Rig: 141 pictures still give 2407 px; 150 take 3 to 7 minutes. EuRoC's checkerboard with 200 and 400 was not solved within 10 minutes (one thread each, low priority).
- **What the owner can do today for the next step 1 recording:**

  | Do | It rests on |
  |---|---|
  | Record step 1 **twice**, and compare the focal lengths. More than about 10 px apart: record again | *Calculated* (KI-59): 10 px are about 1 cm. It does not catch a fault that both recordings share. Since 2026-12-31 the page and `mscal status` do the comparing, with 0.4 % of the focal length as the limit ([guide](guide/collect.md#step-1-recorded-twice)); it is advice and no check, so this issue stays open |
  | If possible use the AprilGrid once and the checkerboard once | *Measured:* on EuRoC two boards showed the fault. The rig's boards differ by 15 to 25 px today, so a difference there is expected and not explained |
  | **Keep tilting the board steeply, as the recipe asks** (corrected 2026-12-25, 18:25; before: "move slowly to the very end", which had no ground) | *Measured* on 12-24: the steep views decide the focal length |
  | Do not take "passed" or the stated error as proof | *Measured*, the table above |
  | Leave `estimate_k3` off for the rig's lens | *Measured:* no effect there |

- **Ideas for a check, not built and not tested on enough recordings:** solve again with k3, and again with the left-out pictures; if the focal length moves by more than a limit, say so. Both cases above would have shown. An error from blocks of time instead of single corners.

## KI-62 AprilGrid searched as "separated": the corners' error depends on how far the board is rolled in the picture — open, found 2026-12-25

- **Who is touched:** every calibration with an AprilGrid whose corners are searched as separated: the rig's board and TUM-VI's. Not the checkerboard, and not a board searched as not separated (EuRoC).
- **Seen** (*real recordings, stored corners*): how far the corners of a tag lie inside it, middle of all pictures with 24 tags or more, by the angle between the board's edges and the picture's:

  | | 0 to 2° | 25 to 45° | Change |
  |---|---|---|---|
  | TUM-VI `calib-imu1`, `calib-imu3` | -0.07, -0.07 px | 0.26, 0.27 px | **+0.33, +0.34** |
  | Rig 12-16; 12-23 165905, 170211, 170834 | 0.37; 0.38, 0.45, 0.48 | 0.68; 0.62, 0.70, 0.71 | **+0.31; +0.24, +0.25, +0.23** |
  | Rig 12-22, numbers 1, 2, 3 | 0.18, 0.25, 0.42 | 0.50, 0.66; 0.71 (15 to 25°) | **+0.32, +0.41, +0.29** |
  | Rig 12-23 174713; 12-24 203607, 204223 | 0.74; 0.68, 0.60 | 0.82; 0.79, 0.67 | +0.08; +0.11, +0.07 |
  | EuRoC, not separated (the control) | 0.06 | 0.05 | none |

- **Cause** (*read in the code, and it fits the size*): `AprilGridDetector::detect` thins the black with a square of 3 x 3 px. That moves a straight edge by 1 px, but one at 45° by 1.41. Afterwards every corner is pushed out by the same 1.41 px along the tag's diagonal, which is right for straight edges only. Up to 0.41 px stay at 45°, about 0.33 on average between 25 and 45°.
- **Not known:** why the last three recordings show so little of it. Their corners lie furthest inside already when the board is straight.
- **What it costs, as far as seen:** little. With it taken out, the correlation of 203607 goes from 0.797 to 0.801. In step 1 it was not looked at.
- **Not the cause of the rig's corners lying inside:** those 0.2 to 0.7 px are there with a straight board as well (KI-22).
- **Next:** no change yet. A push-out by the tag's own angle would be small, but it moves every AprilGrid corner, so it needs a rule and the benchmark first. Idea 3 of [ADR-0012](adr/0012-own-camera-imu-calibration.md) may take care of it on the way.

## KI-60 Tests only: the gyro of the simulated LiDAR + IMU scene read zero whenever the rig turned slower than 0.5 rad/s — resolved 2026-12-25

- **Where:** `tests/unit/lidar_imu_scene.hpp`. It got the gyro from the change of the attitude over 0.02 ms, and OpenCV's `cv::Rodrigues` gives zero for a turn below 0.00001 rad.
- **How much:** about 6 % of the gyro's rows in the usual scene (*calculated*). A scene that turns slowly has more: 33 % in a new one with the quick circling of step 2, and there also the true path came out 58 mm off.
- **The program is not touched in practice:** it takes the turn between two poses, and there the limit is 0.0006°.
- **What it had made us believe:** that the first estimate of the time offset is 2.9 ms off by itself. With the gyro right it is 0.1 ms off (`docs/evidence/lidar_imu.md`, corrected).
- **Fixed** in the scene with a step of 1 ms. No limit and no expectation of a test was changed.

## KI-59 Camera + IMU: a focal length 1 % wrong puts the camera centimetres off, and no check notices it — open, counted 2026-12-25

- **Who is touched:** every camera + IMU result, by either method. Step 2 takes the focal length from step 1 and holds it.
  That step 1 itself passes a wrong one, by up to 6 %, is [KI-63](#ki-63-step-1-passes-a-focal-length-that-is-wrong-by-about-6--on-a-public-recording-and-states-a-far-too-small-error--open-found-2026-12-25).
- **Seen** (*simulated*, 60 sessions of 120 s from 2.0 to 2.8 m, a focal length 1 % too long, [here](evidence/camera_imu_two_distances.md)):

  | | Camera's place, typical error (RMS): right focal length; 1 % too long | What the checks do |
  |---|---|---|
  | Turning from the gyro (`camera_imu.gyro_attitude`) | 1.5 to 1.6 mm; **22 to 24 mm** | turning, correlation, scale, halves pass in all 60 either way, gravity in the 12 in which it was read |
  | The standard method (`camera_imu.accel_lever_arm`) | 9 to 13 mm; **47 to 54 mm** | its scale moves by 0.01 where 0.03 is allowed; it fails in 58 of 60 already with the right one |

  `residual_rms` is over its limit in this simulation, right or wrong alike: the simulated corners jump more than the rig's. So no simulated session would pass as a whole. What the runs show is that no check tells the wrong focal length from the right one, not that such a recording passes.
- **Why:** seen from one distance, a focal length that is too long and a camera that sits further back give the same pictures. The error is the distance divided by the focal length, about 1 mm per px from 2.5 m with the rig's lens (*calculated, and seen in the rig's recordings*).
- **On the rig:** the three calibrations of step 1 differ by 46 px, so the place along the view is not known better than some centimetres, whatever step 2 says.
- **What there is already:** the method "turning from the gyro" says so in its caution, and has a line without a limit, "Focal length in use, compared with the IMU" (`focal_and_board`), which looks for the focal length and the board's size at once. The standard method has neither.
- **What would show it:** the accelerometer measures the distances too. With the board's size held it finds the 1 % in all 60 sessions, to 2 to 3 px (RMS, *simulated*, research script). On the rig it is weaker, 5 to 7 px, and it takes the accelerometer's own scale and the board's size as right: 0.1 % there is 2.4 px. How well the
  existing line does was not looked at.
- **Proposal, not built:** that comparison as an advisory row beside every camera + IMU result, with its uncertainty. Advisory, because it cannot tell a wrong focal length from a wrong scale of the accelerometer.
- **Until then:** a good step 1 is what protects step 2. Two calibrations of step 1 that differ by more than about 10 px are a reason to record step 1 again (10 px are about 1 cm from 2.5 m, *calculated*).

## KI-58 Camera + IMU, `refine=ceres`: the refinement estimates the IMU's noise too low and so trusts the IMU too much — open, in 0.1.0 and 0.2.0~rc1, found 2026-12-25

- **Who is touched:** only camera + IMU results calculated with the setting `refine` on `ceres`, as with KI-57, and also after the fix of KI-57.
- **Seen** (*synthetic* with noise, 40 s, 200 Hz, 16 runs): how many times too low the estimate is, against the noise put in (1.7e-4 rad/s and 2.0e-3 m/s², per square root of Hz):

  | | Before the fix of KI-57 | After it |
  |---|---|---|
  | Gyro | 5 to 180 times | 8 to 180 times |
  | Accelerometer | 1.1 to 1.7 times | 2 to 12 times |

- **What it costs, as far as seen:** the turning. It gets worse with the fix of KI-57, 0.022° before and 0.031° after (RMS). **That loss belongs here and not to the fix:** with the noise held at the values put in it is 0.022° before and
  0.023° after, and the time shift 0.91 ms before and 0.06 ms after.
- **Real recordings:** not known, as their true noise is not. On two of the rig the accelerometer's estimate fell to a third and a quarter with the fix of KI-57; whether the lower value is nearer to the truth cannot be said.
- **Cause, confirmed in simulation** (`vi_refine.cpp`, the end of every outer pass): the noise is taken from what is left over after the fit, divided by the number of links between pictures. Every picture's attitude, place and speed is free and takes up part of the
  noise, and nothing allows for that. A value that is too low makes the next pass follow the IMU more closely, which leaves over even less.
- **A cure was tried on 2026-12-25** (rule written first, [here](evidence/camera_imu_refine_noise.md)): the leftover compared with what it should be after such a fit, corners, gyro and accelerometer together. *Synthetic*, 32 new sessions:

  | | Today | With the cure | With the true noise |
  |---|---|---|---|
  | Gyro's and accelerometer's noise too low by (middle) | 18.9 and 4.6 times | 1.02 and 1.00 times | 1 |
  | Turning, typical error (RMS) | 0.0195° | 0.0145° | 0.0145° |

- **On real recordings the cure missed its rule and is dropped** (*dataset replay*, second trial the same day; the first one's own code had given up silently there). EuRoC: turning off by 0.119° instead of 0.021°. TUM-VI: the time shift gets worse by 0.05 to 0.10 ms, over the limit on three of four. The place gets no worse on any
  of the five. There the estimate does not settle but jumps from pass to pass; why is not known. The program is unchanged; the change is kept as a patch in `research/camera_imu/`.
- **Open.**

## KI-57 Camera + IMU, `refine=ceres`: the refinement turned every acceleration by the attitude half a sample too early — in 0.1.0 and 0.2.0~rc1, fixed in the next version, found 2026-12-25

- **Who is touched:** only camera + IMU results calculated with the setting `refine` on `ceres`. It is off unless chosen on the command line or among a task's advanced settings; the simple page does not offer it. Today's method without it and the method "turning from the gyro" do not have the fault
  (read in the code: both turn an acceleration by the attitude of its own time).
- **What was wrong** (`vi_refine.cpp`, the pre-integration): between two IMU samples the mean of the two accelerations was used, which belongs to the middle of the interval, but it was turned by the attitude at the start. With an IMU at 100 Hz
  that is 5 ms too early. The refinement made up for it with a wrong lever arm, time shift and accelerometer bias.
- **How much:**

  | Evidence | Before | After |
  |---|---|---|
  | *Synthetic*, no noise, 15 s, 100 Hz | 12.9 mm, -0.54 ms, bias 0.043 m/s² off | 0.13 mm, 0.00 ms, 0.0003 m/s² off |
  | *Synthetic* with noise, 40 s, 200 Hz, 16 runs, typical (RMS) | 0.022°, 1.60 mm, 0.25 ms | 0.031°, 1.72 mm, 0.11 ms |
  | *Dataset replay against the reference*, EuRoC, 200 Hz | 0.018°, 5.4 mm, -0.02 ms | 0.021°, 5.6 mm, -0.04 ms |
  | The same, TUM-VI `calib-imu1`, 200 Hz | 0.081°, 2.3 mm, +0.11 ms; halves 2.1 mm apart | 0.082°, 1.8 mm, +0.08 ms; halves 0.8 mm apart |
  | *Dataset replay*, rig 170834, 100 Hz, no reference | halves 8.9 mm apart | halves 7.3 mm apart; the result moves by 0.04°, 1.9 mm, 0.26 ms |

  With noise only the time shift is clearly nearer (in 14 of 16). Place and turning are not: nearer in 9 and in 7 of 16, and the turning's typical error is larger. That loss is not the fix: with the IMU's noise held at its true value the turning is
  0.022° before and 0.023° after, and the time shift 0.91 ms before and 0.06 ms after. It comes from the refinement's own estimate of the IMU's noise, which is too low, before the fix and after it. **That is open: KI-58.**
  On the real recordings the result moves by 2 mm at most: less than what is not known about these results anyway, and on EuRoC not towards the reference. The simulation is what shows the fault.
- **Fixed** in `camera_imu.accel_lever_arm` 1.7.2: the mean acceleration is turned by the attitude in the middle of its interval. Without `refine` the version changes no number. Test:
  `CameraImuRefine.CleanDataGiveTheTrueLeverArmAndShift`; it fails without the fix.
- **Not changed:** the derivatives of place and speed by the gyro's and the accelerometer's bias still use the attitude at the start of the interval. They act only within a pass, as the biases are integrated again in every pass. The exact ones for the
  accelerometer's bias were tried: 0.01 mm at most in simulation. Those for the gyro's were not tried.
- **A stored refined result** keeps its version, 1.7.1 or older, its numbers and its verdict. Where it is shown, a note now says that it was refined with this error, how much that was, and to calculate it again (worked out from the version each
  time, nothing is stored; test `RefinedNote.OnlyResultsRefinedBeforeTheFixSaySo`). In the version that brought the fix alone it said nothing.

## KI-56 On a busy disk a killed recording loses more than one flush interval — open, seen once 2026-12-25

- The recorder says that a crash loses at most one flush interval (`recorder.hpp`: `flush_interval_s`, 1 s unless set). Seen once on this PC, in a trial that ran the time-dependent tests with their files on the PC's data disk,
  while other programs wrote there (7.9 GB in that pass of 89 s, disk busy about half of the time):
  - `Devices.AKilledRecordingLosesAtMostOneFlushIntervalAndIsRecovered`: the last IMU row on disk was 1.19 s older than the kill. The test sets a flush interval of 0.25 s and allows 0.75 s.
  - `e2e_record_recover`: 1 IMU row was left where the test expects over 200, of about 2 s at 200 Hz.
  - Both folders were recovered, with rows and files consistent. What was lost is the end of the recording.
- In the other nine passes of that trial, five of them with the files on the system disk, no disk was busy over 21 % and both tests passed. Recordings here have generated pictures; no camera, no Jetson, no rig recording.
- Likely cause, by reading `recorder.cpp` only: the thread that writes the rows also waits for the disk at each flush (`fdatasync` for two files of every stream, then `capture.json`), and takes no sample meanwhile. The
  samples wait in memory, and a kill loses them. So the loss is the flush interval plus the time the flush takes. Not measured: how long a flush took there.
- Not known: how long a flush takes on the disk the Jetson records to, with a camera at full rate.
- Nothing was changed for it. Open: measure the time of a flush and keep the longest in `capture.json`; then decide whether the waiting belongs in a thread of its own, or whether the promise has to be worded differently.

## KI-55 LiDAR + IMU: with more than the usual three odometry passes a long recording can end in a wrong path — in 0.2.0~rc1, fixed in the next version, found 2026-12-25

- **Where:** `lidar_odometry.cpp`, the passes after the first. The start for every scan is the product of three earlier scan poses. Rounding made these matrices slightly less than rotations, nothing put that right,
  and it grew in every pass, by about twice the number of scans.
- **Seen** (*synthetic*, the turning of step 3, 600 scans, a private copy of the program): how far the matrices are from rotations was 2e-8 after three passes, 8e-6 after four, 2e-3 after five and 0.4 after six. After six the place was
  about 200 mm off instead of about 30.
- **Who is touched:** the usual three passes are not, as far as measured. The setting `odometry_passes` allows up to five; with five it grows with the fourth power of the number of scans (*calculated*), so long recordings are at risk.
- **Fixed** in `lidar_imu.odometry_alignment` 1.3.2: the start is made a rotation again. Test: `LidarImu.RotationsStayRotationsOverManyPasses` (150 scans, five passes: 8e-7 without the fix, at most 1e-12 with it).
- **Results with three passes change a little** in their last shown digits: the registration jumps between plane cells, so the smallest difference in its start moves a pose by up to some tenths of a millimetre, and a weakly held result more. That is
  not better or worse, but a run calculated again is not the same to the last digit.

## KI-52 LiDAR + IMU: with quick turning a result can pass every check and be centimetres off — open, found 2026-12-24, counted 2026-12-25

- **Meanwhile:** do not trust a LiDAR + IMU result from a recording with quick turning, like the circling of step 2, also when it passed. The turning that the guide asks for in step 3 gave no wrong result that passed, but no
  right one that passed either (below). Every LiDAR + IMU result is a candidate in any case: its accuracy is not formally accepted.
- **Counted** (*synthetic*, rule written before the run, `research/lidar_imu/`: `QUICK_TURNS.md`, `RESULTS_QUICK_TURNS.md`): 60 recordings of a simulated room, step 1.3.1, OS1 with 32, 64 and 128 lines, ten seeds each.
  *Wrong* is more than 1°, 3 cm or 5 ms, the limits that the program sets between its two halves.

  | | Passed and wrong | Wrong | Right but refused | Place off, middle (largest) |
  |---|---|---|---|---|
  | Turning of step 2, two minutes | **8 of 30** (3, 2, 3) | 30 | 0 | 6 (12) cm |
  | Turning of step 3, one minute: 44° in 1.5 s about a point that strays by 5 cm | 0 of 30 | 1 | 29 | 1.3 (3.1) cm |

  Only the place is wrong: the rotation is within 0.34° and the time within 2.1 ms in all 60. The largest error that passed is 70 mm in the count; the recording that this was found with, not counted, had 89 mm.
- **What is wrong:** the path that the program works out for the LiDAR swings too far. In the circling, once round in 1.2 s, the LiDAR swings about a point half a metre away. In the count its path shows these swings 9 % (left and right)
  and 15 to 16 % (up and down) too wide, and the turning 4 % too large. The slow sideways tilt is right within 1 %. The distance from the IMU to the LiDAR takes up the swings that are too wide: *calculated* for the first recording,
  15 % of 0.54 m is 80 mm, and 86 mm were seen along the view.
- **Cause: two, the first of them expected, the second not.** The expectation was that straightening the sweeps along straight lines between the scan poses explains all of it. Of its three predictions, written before, **two failed**
  (step 2, 64 lines, three seeds):
  1. *The straightening.* Scans that take no time are hardly too wide any more (0.3 to 2.0 % instead of 9 to 14 %), and at 20 sweeps a second it is 1 to 3 %.
  2. *The matching of the scans.* Without any straightening two of the three results are still wrong, by 125 and 47 mm. Gravity is off there, so the path tilts slowly while the rig turns. Which part of the matching does it is being tried.

  Five passes instead of three do not help: 131, 64 and 27 mm off. These three rows ran with KI-55 (rotations that do not stay rotations over many passes), so they say little.
- **Why no check held it:** both halves are wrong in the same way, so they agree. The scale sees little of it: what swings along with the turning is taken up by the distance, and the slow push, which is left for the scale, is only 1 % too long.
  Gravity refused 22 of the 30, but not the other 8. Nothing compares how far the LiDAR turned with how far the gyro says it turned. In all 30 wrong results of step 2 the LiDAR turned 3.6 to 5.6 % more about the two axes of the
  circling; with step 3 it was 0.2 to 0.8 %.
- **Step 3 as the guide asks for it is refused, right or wrong.** The scale check refused all 30 (0.68 to 0.93, limit 0.97), although 29 were right. Whoever turns a rig about a point that hardly moves learns nothing about the scale.
  How much a person strays is a guess, so the rig may do better. No check is loosened for it.
- **Real recordings** (public, Hilti 2021, carried by hand, step 1.2.0): the LiDAR's path turns 3.2 to 4.4 % more than each of three gyros says in one, 1.4 to 2.0 % in the other. So the fault is probably there on real data; not proven.
- **Real recordings, quick turns on the spot** (*real recordings*, the owner's four-wheeled robot outdoors, OS1-32 at 10 Hz, usual way, program of 958e645, 2026-12-31): **none of four gave a usable result, and mscal refused every one.** In three the path is lost in the turns: at
  about 60° a second, 6° from one scan to the next, the scans no longer fit, the path takes the turn as 0° and goes on in a wrong direction. 7 to 13 % of the scans count as failed there, and over the whole recording the path shows 9 to 28 % of the turning that the gyro says. In the
  fourth, with up to about 5° a scan, it follows the turning (1.0006 of the gyro's); that one is refused because a robot on flat ground turns about one axis only, and for scale and gravity.
  This is another face than the one above: too little turning, not too much, and the checks do see it. With `surroundings` the same four fail for another reason, [KI-65](#ki-65-lidar--imu-with-odometry_map--surroundings-outdoors-with-32-lines-not-one-scan-is-placed-even-when-nothing-moves--open-found-2026-12-31).
- **The program now says it** (2027-01-01, step 1.4.1): advisory rows compare the LiDAR's turning with the gyro's (KI-38). *Synthetic:* of 30 step 2 recordings with the usual way 7 pass, all 7 wrong, and the rows speak on all 7. They still pass: the rows also speak on the 3 right ones of the 30, so they do not decide yet. `surroundings` with its new start does not land yet, [KI-65](#ki-65-lidar--imu-with-odometry_map--surroundings-outdoors-with-32-lines-not-one-scan-is-placed-even-when-nothing-moves--open-found-2026-12-31).
- **Not KI-4:** there the path of a real recording is too short, here it is too long.
- **How the run went:** 69 of 69 rows, one program. It was stopped once at 07:05 because the disk was filling up; the five rows under way were made again from the same seeds.
- **A cure on trial, can be chosen with `odometry_map = surroundings`, not the usual way** (judged twice on 2026-12-25, each rule closed before its run; `research/lidar_imu/`: `RESULTS_SURROUNDINGS.md`, and after the correction below `RESULTS_LANDING.md`). Each scan is matched with the scans before and after it, in cells split until flat.

  | | Old way | New way |
  |---|---|---|
  | *Synthetic*, step 2: passes and is wrong | 8 of 30 | 0 of 30, and all 30 pass |
  | *Synthetic*, step 2: place off, middle (largest) | 75 (136) mm | 1.5 (5.9) mm |
  | *Synthetic*, step 3: passes, none wrong | 0 of 30 | 15 of 30 (21 before the correction, on other recordings; 27 were needed) |
  | *Real*, Hilti 2021: LiDAR turns more than the gyro, two recordings | 3.8 and 1.7 % | 0.6 and 0.3 % |
  | *Real*: place from the provider's, four comparisons | 10 to 24 mm | 19 to 37 mm |

  These are the numbers of the corrected code.

  **The last row failed its condition, so the old way stays the usual one until the reason is known.** Looked at afterwards, not judged: the estimator is not the reason (simulated from the real motion), and two recordings of one mounting differ by about 2 cm with either way.
  Alone, the new way takes 1.04 to 1.08 times as long as the old one. It needs 336 MB instead of 89 MB (128 lines, two minutes; measured during the correction).
- **A unit test shows the fault** (*synthetic*, `LidarImuE2E.QuickCirclingIsNotDrawnTooWide`): the usual way is 43.8 mm off and passes; the new one is 6.2 mm off.
- **The new way could hide its own failures; corrected before it landed** (found by the vehicle session's review, 2026-12-25). A scan was matched with a map that held the scan itself, an earlier pass's failure was forgotten, and a failed scan's pose was still used for the step after it.
  Now a scan is left out of its own map, a failure stays one, a failed scan is no part of any later map, the scans beside it are not straightened along its pose (unless fewer than two good ones are near), and no result uses it. The run says which way it used and that it is on trial. The map holds at most 1500 scans before and after: with 10 scans a second memory grows for the first 5 minutes and then no more. *Calculated:* about 0.6 GB for the scans alone with 128 lines, and the map's cells come on top.
  *Synthetic, judged:* of 120 single scans from other rooms and 180 in a row (LiDAR blocked for 1.5 s) all count as failed, and none in 60 clean recordings. Unit tests: `ScansThatFitNowhereAreCountedAndLeftOut`, `ASlipIsCountedAndLeftOut`, `AScanThatFitsNowhereDoesNotBendThePathBesideIt`.
- **Known limits of the new way:**
  - It can refuse good recordings, because a path that is lost stays lost. After a block of 1.5 s while turning it did not find its way back (*synthetic*, judged): 12 of 12 recordings refused, all 12 with a right result. The same can happen where less than 30 % of a scan fits what was seen before, as after a quick turn through a door, or when something covers the LiDAR at the start. The rest of the scans then count as failed and the result is refused, although a right one may still have come out.
  - A path that jumps is not noticed when the growing pass accepts the jump, and **if it also turns there, the place comes out far wrong**: gravity then points another way in the two parts. With ten foreign scans put in, 5 of 12 results were 43 to 153 cm wrong while only 11 to 16 of 600 scans counted as failed (*synthetic*, judged). Three or four other checks refused each of them.
    Of 48 put-in slips of the LiDAR in its mount (2 to 30 degrees) one was counted. Mostly that is right, because the path follows the LiDAR, which did move; the other checks refused all 48. What is missing is the check against the gyro.
- **Next:** the reason for the real mounting; a check of the LiDAR's turning against the gyro's; a way of turning for step 3 that shows the scale. No limit is widened for any of it.

## KI-54 Pictures are lost between the camera's driver and mscal, and the middleware does not count them — cause on the rig not found, open; from the next version mscal counts and says it, found 2026-12-24

- **Seen on the rig** (*recorded data*, seven recordings of 2026-12-23 and 24, ROS 2 topics, 1920x1200 at 20 Hz, stamps exactly 50 ms apart): in four of them 8 to 10 % of the pictures are missing in the camera's own stamps while it lasts. After every gap
  the next picture comes about 0.2 s late, others come late with nothing lost, and `lost_transport` stays 0. It begins in the middle of a recording (203607, at 59 s) and goes on in the next one, with a new listener. It was gone after the Jetson was restarted.
- **Done: it is counted and said.** `capture.json` (schema `mscal.capture/5`) has `missing_by_stamps` beside `lost_transport`, for pictures and scans. For older recordings it is counted from `device_stamps.csv` when they are judged. While collecting: "Pictures
  are being lost between the camera and mscal: 18 of the last 200.", when at least 3 % of the last 10 s are missing, at three places or more.
  - That rule was written 2026-12-25 15:14 and then computed on the seven recordings (*recorded data*, with a script of the same rule): said 100 % of the time from 10 s after it begins in the four with the fault, never in 194728 and 200117, 1.7 % of the time in
    174713, which lost 20 of 6126 at 8 places.
  - The finished program on a copy of 204223 (*recorded data*, made before the count existed): "249 of 3083 pictures were lost between the camera and mscal (8.1 %)", as the script counts.
- **Tried on the PC** (*synthetic*: a made-up camera of the rig's size, our listener, Fast DDS 2.6.12; 33 runs of 120 or 150 s, rules written before each round). It is not the rig:
  - *A busy computer gives the same signature, with a loss that varies much.* One board search on each of the 8 logical CPUs used: 43 of 2400 lost in one run, every one of its 37 gaps followed by a late picture; with a small IMU stream beside it 53 lost (39 of 39)
    in one run and 9 in another; two runs with the load for the first 60 s lost 0 and 4 and were clean from then on. So it ends with the load, unlike the rig's. Our listener must be the starved side: 20 and 26 % of the pictures late, against 0.2 and 1.8 % with the camera starved.
  - *The rig's IMU speaks against it.* On the PC the load makes the IMU's delay (99 %) 6 to 9 times as long, 0.9 to 5.6 and 7.6 ms. On the rig it stayed at 16 to 20 ms when the pictures began to be lost. A few ms more could partly hide in that, and one single thread
    that is too slow is not excluded.
  - *How other subscribers leave does no lasting harm:* killed, ended by SIGTERM as mscal ends its listener, or signing off, twelve times in each of six runs. More than 30 s after the last one nothing was lost.
  - *Nothing lost* with nothing else running, and with a second subscriber that is quick, slow or stands still (one run each).
  - Two corrections of our own evaluation: it first counted only between the first and the last picture received and so called a run clean in which 509 pictures at the end never came; and "the 1.79 % did not repeat", said after round 2, was wrong after round 3.
- **A second fault, known only on the PC:** another subscriber of the camera is killed (`kill -9`), and our listener gets nothing more, for good, while the camera goes on. 3 of 4 runs, from about 20 s after the kill (twice) or at once. The killed one is counted by the sender for
  20 s. In the three runs where it was tried, a new listener got pictures about 2.5 s after its start. The page then says "No picture has arrived for N s."
  - *Proposed, not built:* after 2 s or 10 periods without a picture, whichever is longer, with the driver still there, listen anew beside the old listener; keep the one that delivers; when neither does within 5 s the camera itself stopped, and it is tried again after
    10, 20 and 40 s, then every 60 s. To be judged by 10 pairs of runs: no silence longer than 8 s, and no new listener in 10 idle minutes.
- **Our listener ended with a Python error** when SIGTERM came between two waits (22 of 30 on the PC). It signed off all the same, within 0.16 s. The error is caught in the next version.
- **Only the rig can answer:** when it happens again, does restarting only the camera's driver end it? What was started or stopped there on 2026-12-24 about 20:37:09?
- **Not tried:** a larger shared memory or a longer history at the driver (settings of the rig, the owner's decision), best effort, a board search that gives way to the listener.

## KI-51 A checkerboard that is not whole in the picture cost seconds a picture, and a board typed with a wrong count looked like "no board" — in 0.1.0 and 0.2.0~rc1, fixed in the next version, found 2026-12-24

- **Seen on the rig** (*real-hardware test*, by the session that works with the Jetson): the board has 10 x 9 squares, so 9 x 8 inner corners, and 9 x 9 was typed. The program never said more than that there was no board. The
  Jetson spent 6.4 to 10.3 s of computing on every such picture at full size and 0.67 to 0.84 s at half size, as while collecting. The next recording, with the right count and 4538 pictures, took about 281 s after Stop.
- **Cause:** the board is searched with OpenCV's `findChessboardCorners`. It leaves early only when it has found a whole board of the count that is set. In any other picture it goes through all its 56 passes.
- **Fixed:** the program first looks for the pattern of squares itself (`board_look.cpp`), in small copies of the picture before the large ones. When that shows that a board of this count cannot be whole in the picture, OpenCV's
  search is left out. In every other picture it runs as before, and only its corners are used: no calibration changes. The way without the look stays in the program for comparing (`BoardSearch::OpenCv`); no setting leads to it.
- **How long now** (*recorded data on the development PC*, computing time for each picture, one thread, old -> new):

  | Pictures | Half size, as while collecting | Full size, as after Stop and in a calibration |
  |---|---|---|
  | The rig's of 2026-12-24 with 9 x 9 set for the 9 x 8 board | 249 -> 3.3 ms | 2651 -> 14 ms |
  | The board cut by the picture's edge (cut out of recorded pictures) | 82 -> 1.7 ms | 380 -> 6.4 ms |
  | An AprilGrid instead of the checkerboard | 193 -> 10 ms | 1133 -> 20 ms |
  | No board at all (EuRoC, a hall) | 32 -> 0.5 ms | 120 -> 2.7 ms |
  | The board found, 2026-12-11 | 19.5 -> 20.0 ms | 86.2 -> 87.3 ms |
  | Right count set, all pictures where OpenCV finds none, 2026-12-11 | 85 -> 30 ms | 498 -> 165 ms |
  | The same, the long recording of 2026-12-24 | 199 -> 26 ms | 1954 -> 185 ms |

  The long recording of 2026-12-24 (every tenth of its 4538 pictures) took 232 s of computing at full size and now takes 36 s.

- **What is found:** exactly what was found before, with corners identical to the last bit, at both sizes: the rig's checkerboard of 2026-12-11 (1362 pictures at full size) and of 2026-12-24 (131 and 3428), EuRoC (1729 and 932),
  the own small set (104). One picture is the exception, EuRoC cam0 at half size: there OpenCV had put the last column on the edge of the paper, and the look rules that board out. Two calibrations of 2026-12-11, with default
  settings and with 120 stated pictures, came out identical in every value. The steps that search a checkerboard have a new patch version for it (camera_intrinsics 1.4.1); no check has one, so nothing advises to run a result in
  use again.
- **A wrong count is named now:** "The board in the pictures has 9 × 8 inner corners (10 × 9 squares), not 9 × 9: correct the board in Settings." while collecting, and after Stop; it is then never enough. It needs three pictures
  with a whole board of one other count and at least 20 corners. On the recording of 2026-12-24 with 9 x 9 set it names 9 x 8, and so it does on that of 2026-12-11 with 9 x 9, 9 x 10, 8 x 8, 8 x 7 and 9 x 7 set; with the right
  count, or without a board, it said nothing on nine sets (*recorded data*). With too small a count a piece of the board can be found where the rest is out of the picture, as before. A calibration started from the command line
  names the other count when it fails for want of pictures, and `mscal detect` says for each picture which board is in view.
- The warning that the board is not recognised now also comes when it is recognised in fewer than 1 of 20 pictures. Before, one chance find kept it away.
- **What stays slow:** pictures in which every inner corner is seen and OpenCV finds no board all the same, mostly because the outermost squares are cut by the picture's edge, and pictures that are blurred or partly covered. That
  is 39 of the 126 pictures without the board of 2026-12-11 and 154 of 1110 of the long recording of 2026-12-24, and nearly all of the time that is left.
- **Tried and not taken: the look's own corners** (*recorded data*). They need no outermost squares, so more pictures are found (39 more on the recording of 2026-12-11, 78 more on the rig's of 2026-12-24 with 4538 pictures) and
  fewer go through the slow search. But the calibration moves, by more than the limits that were set before measuring:
  - With default settings on 2026-12-11 the focal length moved by 5.4 px = 2.6 of its own sigmas; asked for were 2.
  - Over eleven choices of pictures the focal length was 2410.9 px on average (scatter 2.0) with OpenCV's corners and 2409.3 (1.6) with the look's: 2.06 standard errors apart; asked for was under 2. So the choice of pictures alone
    does not explain it.
  - With the same 120 pictures k1 moved by 0.71 sigma, cy by 0.35, k2 by 0.29 and the focal length by 0.14; asked for was 0.1.
  - With the 39 newly found pictures added, cx moved by -5.4 px (2.6 sigma) and cy by +6.0 px (3.4 sigma); asked for were 2. In them the board lies at the picture's edge.
  - Whether that is better or worse was judged on pictures that took no part, with OpenCV's corners; the rule asked for at most 1 % more error. With the additional pictures the error (all of these pictures together / the median
    picture) changed by 0 / -4 % on 2026-12-11 (1221 pictures; where the board reaches far out -5 / -7 %), by +0.9 / +1.4 % on the rig's long recording of 2026-12-24 (3129 pictures), and by +17 / +10 % on EuRoC cam0 (1538
    pictures). So they are not taken. Many of them are blurred. The look's corners without additional pictures were not worse on any of the three.
  It is a change of the calibration method, not of its speed, so it is a step of its own.
- **Not measured:** the time on the Jetson with this version.

## KI-50 Two pictures with the same stamp: with `--allow-nonmonotonic` the converter keeps the second one under the time of the first — open, found 2026-12-24

- **Where**: `scripts/convert/rosbag2_camera_imu.py`, a camera + IMU conversion (without `--lidar`) with `--allow-nonmonotonic`. Without that option such a bag is refused. In 1.4 as in 1.5.
- **What happens**: the option says that repeated stamps are dropped. `data.csv` has one row for the two pictures, but the later picture is written over the file of the first. One of
  the two has a wrong stamp, and nothing says which was kept. The warning counts the repeats.
- **Shown** (synthetic): ten pictures, the fifth with the stamp of the fourth: nine rows, nine files, and the file of the shared stamp holds the fifth picture, in both versions.
- **Not seen on a recording of the rig.** What it does to a camera + IMU result is not measured.
- With `--lidar` the first picture is kept (tested).
- **Next**: keep the first picture there too, with a test.

## KI-49 The cross-check of the three results has not been seen on real data, and one of the three cannot be made on the simple page — open, new in the next version, 2026-12-24

- **What it is**: with camera + IMU, LiDAR + IMU and LiDAR + camera in use for the same sensors, `mscal status` and **All three** on the simple page say how far the camera of its own
  result is from the camera placed through the LiDAR. It has no limit, stores nothing and changes no result.
- **Evidence**: synthetic tests only (`test_loop_closure`, `test_gui_loop`): made-up results of one made-up rig, with a known turn or shift put into one of them. They show that the
  arithmetic and the directions are right. How large the gap is for three good results of a real rig is not known, so no number can be called good or bad yet.
- **Not reachable from the simple page alone**: it has no LiDAR + camera step. That result comes from **Advanced…** or the terminal, and is itself a candidate (KI-2, KI-3). Whether it
  becomes a step is the owner's decision.
- **What it cannot see**: an error in the camera's own calibration, which camera + IMU and LiDAR + camera share, can partly cancel; an error in where the LiDAR's own origin is cancels
  completely.
- **Next**: three results of the rig, made without moving a sensor in between.

## KI-48 The History page, and with it opening a workspace, takes half a minute when there are hundreds of runs — in 0.2.0~rc1, fixed in the next version, found 2026-12-24

- **Measured** on 2026-12-24 on the PC (x86, two threads of one core, nothing else running), on a copy of the rig's workspace and on the same copy with 400 more camera + IMU runs (copies of one run, each with its checks):

  | | 29 runs, before | after | 429 runs, before | after |
  |---|---|---|---|---|
  | Filling the History page | 0.78 s | 0.13 s | 29.4 s | 0.6 s |
  | Opening the workspace in the window | 0.90 s | 0.25 s | 29.8 s | 1.0 s |
  | Openings of a validation's file in one fill | 762 | 157 | 183,600 | 2,957 |

  "Before" is the next version's code of the same day, not a build of 0.2.0~rc1; that one fills the page in the same way (by reading). Not measured on the Jetson.
- **Cause, measured:** each row asked for its state by itself, 68 ms at 429 runs: 46 ms for reading all validations, 21 ms for the results in use, whose files are hashed. Opening a workspace fills this page.
- The rig's workspace has about 30 runs today and grows with every recording day.
- **Fixed for the next version (2026-12-24):** both are read once for a fill and handed to every row; nothing is kept for the next fill. What the rows and tables of the page say is the same as before, compared on both workspaces.
- Test (synthetic): `GuiHistory.WhatTheRowsShareIsReadOnceForAFillAndEveryRowSaysTheSame` counts how often the files are opened, not the time; it fails without the change.

## KI-47 Two programs that look at the same recording in the same moment: one can be told that it is being recorded now — open, found 2026-12-24

- **Seen once** (synthetic): two tests, each a program of its own, imported the same finished recording in the same moment. One was refused: "... is being recorded now: import it when the recording has finished". Trying again is enough, nothing is damaged.
- Cause, by reading (`recording_in_progress()` in `src/devices/src/recording_check.cpp`): to find out whether a recorder holds the folder's lock, a program takes the lock itself for a moment and gives it back. Two that do so at once take each other for a recorder.
- By reading, what else could come of that moment: `mscal record check` can say the same, and the simple page can leave out a collection that is not finished until it looks again. A recorder that starts in that moment would be refused; it makes its folder
  new just before, so nothing else has a reason to look there.
- **In ordinary use, GUI and command line side by side:** not on one workspace. The second program is refused with "workspace is in use by another mscal process" (tried on 2026-12-24 with the lock held). It can be met when they import or check the same recording from
  two workspaces, or when `mscal record check` runs while the GUI imports, and only within the moment that the lock is held.
- The tests that import the recording in `tests/fixtures/old_formats` use a copy each. The program is not changed.

## KI-46 The simple page calls an adopted candidate of the camera + IMU step "Calibrated" and "done" — in 0.2.0~rc1, fixed in the next version, found 2026-12-24

- It concerns results of the second camera + IMU method, "turning from the gyro" (`camera_imu.gyro_attitude`), which has to be chosen by name under Advanced or on the command line. The method used without choosing is not a candidate and is shown rightly.
- **Seen** on 2026-12-24 on the PC with a build of 570536e, the commit of 0.2.0~rc1, on a new workspace with EuRoC's recordings, camera step and this method adopted: `mscal status` says "Adopted as candidate — accuracy not formally accepted"; the step button of the simple page says
  "2 Camera + IMU ✓ done". In a test with rc1's page and such a result its headline is "Calibrated", "This result is in use". `calibration.json` has `"status": "candidate"`, but `camera_imu.yaml` and `camchain-imucam.yaml` of the same export do not say it.
- Before the result is taken into use the page does say it: "Passed, as a candidate", and the button "Use as a candidate" (by reading).
- Cause: for a result in use the page went by the kind (LiDAR or not) and not by the method.
- **With 0.2.0~rc1:** believe Status, the Workflow page or `calibration.json`, not the simple page, for a result of this method.
- **Fixed for the next version (2026-12-24):** one question decides for every kind and method, on the page and in the export: has the result a caution (`result_standing()`)? The page then says "✓ candidate" and "Candidate in use", as for LiDAR + IMU, and each text file of the
  export has a line "# CANDIDATE RESULT - ...". The words for the camera step and the first camera + IMU method are as they were.
- Tests (synthetic): `GuiKnownCandidate` and `UnknownMethod.TheTextFilesOfAKnownCandidateSaySoToo`, for every camera + IMU method of the program; both fail without the change. On the workspace copy of KI-43 with 29 runs, only the two text files of the
  candidate changed, by that one line.

## KI-45 Research code: the test for hidden points drops surfaces seen at a flat angle, most of all the ground — open, found 2026-12-24

- **Not in the product.** It is `visible()` in `research/lidar_camera/nid.py` (LiDAR + camera without a board, ADR-0010). A search of `src/` and `apps/` found no such test there.
- What it does: a point is dropped when it lies clearly behind the nearest point in the cells of 8 px around it. On a flat-lying surface the points just below are much nearer, so the surface hides itself.
- Counted, share of the ground points that is kept: a dense FARO scan 12 %; KITTI 0005 and 0035, one scan each, 29 and 32 %; synthetic scene at 600 px 24 to 31 %; synthetic scene with the rig's camera (2400 px) and an OS1 80 to 98 %. OS0 not counted. Table: `research/lidar_camera/RESULTS_FARO.md`.
- What rests on it: every result of NID and of the picture points, both versions, in ADR-0010. Whether a result would change is not known. Verdicts stay as their rules gave them.
- **Tried on 2026-12-24 and stopped:** a new test that hides points behind surfaces made of the LiDAR's own neighbouring returns. Against the truth of the synthetic scene it passed at 600 px for all LiDARs, but at 2400 px too many hidden points got through with sparse rings (OS1-32 11.3 %, OS0-64 10.9 %, limit 10 %): their rings are 1.4 deg apart, and there the fixed 2 deg rule joins jumps of several metres. The ground kept also fell with OS1-32 and OS1-64. No calibration was made with it; the old test stays the one in use. Results: `research/lidar_camera/RESULTS_WITNESS.md`.
- **Seen earlier and not followed up:** the working notes of the evening of 2026-12-23, before stage C ran, already say that many floor points far out are dropped by this test. It was listed there as a weak spot of the synthetic scene and neither looked into nor reported.
- Not repaired: a repair is a new version of the methods and needs a list of its own before it runs.

## KI-44 No test reads the oldest two formats: `mscal.calibration_export.v1` and `mscal.capture/1` — in 0.2.0~rc1, tested since 2026-12-24

- Found by reading the tests while the release notes of 0.2.0~rc1 were written. No fault was seen: it is a gap in what is tested.
- The program says that it reads `mscal.calibration_export.v1`, v2 and v3 (`src/engine/src/param_formats.cpp`) and `mscal.capture/1` to `/4` (`src/devices/src/recording_check.cpp`; a `/1` counts as complete,
  whatever it says itself).
- Covered by tests: exports v2 and v3; `capture/2`, `/3` and `/4`, and that `/5` is refused; tasks of the previous version (`mscal.task.v1`) and runs with missing fields.
- Not covered until then: an export v1 and a recording with `capture/1`. If a change had broken reading them, no test would have failed.
- **Closed (2026-12-24):** `tests/unit/test_old_formats.cpp` reads one file of each, and both are read as they should be: the export is imported with its values, the recording is complete, checked and imported with
  every picture and sample. The files were written by builds of the last commits that wrote these formats (88bfd37 and 10849ae), from simulated data: `tests/fixtures/old_formats/README.md`.

## KI-43 A program shows a result of a method it does not know as adopted and exports it as formal — in 0.1.0 and 0.2.0~rc1, fixed in the next version except for calibrations imported again, found 2026-12-24

- **Seen** by the release session on 2026-12-24 on the PC (x86), with a 0.1.0 built from 4922a9b, on a copy of the rig's workspace of 2026-12-23. In that copy 0.2.0~rc1 had calculated, checked and adopted a result of
  the second camera + IMU method (`camera_imu.gyro_attitude`), which 0.1.0 does not have. Not seen on the Jetson, where nothing was tried.

  | Where | 0.2.0~rc1 | 0.1.0, same records |
  |---|---|---|
  | `mscal status`, workflow, History | adopted as candidate, accuracy not formally accepted | "Adopted" |
  | `calibration.json` of the export | `"status": "candidate"`, `accuracy_acceptance` "not_accepted" | `"status": "formal"`, neither caution nor `accuracy_acceptance` |

- The numbers of the result are the same in both. What is lost is the statement that its accuracy is not accepted.
- **Cause, by reading:** the caution is taken from the list of methods of the program that is running, not from the records (`src/engine/src/workflow.cpp`, `export.cpp`, `evidence.cpp`, `sensor_pose.cpp`). A method that is not in the
  list has no caution, and no caution means "adopted" and "formal". The record of the validation does say `"result_class": "candidate"` (`data.accuracy_acceptance`), but that is not looked at there.
- 0.2.0~rc1 does the same with a method it does not have: tried on 2026-12-24 with a made-up one (synthetic), "Adopted" and `"status": "formal"`.
- 0.1.0 neither calculates nor checks with the unknown method; it says that it is not available.
- **Today:** before going back to 0.1.0, take a result of the first method into use. An export that 0.1.0 made of a result of the second method is a candidate, whatever its status says.
- **Fixed for the next version (2026-12-24):** one place decides for every surface (`result_standing()` in `src/engine/src/engine.cpp`). A result of an unknown method is a candidate, whatever its record says: a later version may
  have accepted the method, this one cannot tell. `mscal status`, workflow, History, Status and the simple page say "Adopted as candidate — method not known to this version; accuracy not accepted"; the export has `"status": "candidate"`,
  and each of its text files says so in a line of its own. What the record gives as the reason is repeated. No record is changed and no format is new.
- Tests (synthetic): `test_unknown_method.cpp` and `test_gui_unknown_method.cpp`, on a workspace written by another program that has a method of its own; they fail without the change. What is said about the methods this version knows is unchanged:
  on a copy of the rig's workspace of 2026-12-23 with EuRoC results added, every output and export of its 29 runs was the same with this change, apart from the times (KI-46 came after it).
- **Its inputs too (2026-12-24):** a result is at most as accepted as the calibrations it was computed with. A result of a method this version knows, on a camera calibration that is itself not accepted (an unknown method's, or an imported
  `calibration.json` that says so), is a candidate everywhere, and its caution names that calibration. An input whose record cannot be read counts as not accepted. The input is looked up when the result is shown, so older results are judged too.
  The names are in the run already: no record is changed and no format is new.
- An imported camera calibration that says nothing of its accuracy (a Kalibr file, a data sheet) changes nothing; the report and the YAML files of the export say in one line that it comes from outside the workspace. The KITTI text files and
  `calibration.json` do not have that line; `calibration.json` names the parameter set and its source.
- Tests of this (synthetic): `UnknownMethod.AResultIsAtMostAsAcceptedAsItsInputs`, `...ThePreviewOfAnAdoption...`, `...WhatItsInputsAreIsSaidBeforeAdopting...` and `GuiKnownCandidate.AResultOnAnUnacceptedCameraCalibration...`; they fail without the change.
- **Still open, by reading:** only the import of `calibration.json` keeps what was said of the accuracy. The YAML files of a candidate say it in a comment, and their import does not read comments: such a calibration comes in as one that says
  nothing. The same holds for a `calibration.json` exported as "diagnostic": the import notes the state in the set's origin, and nothing asks for it. **When it matters whether a calibration was accepted, import its `calibration.json`, not a YAML file.**
- A run that names no method at all still reads "Adopted". The engine always writes the method, and existing tests build such runs by hand and rely on it.
- 0.1.0 and 0.2.0~rc1 stay as they are, so the advice above holds for going back to them.

## KI-42 A few badly wrong poses among thousands can pull the mandatory correlation check below its limit — open, the owner's decision, found 2026-12-23

- What is checked: how well the turning speed between neighbouring pictures follows the gyro's, as one correlation coefficient over all pairs. At least 0.9 is mandatory for every camera + IMU method. It is an ordinary correlation: a pair counts by the square of its size, and nothing limits a single one.
- **Synthetic:** one picture of 1361 with its pose 30 deg off takes the correlation from 0.960 to 0.400. The lever arm hardly changes (8.1 to 8.3 mm from the truth).
- **On the rig's five recordings** (real hardware, the program's corners, calibration in use; `research/camera_imu/e61_correlation_pairs.py`): the pairs furthest from the gyro are taken away first. In the worst pairs the pictures say 4 to 7 rad/s where the gyro says about 1.

| Recording | Pairs | As it is | without the worst 5 pairs | without the worst 1 % | the same 1 %, gyro 1 s beside its time (control) |
|---|---|---|---|---|---|
| 12-22, 1 | 2732 | **0.805** | 0.873 | 0.933 | 0.305 |
| 12-22, 2 | 2193 | **0.870** | 0.900 | 0.937 | 0.597 |
| 12-22, 3 | 1638 | 0.915 | 0.933 | 0.956 | 0.499 |
| 12-23, 170834 | 1621 | 0.968 | 0.984 | 0.990 | 0.541 |
| 12-23, 174713 | 5623 | **0.872** | **0.909** | 0.967 | 0.414 |

  Taking away what does not fit helps any recording, so the numbers without the worst pairs prove nothing by themselves. The control shows that a gyro that really does not belong to the pictures stays far below 0.9.
- As information, and with the caveat that this corner search failed its simulated test: 174713 reads 0.855 with the program's corners and 0.995 with corners taken at the crossings with the small black squares (2424 px), one picture on a line left out.
- **What it means for a recording that "did not pass" for this:** the check says that some poses are badly wrong, or that camera and IMU do not belong together in time. It does not say which. With few wrong poses the recording may be good, and recording again need not help, as small pieces of the board come again. The verdict stands all the same: **the check is mandatory, and no recording is made to count by this entry.**
- Two ways to make the measure robust, neither built, no limit touched:
  1. **Leave out what the calculation leaves out.** The rotation is already solved without pairs that are far from the gyro. The same pairs could be left out of the correlation, at most a stated share (1 %, say), with the share shown. Simple and explainable. Its risk is that it is the gyro that says which pairs go, so it must keep a recording with a wrong clock failing.
  2. **Weigh each pair by how well its two poses are known** from their corners. Small pieces of the board then count little, and nothing is chosen by the outcome. It does not help against a pose that is wrong and looks well known (a tag read with a wrong number, KI-36).
- **Tested as research on 2026-12-23** (`docs/evidence/camera_imu_correlation_measure.md`; 17 public and simulated recordings, 146 cases that must fail, limit 0.90 fixed on half of them): **none is proposed, by the rule written before.** The first way lets one wrong picture pass in all 17 (today's check
  in 2), but also lets through one clock jump of 0.2 s that today's check catches just barely (0.905 against 0.898). The second keeps all that today's catches and does not help against one wrong picture. As information the rig's five read 0.93 to 0.99 with the first. **Present state: the check stays as it is, until the owner's next recordings.** If a good one then fails for a few pictures,
  the first way is tried again, with a limit of 0.91 fixed beforehand and on fresh data; that 0.91 would have done was seen only afterwards and proves nothing.
- A change of a mandatory check changes which recordings pass, so it is the owner's decision. Before it, a test with recordings that must fail (clock beside its time, another recording's gyro, hardly any turning) and the limit fixed on other data than these five.

## KI-41 A picture whose corners all lie on one line gets a pose that is not a number, and one such picture stops a camera + IMU run — in 0.1.0 (4922a9b, by reading), fixed in the next version, found 2026-12-23

- Seen in a synthetic test, not on a recording. Corners on one line do not fix how the board is turned about that line. `camera_intrinsics::solve_pose` says "solved" all the same, with NaN in the pose (OpenCV's IPPE start). `camera_imu::target_pose` then compares the reprojection error, NaN too, with its limit: `NaN > 3` is false, so the picture is taken.
- **Failing case, the gate:** a 6 x 6 AprilGrid seen by the rig's camera, 0.3 px of noise, the area of use cut so that only the 12 corners of the board's first line are inside it, 400 random poses. 395 came out as `Posed`, all 395 with NaN; 5 were refused. Expected: none posed.
- **Failing case, the run:** 68 s of simulated turning, 1361 whole pictures; in one of them (number 600) only the 12 corners of one line are kept and solved by `solve_pose`. All three methods calculate the recording without that picture, and none with it:
  - today's: no lever arm (`ok` = false). Its rotation and time shift still come out right.
  - refined: Ceres refuses, "ParameterBlock ... has at least one invalid value".
  - gyro attitude 1.2.0: stops with "the turning does not determine the rotation between camera and IMU: turn the rig about more than one axis". **That message is false** and sends the user back to record again.
- No wrong result was seen from it: the run fails, for a reason it does not name.
- **A pose on one line that is finite** (any turn about the line fits the corners equally well; made by hand, 30 deg off): gyro attitude gives that picture no weight in the turning and is right; the lever arm moved by under 0.1 mm. Today's lever arm is as far from the truth as before (8.3 mm, 8.1 before), but its correlation falls from 0.960 to **0.400**, which is below the mandatory 0.9. `solve_pose` gave no such pose in the 400 cases.
- When it can happen: 12 corners or more on one line and no others. The AprilGrid search hands out whole tags, so it takes the area of use to cut a board down to one line; a checkerboard with 12 inner corners or more in a line can be cut the same way. In the stored corners of the five camera + IMU recordings of the rig (12-22 and 12-23, 14474 pictures) there is none: at least 16 corners each, never on one line. Seen for the first time in a research script that leaves out single corners.
- By reading, not tried: the collecting page counts with the same `target_pose`. The LiDAR + camera run has the same comparison (`rms > limit`) after `solve_pose`.
- **Fixed (2026-12-23, evening):** `solve_pose` says "not solved" when the object points lie on one line (their spread across it is under a thousandth of the spread along it) and when a pose is not finite. The comparisons after it in `target_pose` and in the LiDAR + camera run refuse an error that is not a number. The collecting page uses `target_pose` and needed nothing of its own; the LiDAR + camera page compared the right way round already.
- Such pictures are left out, and every camera + IMU method says so in the run's message, also when the run fails for another reason: "1 picture left out: the corners there do not fix the pose of the board, as when all are on one line". LiDAR + camera says it of boards. No field was added to the stored records; no limit, check or verdict rule was changed.
- Tests (synthetic), each failing before and passing after: lines in three directions, pinhole and fisheye, with and without noise, with one row of three tags that must stay solved; the gate with 100 pictures cut to one line, and one row of tags that must be posed; a whole recording through the engine with one such picture, for the four ways of calculating camera + IMU. Before the fix that recording failed with "the motion does not determine the lever arm" (today's and refined) and "the corners do not fix the pose of the pictures" (gyro attitude).
- Versions: camera_imu_rotation 1.6.1, camera_imu.accel_lever_arm 1.7.1, camera_imu.gyro_attitude 1.2.1, lidar_camera 1.8.1. The camera calibration stays 1.4.0: its calculation gets the poses from its own solver.
- **A deliberate exception, not an oversight (decided by the managing session, 2026-12-23):** the *check* of a camera calibration poses its held-out pictures with `solve_pose`, so it, too, now leaves out one with all corners on a line, and its validator version stays 1.6.0 all the same. A raised version would put "validated with ... 1.6.0; this build has ... (changed checks): validate again" on every stored result, also on the one in use, for a case that cannot change any stored validation whose `holdout_rms_px` is a number. By reading: a stored validation that did meet the case shows it, as `holdout_rms_px` has failed there with "value is not finite".
- Not tried: a LiDAR + camera run with such a board. The synthetic scene has at most 5 corners in a line, and 12 are needed.

## KI-40 The number behind "hardly moved" sees pushes up and down, but hardly the level ones — open, found 2026-12-23

- What it is: `accel_dynamic_rms`, the RMS of the length of the measured acceleration minus gravity (its median length), over all of the
  recording in which the board is in view (`src/engine/src/camera_imu_capture.cpp`). Gravity stands across a level push, so the push changes the length only at second order.
- Calculated, not measured, for a rig that is only pushed, 20 cm to each side, there and back in 2 s: 1.40 m/s² up and down, 0.07 m/s² level.
  With 10 cm: 0.70 and 0.02. The note "The rig was turned but hardly moved" is said below 0.2.
- So the note can stay although the rig was pushed forward and back and sideways as it should be, and pushing only up and down takes it away
  although the other two ways are missing. It is a mean over the whole recording, so it also goes away late.
- What it decides: only that note with its moving picture, a hint and a line of the older capture window, and the line "translation" of the CLI.
  Never ENOUGH, a check or a result.
- The note's second half, "the distance between camera and IMU only poorly", is not supported by this number, nor by one for each direction: on the
  rig's recordings such a number does not tell a good distance from a poor one (the research session's study, 2026-12-23).
- What a number for each direction, with gravity taken out, can say (`docs/evidence/camera_imu_push_number.md`): in simulation it reads a push right (1.37 of 1.40 m/s²; the other
  directions at most 0.005). Only *toward and away from the board* does it tell a push from turning: turning about a point 26 cm away reads 0.44 sideways and up and down by itself, 0.07 forward.
- The rig's five recordings (real hardware) read 0.16 to 0.25 forward; the guide's recipe with its push, simulated, 0.56. So all five were pushed less than half as much as asked, and none can show whether a strong push helps.
- Beside it, also calculated: pushing without turning lowers the mean of the turning. A weakest direction of 0.25 rad/s after 60 s is below the
  0.20 it needs after about 34 s of pushing alone, and ENOUGH is taken back. The moving picture therefore turns the rig after each push.
- Open: whether to measure it for each direction with gravity taken out, and what the note may then say. Until then no number, no limit and no
  sentence is changed.

## KI-39 Timed by arrival, one short wait of the computer looks like an IMU gap; a test fails now and then because of it — open, found 2026-12-23

- Seen: `LidarImuLive.TheRecordedStampsDoNotChangeTheVerdictOfAReplay` failed once in a suite on a loaded PC. It replays 8 s of a synthetic LiDAR + IMU recording twice at real speed, without and with the recorded
  stamps, and compares. Without them one or two scans fewer counted (72 or 73 of 75; 74 with them), and the bar "IMU without gaps" was there (97 or 98 % of the scans): seven bars against six. ENOUGH was the same.
- Cause, by reading the code: without stamps a sample is timed when it is handed on. When the program has to wait over 50 ms there (`data::kImuGapS`), that counts as an IMU gap, and each pair of scans across it is
  left out. The bar is there only when a pair was left out. No sample was missing: 3201 both times.
- Measured on this PC under load, 2026-12-23, the test alone again and again on four cores that it shared: beside seven of the longest tests 0 failures in 30 runs (load of the PC 17 to 40), beside the
  tests that ran next to it when it first failed 0 in 40 (17 to 36), beside one test of the timing pass 1 in 30 (12 to 42; 37 at the failure). So the timing pass does not make it steady. What made the program wait was
  not measured.
- Seen stronger, 2026-12-25, in a suite on this PC with the timing pass at normal priority: 62 of 75 scans counted, 83 % of the scans, and a warning on that side only, "The scans have 4 gaps, the longest 0.92 s". Seven bars
  against six and 3201 samples both times, as before. In the first 75 s or so of that pass the disk with `/tmp` was slow: `e2e_bench_recording` measured 75 MB/s and took 76 s (491 MB/s and 15.6 s in the suite before; 678 MB/s and
  15.6 s in the one after, with other heavy work held, which passed). So waiting for the disk is a candidate for what makes the program wait. Not proven: no log of load and disk was kept in the suite that failed.
- It is how the product counts times of arrival, not only the test. A replay with the recorded stamps does not have it: those times are the recording's (KI-28). KI-14 is the same question, late or lost, for what is
  *said* about missing samples; there the device's stamps decide. The gaps that leave out pairs are those of the times used for calculating: with arrival times a wait counts there.
- Not measured: whether it happens on the Jetson while recording. LiDAR + IMU cannot be collected live yet.
- Open: a steady test needs a change of its body, or of how arrival times are taken.

## KI-38 LiDAR + IMU: a LiDAR odometry that has lost the vehicle is not noticed by its own check — open, found 2026-12-23

- **The program now says it, and refuses nothing for it** (2027-01-01, step 1.4.1, checks 1.3.0): three advisory rows, the LiDAR's turning against the gyro's: `gyro_turning_share`, `gyro_largest_step`, `gyro_drift`. A result can still pass with a path that lost its way; then the result page and the terminal say by how much the two
  differ and that one of them is wrong. When they speak on right results: `docs/evidence/lidar_imu.md`. This entry stays open until they decide.
- **The same as required checks was judged, that is NOT in this program** (2026-12-31, branch `work/lidar-imu-open-place`, `research/lidar_imu/`: `GYRO_CHECK.md`, `RESULTS_JUDGE_OPEN_PLACE.md`): the LiDAR's turning against the gyro's, by its share, its largest step and its drift over 10 s. *Synthetic,* usual way: all 7 wrong results that would have passed are refused. No right one passes there with or without it; it objects to 3 of 24
  right ones, which other checks refuse too. *Real:* it refuses the usual way on all four driving recordings of the owner's robot and on Hilti in 6 of 6. The recordings below were not run with it.
- Seen on five of 15 public vehicle recordings (Zenodo 22098085, real sensors, no ground truth), algorithm defaults. Turning = sum of the angles
  of all steps, LiDAR odometry against gyro:

  | Recording | LiDAR | Odometry / gyro [deg] | Ratio | `odometry_failed_pairs` (limit 0.05) | `correlation_peak` (limit 0.90) |
  |---|---|---|---|---|---|
  | flat1 (adapted copy) | Velodyne | 2094 / 997 | 2.1 | 0 | 0.53 |
  | flat2 | Velodyne | 1109 / 761 | 1.5 | 0 | 0.67 |
  | flat3 (adapted copy) | Velodyne | 1183 / 693 | 1.7 | 0 | 0.36 |
  | Outdoors3 (adapted copy) | Velodyne | 3932 / 1919 | 2.0 | 0.31 | 0.92 |
  | field | Ouster | 1552 / 1207 | 1.3 | 0 | 0.77 |

  On the other ten the ratio is 0.90 to 1.06. The adapted copies leave out 2, 2 and 5 IMU samples whose stamps do not increase.
- The check meant to notice a failed odometry, `odometry_failed_pairs`, passed on four of the five. It counts scans whose own fit is bad or has
  too few points; a scan can fit well at a wrong place.
- **No wrong result was let through:** validation refused every one of these runs on other checks, `rotational_excitation` and
  the differences between halves among them.
- What it does: the numbers of these runs, all three flat Husky recordings among them, say nothing about the calibration method.
- The cause was not looked into. No fix and no new check yet; an idea for one is in ADR-0009.
- Runs and tables: [`evidence/lidar_imu_vehicle_runs.md`](evidence/lidar_imu_vehicle_runs.md).

## KI-37 A line of the board file with another indentation is dropped without a word — open, found 2026-12-23

- Seen: EuRoC's `april_6x6.yaml` has all its fields indented by two blanks. A line `edgeMarginPx: 0` added at its end without the blanks was not read. There was no error and no warning; the default was used: 4 px at that time, instead of the 0 stated in the file.
- Seen with this one field. That every optional field (`tagBorderBits`, `separateCorners`) behaves the same is a reading, not tried.
- What it does to a user: a stated setting has no effect. The run's record shows the value that was used (`resolved_target`), the page does not point to it.
- Next: no fix yet.

## KI-36 An AprilGrid tag can be read with a wrong number — open, seen once in a simulation, found 2026-12-23

- Seen once in 6400 searches of drawn boards (9i, board 784, blur 1.9 px, search at half size, corners not separated): tag 7 was read at (405, 91). Its true place is 721 px away, outside the picture. By calculation (405, 91) lies beside the board, above its top row, where there is no tag.
- What it does: that picture's pose is turned by 65 deg, the other 22 tags being right. `solve_pose` takes all corners read, without a check for one that does not fit. Camera + IMU then drops a picture whose fit is worse than `max_view_rms_px` (3 px), and the camera calibration drops outlying pictures; whether they catch such a case was not tried.
- The same picture searched at full size, not separated: tag 7 is not read, the 22 others are right (pose 0.07 deg off). Half size with separated corners: tag 7 is read too, but at its own place at the edge, 12 px off (KI-35).
- The search runs with `max_hamming` 2 (up to two wrong bits are allowed); a run may state another value. The cause was not looked into.
- **Real recordings, 2026-12-23, none found.** Rule written before the count: a tag is far when its worst corner is more than half a tag side from where the board's pose puts it. Rig (five recordings, 9963 pictures, 310470 tags) and EuRoC (three, 3138 pictures,
  83658 tags), full size: no far tag. Half size, rig 12-16 and EuRoC `cam_april` cam0 (87973 tags): three far tags, all partly outside the picture (40 to 48 px off, KI-35), none with a wrong number. The three rig recordings of 12-22 were not searched at half size for this.
  Control, on paper: a wrong number given to one tag in 300 pictures of each recording is found as far in 2397 of 2400 (full size); the three missed are in pictures with 4 or 5 tags.
- Where it could matter: half size is used only in the live view while collecting, on pictures 1400 px wide or more, and by `mscal detect` when asked for. Runs and validations search at full size.
- Next: no fix yet.

## KI-35 An AprilGrid tag partly outside the picture is read, with false corners — open, in 0.1.0 and in the next version unless a setting is used, found 2026-12-23

- Seen: rig recordings, and EuRoC. The tag at the picture's edge is still read, and its corners are put just inside the picture. The program has no check there.
- How often, by the rule of 9h (both corners of a side): 105 tags in 75 pictures of the rig's five recordings: 2026-12-11 10 tags in 6 of 1154 pictures, 2026-12-16 16 in 13 of 1820, 2026-12-22 33 in 27 of 2889,
  6 in 4 of 2418, 40 in 25 of 1682. The side is 1.4 to 6.9 px too far inside. EuRoC: 12 tags in three recordings. TUM-VI: none.
- An *estimate* from the board's calculated place, added after the marks had been seen, that also counts tags with one corner outside: 455 tags in 435 of the rig's 9963 pictures. Worst corner 4.5 px off in the middle, 14 px at most.
- The released 0.1.0 has it. A recording made with 0.1.0 can be calculated again with a later version. What leaving such tags out changes in a result: below.
- Checkerboard: no. The search needs the whole board, and OpenCV gives none back when an inner corner is 8 px or nearer to the edge (tried on a drawn board with OpenCV 4.5.4 in Python, not through mscal; at half size, as while collecting, between 16 and 20 px).
- **A guard is in the next version, off by default (2026-12-23):** a tag is left out when one of its corners, as handed out, is nearer than a distance to the edge of the picture. Board setting `edge_margin_px`, in the board file
  `edgeMarginPx`; 0, or no such line, uses every tag. A task stored before calculates as before. The value tried is 4 px, as Kalibr's; it was chosen after the numbers of 9h had been seen.
- **Why off:** the before/after (9i) had stop signs, one in the simulation and five cases on public recordings, and its rule then keeps the guard from being the default. Decided by the managing session on 2026-12-23 at 14:59, after the result. Both
  sides, not weighed here:
  - With the guard, simulation: rotation error of the board's pose, middle value 0.072 -> 0.057 deg, 95 % 0.450 -> 0.331, over the searches that lose a tag. Where a cut tag had been read 0.093 -> 0.061, where only whole tags were lost 0.045 -> 0.052 (middle values).
  - EuRoC camera, 12 runs: model difference to the reference 3.73 -> 2.69 px (middle value), smaller in 11; focal length error larger in 8. TUM-VI camera: 4 runs better, 8 worse, 96 the same.
  - EuRoC camera + IMU: time error 0.163 -> 0.237 ms (own intrinsics) and 0.117 -> 0.167 ms (published); lever arm error 8.9 -> 5.8 and 9.5 -> 8.3 mm.
  - One whole tag, 1.5 px inside the edge, was lost at TUM-VI calib-cam8; the fit then threw its picture out, and an Advisory check went from passed to failed.
  - Rig, no reference: the AprilGrid's focal length moves by -0.18, +0.11, 0, +0.75 and +1.51 %, the board's bend by 0.23 mm at most.
- **Set to 4 it does not catch every such tag** (synthetic scan, drawn boards turned by 0 to 45 degrees and moved over the edge). Searched at full size with separated corners none of the tags read stayed in. With corners not separated, and in the search at half
  size used while collecting, a few large or little turned tags are read with every corner 4 to 7 px inside, and stay. Their corners can be more than 10 px off. In 9i's two sets of drawn boards 20 of 2838 cut tags read stayed: 19 at half size, one at full size with separated corners.
- **What could come next, not built, a question for the owner:** a guard that leaves out only the tags that are cut, not the whole tags near the edge. In the simulation the gain is in the first and the price in the second.
- Kalibr has the same guard: `minBorderDistance`, 4.0 px by default, a tag is dropped when one corner is nearer (read in its source, `GridCalibrationTargetAprilgrid.hpp`; it checks before the corners are refined, mscal checks them as handed out).
- Table and numbers: `docs/evidence/benchmark_plan.md`, 9h and 9i.

## KI-34 An AprilGrid tag cut inside its black border can be read, with false corners — open, found 2026-12-23

- Seen in simulation only: session 13 of the simulated recipe (camera + IMU comparison), pictures drawn with a cover over a part of the board, its edge white like the paper. In 20 of 1581 pictures the pose is more than 2 deg off,
  the worst 14.7 deg; the middle picture is 0.20 deg off. (Whole rotation against the drawn pose, solved as the program solves it: `solve_pose`, the first of the two poses a flat board allows. With the
  better fitting of the two it is 21.) In all 20 the edge of the cover runs just inside the black border of a row of tags.
- What happens: the tag is still read with its right number, but its outer corners are taken at the edge of the cover instead of the edge of the tag. In those 20 pictures the largest corner error is 0.8 to 4.0 px
  (the half pixel of KI-18 taken off, which the corners used here still had; it changes no count).
- Not noticed: those poses pass the limit on the fit (`max_view_rms_px`, 3 px), and the check made on the simulated sessions (middle turning difference) does not see it, as it is a middle value and few pictures are hit.
- What it needs in real use: an edge that runs along a whole row or column of tags, inside the black border (13 mm wide on the rig's board), and white like the paper beside it.
- **Looked for in real recordings (2026-12-23, rule 9h of the benchmark plan), none found:** in about 26 000 pictures with the board (rig 12-11, 12-16 and three of 12-22; EuRoC; TUM-VI) 257 tags were marked, and none was cut by a
  cover, a hand, glare or the edge of the board. Hardly anything is held in front of the board in them, so they say little about covers. A tag partly outside the picture is another matter: KI-35.
- Next: stays open. No fix yet. One idea, not tried: compare each tag with the board fitted to the others.

## KI-33 With type larger than the desktop's the page does not hold everywhere — open, found 2026-12-23

The page is laid out for the type of an Ubuntu desktop: Ubuntu, 11 pt at 96 dpi, a line 17 px high. Seen on the PC with larger type, in Ubuntu and in DejaVu Sans, the only family of the Jetson-like image:

- **Where the sensors are** is not drawn at 1280×640 from 19 px on with Ubuntu (which has no size 18 px high) and from 18 px on with DejaVu Sans. The page then says "The drawing needs a higher window.", and the sentence with the numbers stays.
- **A warning below the headline**, in the lowest window (1016 wide, about 459 high): its end lies below the edge and one has to scroll. By 7 px with DejaVu Sans at 19 px; by 42 px at 21 px, and there "The focal length may be wrong." is out of sight before "Use this result"
  is pressed. The sign and the beginning stay in sight. With Ubuntu at 21 px too; at 20 px it fits.
- **The words of the picture "tilt"** in the narrowest panel (318 px wide), with DejaVu Sans: a little higher than their place at 19 px, all of it still to be seen; at 21 px they take four lines, the lower edge of the last is cut, and the picture gets smaller. Nothing overlaps, and the words can be read.
- **At 110 dpi**, 21 px with Ubuntu and 22 px with DejaVu Sans: the warning with a result that is out of date ends 26 and 31 px below the edge in the lowest window. The longest hints take four lines instead of three, with DejaVu Sans only.
- The height is not all: with a wider family (DejaVu Math TeX Gyre) the drawing was not whole at 1280×640 even at 17 px.
- **Not known: the type on the rig's own screen** (`docs/release-candidate.md`, B4d).
- The tests of these places set type 17 px high themselves. So they show that the page holds on the desktop's type, and nothing about larger type.
- Next: decided after B4d. If the rig's type is larger, the page has to hold with it before that version is used there.

## KI-31 The fisheye fit drops either no picture or a third of them, by tiny differences — open, found 2026-12-23

- Seen: TUM-VI calib-cam1 at 1024 px, cam0: of 50 pictures either none is dropped, or 12 to 16. Default run and five subsets, with the program before and after KI-18: 50 pictures in some runs, 34 to 38 in the others.
- Cause, *read in the code, not proved*: OpenCV's test for badly determined pictures. mscal answers it by dropping the picture and trying again. Half a pixel, or one picture less, is enough to change what it says.
- Effect: the same recording gives slightly different intrinsics (cx and cy by up to about 0.2 px). It blurs every comparison: the rotation error of camera + IMU goes from 0.062 to 0.067 deg when 34 pictures become 33.
- Benchmark cases it reaches: in the comparison for KI-18, among the separated corners, all runs of calib-cam1 1024 px cam0 but one, and calib-cam4 512 px (cam0 and cam1, two subsets each, by 1 to 2 pictures). Through the intrinsics also camera + IMU with
  mscal's own intrinsics at 1024 px, cam0, calib-imu1 to 4. 1024 px cam1 kept its pictures.
- The verdict follows it: with 50 pictures `radial_coverage` passes, with 34 to 38 it fails, in all twelve runs. The test `e2e_cli_datasets_tum1024_camera_imu` had rested on the dropped pictures and now asks only that the verdict follows the reach. **When the fit is stable, that step gets a
  definite expectation again.**
- Next: no fix now. A task of its own later.

## KI-30 A result near a limit can pass or fail by half a pixel — open, no fix planned, found 2026-12-23

- The usable picture radius is counted in 2 px rings around the principal point, and the outermost ring counts when half of it is lit. Seen in seven TUM-VI runs, with the
  same pictures and the same distortion: half a pixel made the radius smaller by 6 to 25 px, and `distortion_monotonic` or `extrapolation_ratio` turned from failed to passed. No verdict changed by that.
- Three verdicts did change with KI-18, all at calib-cam1 1024 px cam0: default failed → passed, subset 1 passed → failed, subset 3 failed → passed. There the pictures kept decide (KI-31), not the radius.
- No limit was changed. Near a limit, read the value and not only the outcome.

## KI-26 Intrinsics exported from mscal and imported again have lost where they came from — open, found 2026-12-23

- Read in the code: an imported camera calibration is an outside one. That it was once calculated by mscal, from which board and with which version, is not kept.
- Effect: the note about old AprilGrid corners (KI-18) cannot appear for it. A camera + IMU calculation then uses intrinsics with the half pixel together with corners without it, and nothing says so.
- Until then: calibrate the camera again instead of importing an old AprilGrid result. Next: to be decided.

## KI-32 A stored result that is not valid any more was not always spoken of first — in 0.1.0 (4922a9b, by reading), fixed in the next version

- When: on step 3 with live sensors chosen in Settings, the page said "Choose a recording" and nothing of the result. On every step, "Not finished" came before the result.
- What a user saw: the step's button said "out of date", but not why, nor what to do. No result was shown as better than it is.
- Fix: such a result comes first with its reasons; the rest stands below as a note, and "Check it" is still offered; the line under the headline then names it. With a valid result the order is as before, and "Not finished" says that the
  result in use stays in use. "Save result…" is off under "Do not use this result"; Advanced still exports it with the reasons, not as a formal result.
  Tests: `GuiLook.AResultThatIsNotValidIsSaidBeforeAnythingElse`, `GuiLook.NotFinishedLeavesTheResultInUse`.

## KI-29 Step 2 could be started when it could not succeed — in 0.1.0 (4922a9b, by reading), fixed in the next version

- When: the camera's calibration (step 1) is there but out of date, for example after stricter limits were applied to it under Advanced and it did not pass them.
- What a user saw: step 2 offered "Start collecting", or said "Collect and compute again." on its old result. The recording could never become ENOUGH, and a run was refused
  ("the Active camera_intrinsics result is not valid"). A note said "calibrate the camera again first", but only once collecting had begun. No wrong result came of it, only a recording for nothing.
- Cause: the page asked whether a camera calibration is in use, not whether a run would take it.
- Fix: one rule in the engine (`usable_as_input`) for the page, for judging the recording and for starting the run. The page says "Camera first" and Start is off. A calibration that was only
  checked by an older program is still taken. Tests: `GuiLook.CameraFirstAlsoWhenItsCalibrationIsOutOfDate`, `GuiLook.ACameraCheckedByAnOlderProgramIsStillTaken`.

## KI-28 A replay did not hand on the stamps a recording was made with — in 0.1.0, resolved for the next version

- Seen: `mscal collect --replay` and the page's "Recording" source gave each sample the time it arrived at in the recording as its device stamp, so every clock looked as if it ran well.
- Fix: both hand on the stamps in `device_stamps.csv`, and each sample comes as late as it came when it was recorded. A sample without a stamp comes without one. Datasets that
  have none are played as before. `mscal record --replay` is unchanged.
- The other two steps: the camera's own step does not read the stamps; it judges "held still" by the arrival times, which are now exactly those recorded. For LiDAR + IMU the IMU's stamps
  decide only what is said about lost samples and about a clock that stands still, as for the original recording; the matching goes by arrival as before.
- Differs from live: the delays are the recording's, not new ones; samples lost before the recording stay lost; ROS header stamps are called "its own clock" in a replay.

## KI-24 A picture that OpenCV refuses ended the program in the search — resolved 2026-12-23

- Seen: by reading, and with a synthetic file: a PNG whose header claims 40000 x 40000 makes `cv::imread` (4.5.4) throw. The pictures are searched on several threads, and an exception that
  leaves a thread ends the program. Not seen on a real recording.
- Where: in 4922a9b in the run's search (`detect_frames`) and in the search after Stop (`CaptureSession::preload`); since 8f7ebd2, on `next` only, also in the run's print decision.
- What a user would see: the program disappears in the middle of the calculation or of the check, with nothing on the page. On the command line, `mscal run` on 30 pictures with that file among them:
  `terminate called ...`, exit 134; the next `mscal` command recorded the run as aborted. Now the run fails with the file's name, exit 4 (both 2026-12-23, checkerboard and AprilGrid).
- Not the likely damage: a PNG that was cut off (tried at 0 to 99.9 % of its bytes) does not throw. It comes back empty: the run leaves the picture out, and the check after Stop says which file cannot be
  read. A JPEG that was cut off comes back with a part of the picture.
- Fix: all three searches turn the exception into an error that names the file. Tests: `Print.APictureThatThrowsIsAnErrorNotTheEndOfTheProgram` and the one of the same name in `CaptureTest`.

## KI-27 The limits of one task could judge the adopted result of another — in 0.1.0 (4922a9b), fixed in the next version

- Needs all of this: two tasks for the same sensors and the same method, limits applied in both ("Apply acceptance settings" on the Task page, or `mscal task
  acceptance`), and as many times in one as in the other. The simple page cannot change limits.
- Effect, on the adopted result of the first task:
  - The second task's stricter limits: a good result is shown as "Outdated — acceptance settings changed".
  - The second task's looser limits: **a result that fails its own limits is shown as "Adopted"**.
  - Such a result, once replaced by another, could be adopted again through the second task's judgement.
- Cause: applying limits judged the adopted result whichever task it came from, and the state was read from the newest judgement with the same revision number,
  whichever task that was made for.
- Is a workspace concerned? Compare `task_id` in each file of `validations/` with `task_id` in `runs/<its run_id>/run.json`. Different, and the
  `acceptance_revision` equal to that of the run's own task (`tasks/<id>.json`): concerned.
- Until then: apply the first task's own limits once more. Its result is judged again and shown right, as long as the numbers stay different.
- Fixed: limits judge only a result of their own task, and only such judgements count, for the state, the shown checks and adoption. Nothing stored is changed; an
  old workspace reads right as it is.
- Evidence: synthetic tests (`TwoTasksTest`: they fail on the old engine): state, step label, checks shown, adoption, export, input check of a new run. `mscal status`,
  the test for a concerned workspace and the way out: tried with the program before the fix, on a synthetic workspace. The Status page takes the same state: from
  reading.

## KI-25 A long recording name can squeeze the bars while "Computing…" is shown — in 0.1.0, resolved for the next version 2026-12-23

- In 0.1.0 (4922a9b) the page says "opening dataset <name>" while computing. A name wider than the panel, by its length or by the font, makes the panel too low and
  squeezes its bars for as long as that is said. Cosmetic: no number and no verdict is affected.
- Found by two look tests on emulated ARM64, reproduced on the PC with another font. 0.1.0 has the same code as far as read; not tested on that version.
- Fix: the name may go on to the next line at a "_" (b5a33f0). The look test has a long name of its own.

## KI-23 A bent board gives a wrong focal length — a check says so since 2026-12-23, open until the ruler, found 2026-12-22

- Seen: the rig's AprilGrid gives 2173 px, the checkerboard 2420 px. The AprilGrid is bent: its edges 7 mm (left, right) and 3 mm (top, bottom) behind the middle, as
  far as pictures of three days tell. With that shape it gives 2383 to 2401 px. The ruler has not confirmed it yet.
- Cause: every calculation takes the board as flat. In a simulation 4 mm cost 80 px of 2420.
- Effect: intrinsics and distances from that board are wrong. The error shown stays under 1 px. The intrinsics in use come from the checkerboard. That one is
  probably twisted by about 1 mm, worth 0.3 % of the focal length; the method is good to 1 to 2.5 mm.
- **Built 2026-12-23 for the next version, a candidate until the ruler:** a note in the program when a board seems bent by more than 3 mm along its rows or columns. It never fails a result. On the public boards it does not warn (22 default results, 110 subsets; 11 subsets cannot tell). On the rig's AprilGrid it
  warns in all five recordings, on the rig's checkerboard not. Method, controls and every run: `docs/evidence/benchmark_plan.md`, amendments 9e and 9f.
- **Quiet does not mean flat.** 3 mm is what the method can tell from flat on the public boards, not what harms a result: in simulation 2 mm already cost 1.3 to 1.6 % of the focal length. A twisted board (corners alternately up and down) is not judged.
- Method and limit were fixed after seeing the data. The ruler on the rig's two boards is the first independent check. Expected: AprilGrid about 6 to 7 mm at both ends along the middle row, about 2 mm along the middle column (less certain); checkerboard under 1 mm along rows and columns.
- On the simple page the warning stands with a sign right below the headline, above the bars, in one short sentence; the whole one is under Details.
- Where: Advisory `board_shape` of the intrinsics validator 1.5.0. The bend along rows and columns with its uncertainty, and the twist (not judged), are always in the record and in Details; without a value they say why. Older validations do not have it.
- The program's own code gives the values of the table on all 138 runs, to 0.0001 mm, and no value on KITTI's 120. It takes 20 ms on the PC for a run of about 50 pictures, 65 ms at most. Not measured on the Jetson.
- **On the rig's checkerboard the check is misled the same way (2027-01-01).** For the result in use it notes about 1 mm hollow along the rows, and the owner's straight edge says the short edges lie back
  ([result](evidence/board_bend_result.md)). It stays quiet there, under its limit of 3 mm. So its values of about 1 mm cannot be relied on for this board. The twist of about 1 mm above comes from the same kind of solve; the owner's words neither confirm nor refute it.
- Through the program itself, two rig recordings of 2026-12-11 (rig recordings, without a known truth until the ruler): AprilGrid +7.0 ± 0.5 mm along the rows and +2.4 ± 0.5 mm along the columns, said to be bent; checkerboard -0.6 ± 0.6 and +0.3 ± 0.5 mm, quiet. Both fail the validation, for other reasons.
- Next: the ruler; a flat AprilGrid. `docs/evidence/two_boards.md`.

## KI-22 On the rig's AprilGrid pictures the corners are in effect not refined — open, cause measured 2026-12-22

- Seen: two rig recordings (2026-12-11 19:24 and 2026-12-16), searched *not separated*. Start the refinement half a pixel further left and up, and the
  corners end up about 0.44 px further left and up, on average. On EuRoC they end up in the same place (0.01 px).
- Cause: the rig's pictures are blurred by 1.8 to 1.95 px (EuRoC 0.7 px), and the refinement looks only 2 px around. The gaps are not the difference (0.7 and
  0.5 px). The blur falls with distance, by 0.8 to 1.6 px per metre between 1 and 2 m, and
  hardly depends on movement: the lens seems to be focused further away.
- Effect: the corners are only as good as the tag search leaves them. **Not** the cause of the AprilGrid's short focal length: that stays with well
  refined corners, and comes from a bent board (KI-23).
- **Tried 2026-12-23 (A2) and decided: no change.** Eight other ways were compared with today's 2 px window: 3 to 6 px, three windows that grow with the tag, and no refinement at all. By the rule written before the run all are out. The managing session kept to the plan, and
  the next version does not wait for this. Table: `docs/evidence/benchmark_plan.md`, amendment 9d. Windows of 4 to 6 px, proposed here before, are worse in the simulation wherever black squares are near.
- **Corners at the crossings with the small black squares: rests until new recordings** (`docs/evidence/aprilgrid_crossing_stated.md`). On the rig they are lost with distance (83 % usable under 1.6 m, 3 % beyond 2.3 m in 174713) and with tilt, not with turning.
- **A lead, not a result:** no refinement is better than today in 439 of 461 simulated kinds of pictures (RMS 0.12 against 0.54 px). It is out by the rule: worse in 7 kinds, all without a gap between the black squares, and 9 signs, most at calib-cam1 512 px cam0, which is
  searched with the wrong print (KI-17).
- **EuRoC cam0 is open.** KI-18 moved it away from the published values (model difference 1.74 → 2.32 px, cx -1.68 → -2.29 px) and no window brings it back. It is the only development recording that is really not separated, so the only public one that shows what happens to such a board. The rig's
  board is decided *separated* on all five recordings, and separated corners are not refined; EuRoC speaks for the rig only where its board is searched as not separated.
- Next: a new test with its own rule, written first, on data that is really not separated; the owner's new recordings with both boards and the ruler are the natural data. Not started. Until then add
  pictures at 2.5 m to the near tilted ones, not instead of them; whether 2.5 m is sharp enough is not known. Numbers: `docs/evidence/two_boards.md`.

## KI-21 While collecting, camera and IMU are timed by arrival, not by their own stamps — in 0.1.0, built for the next version 2026-12-23, open until seen on the rig

- Seen: the live count takes the time each sample arrived. The run takes the sensors' own stamps where they run, by a line fitted through all of them
  (docs/timing.md). The stamps do reach the page with every sample; the live count does not use them.
- Effect: the page's numbers are lower than the run's: correlation 0.852 against 0.917 on the rig's recording 3. So the page cannot use the run's limit (KI-19).
- What it takes: fit the line on what has come so far, and time the pictures again when the line moves. A sensor whose stamps stand still (the IMU in
  recording 1) or jump (the camera in recording 2) stays on arrival anyway.
- Not a full cure: recording 3 passes the run's 0.9 and would still be below it in 7 to 23 % of the moments while collecting.
- Design, what can go wrong and how to test it: last section of `docs/evidence/camera_imu_live.md`.
- Built 2026-12-23 for the next version, for camera + IMU: rule and tests in `docs/timing.md`. LiDAR + IMU still counts by arrival.
- Replayed on the PC: recording 3 now shows 0.913 where the run has 0.917 (0.855 before), when every picture is looked at. No stream went back and forth.
- Left: none of the rig's recordings turns enough for ENOUGH, so ENOUGH on the sensors' own stamps has been seen in tests and half simulated data only. CPU on the Jetson: not measured.

## KI-20 The scale of the camera's path comes out far too small when poses are noisy — open, found 2026-12-22

- Seen: the rig's recordings of 2026-12-22: 0.15 to 0.17 instead of 1. `trajectory_scale` fails, as it should.
- Cause: the fit treats the noisy side as the known one, and noise pulls the slope towards 0. Poses from partly seen boards are the noise.
- Effect: the lever arm is not usable from such recordings. No wrong result passes because of it: the check catches it.
- Proposed, not built: exchange the two sides; numbers and what is unexplained in `docs/evidence/camera_imu_live.md`.

## KI-19 Camera + IMU could say ENOUGH when the pictures follow the IMU nowhere — closed 2026-12-22 for that case, open for a grey zone

- Seen: synthetic. The board's pictures and the turning did not belong together at all, and the page's count was enough. The run on such a bag: turning
  0.491 rad/s, correlation -0.15, fails its `correlation_peak`.
- Cause: a pair is left out when it disagrees three times as much as the usual pair. If all disagree, none is left out. The run has the same rule.
- Closed: the page, `mscal collect` and `mscal review camera-imu` judge the correlation too, once the turning is enough: from 0.5 while collecting, with the
  run's own limit after Stop and in the review. 0.5 rests on four recordings (`docs/evidence/camera_imu_live.md`).
- Open: between 0.5 and 0.9 ENOUGH can be taken back after Stop. Below 0.8 it carries a note; between 0.8 and 0.9 it says nothing. KI-21 narrows this.
- Observed 2026-12-23 (half simulated, one run, build 95b38ca): EuRoC with the rig's delays, the camera's clock set forward by 0.3 s at 65 s, after ENOUGH. The page stayed at ENOUGH, "Press
  Compute." without a note until the end at 72 s. The check then timed the camera by arrival and refused: 0.80 of 0.9, with the advice to turn more slowly, which was not the cause.
- Narrowed for the next version: while the clock is checked the page asks for about 10 s more. Once a clock has failed, the note names it and shows for all below what the result needs, and the
  advice after Stop, in the review of a recording and beside a result that failed for it names it too. Not changed: ENOUGH is still said from 0.5, so such a recording is still refused after Stop.
- Open, wording: with that note the page still says "Press Compute." under ENOUGH, above a note that the check after Stop will probably refuse it. Two messages that pull apart; look at it with KI-21.

## KI-18 AprilGrid corners were off by half a pixel — in 0.1.0, corrected for the next version 2026-12-23

- Seen: a simulated AprilGrid with known corners. Searched with the black squares separated, all corners are shifted by +0.5 px in x and in y.
  Not separated they are not, as long as the picture is sharp; on the rig recordings they are shifted too (about 0.44 px).
- Cause: the AprilTag library counts from the edge of the first pixel, OpenCV and the rest of mscal from its centre. The 0.5 was not subtracted.
- Effect, separated: a principal point too large by 0.5 px in x and in y; focal length and errors do not change, so nothing on the page told. Checkerboard results are not affected.
- Fix: it is subtracted for all AprilGrid corners. New versions: camera_intrinsics 1.3.0 (its validator 1.4.0), camera_imu_rotation 1.5.0, camera_imu 1.6.0, lidar_camera 1.7.0.
  Older results stay as they are. Where an older AprilGrid camera calibration in use meets newer corners, page, Details, report and command line say so and advise to calibrate the camera again.
- **Stop signs fired** in the comparison (22 lines), and the work went on after two proofs and a decision of the managing session. EuRoC cam0 (not separated, refined) is open: the change does not help there and may harm a
  little (KI-22). The proof that the half pixel is right is the simulation, not the recordings. All of it: `docs/evidence/aprilgrid_half_pixel.md`.
- The rig's board: *separated* on all five rig recordings by the print decision. The change is -0.500 px there by the code, not measured on rig pictures.

## KI-17 How an AprilGrid is printed could be decided wrongly — resolved 2026-12-22, except for very small tags

- Seen: the rig recording of 2026-12-16. "Separated corners" was taken when it showed at least twice the tags; here it was 696 against
  494, so the other was taken. Calculated with separated corners the same recording gives a correlation of 0.95 instead of 0.54.
- Effect: board poses that are wrong by a little everywhere: the camera + IMU result fails. What was concluded in 2026-12 about
  the rig's camera + IMU recordings was calculated with the wrong print. Those runs stay as they are.
- Fix (owner, 2026-12-22): the way whose corners fit a flat board better, one rule for run, collecting and check; what is stated is never
  decided; Settings has the choice; every new result says which was used. Right on the five rig and two EuRoC recordings.
- Left: TUM-VI at 512 px. Hardly any tags are read, and 4 of 12 recordings are still decided wrongly: state the board there. An
  overexposed board with small tags can be decided wrongly too (simulation).
- Little evidence: two boards and two cameras. Numbers and limits: `docs/evidence/aprilgrid_print.md`.

## KI-16 "Nearly there" can take long, and closing a collection waits for the trial fit — on the PC gone since 2026-12-23 (next version); open until it is measured on the Jetson, found 2026-12-22

- Seen: camera step, EuRoC `cam_april` replayed in real time. "Nearly there: hold on" stood for 9 and 11 s on the PC and about
  16 s on the rig's Jetson (one run). With only the fit slowed five times it stood for 114 s, ten times: not over after 164 s.
- Cause: ENOUGH waits for a trial fit that has the newest pictures, so for the rest of the running fit and usually one more. A
  fit takes 0.3 to 0.6 s with 20 pictures, 3 to 5 s with 40, 9 to 15 s with 55 (measured 2026-12-23, PC alone, three recordings; the 15 s
  hold a second solve without the outliers). The day before, 7 s were noted for 55: other pictures; the reason was not looked into.
- Effect: ENOUGH comes late, not wrongly. Stop is always possible, and the check of the recording decides: six replays stopped
  before the page had said ENOUGH were all enough.
- Also, from reading the code and not measured: a collection that is closed, or replaced by a new one, while a fit runs waits
  for that fit, and the page stands still meanwhile.
- Where the time goes: 97 to 99 % is OpenCV solving its equations by SVD. By LU, and without the uncertainties, one solve of 55 pictures takes 0.13 to 0.23 s
  and gives the same focal length to 0.0000001 px (measured on the PC, nine sets of pictures).
- **Built 2026-12-23 for the next version:** the trial fit while collecting is solved that way: 0.25 s instead of 15 s with 55 pictures (PC). When it fails, or its error is above the limit, it is done again in full. The check after Stop stays full.
  In 12 runs over real recordings ENOUGH, every bar and the pictures left out were the same at every picture. Rule (written first) and result: `docs/evidence/benchmark_plan.md`, amendment 9g.
- **The gain depends on the error being under ENOUGH's limit (0.95 px while collecting).** Above it both are solved, which takes as long as before and a little more. So on the
  rig's AprilGrid of 2026-12-11 (the board that seems bent, error around 1 px): 50 of 51 pictures. And on TUM-VI's fisheye lens, which the trial's model does not fit: all 85, with the same answer both ways.
- **Measured again on the PC, 2026-12-23:** the same recording in real time, old and new in turn, five replays each that reached ENOUGH. "Nearly there" stood for 1.3 to 5.8 s in all with the full
  fit and for 0 to 0.25 s with the quick one. ENOUGH came at 54.7 to 60.4 s, now at 52.3 to 53.2 s. The 9 and 11 s of the day before did not come back with the full fit
  either; the program had changed since and the reason was not looked into.
- Closing in the middle, three each: once a full fit was running, and it took 0.9 s; with the quick one 0.05 s at most. The page's own window was not looked at.
- Not measured: the Jetson.
- On a slower computer the board must be held still longer before a picture is taken: the live view has to see it twice in the same place. On the rig's Jetson about
  0.4 s, *calculated* from the replay log of 2026-12-22, not measured with a person.
- **What that guard does not cover:** a fast fit with a small error is not solved a second time. When LU cannot solve the equations it takes no step, and OpenCV ends as
  if it were done. The error shown is then still the true one of that camera, but tilt and principal point may not be the best ones, and nobody is told. (Read in OpenCV's
  source, 4.5.4 and 4.8.0.)

## KI-15 A corner is asked for, and its pictures are refused as not new — explained on the page since 2026-12-22; the check counts holds since the same day

- Seen: emulated ARM64, scripted boards: 319 of 324 px reached, "Bring the board right into the top left corner", and none of the
  far-out pictures shown was taken. The same rule on the rig recording of 2026-12-11 at 19:16 (every picture searched): still pictures
  reaching 994 to 1036 px were refused, and the reach stayed at 921 of 944 px.
- Cause: a picture is taken when position, size and tilt differ enough from those taken before (`min_novelty`). How far out it
  reaches does not count, nor that the earlier one like it is held out of the fit. The choice after Stop has the same rule.
- Effect: ENOUGH comes late or not at all. A slow computer meets it more often, as it leaves out pictures.
- Shown: the page and `mscal collect` then say to tilt the board differently. Which pictures are taken has not changed.
- Since 2026-12-22 they also ask for each corner a second time, tilted another way, once the corners are far enough out (`docs/adr/0008`).
- Also since then: a picture refused in the corner asked for that is not far enough out says how much further, and to tilt. Before, the
  page went on asking for that corner without saying why nothing was taken (seen in a test on a slow computer: 303 px, 307 reached
  in another corner, about 325 needed).
- Compared on seven recordings (2026-12-22): keeping the best of alike pictures instead of the first, by four rules. None mends the recording
  that stops short of a corner, and no result gets clearly better, so the rule stays. What goes with enough reach is several visits to the
  corners: `docs/evidence/alike_pictures.md`.
- `radial_coverage` counts one hold of the board once since validator 1.3 (2026-12-22), and ENOUGH needs two visits to the corners.
  Before, two pictures of one moment could carry the outer part of the image alone: the rig's intrinsics of 162 pictures passed that way.
  Results in use stay in use. What changed, for which results, and why: `docs/evidence/corner_reach.md`.
- Limitation: a hold is told by pose and time. The same pose 2 s later, or another tilt at once, counts as a second look. The page asks
  for more than that, the check does not.

## KI-14 IMU samples that arrived late were reported as missing — resolved 2026-12-22

- Seen: 2026-12-22, a rig recording replayed at real speed on a busy PC. All 9139 rows were there, 10.0 ms apart by the
  device's stamps, and "about 234 of 9373 IMU samples are missing" was said (215 in a second replay).
- Cause: the estimate looked at the host's receive times only, and a held-up computer spreads those like a loss.
- Fix: the device's own stamps, which every recording keeps, say what was lost, when its clock runs (increasing, at the
  host's pace, no step). Otherwise the receive times, as before: the rig's IMU without satellite time is such a case.
- Not changed: the gaps that `imu_support` and the lever arm look at. They are those of the times used for calculating.
- **What covers `device_stamps.csv`.** It is not in a dataset's fingerprint: adding it would make every recording imported so far
  read as changed. Since camera_imu 1.4 (later the same day) it decides when samples were made, so the run keeps the file's
  sha256 (`diagnostics.stream_times`) and a validation compares it: an edit after the run makes the result incompatible, as any
  other changed data does. An edit between the import and the run is **not** noticed; the run then records the edited file.
  Proposed, not built: a fingerprint that includes the file, for recordings imported from then on.
- IMU noise still uses the arrival times, and `rate_jitter` refuses them when they are uneven. It takes hours of standing still, where
  a line through a drifting clock would put the clock's own noise into the result; that has not been looked at.
- Evidence: `docs/evidence/imu_loss.md`.

## KI-13 ENOUGH was not steady at the limit, and could be refused after Stop — resolved for the camera step 2026-12-22

- Seen: a rig recording of 2026-12-11 switched between ENOUGH and NOT ENOUGH; EuRoC `cam_april` stopped at the first ENOUGH
  was refused by the check of the recording. Compute then calculated anyway, and the result failed.
- Causes, fix and limits of the fix: `docs/adr/0008`, "Steady while collecting".
- Left: camera + IMU and LiDAR + IMU enter ENOUGH at the limit itself, without a margin.

## KI-12 Short IMU gaps about once a second can leave a lever arm slightly off that passes — open, shown since 2026-12-17

- Seen: 2026-12-17, EuRoC `imu_april` with gaps made by a script. Of 117 damaged copies that passed every check, 10 were out of the
  benchmark tolerance: lever arm 20.3 to 28.6 mm off (limit 20 mm; undamaged 9.1 mm), or rotation 0.51° and 0.53° (limit 0.5°). None
  of 105 damaged TUM-VI copies.
- Cause: the lever arm needs about 1 s without a gap at a time. Such gaps leave most pairs (`imu_support` passes) and few
  of those seconds, in both halves alike, and two thin halves can agree by chance.
- Shown: Advisory `lever_arm_support`, below half of the windows, with the count in its reason. It decides nothing.
- Not closed: as a deciding check it refuses all ten at 0.5, and about three quarters of the good results of these damaged recordings
  too. The owner's decision; numbers in `docs/evidence/imu_loss.md`.
- Recordings without gaps are not affected.

## KI-11 Unusable IMU rows were dropped without a word, and the noise result changed — resolved (reporting 2026-12-16, acceptance 2026-12-17)

- Seen: 2026-12-16, same review (synthetic test). The CSV readers skipped a row with too few columns, text, `nan`,
  `inf` or an overflowing value, and kept no count. With every other row of a 200 Hz recording unusable,
  `mscal dataset timing` said 100 Hz and `findings: none`: each interval doubles, so nothing jitters or reaches the
  3x gap limit.
- Effect: on 700 s of synthetic white noise, accel y noise density read 1.011e-3 instead of 7.18e-4 (+41 %, the
  square root of the halved rate). On 8000 s of the same, where the duration check no longer helps, the run **passed**.
- Reporting (2026-12-16): unusable rows are counted and named by `mscal dataset timing` and in the runs' messages.
- Acceptance (owner's request, 2026-12-17; evidence in `docs/evidence/imu_loss.md`). No limit on the missing share:
  half of the samples lost evenly does a motion-based calibration no measurable harm, while a few long gaps do.
  - The readers estimate the samples missing from the intervals, whether or not a row was left behind, and every
    reader leaves unusable rows out (the `.npy` reader kept them as NaN).
  - IMU noise: `rate_jitter` (limit unchanged) compares the longest interval with the sensor's own, so the recording
    above fails, with the size of the error in the reason.
  - Camera–IMU (both kinds) and LiDAR–IMU: motion across a gap over 50 ms is left out instead of interpolated, and the
    new Required check `imu_support` asks that at least half of the frame or scan pairs remain.
- Effect on existing workspaces: stored validations do not change. Validating a camera–IMU or LiDAR–IMU run made before
  this **again** gives Inconclusive ("run the task again"), because such a run did not record its gaps.
- Control: results and earlier checks are identical in five runs on three real recordings without loss. The rig's healthy recording
  of 2026-12-16, whose receive times arrive in bursts, reports no loss.
- Limits: the 0.5 rests on one marginal case, and is carried over to LiDAR–IMU without evidence of its own. Loss so
  regular that a steady slower rate is left cannot be seen when no row is left behind.
  In a stream that arrives in bursts, a loss shorter than 50 ms looks like a late arrival and is not counted.
- Still silent: the camera–IMU review window (it takes this over with the integration of `vnext/simple-collect`), and an
  image list (`data.csv`) row whose timestamp cannot be read (a listed image that is missing is counted).
- Tests: `ImuRows.*`, `EngineTest.DatasetTimingFindsGapsAndSteppedClocks`, and those listed in the evidence file.

## KI-10 A number too large in the input aborted mscal with a core dump — resolved 2026-12-16

- Seen: 2026-12-16, same review as KI-8 and KI-9 (synthetic test, no external data). `std::stoll` and its
  siblings throw `std::out_of_range` on a number too large for the type; three callers did not catch it, so
  the process called `std::terminate`. Each was reproduced on the command line before it was fixed:
  - `mscal dataset import <folder> --reader image_folder` on a folder holding `99999999999999999999.png`:
    `terminate called after throwing an instance of 'std::out_of_range' ... what(): stoll`, SIGABRT, core
    dumped, exit 134 (`dataset_reader.cpp`, the all-digit file name read as a nanosecond timestamp).
  - `mscal dataset import imu.npy --reader tum_vi_npy` on an npy header saying
    `'shape': (99999999999999999999999, 7)`: the same abort in `stoull` (`imu_readers.cpp`).
  - `mscal history` in a workspace holding a `run.json` with `"schema": "mscal.run.v99999999999999999999"`:
    the same abort in `stol`, in the schema comparison added that same day for KI-9
    (`workspace_store.cpp`) — a new line of code with the same defect, which is why this is a class, not
    three mistakes.
- Fix: `core/parse.hpp` — `parse_int64`, `parse_uint64`, `parse_double`, each taking the **whole** string and
  returning nothing when it does not fit, is not a number, or (for the double) is not finite. Every
  conversion in `src/` and `apps/` now goes through them, including the ones that were already wrapped in
  `try` (the recording check, the timing report, the EuRoC image CSV, the DSO parameter reader, `--set` on
  the CLI, the bench's sysfs reads), so there is one rule instead of a habit. After the fix each case says
  something and exits properly: the file names are read as "no timestamps" and `mscal dataset timing` says
  `images: no timestamps (time-based calibrations cannot use this stream)`; the npy is refused with
  `error: npy shape is not a size this build can hold [data.format]`, exit 1; the record is reported as
  unreadable, naming the schema it holds, exit 0 (KI-9).
- Guard: `tests/number_parsing.py` (ctest `number_parsing`) fails the suite on any new `std::stoi/stol/stoll/
  stoul/stoull/stod/stof/stold` in `src/` or `apps/`, in the style of `tests/image_reads.py`.
- Tests: `Parse.WholeStringOrNothing`, `ImageFolder.FileNamesTooLargeForATimestampAreNotTimestamps`,
  `TumViNpy.AShapeTooLargeToHoldIsRefused`, and the schema case in
  `StoreTest.UnreadableRecordsAreAccountedForNotDropped`.
- Malformed *rows* are KI-11.

## KI-9 A record that could not be read was dropped from every list without a word — resolved 2026-12-16

- Seen: 2026-12-16, same review as KI-8 (synthetic test, no external data). `load_all` and `runs()` kept
  only the records that loaded (`if (r.ok())`). A truncated `run.json` therefore vanished from
  `mscal history` with exit 0, and `mscal workflow` quietly read "0/1 calibrations adopted" — the same
  text a workspace with no run at all would print. A record written by a *newer* mscal was indistinguishable
  from a damaged one: both were simply absent.
- Fix: `store::WorkspaceStore::unreadable_records()` reads the record directories again, read-only, and
  returns one sentence per file it could not read. It is a scan, not an account kept as a side effect of
  earlier list calls: `mscal status` reads the Active records by id and never lists the others, so a cache
  filled by list calls would have said nothing there (and could go stale in the GUI, which holds one store
  open). `mscal history` and `mscal status` print a note naming the file, the GUI's history page shows the
  same sentence above the table, and `plan_workflow` puts it at the top of its notes, so the workflow page
  and `mscal workflow` say it too. Exit codes are unchanged: being unable to read a record is not by itself
  a failed command.
- Cost, measured on a copy of the largest workspace blown up to 549 runs, 488 validations and 2.1 GB
  (no real workspace is near this): `mscal status` 0.18 s, `mscal workflow` 0.28 s, `mscal history` 1.22 s;
  on the largest real workspace, 0.05–0.06 s.
- The `store.schema` message now says which side is newer — "it was written by a newer mscal; this build
  reads 'mscal.run.v2' and 'mscal.run.v1'. Update mscal, or read this workspace with the version that wrote
  it" — instead of only naming the two schema strings.
- Not changed: the torn last line of `events.jsonl` is still quarantined on open and reported through
  `OpenReport::quarantined_event_line`; that is designed behaviour with its own test.
- Control: 5099 real records in the 650 workspaces on the development PC (755 runs, 1949 validations, 755
  tasks, 728 datasets, 262 parameter sets, 650 workspace documents) were parsed read-only by a script that
  compared their schema with the versions this build accepts: none differs (field types were not checked). 647 of the 755 runs are `mscal.run.v1`
  and 6 of the tasks are `mscal.task.v1`, so the previous-schema path is exercised by real data.
- Tests: `StoreTest.UnreadableRecordsAreAccountedForNotDropped` and the last part of `e2e_tampered_records`
  (a truncated `run.json` for the adopted run, a truncated one for a run nothing points at — which only a
  scan can notice — then the same file as `mscal.run.v99`, and each restored afterwards).

## KI-8 A sealed record changed after sealing was still reported as valid — resolved 2026-12-16

- Seen: 2026-12-16, system-level quality review of the release candidate (synthetic test, no external data).
  Every sealed record carries `content_sha256`, the hash of its own content, and the export copies it into
  the report as provenance — but nothing ever recomputed it. In a workspace built by the normal flow,
  changing `result.intrinsics.fx` from 500.22 to 9999.0 and `cx` from 320.03 to 1.0 inside a sealed,
  validated and adopted `run.json` left `mscal status` saying `state Adopted`, `mscal history` saying
  `acceptance passed`, and `mscal export` producing a **formal** export whose
  `provenance.run_content_sha256` did not match the content it shipped.
- Cause: the hash was written at seal time and read back only to be printed. `WorkspaceStore` had no
  verification entry point, so no caller could have checked it.
- Fix (`store::WorkspaceStore::verify_seal` / `verify_run` / `verify_validation` / `modified_artifacts`,
  `engine::Engine::seal_problems`): the record file is re-hashed **as stored** and compared with the hash it
  carries; a run's artifact hashes are re-checked too. Reading and listing never consult this, so a damaged
  record stays visible and is named; an acceptance validation (`store.seal`), an adoption, and a formal
  export refuse it, and the Active slot reads `Not valid — a sealed record has been changed`
  (`SlotIssue::Changed`, the same text in the CLI, the GUI and the export).
- A record that carries **no** content hash is the same problem, and is refused by the same gates: a run is
  sealed as soon as it stops running (succeeded, failed or aborted alike) and a validation is sealed when it
  is written, so an empty `content_sha256` on either is damage, not an exemption. Without this, blanking the
  field — the one edit a content hash cannot catch — restored the whole defect, including the artifact check.
  Checked in `e2e_tampered_records`; no record written by any version of mscal is without a hash (control
  below).
- **Limit of this check.** `content_hash` is a plain, unkeyed sha256 and no other record stores a run's
  hash, so anyone who edits a record can recompute its hash and re-seal it. The check catches a record that
  was *changed*, not one that was deliberately re-sealed; it is an integrity check against damage and
  accident, not a signature. Making it one would need a hash of the run in the validation and in the
  adoption event (a schema change), and is not being done for this release candidate.
- Controls run before the check was wired in, so that it cannot raise a false alarm:
  - 2969 real, untouched records — 757 `run.json`, 1950 validations, 262 parameter sets — in the 650
    workspaces on the development PC verified: 0 modified, 0 unreadable (read-only, no lock taken, nothing
    written; the workspaces were read where they are, and `mscal` itself was never run on them, since
    opening a workspace takes its lock and seals partial runs). 647 of the 755 `run.json` files that the
    schema scan read are the previous schema `mscal.run.v1` — hashing the struct this build would rebuild
    from them would have reported every one as modified, which is why the file is hashed as stored.
  - None of those records carries an empty content hash (checked separately over the same 650 workspaces),
    so treating a missing hash as damage cannot reject a record mscal wrote.
  - The same record re-dumped with `sort_keys=True, indent=4`, and again compact, still verifies:
    reformatting is not a change of content.
  - A single last-digit change (`fx 500.2196963792596 → ...97`) reads as modified.
  - `git log -L :content_hash:` shows one commit only, so the hashed form never changed and no
    "sealed before version X" exemption is needed.
- Tests: `StoreTest.SealVerificationCatchesAChangedValueAndNotAReformattedFile` (the four controls above)
  and `e2e_tampered_records` (synthetic: a changed result value, a changed artifact and a changed validation
  record, each checked through `status`, `export`, `validate` and `adopt`, and each restored afterwards).

## KI-5 Intrinsics validation accepts calibrations from a single image — resolved 2026-10-29

- Seen: 2026-10-28, benchmark on b39b368 (`docs/evidence/benchmark.md`, reference-tool comparison).
  On the KITTI calibration drives (static scene) the duplicate-frame filter leaves one distinct image
  per camera; its 13 board views satisfy `min_views` (10), and results with cx −104 px, cy −84 px or
  fx +9.5 % from KITTI's reference pass validation (only the Advisory `focal_std_ratio` objects).
  Wrong intrinsics then give consistent but wrong LiDAR–camera extrinsics that also pass (10.9°, 44 cm).
- `min_views` counts board views, not distinct frames or poses. Open; no fix in the benchmark cycle.
- 2026-10-29: validator `camera_intrinsics.reprojection` 1.1.0 adds `independent_frames` (Mandatory, ≥ 10 distinct
  images), `pose_diversity` (Required, ≥ 5° tilt spread), `distortion_monotonic` (Required, invertible over the
  observed area) and Advisory `distortion_monotonic_corners` / `extrapolation_ratio`; `coverage_fraction` is
  Required. Results validated with 1.0 keep their status with a "validate again" notice.
- Regression (`docs/evidence/validation_cycle1.md`, re-validation of the 283 sealed benchmark runs): gross
  errors (> 10 px) passing validation 128 → 3; every KITTI single-image calibration rejected
  (`independent_frames`); no TUM-VI run newly rejected. The remaining 3 are KI-7.

## KI-7 Intrinsics: distortion used far beyond the data can still pass — resolved 2026-11-04 (limitation below)

- Seen: 2026-10-29 regression. Three TUM-VI 512 frame subsets (27–37 px model RMS against the reference,
  edges up to 240 px, reprojection 0.6–0.9 px) pass validator 1.1: their distortion is monotonic but
  extrapolated; only the Advisory `extrapolation_ratio` (1.62–1.71 > 1.5) flags them, and two moderate
  cases (4–8 px) sit at ≈ 1.51. Making it Required needs a principled threshold first (owner decision).
- Fix (validator 1.2, `benchmark_plan.md` addendum 2): the result is validated over an **area of use** (the
  lit image radius measured from the calibration images, or a radius the task declares). Required
  `radial_coverage`: corners of two frames (since validator 1.3: of two separate holds, KI-15) + one grid cell must reach it; Required `distortion_monotonic`
  over all of it. Regression (`docs/evidence/validation_cycle2.md`): gross errors passing 3 → 0, false
  acceptance 118 → 13, false rejection 0; 88 good TUM-VI / EuRoC-k3 results are no longer validated for the
  whole image (they pass for a declared area of use).
- Limitation: within the one-cell band beyond the data the extrapolation error against the reference can
  still reach ≈ 10 px (TUM-VI 1024 subset1, 8 % of the image).
- Downstream (resolved 2026-12-11, `benchmark_plan.md` addendum 3): camera–IMU (camera_imu_rotation 1.1,
  camera_imu 1.2) leaves out corners beyond the validated area of use of its Active intrinsics, copied into
  the Run's input binding (run schema v2). A Required check `intrinsics_area_of_use` passes only for a
  validated area; external intrinsics or a radius declared on the camera–IMU task alone give Inconclusive
  (owner, 2026-12-11: a declared ROI is not a validated ROI). Re-adopting the intrinsics within another area
  makes the camera–IMU result stale. Evidence: `docs/evidence/validation_cycle3.md`.
- LiDAR–camera (resolved 2026-12-11, `benchmark_plan.md` addendum 5): `lidar_camera.target_planes` 1.4 poses each
  board from its corners within the same area; validator 1.4 has the same Required `intrinsics_area_of_use`
  (external intrinsics → Inconclusive), and results stay candidate results (KI-2/KI-3). Synthetic: narrowed to
  330 px, 40 corners and 2 of 9 boards left out, answer 0.27° / 0.4 cm; KITTI (external K_00) records "no
  validated area".
- Owner decisions (2026-12-11): the one-cell band stays (the capture window shows it as extrapolated, KI-7
  indicator); `extrapolation_ratio` stays Advisory until evidence supports a principled Required threshold.

## KI-6 IMU noise: random walk unstable across windows, unchecked — resolved (reporting) 2026-10-29

- Seen: 2026-10-28, benchmark on TUM-VI imu-static2: K is 0.10–2.34 of TUM's value across 9 h to 111 h
  windows (white noise N within ±2 % across the same windows). No check reports the instability.
- 2026-10-29: algorithm `imu_noise.allan` 1.1.0 records where K is read (τ, local slope, independent clusters) and
  K of each half (estimates unchanged); validator 1.1.0 adds Advisory `random_walk_slope`, `random_walk_clusters`,
  `random_walk_halves` and reports white noise and random walk separately (validation data, result viewer,
  `mscal validate`, `calibration.json`, comments in `imu.yaml`): random walk is "not established" unless all
  three pass on every axis. The K estimator is unchanged.
- Regression: estimates identical in 17 of 17 TUM-VI windows; white noise reliable in 17, random walk "not
  established" in 17 (too few clusters at the read point, halves up to 15× apart). An unstable K is now
  never reported as reliable; a better K estimate needs other data (much longer or a different method).

## KI-2 LiDAR–camera validation passes runs with large translation error on KITTI

- 2026-10-28 benchmark: confirmed on the hold-out cameras image_01..03 (51 passed runs outside 0.5° /
  5 cm, 12 failed runs inside it, the closest ones failing `normal_agreement` / `leave_one_board_out`).
  KITTI's references themselves differ by up to 1.0° / 6.8 cm between days.
- 2026-10-29 (owner: LiDAR results must not be represented as formally accuracy-accepted on the current checks):
  validation records of cautioned kinds (LiDAR–camera, LiDAR–IMU) carry `accuracy_acceptance: not_accepted`;
  outcome texts read "passed — checks only, accuracy not formally accepted" (CLI validate/history, GUI
  validations, viewer, HTML), "Checks passed — ready to adopt (accuracy not formally accepted)" before
  adoption, exports are `formal_checks_only` with `accuracy_acceptance` in calibration.json, a line in the KITTI
  txt and a comment in the YAML; the adopt dialog shows the limitation. Adoption and export stay possible
  (research use). Validation logic unchanged; the accuracy problem itself stays open.
- 2026-11-04 (owner: keep adoption for research and comparison, but separate candidate results from formal
  accuracy acceptance; never deliver them as formally accepted system results): one vocabulary on every
  surface: "candidate result: checks only, accuracy not formally accepted", "Adopted as candidate",
  export status `candidate` (calibration.json schema v3; v2 `formal_checks_only` still read),
  `accuracy_acceptance.result_class: candidate`, "CANDIDATE export" in the CLI and GUI.

- Seen: 2026-10-22, algorithm/validator 1.2.0, five KITTI raw calibration drives (reference-tool
  comparison, `docs/evidence/lidar_camera.md`). point_to_plane runs 15–24 cm from KITTI's
  reference pass acceptance (two of five drives per prior setting); 0058 passes or fails with the
  prior at the same error. Outcomes do not track the error for either method.
- The checks constrain residuals, scale and held-out normals, none of which sees a translation
  along the weakly constrained (vertical) direction.
- Cause (2026-10-22, displacement analysis): every KITTI board is 4.9–7.8 m away; rotation and
  translation trade off about that depth (candidates agree within 2–10 cm at the boards, differ by
  17–60 cm at 20 m). No check on these scenes can see the trade.
- The board-outline check is in as **Advisory** (1.3.0, owner decision); on KITTI it does not
  separate the candidates (reference itself +2–5 cm). Not a fix.
- 2026-12-15, synthetic layouts (`docs/evidence/lidar_camera.md`, last section): the check proposed here earlier, on the
  spread of board distances, is **withdrawn**: it does not separate layouts with small and large translation errors
  (about half wrong on each side). Neither do the other metrics at the 10 % set beforehand. The best, the gain from
  board misfit to translation (rank correlation 0.82–0.85), is a candidate for an Advisory figure (owner decision).
- 2026-12-16 (owner decision): the gain is now **reported, not judged**. Algorithm `lidar_camera.target_planes` 1.5
  records it and validator 1.5 shows it as one Advisory row `translation_sensitivity` with **no comparator and no
  threshold**, rendered as `information`: "an independent plane-distance error of 1 cm on each board would move the
  translation by X cm — linearised sensitivity of the layout, not a measurement of this result's error, and no
  accuracy criterion". Advisory never decides (requirement 4.12.13) and a row with no condition raises an information
  hint, not a warning. Computed only for what KI-2 measured (point-to-plane, equal boards, free scale); otherwise the
  row says why there is no figure. Cross-checked against `ki2_layouts.py` to 1e-9; outcomes and candidate labelling
  are unchanged, shown by comparing each outcome with and without the row on four cases and by the full suite.
  **No acceptance rule changed, and no threshold exists to change one.** Evidence: `docs/evidence/lidar_camera.md`.
- Treat every Passed LiDAR–camera validation as unverified in translation; results stay candidates. Next: an
  independent measurement, for example the checkerboard pattern test of KI-3 (H8), which sees what the plane
  distances do not, as a held-out check on synthetic data first.

## KI-3 Systematic vertical offset of point_to_plane on KITTI

- 2026-10-28 benchmark: negative on all 20 drive–camera pairs (hold-out cameras included), 12–22 cm on
  12 of them; smallest (1–6 cm) on drive 0119, the development drive.

- Mean dt y −15.7 cm over five drives against KITTI's reference; board_normals −1.1 cm. Not seen on synthetic data.
- 2026-12-15 (`docs/evidence/lidar_camera.md`, `scripts/kitti/ki3_analysis.py`; criteria fixed beforehand):
  - **point_to_plane is the one that is off**, at the boards' depth: the checkerboard pattern, which uses no plane
    distance, fits the reference better on 5 of 5 drives. This test was added after the first results were seen, and its margins are
    thin (1.3–1.6 cm against a limit of 1 cm).
  - **Excluded as the source:** solver bias, constant elevation error, black/white squares (real, 1–26 mm,
    but they move the offset by less than 1 cm), millimetre errors amplified by the geometry.
  - **Seen, cause open:** range offsets per laser (18 mm standard deviation) repeat on all drives, but the boards stand in
    the same places, so a laser's error cannot be told from a board place's. Correcting them does not close the gap.
  - **Camera side:** not the source of the board tilts (the same in all four cameras), but the offset still differs by up to
    12 cm between cameras on one drive, unexplained.
  - **Not answered:** one laser block; laser offsets tilting boards that few lasers hit (undecided); a per-laser
    *elevation-angle* error (distinct from H3's range offsets and H5's constant elevation error), which
    arXiv 2611.23972 reports for 128-channel units with a CAD reference. Its effects there are millimetres, mostly
    along the camera axis, not centimetres vertically, so it is not shown to explain this gap; untested here, and any
    test needs an addendum first. Literature, not evidence of ours.
  - **Source not found.** No algorithm change is justified; the default method stays.
- Next: scenes with boards in different places (KITTI's are nearly identical on all drives) and more than 15 lasers on each.
- 2026-12-16, shortlist before any large download (owner): **no public dataset found that provides target scenes with a
  reference extrinsic obtained independently of plane fitting.** The two large target-based toolboxes ship no data, the
  main survey list has no dataset section, and the one paper whose reference would do (CAD, 0.11-1.7 mm, 128 channels,
  checker plate: arXiv 2611.23972) has not released its data. Only lead: the Hilti 2023 calibration sequences, contents
  unverified and only 32 beams. Candidates, what each was judged on, and the next steps: `docs/datasets.md`.
  **Nothing was downloaded.**

## KI-4 LiDAR odometry 1.8 % short on one real recording, cause not known (lidar_imu 1.2)

Corrected baseline of 2026-12-15 (`docs/evidence/lidar_imu.md`, last section; method in `benchmark_plan.md` addendum 6;
`scripts/hilti/odometry_scale.py`). Synthetic scene: 0.994–1.002.

| Recording (Hilti 2021, Ouster OS0-64) | Odometry / reference (95 %) | Reading |
|---|---|---|
| UZH run 2, Vicon | 0.982 (0.977–0.988) | scale error established |
| LAB_Survey_2, published ground truth | 0.997 (0.991–1.010) | no scale claimed: includes 1, varies with the window length |

- Effect: the lever-arm fit sees a shortened trajectory; `trajectory_scale` (Required) is 0.93–0.98 on UZH, 0.98–0.99 on
  LAB. The extrinsic agrees with the provider on LAB within 0.18–0.44° / 6–25 mm.
- Recording-specific, so a fixed range correction is not justified. Nothing in the algorithm was changed.
- **Withdrawn** (earlier entries, 2026-10-23 to 2026-12-11):
  - "0.8 % long on LAB": the ground-truth file holds two copies of the trajectory 35 ms apart, and they were mixed.
  - "Large shortfall in fast rotations" (0.93–0.94 above 40°/s on UZH): mostly the wrong reference point. Vicon tracks
    `optitrack_marker`, not the prism. What remains (−0.9 % UZH, −1.2 % LAB) does not meet the criterion set beforehand.
  - The alphasense accelerometer-scale hypothesis rested on the LAB number; it is open, with no support left from it.
- History: scan-to-scan registration (1.0) was shorter than the local map of 10 scans (1.1); the four forward de-skew
  iterations (1.2) changed little on UZH. Those ratios used the prism and the norm ratio; compare them only with each other.
- Next: accelerometer against the Vicon trajectory on UZH (separates the odometry from the Vicon scale without the
  LiDAR); a recording with calibration motion. Option, not taken: de-skew with the gyro. It would feed the IMU into the
  trajectory it is calibrated against, so it needs its own check for bias.

# Resolved

## KI-1 `Targets.CheckerboardDetectionOnRenderedImage` aborted under ASan with leak detection — resolved 2026-10-23

- Seen: 2026-10-22, `asan` preset, `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1`,
  `ctest -E Gui -j 8`. Result "Subprocess aborted" after 0.50 s; the run log was not kept with
  `--output-on-failure`, so the sanitizer message is unknown.
- Not reproduced since: the test alone with `--repeat until-fail:10`; non-GUI unit tests at `-j 16`
  x3; the original set (`-E Gui -j 8`, with the end-to-end tests) x3 — all passed.
- Not seen without leak detection (dev, headless, asan presets, CI).
- Suspects (unverified): a leak report from OpenCV's thread pool at exit under parallel load, or
  a resource limit under parallel load. The committed `asan` preset runs with `detect_leaks=0`.
- Next: when it happens again, keep the full output (`--output-on-failure`, `ASAN_OPTIONS` with
  `log_path=`). Re-check periodically with
  `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1:log_path=/tmp/asan ctest --test-dir build/asan -E Gui -j 8 --repeat until-fail:5`.
- Cause (2026-10-23, reproduced with `log_path`): LeakSanitizer "8208 byte(s) leaked in 2
  allocation(s)" from `operator new[]` inside `libtbb.so.2` (Intel TBB, OpenCV's parallel backend),
  still live at exit when TBB workers are being torn down — third-party, timing dependent, no mscal
  frame. Not an mscal leak.
- Fix: `tests/lsan.supp` (narrow: `libtbb.so`; plus the Qt offscreen platform's screen and fontconfig
  for the GUI tests, 656 bytes per test, no mscal frame), and the `asan` preset now runs **with** leak
  detection (`detect_leaks=1`, suppressions); GUI tests get full malloc stacks so the narrow
  suppressions match. Verified: full asan suite x3 at `-j 8` (the original setting), 89/89 each.
