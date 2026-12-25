# Results: what mscal can calibrate, and how well

State on 2026-12-18, `main` = `6a993eb` (the simple page, with the camera step drawn). One page for the owner: what works,
how good it is against which reference, on which data, and what is not shown yet. The numbers are those of the evidence
files; where a later cycle replaced an earlier figure, the current one is given and the older one is named. On `6a993eb`
the full local CI passed (235, 273, 235 and 273 tests, x86 and emulated ARM64; dataset and screenshot tests skipped) and
so did the ARM64 package check, in an emulated container.

**Nothing has been calibrated from the rig's live sensors yet.** The rig's Jetson has the package built from `0417c30`
(2026-12-16), not `main`: the drawn page has never been on it. With that package the GUI opened, mscal listened to the two
ROS 2 topics for 10 s each, and it replayed a recording. No recording from live sensors through mscal, and none of parts
B to E of [release-candidate.md](release-candidate.md), has been run.

**Kinds of evidence**, named on every line below:

| Label | Means |
|---|---|
| synthetic | rendered or simulated data with a known answer |
| public vs reference | public dataset (EuRoC, TUM-VI, KITTI, Hilti), compared with a published calibration made by another tool. None of these is ground truth |
| public, replayed | public dataset played through the page or `mscal collect`; the verdict is shown, not compared with a reference |
| public, damaged | public dataset with data cut out by a script |
| rig recording | a recording of the rig, copied and replayed on the development PC; no hardware operated |
| fake driver | a fake ROS 2 driver on the development PC, real middleware |
| Jetson | on the rig's Jetson, package `0417c30`: listening only, or a replay |
| emulated ARM64 | a Jetson-like container under emulation, not the Jetson |

## Overview

Signs: ● works, ◐ usable with a limit, ▲ candidate only (accuracy not formally accepted). Each sign has its words beside it.

| Calibration | Status | Best measured, against what | Main limitation | Details |
|---|---|---|---|---|
| Camera intrinsics | ◐ Usable on recordings with many distinct views; no run within the 1 px criterion | TUM-VI 1024: 0.78–1.05 px model RMS, fx +0.2–0.3 % from Kalibr (public vs reference) | Valid only inside the area the pictures reach; no rig recording has passed yet | [camera_intrinsics](evidence/camera_intrinsics.md), [cycle 2](evidence/validation_cycle2.md) |
| Camera + IMU | ● Works on well-conditioned recordings | TUM-VI 1024, three unseen sequences: 0.03–0.07°, 1.2–2.6 mm, +0.17…+0.26 ms from Kalibr (public vs reference) | No result from the rig; frequent short IMU gaps can pass a lever arm slightly off (KI-12) | [camera_imu](evidence/camera_imu.md), [cycle 3](evidence/validation_cycle3.md), [imu_loss](evidence/imu_loss.md) |
| IMU noise | ◐ White noise yes, random walk no | TUM-VI 111 h at rest: white noise 0.91–1.10 of TUM's value on five axes, accel y 0.73 (public vs reference) | Needs 2 h at rest; the rig's IMU times stood still on 2026-12-16 | [imu_noise](evidence/imu_noise.md), [cycle 1](evidence/validation_cycle1.md) |
| LiDAR + camera | ▲ Candidate only | Five KITTI drives: mean 1.72° / 16.6 cm from KITTI's toolbox result (public vs reference) | Checks do not bound the translation (KI-2); vertical offset (KI-3) | [lidar_camera](evidence/lidar_camera.md) |
| LiDAR + IMU | ▲ Candidate only | Hilti UZH: 0.14–0.20°, 18–20 mm; Hilti LAB: 0.18–0.30°, 9.5–23.1 mm, from the provider (public vs reference) | Both recordings too weakly turned for the checks, so all fail; odometry 1.8 % short on UZH (KI-4) | [lidar_imu](evidence/lidar_imu.md), [cycle 1](evidence/validation_cycle1.md) |
| Recording | ◐ Works on the PC | 30 min camera + IMU and 100 min IMU, every sample on the disk bit for bit (synthetic) | Speed on the Jetson not measured; power loss not tested | [recording_reliability](evidence/recording_reliability.md) |
| Simple page | ◐ Camera and camera + IMU built | EuRoC: ENOUGH and passed (public, replayed); three rig recordings: NOT ENOUGH and failed (rig recording) | The owner has not tried the drawn screens on the rig; not used with live sensors | [ADR-0008](adr/0008-simple-collect-page.md), [guide](guide/collect.md) |

## Camera intrinsics ◐

Usable when the board was seen in many places and tilts. Not yet shown on the rig.

- **Accuracy** (public vs reference, benchmark of 2026-10-28; the results did not change since, only the checks):
  TUM-VI 1024 0.78–1.05 px model RMS; TUM-VI 512 (16 cameras) fx −1.1…+1.1 %, 0.7–4.4 px; EuRoC 1.7–4.0 px. **No run meets
  the benchmark's 1 px criterion.** The reference limits this: TUM's own 512 and 1024 results differ by 0.36–0.46 px RMS.
- **Checks** (public vs reference; validator 1.2, cycle 2, 269 runs with a reference; 1.3 since 2026-12-22, see `evidence/corner_reach.md`): 13 pass, all outside the
  1 px criterion; 0 gross errors (> 10 px) pass, down from 128 in the benchmark and 3 in cycle 1. 88 results within 3 px of
  the reference that passed before are refused for the whole image, because no picture reached its edge; they can pass
  for a declared area of use.
- **Synthetic:** fx within 0.3 % / 0.5 % (radtan / fisheye), principal point within 1 px. Raw Bayer through the whole
  chain: fx 501.05 for a true 500.
- **Rig recordings** (rig recording): three recordings (2026-12-11 twice, 2026-12-16) are NOT ENOUGH and fail validation.
  The one of 2026-12-16 is at the tilt limit (3.4–6.0° of 5°).
- **Limits** (public vs reference): beyond the pictures, within one grid cell, the lens model can still be about 10 px off
  (KI-7, kept by the owner and drawn as "less sure"). On a single image errors reached tens of pixels; these are now
  refused (KI-5).

## Camera + IMU ●

Works when the rig turns about every axis with the board in view. No result from the rig yet.

- **Accuracy** (public vs reference): TUM-VI 1024 calib-imu2–4, both cameras, not used in development: 0.03–0.07°,
  1.2–2.6 mm, +0.17…+0.26 ms (the reference states 0). EuRoC cam0: 0.332° / 9.1 mm / −0.20 ms. This EuRoC figure is
  current; the 0.083° / 10.0 mm of October used k3 intrinsics, which now fail `distortion_monotonic`.
- **Checks** (public vs reference; current: addendum 4 of cycle 3, 53 benchmark cases): 18 pass, all accurate;
  9 Inconclusive by design (published intrinsics have no validated area); 18 fail, all outside the criteria; 8 stop
  (missing local images, too few posed pictures). 0 false acceptances, 0 false rejections on mscal's own intrinsics.
- **TUM-VI 512** (public vs reference): 0.8–5.3°, 10–72 mm, or the run stops; validation refuses every one. The detector
  finds too few consecutive pictures at 512 px.
- **Synthetic:** rig flow end to end 0.111° / 2.6 mm, time shift +14.81 ms for 15 ms. Simulated devices on separate
  clocks: 0.089° / 3.3 mm. Ceres refinement: 0.007–0.034° and 1.3–1.8 mm against 0.18–0.30° and 19–84 mm linear, but
  mixed on real data, so it stays an option.
- **IMU gaps** (public, damaged): half the samples lost at random moves EuRoC by 0.02° and 0.3 mm. With `imu_support`
  (Required: at least half of the frame pairs without a gap) the checks refuse the bad results of the loss tables. One
  pattern gets past: gaps about once a second left 10 of 117 EuRoC results that pass every check 20.3–28.6 mm or
  0.51–0.53° off (KI-12).
- **Not shown:** any result from the rig. External intrinsics give Inconclusive, never a formal result.

## IMU noise ◐

The white noise can be used. The random walk is only an order of magnitude.

- **Accuracy** (public vs reference, TUM-VI imu-static2, 111.4 h, in 17 windows of 9 h to 111 h): white noise N within
  0.91–1.10 of TUM's values on five axes, spread under ±2 %; accel y 0.73. Rate random walk K: 0.10–2.34 of the reference.
- **Checks** (public vs reference): white noise reliable in 17 of 17 windows; random walk "not established" in 17 of 17.
  An unstable K is never reported as reliable (KI-6); a better K needs other data.
- **Synthetic:** N within 5 %, K within 25 %. Every other sample lost now fails `rate_jitter`; before, it passed with
  densities √2 too high (KI-11).
- **Rig** (rig recording): on 2026-12-16 the IMU's own times stood still and its receive times came in bursts
  (`rate_jitter` 3.6, limit 0.2). Until the IMU's own times run, no recording on this rig can pass the noise calibration.

## LiDAR + camera ▲

Every result is a **candidate result: checks only, accuracy not formally accepted**. It can be adopted and exported for
research and comparison, never as a formally accepted calibration. Treat its translation as unverified.

- **Accuracy** (public vs reference, five KITTI calibration drives, KITTI's intrinsics): mean 1.72° / 16.6 cm, with a
  vertical offset of −15.7 cm. Over 130 runs on 5 drives × 4 cameras: median 1.6° / 15 cm. KITTI's own results differ
  between days by up to 1.0° / 6.8 cm, so KITTI cannot confirm better than that.
- **Checks** (public vs reference, validator before 1.4, benchmark and cycle 1): on KITTI they did not follow the
  error. 51 runs passed outside the criterion and 12 close ones failed. All boards stand 4.9–7.8 m away, where rotation
  and translation trade against each other (KI-2). Since validator 1.4 a run on external intrinsics is Inconclusive;
  the 180 runs were not counted again under it.
- **Vertical offset** (KI-3, public vs reference): the point-to-plane fit, not KITTI's reference, is off at the boards;
  the source was not found.
- **Synthetic:** 0.241° / 0.27 cm from the known answer (newest, algorithm 1.4).
- **Since 2026-12-16** (synthetic and KITTI): an Advisory figure, `translation_sensitivity`, says how far 1 cm of board
  error moves the translation. It decides nothing.

## LiDAR + IMU ▲

Candidate results only, as above. Close to the provider on both public recordings, but no recording yet that the checks
accept.

- **Accuracy** (public vs reference, provider calibration): Hilti UZH run 2, whole recording, three IMUs: 0.14–0.20°,
  18–20 mm. Hilti LAB_Survey_2, whole recording: 0.18–0.30°, 9.5–23.1 mm. Time shift +9…+12 ms on both (no reference).
- **Checks** (public vs reference): all 20 runs fail, although the LAB results are within the criterion (0.5° / 30 mm):
  against the provider these are false rejections. Both recordings are hand-held walks with too little rotation
  (0.13–0.16 rad/s, needs 0.2), so the checks cannot confirm them.
- **Synthetic** (algorithm 1.2): 0.007° / 1.6 mm, time shift 14.7 ms for 15.0 ms; validation passes.
- **Odometry scale** (KI-4, public vs reference, corrected 2026-12-15): 1.8 % short on UZH (0.982); no scale error
  established on LAB. The earlier "0.8 % long on LAB" and "short in fast turns" are withdrawn.
- **Not shown:** a recording made for calibration, with rotation about every axis.

## Recording ◐

What is sent reaches the disk, on the development PC. The Jetson is not measured.

- **Faults** (synthetic): a killed recording loses at most one flush interval (0.17–0.22 s for 0.25 s) and is recovered.
  A write error or a full disk stops the recording cleanly; cut rows and files are reported and recovered.
- **Endurance** (synthetic, development PC): 10 and 30 min of 1920×1200 raw Bayer at 20 Hz with IMU at 200 Hz, and 100 min
  of IMU: everything sent is on the disk, bit for bit. A first 100 min run lost 2329 samples; the queue was fixed.
- **Speed** (synthetic, development PC): 2448×2048 raw Bayer at 20 fps for 2 min, 2400 of 2400 pictures. The rig's
  pictures take about 1.9 GB a minute.
- **Over ROS 2** (fake driver, 1920×1200 at 20 Hz): a reliable listener lost 0 of 600 pictures; best effort lost 11 to 38
  of 600.
- **Not shown:** speed, heat and disk on the Jetson (check B4); behaviour on power loss.

## Simple page ◐

The page says ENOUGH or NOT ENOUGH, and its verdicts agree with the checks so far. The owner has not tried it on the rig.

- **Built** (synthetic, `test_gui_simple`: the page's complete flows pass): the camera step and the camera + IMU step, with
  the live view and ENOUGH / NOT ENOUGH. Screens 1 and 2 are drawn (places covered, the circle to reach, where to go next;
  the result against its limits). Screens 3 (camera + IMU drawn) and 4 (LiDAR + IMU, candidate) are not built.
- **Verdicts** (public, replayed): EuRoC `cam_april` and `imu_april` ENOUGH and passed, three times each. EuRoC with 80 ms
  of IMU cut out every 200 or 600 ms (public, damaged): NOT ENOUGH, and the run fails.
- **Verdicts** (rig recording): the camera + IMU recording of 2026-12-16 and three camera recordings: NOT ENOUGH and failed.
- **On the Jetson** (Jetson, package `0417c30`): listening 10 s per topic beside the running drivers: camera 20.0 Hz,
  IMU 100.0 Hz, the drivers kept running. A replay of 12 s beside the drivers: about 5 searches a second on 1.4 cores.
  The search after Stop is not timed there (check B4b).
- **Not shown:** the drawn page on the Jetson; the owner trying it; a collection from the live sensors (it needs the
  owner's policy file and someone to move the board).

## Open questions and known issues

- **KI-2** LiDAR + camera: validation passes runs with large translation error; boards at one depth. Open.
- **KI-3** LiDAR + camera: vertical offset of the point-to-plane fit on KITTI; source not found. Open.
- **KI-4** LiDAR + IMU: odometry 1.8 % short on one recording; cause not known. Open.
- **KI-12** Camera + IMU: gaps about once a second can leave a lever arm slightly off that passes. `lever_arm_support` is
  shown and decides nothing; whether it should decide is the owner's question.
- **KI-11** limit: `imu_support` ≥ 0.5 rests on one marginal case, and is carried over to LiDAR + IMU without evidence of
  its own.
- **KI-7** limit: up to about 10 px of lens-model error in the one-cell band beyond the pictures. Closed for now by the owner.
- **KI-6** IMU noise: random walk is reported as not established; no better estimate yet.
- **KI-8** limit: a content hash catches a changed record, not one deliberately sealed again.
- Rig timing: the IMU's own times stood still; clock of each stamp, trigger and exposure open ([timing.md](timing.md)).
- Jetson: checks B to E of [release-candidate.md](release-candidate.md) not run. `0.2.0~rc1` was cut on 2026-12-24 ([release-notes.md](release-notes.md)).
- The GitHub workflow (started by hand only) does not build the ROS 2 listener; `scripts/ci_local.sh` does, on x86_64 and ARM64.
- Owner's question: an interim package for the Jetson, before `0.2.0~rc1`? The one there (`0417c30`) has a false "data is
  missing" warning and loses some pictures between driver and mscal. Recommended by the core session: skip it, and install the
  candidate.
- `WorkflowStatesTest.ExternalIntrinsicsInputIsNotWaiting` failed once, cause unknown, not seen since.
- TUM-VI 512 camera + IMU: the detector finds too few pictures (benchmark limit, not a KI).

## Where the details are

Living documents change as work goes on; records describe finished work and are not rewritten.

| File | Holds | Kind |
|---|---|---|
| [direction.md](direction.md) | the owner's rules for the GUI, order of work | living |
| [architecture.md](architecture.md) | layers, model, stage status | living (some figures in its status table are older than this page) |
| [known-issues.md](known-issues.md) | every KI with cause, effect and status | living |
| [release-candidate.md](release-candidate.md) | checks before and on the Jetson, owner decisions | living |
| [evidence/benchmark.md](evidence/benchmark.md) | the 547-run benchmark of 2026-10-28: verdicts per kind, unsuitable data | record |
| [evidence/benchmark_tables.md](evidence/benchmark_tables.md) | every benchmark run, generated | record |
| [evidence/benchmark_plan.md](evidence/benchmark_plan.md) | criteria fixed before the benchmark (camera + IMU 0.5° / 20 mm / 2 ms and the others), addenda 1–7 fixed before each later cycle | record, still cited by code and evidence |
| [evidence/validation_cycle1.md](evidence/validation_cycle1.md) | KI-5, KI-6, LiDAR labels; second Hilti recording | record |
| [evidence/validation_cycle2.md](evidence/validation_cycle2.md) | intrinsics validator 1.2, area of use (KI-7) | record |
| [evidence/validation_cycle3.md](evidence/validation_cycle3.md) | camera + IMU and LiDAR + camera within the intrinsics' area; current camera + IMU baseline | record |
| [evidence/camera_intrinsics.md](evidence/camera_intrinsics.md) | method and first real-data results (2026-10-22) | evidence log |
| [evidence/camera_imu.md](evidence/camera_imu.md) | conventions, method, first results, Ceres option | evidence log |
| [evidence/imu_noise.md](evidence/imu_noise.md) | units, parity with MATLAB, TUM-VI result | evidence log |
| [evidence/camera_imu_live.md](evidence/camera_imu_live.md) | the first live camera + IMU recording: why it failed; each stream timed by its own clock; how the AprilGrid is printed | evidence log |
| [evidence/aprilgrid_print.md](evidence/aprilgrid_print.md) | how the program decides the way an AprilGrid is searched; seven recordings, a simulation | evidence log |
| [evidence/two_boards.md](evidence/two_boards.md) | checkerboard and AprilGrid solved together; the AprilGrid is bent by 7 mm; blur and corner refinement (KI-22, KI-23) | evidence log |
| [evidence/bent_board_runs.md](evidence/bent_board_runs.md) | KI-23: how bent each board comes out, every stored run; what the check says | evidence log |
| [evidence/aprilgrid_half_pixel.md](evidence/aprilgrid_half_pixel.md) | KI-18: AprilGrid corners half a pixel off; cause, the correction built 2026-12-23, the stop signs that fired | evidence log |
| [evidence/alike_pictures.md](evidence/alike_pictures.md) | taking the best of alike pictures instead of the first: compared on seven recordings, not adopted | record |
| [evidence/live_signs.md](evidence/live_signs.md) | step 2 while it is collected: what "only part of the board", its advice, "too near" and "light to spare" rest on; no check | evidence log |
| [evidence/corner_reach.md](evidence/corner_reach.md) | intrinsics validator 1.3: one hold of the board counts once in `radial_coverage`; which stored results that changes | evidence log |
| [evidence/imu_loss.md](evidence/imu_loss.md) | lost IMU samples per kind; `imu_support`, `lever_arm_support` | evidence log |
| [evidence/lidar_camera.md](evidence/lidar_camera.md) | detector, method, KITTI, KI-2 and KI-3 analyses | evidence log |
| [evidence/lidar_imu.md](evidence/lidar_imu.md) | method, synthetic, Hilti, odometry scale (KI-4) | evidence log |
| [evidence/recording_reliability.md](evidence/recording_reliability.md) | faults, speed, raw Bayer, endurance, ROS 2 loss | evidence log |
| [evidence/device_system.md](evidence/device_system.md) | simulated device clocks through the whole chain | record |
| [evidence/gui_workflow.md](evidence/gui_workflow.md) | tests of the older GUI pages, now under *Advanced* | record |
| [adr/0008-simple-collect-page.md](adr/0008-simple-collect-page.md) | the simple page: decision, how it works, its evidence | living |
| [guide/collect.md](guide/collect.md) | how to use the simple page | living |
| [guide/getting-started.md](guide/getting-started.md) | the older GUI pages, now under *Advanced* | living |
| [guide/rig-recording.md](guide/rig-recording.md) | calibrating from a ROS 2 bag of the rig | living (its status line is from 2026-12-11) |

How the simple page came into `main` (the plan agreed between the two sessions, 2026-12-17 and 18) is in the history:
`git show 6a993eb:docs/integration-plan.md`. Its open items are in the list above; the owner's decisions in it are in
[release-candidate.md](release-candidate.md) (decisions 6 and 7) and [direction.md](direction.md).
