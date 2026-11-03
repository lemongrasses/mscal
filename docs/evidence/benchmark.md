# Calibration benchmark report (2026-10-28)

> **Update 2026-10-29:** the validation defects found here were addressed in validation-reliability cycle 1;
> the re-validated outcomes, the second LiDAR–IMU recording and what remains open are in
> `validation_cycle1.md`. The accuracy figures below are unchanged (the same sealed runs).
>
> **Update 2026-11-04:** intrinsics validator 1.2 (KI-7, area of use and radial coverage) and LiDAR candidate
> results: `validation_cycle2.md`.

Question (owner): are the five calibration algorithms validated well enough on public data to move on to
real-device integration? Plan, criteria and hold-out set: `benchmark_plan.md`, committed before any run
(b39b368, the baseline: algorithms and thresholds unchanged throughout). Every run, number and failure:
`benchmark_tables.md`. Harness: `scripts/bench/`.

**Evidence type: reference-tool comparison.** No dataset available has calibration ground truth; each
reference is a published calibration from a tool (Kalibr, the KITTI toolbox, the Hilti provider), mostly
made on the same recordings. "Accurate" below means "within the plan's criteria of that reference".

**Size:** 547 runs: 149 on development sequences, 380 on the hold-out (run once), 18 on an extra hold-out
added after review (TUM-VI calib-imu2–4 at 1024 px, the only camera–IMU sequences independent of
development at a resolution where the method works; code identical to the baseline), plus 7 re-runs after
a harness bug (frame lists named images missing from the incomplete local EuRoC cam1 copy). Nothing was
re-run to pass; failed runs are kept with their messages. Raw records: 573 MB under `~/mscal_bench`.
Two diagnostic runs/reads are labelled as such below; they changed nothing.

## Verdicts

| Kind | Category | Basis (worst cases next to typical; † = development sequence, optimistic) |
|---|---|---|
| Camera–IMU | **Acceptable on well-conditioned data** (confirmed on independent sequences); fails safely otherwise | Independent TUM-VI calib-imu2–4 at 1024 px, both cameras: 0.03–0.07°, 1.2–2.6 mm, +0.17…+0.26 ms, all 18 passed; stereo consistency 0.02–0.05° / 0.3–0.8 mm. Development: TUM-VI 1024† 0.06° / 1.2 mm, EuRoC cam0† 0.33° / 9 mm (0.08° with k3 intrinsics). At 512 px (5 sequences) 0.8–5.3°, 10–72 mm, −10…+32 ms or the run stops, and **validation failed every one of them**: 0 false positives, 0 false negatives in 53 runs |
| Camera intrinsics | **Functional, limited evidence; validation defect** | TUM-VI 1024 0.78–1.05 px model RMS (fx +0.2–0.3 %); TUM-VI 512, 16 cameras: fx −1.1…+1.1 %, 0.7–4.4 px RMS; EuRoC† 1.7–4.0 px (fx +0.3…+1.3 %). **No run meets the 1 px criterion** (269 with a reference). On single-image or weak data (KITTI, own capture) errors reach 127 px RMS (cx −104 px) **and validation passes them** |
| IMU noise | **Functional; white noise well determined, random walk not** | N: five axes within 0.91–1.10 of TUM's values in all 17 windows (9 h to 111 h), spread < ±2 %; accel y at 0.73 (just outside ±25 %). K: 0.10–2.34 of the reference across windows |
| LiDAR–IMU | **Functional, single-recording evidence; validation (correctly) fails the data** | One 89.5 s Hilti recording, 3 IMUs × 4–5 windows: 0.04–0.32°, 15–23 mm (45–49 mm on the first half alone), against the provider calibration; time shift +9…+12 ms (no reference). Validation failed all 14: rotation excitation 0.13–0.15 rad/s < 0.2 |
| LiDAR–camera | **Known unresolved accuracy problem; validation unreliable on KITTI** | KITTI, 5 drives × 4 cameras, reference intrinsics: median 1.6°, 15 cm over 130 runs (dev image_00 0.7–2.3°, 6–24 cm; hold-out cameras up to 3.3° / 96 cm, 91° when the prior is too far off). Vertical offset negative on all 20 drive–camera pairs, 12–22 cm on 12 of them (KI-3); drive 0119, the development drive, only 1–6 cm. Validation passes 15–24 cm errors and fails the cases closest to the reference |

## Camera–IMU

- **Data:** EuRoC imu_april cam0†; TUM-VI calib-imu1 512† and 1024† cam0, cam1 (hold-out); calib-imu2–4 at 512 (hold-out) and at 1024 (extra hold-out), both cameras. EuRoC cam1 not evaluable: the local ASL copy has no cam1 images (the bag is complete).
- **Accuracy:** see verdicts. EuRoC is 0.31–0.33° with the default intrinsics (k3 off) or EuRoC's published 4-coefficient intrinsics. A diagnostic run of the earlier configuration (mscal intrinsics with k3) on the baseline reproduces the 0.083° / 10.0 mm / −0.48 ms of `camera_imu.md` exactly. So there is no regression; on this lens the rotation depends on the distortion model.
- **Robustness:** `max_shift_s` 0.1 and 0.2 give identical results in every case; reference vs own intrinsics differ by ≤ 1.5 mm on 1024, more on 512 (where both fail).
- **Repeatability / consistency:** T_cam1_cam0 from the two cameras' results matches the stereo reference to 0.02–0.05° and 0.3–1.9 mm on all four 1024 sequences (baselines 99.1–101.5 vs 101.0 mm). At 512 it is off by 1.5–4.1° and 21–96 mm. The time shift is +0.17…+0.26 ms on every 1024 sequence (the reference states 0).
- **Validation:** 0 false positives, 0 false negatives (53 runs incl. both hold-outs). Failing runs stop with explicit reasons (posed-frame pairs, accelerometer fit, timestamps).
- **Observability / data:** at 512 px the AprilGrid is posed in too few consecutive frames for this method; the 512 results show it, and the validator rejects them.
- **Runtime:** ≤ 9 s wall, ≤ 41 s CPU, peak 0.5 GB.

## Camera intrinsics

- **Data:** EuRoC cam_april/cam_checkerboard cam0†, cam1 (no reference on disk); TUM-VI calib-cam1 512†/1024† cam0, cam1; calib-cam2–8 512 (hold-out, 14 cameras); KITTI 5 drives × 4 cameras; own capture.
- **Accuracy:** the 1 px criterion was not met anywhere. On TUM-VI the comparison is limited by the reference itself: its 512 and 1024 exports disagree by 0.36–0.46 px RMS, 1.6–2.2 px max, 0.3–0.4 % in fx. Within that, 1024 is close (0.8–1.0 px RMS). 512 shows a sequence-to-sequence fx spread of about ±1 % (development sequence +0.1…+1.1 %, new sequences −1.1…+0.9 %), larger than the reference's own spread.
- **Robustness / repeatability** (five 50 % frame subsets): TUM-VI 1024 fx within ±0.1 %; TUM-VI 512 mostly within ±0.2 %, but some subsets reach +1.5…+2.3 % with 0.6–0.9 px reprojection RMS, and their distortion runs away at the image edge (up to 240 px). They still pass. EuRoC within ±0.5 % (checkerboard cam1 −1.6 %). k3 on: unstable wherever the data is weak.
- **KITTI and own data — validation defect (significant, reproducible):** the KITTI calibration drives are a static scene; the algorithm's duplicate-frame filter leaves one distinct image (13 board views, 10 used). Results reach cx −104 px, cy −84 px, fx +9.5 %, and **validation passes them**: `min_views` counts board views from a single image, and only the Advisory `focal_std_ratio` objects. KITTI's own reference is also single-shot (cx fixed at 690; across dates cy varies 16 px, model difference up to 16 px). A diagnostic read of the LiDAR–camera runs confirms the ill-conditioning: on every KITTI camera the boards fit both KITTI's reference intrinsics and mscal's very different ones (cx up to 104 px apart) with PnP reprojection ≤ 0.25 px, and no board is rejected. The single image does not determine the principal point. That the large offsets fall on the right cameras (image_01/03) is not explained further. The own capture: fx +8.5 % (k3 off) / +2.4 % (k3 on) against an earlier OpenCV result, passing.
- **Validation:** 9 of 269 compared runs failed validation; none of the others is within the criterion. Against the benchmark criterion, then, the validator never rejects an inaccurate intrinsics result except on its own RMS checks. Partly that reflects how strict the criterion is relative to the references, but the KITTI/own cases are errors of tens of pixels.
- **Runtime:** median 2 s wall (12 s CPU), worst 25 s, peak 0.5 GB.

## IMU noise (Allan)

- **Data:** TUM-VI imu-static2 (111.4 h) whole and in 4 × 27.8 h and 12 × 9.3 h disjoint windows. Same sensor and recording as the reference, so this is repeatability plus agreement with values read off TUM's plots. EuRoC imu_april (72 s) is unsuitable.
- **Results:** see verdicts. TUM gives one value per sensor type, so per-axis differences (accel y 0.73) may be real axis differences.
- **K (rate random walk)** is poorly determined: 0.10–2.34 of TUM's value depending on the window, and the full 111 h gives gyro x 0.15. No check flags this instability.
- **Validation** passed all 17. The criterion failed only on accel y N and on K; neither is checked by the validator.
- **Runtime:** ≤ 33 s; peak RSS 7.7 GB on the whole 5 GB `.npy` (memory-mapped).

## LiDAR–IMU

- **Data:** Hilti 2021 UZH run 2 (89.5 s), the only recording: windows 10–60 s (development), whole, first and second half. IMUs: Alphasense, Ouster internal, ADIS (hold-out).
- **Accuracy vs the provider calibration:** whole run 0.14–0.20°, 18–20 mm for all three IMUs. Halves 0.04–0.32°, 15–23 mm, except the first half: 45–49 mm, mostly along the LiDAR vertical, the same physical error in all three IMU frames, with trajectory scale 0.93–0.95. The time shift is +9…+12 ms in every run, consistent across IMUs and windows; the provider states none.
- **Robustness:** `max_shift_s` 0.2 gives identical results.
- **Validation** failed all 14 runs: weakest rotation excitation 0.13–0.15 rad/s against the 0.2 minimum, plus residual, trajectory scale and translation std. Against the provider these are false negatives, but the recording really is weakly excited (the review window shows the same before any run). The LiDAR odometry is 2–7 % short (trajectory scale 0.93–0.98, KI-4).
- **Runtime:** 3–7 min per run, effectively single-threaded (CPU time ≈ wall time), peak 0.1 GB. On the Jetson's slower cores expect several times that.
- **First-half window:** `max_scans` limits the scans only; the angular-acceleration check of those runs still uses the whole IMU stream, so their validation numbers are not purely first-half.
- **Evidence limit:** one 89 s recording. Independent recordings would need further Hilti sequences (several GB each; owner's decision, see the plan).

## LiDAR–camera

- **Data:** KITTI calibration drives, image_00† (all five drives were used in development) and image_01–03 (hold-out). Reference intrinsics (external) and mscal's own; eight priors.
- **Accuracy:** see verdicts and the drive × camera matrix in the tables. The vertical offset is negative on all 20 drive–camera pairs (median per pair −1.4…−22.3 cm) and reaches 12–22 cm on 12 of them, on hold-out cameras as well (KI-3). Drive 0119, on which the algorithm was developed, shows the least (1–6 cm on all four cameras). The KITTI references themselves differ between days by up to 1.0° and 6.8 cm (same rig), so KITTI cannot confirm anything better than about 1° / 7 cm. The offset is larger than that.
- **Robustness:**
  - Priors rotated up to 10° or shifted up to 0.3 m give the same result to 0.1 cm.
  - 20° fails on every drive with "only 2 boards have LiDAR points" (a safe failure).
  - The default prior fails on 0072 (all cameras); the mount prior works there.
  - Own intrinsics make things worse: up to 12.8° / 1.2 m, because of the intrinsics defect above.
- **Validation (unreliable on KITTI):**
  - 51 false positives (passed, outside the criterion), mostly 15–24 cm results. One is severe: 10.9° / 44 cm with mscal's KITTI intrinsics, where every LiDAR-side check looked healthy.
  - 12 false negatives: the cases closest to the reference (0.3° / 4 cm, 0119 image_03, 0108 image_02) fail `normal_agreement` / `leave_one_board_out`.
  - On 0058 image_00 the outcome flips between passed and failed across priors whose results agree to 0.1 cm (a check sitting at its threshold).
  - Gross failures (85–91°) are caught.
- **Observability:** boards at 5–8 m only (KI-2); a single static frame.
- **Runtime:** ≤ 4 s, 0.4 GB.

## Datasets unsuitable for a calibration (and why)

| Dataset | Unsuitable for | Reason |
|---|---|---|
| KITTI calibration drives | camera intrinsics | static scene: one distinct image per camera; reference single-shot with cx fixed |
| KITTI calibration drives | LiDAR–camera accuracy below ~1° / 7 cm | the reference varies that much between days; boards at one depth band |
| KITTI calibration drives | LiDAR–IMU | no motion |
| EuRoC imu_april | IMU noise | 72 s (needs ≥ 2 h at rest) |
| EuRoC imu_april cam1, cam_checkerboard cam1 (local copies) | camera–IMU / complete intrinsics | images missing in the local ASL copy (bags complete) |
| EuRoC cam1 | intrinsics accuracy | no reference on disk |
| TUM-VI 512 | camera–IMU | too few consecutive posed frames for the method; validation rejects every run |
| Hilti (cameras) | camera–IMU | no calibration target |
| Hilti UZH run 2 | formally passing LiDAR–IMU | rotation excitation below the check (0.13–0.15 rad/s) |
| own smoke capture | intrinsics accuracy | reference is an earlier OpenCV result on the same images, camera unknown |

## Defects found (significant, reproducible; not fixed here, per the plan)

1. **Intrinsics validation accepts single-image calibrations.** `min_views` counts board views, not distinct poses or frames. KITTI-type data passes with tens of pixels of error.
2. **The error passes through to LiDAR–camera.** Wrong intrinsics give a consistent but wrong extrinsic (10.9°) that the LiDAR–camera validator passes.
3. **LiDAR–camera:** vertical offset, negative on all 20 drive–camera pairs and 12–22 cm on 12 of them (KI-3), including hold-out cameras; smallest on the development drive. On KITTI the validator's verdicts do not track agreement with the reference (KI-2).
4. **IMU noise:** the random-walk estimate is unstable across windows (factor of about 10), and no check reports it.
5. **Intrinsics on frame subsets:** solutions with runaway edge distortion (up to 240 px) pass when reprojection RMS stays ≤ 1 px.

Each needs its own development and evaluation cycle, on data other than these benchmark sequences. That decision is the owner's.

## Assessment: ready for real-device integration?

- **Acquisition and recording infrastructure: yes.** Nothing here blocks the device layer, recording or the Basler adapter work. Calibrations are computed from recordings, so they can be re-run when algorithms improve.
- **Using calibration results from the own rig:**
  - **Camera–IMU** (the first rig's main calibration): usable on well-conditioned recordings, confirmed on independent sequences (TUM-VI 1024: ≤ 0.07°, ≤ 2.6 mm, ≤ 0.26 ms). Use enough resolution and target views that most frames are posed, and rotation about every axis (the review window shows both); estimate k3 where the lens needs it (EuRoC: 0.08° vs 0.33°). Validation has been reliable here (0 FP, 0 FN in 53 runs).
  - **Camera intrinsics:** usable on recordings with many distinct poses. Do not trust validation alone until defect 1 is fixed; check that the recording has many distinct frames (the capture window's coverage).
  - **IMU noise:** white-noise values can be used; random walk only as an order of magnitude.
  - **LiDAR–IMU and LiDAR–camera:** not validated to a level that supports accuracy claims; known issues remain. LiDAR is not in the first rig.
- **Before claiming accuracy on the own rig,** an independent reference is needed (for example a surveyed target layout, or a second calibration tool on the same recordings). The public references here limit what can be confirmed: TUM-VI to about 0.4 px / 0.3 %, and KITTI to about 1° / 7 cm.
