# Validation-reliability cycle 3: camera–IMU within the validated area of use of its intrinsics; radial-reach indicator (2026-12-11)

Owner decisions (2026-12-11), resolving the open questions of cycles 1–2:
- the one-cell `radial_coverage` tolerance stays; the camera capture window shows the radial reach and makes
  the extrapolation risk clear, without requiring targets to reach the exact image boundary;
- `extrapolation_ratio` stays Advisory until evidence supports a principled Required threshold;
- LiDAR adoption stays available for research as a candidate result (unchanged since cycle 2), KI-2/3/4 tracked;
- camera–IMU must respect the validated area of use (ROI) of its intrinsics; observations outside it must not
  silently receive formal validation; a user-declared ROI is not a validated ROI (in particular for external
  intrinsics): without sufficient evidence the outcome stays Inconclusive; after the exclusion, the remaining
  observations must be checked for sufficiency.

Method, checks and the consequences were fixed in `benchmark_plan.md` addendum 3 (commit 395cbe1) before any
regression run. **Evidence types:** synthetic known answer; reference-tool comparison (EuRoC, TUM-VI; the
references are Kalibr estimates, not ground truth). Raw records outside the repository:
`~/mscal_bench/cycle3_revalidation.{jsonl,log}`.

## What changed (code)

| Change | Calibration results |
|---|---|
| Capture window: radial reach toward the image edge (`engine::CaptureSession::radial_reach`): supported radius as the validator computes it (held-out frames not counted), one-cell tolerated band, area of use (lit image or declared); circles and bands on the frame (amber = extrapolated but tolerated, red = beyond the tolerance), bar and text predicting `radial_coverage`; "Area of use" field writes the task's `radial_coverage` threshold | unchanged (indicator only) |
| Run schema v2: the input binding carries the `area_of_use` of the validation that made the input Active (v1 runs read with none); a re-adoption of the same upstream run within another area makes downstream results stale | unchanged |
| camera_imu_rotation 1.1, camera_imu 1.2: corners beyond the area applied (validated, or validated narrowed by the new `intrinsics_area_px` setting, or declared only) are left out before the pose is solved; views with < 12 corners left are not posed; counts in `diagnostics.intrinsics_area_of_use`; a run that fails a minimum says how many views the area removed | identical where no corner lies beyond the area (all real recordings below) |
| Validators camera_imu_rotation.checks 1.1, camera_imu.checks 1.3: Required `intrinsics_area_of_use` (Passed only for a validated area with no corner beyond it; Skipped → Inconclusive for a declared-only area, no area, or a run that predates it); Advisory `area_views_retained` (≥ 0.8) | — |
| Surfaces: CLI `validate` line, result viewer summary and hints, export `inputs[].area_of_use` | — |
| Camera–IMU review (GUI "Review recording…", `mscal review camera-imu`): counts frames as the run poses them (≥ 12 corners inside the area), says how many frames the area loses, and that external intrinsics or none adopted give no formal result; `enough` uses the usable frames | — |

## Results

### Synthetic known answer (`test_camera_imu_area`)

A camera moving in front of a static checkerboard (240 rendered frames, 20 Hz, 187 with the board), an IMU on
the same rigid body (200 Hz, gyro and accelerometer from the same trajectory), known T_cam_imu:

| Case | Area | Corners used / beyond | Views posed | Rotation | Translation | Outcome |
|---|---|---|---|---|---|---|
| Active intrinsics, validated r ≤ 250 px | validated | 9649 / 449 | 187 of 187 | 0.061° | 3.7 mm | **passed** |
| same, task narrows to 40 px | validated, narrowed | — | too few | — | — | run **failed**: message names the area |
| external intrinsics (datasheet) | none | 10098 / 0 (out to 339 px) | 187 | 0.061° | 3.5 mm | **inconclusive** (`intrinsics_area_of_use` skipped; cannot be adopted) |
| external intrinsics + declared 250 px | declared | 9648 / 450 | 187 | 0.081° | 3.1 mm | **inconclusive** (declared, not validated) |

The review session over the same recording counts what the run uses: 449 corners beyond 250 px, 187 of 187 frames
usable (identical to the run's diagnostics); narrowed to 40 px it reports fewer than 20 usable frames, "not
enough", and the lost frames (`test_camera_imu_area`).

### System test of the offline rig flow (synthetic evidence)

`tests/e2e/test_rig_system.py`: one synthetic rosbag2 with the rig's topics, an intrinsics stretch (30 board poses
reaching the edges, IMU at rest) and a camera–IMU stretch (camera and IMU on one rigid body, known T_cam_imu as in
`test_camera_imu_area`, IMU header stamps 15 ms ahead of the camera's). Through the real tools: convert both windows
→ import → `dataset timing` (no converter finding) → intrinsics validated within a declared r ≤ 250 px → adopt →
`review camera-imu` → camera_imu → validate → adopt → export → `params import` of the exported camchain-imucam.

| Quantity | Result |
|---|---|
| Intrinsics (rendered 500 / 500 / 320 / 240) | fx 500.22, fy 500.33, cx 320.03, cy 240.56; Passed within 250 px |
| Corners beyond 250 px excluded / used | 408 / 9690; 187 views posed; none used beyond the area |
| Review vs run | corners beyond, frames with the target and usable frames identical |
| T_cam_imu vs the known answer | 0.111°, 2.6 mm |
| Time shift (IMU stamps 15 ms ahead; Kalibr t_imu = t_cam + shift) | +14.81 ms (sign as the convention predicts) |
| Validation | Passed (formal: the 250 px were declared on the *intrinsics* task and checked there, `radial_coverage` passed, so they are a validated area; an area declared on the camera–IMU task or external intrinsics stays Inconclusive, `test_camera_imu_area`) |
| Export | camchain-imucam states "intrinsics used within r <= 250 px"; `calibration.json` inputs carry the area; re-imported values equal the run's to 1e-9 |

This is the first end-to-end exercise of the corner exclusion (no real recording reached beyond its area).

The review window shows the area with the frames (`Gui.CameraImuReviewShowsTheIntrinsicsAreaOfUse`, offscreen
screenshots looked at): with no intrinsics adopted it says so; with external intrinsics and a declared 120 px area it
shows "declared, not validated", the Inconclusive hint and the frames lost, centred on the external set's principal
point (as the run centres it).

### Real data (dataset e2e and observation runs, reference comparison)

| Recording | Area of use (validated) | Corners beyond | Views kept | vs. reference | Validation |
|---|---|---|---|---|---|
| EuRoC imu_april, cam0 | r ≤ 459 px (lit image) | 0 of 183 208 | 1409 of 1409 | rotation 0.332°, translation 9.1 mm; refined 0.140° / 8.6 mm | passed |
| TUM-VI 1024 calib-imu1 | r ≤ 560 px (declared, validated by validator 1.2) | 0 of 146 220 | 1038 of 1038 | rotation 0.055°, translation 1.4 mm; refined 0.063° / 1.7 mm | passed |
| TUM-VI 512 calib-imu1 (observation) | r ≤ 280 px (declared, validated) | 0 of 3552 | 194 of 194 | rotation 3.24°, translation 76.5 mm | failed (`correlation_peak`, `residual_rms`, halves: as in the benchmark at 512, unrelated to the area) |

**Finding:** in none of the real camera–IMU recordings does any corner lie beyond the intrinsics' validated area
of use; the calibration motions keep the target near the image centre. The results are therefore identical to
cycle 2 (same numbers to the printed precision). The exclusion itself is exercised on real data only through
the narrowing below.

### Sufficiency after the exclusion: TUM-VI 1024, area narrowed by the task (observation)

The same validated intrinsics (r ≤ 560 px), camera_imu with `intrinsics_area_px` reducing the area:

| Area applied | Corners beyond (of 146 220) | Views kept (of 1038) | Pose triples | Rotation | Translation | Validation |
|---|---|---|---|---|---|---|
| 560 px | 0 | 1038 | 943 | 0.055° | 1.4 mm | passed |
| 450 px | 1 239 | 1038 | 960 | 0.059° | 2.5 mm | passed |
| 350 px | 11 928 | 1038 | 981 | 0.058° | 3.7 mm | passed |
| 250 px | 44 235 | 1030 | 989 | 0.045° | 2.8 mm | passed |
| 150 px | 100 557 | 900 | 750 | 0.060° | 4.2 mm | passed |

With up to 69 % of the corners and 13 % of the views removed, the existing checks still pass on the kept
observations and the result stays within the dataset guards (0.5°, 5 mm). The translation difference grows
from 1.4 mm to 2.5–4.2 mm (a tighter area shortens the lever of the target poses). When too few views remain the
run fails and says so (synthetic, above): sufficiency is decided by the existing minima and checks, evaluated
on the kept observations only.

### Control: the benchmark's 53 sealed camera–IMU runs re-validated (runs untouched)

| Before (validator of cycle 2) | Now | Runs |
|---|---|---|
| passed | inconclusive | 27 |
| failed | failed | 18 |
| inconclusive | inconclusive | 8 |

As stated before the run: every one skips `intrinsics_area_of_use` (they import the reference intrinsics and
predate the area), so none is formally validated any more; their accuracy is unchanged by construction.

## Radial-reach indicator (capture window)

- Synthetic (`CaptureTest.RadialReachAgreesWithTheValidator`): the window's supported radius and area agree with
  validator 1.2 within the distance between the image centre and the solved principal point (the window has no
  principal point before calibration and says it shows an estimate); its state predicts `radial_coverage` for
  central-only frames (short → failed), a declared area just beyond the data (tolerated → passed) and all frames.
- EuRoC cam_april (`CaptureTest.EurocCamApril`): window 417 of 446 px (tolerated: the outer ≈ 30 px band is
  extrapolated), validator 410 of 462 px, `radial_coverage` passed.
- GUI (`Gui.CaptureWindowAcceptsAndCalibrates`): bar, text ("will fail" / "will pass … extrapolated"), declared
  area written to the task as the `radial_coverage` threshold. Screenshots in the guide (synthetic).

## Verification

- `scripts/dev.sh build && scripts/dev.sh test` (dev, GUI): 161 of 161, with `MSCAL_DATASETS` (dataset e2e
  included, reference comparison); headless `-Werror` build and tests: 137 of 137.
- Local CI (`scripts/ci_local.sh`) on f6256b0: x86_64 headless 137/137, x86_64 dev 161/161, ARM64 Jetson-like
  (cross-compiled against the device's libraries, tests emulated; not the real Jetson) headless 137/137, dev
  161/161.

## Open

- LiDAR–camera also binds the intrinsics: its binding carries the area and its results go stale on an area
  change, but its board poses still use every corner (KI-7, open downstream). LiDAR results are candidate results
  only, so no formal validation rests on them.

- No real recording exercises corners beyond a validated area; a rig recording with the target near the image
  edges would (the owner's rig data, when available).
- External intrinsics can no longer give a formally validated camera–IMU result. A path for them would be to
  validate the external set itself with mscal on a calibration recording (not implemented; would need its own
  checks).

## Updated camera–IMU baseline (benchmark_plan.md addendum 4, 2026-12-11)

All 53 camera–IMU benchmark cases re-run at 55d7d30 (Release binary; `~/mscal_bench/cycle4_55d7d30`, outside the
repository) with `bench.py --intrinsics active`: mscal's own intrinsics validated (TUM-VI: declared r ≤ 560 px at
1024, ≤ 280 px at 512; EuRoC: the lit image, 459 px) and adopted, so camera–IMU binds them with their validated area;
the reference intrinsics (`ref_intr`) imported as before.

| Cycle 3 baseline → cycle 3 revalidation → now | Cases | |
|---|---|---|
| passed → inconclusive → **passed** | 18 | every `own_intr*` case of EuRoC cam0 and TUM-VI 1024 (imu1–4, both cameras); all within the accuracy criteria |
| passed → inconclusive → inconclusive | 9 | every `ref_intr` case: published intrinsics have no validated area of use (owner rule), by design |
| failed → failed → failed | 18 | TUM-VI 512 (detector, `docs/evidence/camera_imu.md`); all outside the accuracy criteria |
| inconclusive → inconclusive → inconclusive | 8 | runs that stop (EuRoC cam1: incomplete local copy; TUM-VI 512 cam1: too few posed frames / accelerometer fit) |

- The 27 cases moved by addendum 3 are resolved: 18 formally Passed again, 9 Inconclusive by design.
- Accuracy is unchanged to the printed digits (e.g. EuRoC cam0 0.332° / 9.1 mm / −0.20 ms; TUM-VI imu1_1024 cam0
  0.062° / 1.2 mm / +0.20 ms): **no corner of any recording lay beyond its validated area** (0 excluded, every view
  kept), as in the dataset e2e.
- Validation against accuracy: every Passed case is accurate, every accurate `own_intr` case Passed; every inaccurate
  case Failed or stopped. 0 false acceptances, 0 false rejections among the `own_intr` cases.
- Every intrinsics validation the harness needed passed (no `setup_failed`).

## LiDAR–camera within the area of use (benchmark_plan.md addendum 5, 2026-12-11)

`lidar_camera.target_planes` 1.4 / `lidar_camera.plane_checks` 1.4 apply the camera–IMU rule (shared code,
`src/algorithms/src/area_of_use.*`). Results remain candidate results (`accuracy_acceptance: not_accepted`).

| Case (evidence type) | Result |
|---|---|
| Synthetic scene, adopted intrinsics validated over the lit image (`test_lidar_camera_e2e`) | source validated, 0 corners excluded; known answer and outcome as before |
| Same, narrowed by the task to 330 px | 40 corners and 2 of 9 posed boards left out (each kept board still selects its LiDAR points over its whole detected extent); 0.265° / 0.39 cm from the known answer (full: 0.241° / 0.27 cm); `intrinsics_area_of_use` Passed; still a candidate |
| Same, narrowed to 120 px | fewer than 3 boards: the run fails and names the area |
| External intrinsics (KITTI-format file) | source none: Inconclusive (was Passed) |
| Review session over the scene at 330 px | boards posed, boards lost and corners beyond equal the run's |
| KITTI 0119, KITTI's K_00 as external intrinsics (dataset e2e, reference data) | "no validated area": corners out to 694 px used, `intrinsics_area_of_use` skipped; validation failed on its other checks as before |
