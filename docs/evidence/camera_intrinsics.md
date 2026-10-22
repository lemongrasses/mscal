# Camera intrinsics — evidence log

Evidence types: **synthetic** (known ground truth), **reference comparison** (a published or
earlier calibration of the same data), **hardware** (our own devices; none yet).
Numbers below were observed on the dates given; they are not acceptance tolerances (P-03 open).

## Synthetic (automated, `ctest`)

- `test_camera_intrinsics`: pinhole-radtan and pinhole-equi recovered from 40 synthetic views
  with 0.1 px noise (fx within 0.3% / 0.5%, principal point within 1 px).
- `test_gui`: drives the real Qt widgets offscreen (select task → Run → Validate). It found a
  detector bug: the fixed 11 px `cornerSubPix` half-window (ported from legacy) pulled corners
  of distant boards (~18 px squares) onto neighbours, giving 2–3 px errors even with the true
  camera matrix. The window is now 40% of the detected corner spacing (2–11 px).
- `test_engine`: distortion-free rendered checkerboard images (fx = fy = 500, cx = 320,
  cy = 240) through import → run → validate → adopt → export; each intrinsic within 3σ of the
  solver's reported standard deviation.

Board sets: `EngineBoardSet.OneViewPerBoardAndDuplicateFramesSkipped` renders a static scene of 12
boards (3 identical frames): one view per board, 2 frames counted as duplicates, fx/fy within 1%
and the principal point within 10 px of the renderer's.

## Real datasets (manual, 2026-10-22, mscal `vnext/main`)

Datasets from `$MSCAL_DATASETS` (see `docs/datasets.md`); default settings unless noted.

### EuRoC `calibration_datasets/cam_april` (cam0, AprilGrid 6×6, pinhole-radtan)

| | value |
|---|---|
| tag border probe (20 frames) | 1-bit: 20 tags, 2-bit: 243 tags → 2-bit |
| frames searched / with target | 300 / 179 |
| views calibration / held-out | 49 / 36 |
| fx, fy | 460.20, 458.81 |
| cx, cy | 365.54, 247.94 |
| k1, k2, p1, p2 | −0.2865, 0.0765, 0.00047, 0.00021 |
| RMS calibration / held-out | 0.608 / 0.577 px |
| Acceptance validation | Passed |

No reference intrinsics are available locally: the EuRoC calibration folders contain only
`T_BS`, not intrinsics (those are in the sequence archives, not downloaded).

History of this number during development (same data): legacy-style 1-bit decoding without
sub-pixel refinement found the target in 45/300 frames (RMS 0.82 px, fx 451.2); adding
sub-pixel refinement gave RMS 0.68 px, fx 455.7; decoding the board's actual 2-bit tag borders
raised the yield to 179/300 frames with the result above. The legacy detector's low yield on
this data (378/1450 frames in M5ax) has the same cause.

### EuRoC `calibration_datasets/cam_checkerboard` (cam0, checkerboard 7×6 inner, 60 mm)

| settings | frames with target | fx, fy | cx, cy | RMS cal / held-out | focal std |
|---|---|---|---|---|---|
| defaults (k3 fixed) | 218 / 300 | 464.52, 463.73 | 367.03, 246.13 | 0.214 / 0.261 px | 0.10% |
| `estimate_k3=true` | 218 / 300 | 461.42, 459.96 | 361.20, 247.51 | 0.093 / 0.134 px | — |

### EuRoC cross-target consistency (same camera, two targets)

With k3 fixed, the AprilGrid (fx 460.20) and checkerboard (fx 464.52) results differed by 0.9%,
far beyond the reported focal uncertainty (~0.1–0.2%). With `estimate_k3=true` they agree:

| target | fx, fy | cx, cy | RMS cal / held-out |
|---|---|---|---|
| AprilGrid (cam_april) | 461.28, 460.02 | 366.39, 249.84 | 0.541 / 0.518 px |
| checkerboard (cam_checkerboard) | 461.42, 459.96 | 361.20, 247.51 | 0.093 / 0.134 px |

Conclusion: the EuRoC lens needs k3; the 4-coefficient radtan model biases focal length by a
target-dependent amount. Still open: the principal point differs by ~5 px in cx between the two
targets, and AprilGrid corner noise (~0.5 px) is much larger than checkerboard X-corner noise
(~0.1 px). `estimate_k3` stays off by default for Kalibr compatibility; tasks for wide lenses
should enable it.

### TUM-VI `dataset-calib-cam1_512_16` (cam0, AprilGrid 6×6 with 2-bit tag borders, pinhole-equi)

Reference: Kalibr result shipped by TUM (`pinhole-equi-512/camchain-imucam-imucalib.yaml`):
fx 190.978, fy 190.973, cx 254.932, cy 256.897.

| settings | views (cal/hold) | fx, fy | cx, cy | RMS cal / held-out |
|---|---|---|---|---|
| defaults | 34 / — | 193.07, 193.03 | 255.22, 256.93 | 0.294 / 0.637 px |
| all frames, max_views 150 | 79 / 21 | 193.09, 192.96 | 255.28, 257.09 | 0.590 / 0.472 px |

Held-out values re-measured after 741cd8b (fisheye held-out poses refined in pixels); before it
they were 0.638 / 0.474 px. Calibration results unchanged.

**Reference comparison on the same detected corners** (pose re-solved per view): ours 0.597 px
vs Kalibr 0.602 px (calibration views), ours 0.474 vs Kalibr 0.473 px (held-out). The 1% focal
difference is the focal/distortion trade-off of the equidistant model, not a worse fit.
TUM-VI tags use a 2-bit black border (Kalibr generator default); detection needed the 2-bit
decoder (`tag_border_bits`, auto by default).

### TUM-VI `dataset-calib-cam1_1024_16` (cam0, pinhole-equi, corner separation)

Reference: Kalibr `pinhole-equi-1024/camchain-imucam-imucalib.yaml`: fx 380.81, fy 380.81,
cx 510.29, cy 514.33. Settings: `camera_model=pinhole-equi`, `max_detect_frames=0` (all 436
frames); the probe chose 2-bit tag borders and corner separation (665 tags vs 0 without).

| | views (cal/hold) | fx, fy | cx, cy | RMS cal / held-out |
|---|---|---|---|---|
| mscal | 38 / 50 (12 rejected) | 381.56, 381.54 | 510.90, 514.68 | 0.249 / 0.274 px |
| reference intrinsics on the same corners (pose re-solved) | | | | 0.252 / 0.273 px |

fx is 0.20% above the reference; the reference fits our corners no better than our result does.

Three defects found on the way (all fixed, each with a test or guard):

1. With the earlier (sub-pixel-refined) corners `cv::fisheye::calibrate` failed in
   `InitExtrinsics` (`fabs(norm_u1) > 0`) after all ill-conditioned views were dropped. The
   equidistant solver now falls back, only when the direct solve fails, to solving the views whose
   corners stay within ~75° under OpenCV's initial f = max(w, h)/π first and then all views from
   that result (EuRoC/TUM-512 unchanged). With the final corners an offline replay of the direct
   path on these views succeeds, so the fallback probably did not run here; runs do not yet
   record which path was taken, and the fallback has no unit test.
2. Held-out RMS was 15 px from one view: a corner beyond 90° off-axis (the field of view
   exceeds 180°). `cv::fisheye::projectPoints`
   uses atan(r/z) and mirrors such points through the principal point. mscal now projects the
   equidistant model with atan2(r, z) and poses fisheye views from corners within ~80°, then
   refines in pixels (`EquidistantBeyondNinetyDegrees` unit test).
3. With separation, `cornerSubPix` (half-window 2) made corners worse than the edge-fitted quad
   corners: calibration RMS 1.14 px vs 0.25 px here, 1.55 px vs 0.44 px on EuRoC with separation
   forced. Sub-pixel refinement is now skipped after separation. (Larger windows also lowered RMS
   but pulled fx away from the reference: half-window 6 → fx 382.61.)

### KITTI raw `2011_09_26_drive_0119_extract` cam0 (single shot, 13 checkerboards, `checkerboard_set`)

Reference: KITTI toolbox `calib_cam_to_cam.txt` K_00/D_00 (unrectified 1392×512): fx 984.24,
fy 980.81, cx 690.00, cy 233.20, D (k1 k2 p1 p2 k3) −0.373 0.204 0.0022 0.0014 −0.072.
Settings: target `{"type": "checkerboard_set", "square_size_m": 0.0995}`, `estimate_k3=true`.
The 17 frames are one static scene: 16 are skipped as duplicates, the 13 boards of one frame
become 13 views (holdout = 3 whole boards, not copies of calibration views).

| | views (cal/hold) | fx, fy | cx, cy | RMS cal / held-out |
|---|---|---|---|---|
| mscal | 10 / 3 | 975.7 ± 6.2, 986.6 ± 5.8 | 661.8 ± 18.8, 169.9 ± 18.9 | 0.139 / 0.110 px |
| reference intrinsics on the same corners (pose re-solved) | | | | 0.148 px (cal) |
| mscal, all 13 boards (`--validation none`) | 13 / — | 977.5, 984.6 | 650.3, 197.8 | 0.131 px |

Focal lengths agree within 1%. The principal point differs by 28 / 63 px (1.5σ / 3.4σ) — but the
reference fits these corners no better (0.148 vs 0.139 px), so one shot of 13 boards does not
determine the principal point well; neither value is confirmed by this data. KITTI's cx of
exactly 690.000000 suggests it was not freely estimated either.

### Own `camera_checkerboard_smoke_002` (left camera, checkerboard 9×8 inner, 60 mm)

Reference: earlier OpenCV calibration in the dataset (`ref_result/cam_left_0607.yml`,
5 coefficients incl. k3): fx 531.89, fy 534.78, cx 629.14, cy 380.78.

| settings | fx, fy | cx, cy | RMS cal / held-out | reference on same corners |
|---|---|---|---|---|
| defaults (k3 fixed) | 576.97, 579.88 | 636.61, 382.66 | 0.655 / 0.655 px | 0.555 / 0.549 px |
| `estimate_k3=true` | 544.38, 546.62 | 637.73, 378.32 | 0.521 / 0.523 px | 0.555 / 0.549 px |

(The `estimate_k3` row was re-run after the checkerboard refinement-window fix; before it,
fx was 544.15 — the large squares of this set already used the maximum window.)

This lens needs k3: without it radtan underfits (worse than the reference on the same corners).
With k3 the fit is slightly better than the reference; focal std is ~1.1% (advisory check
`focal_std_ratio` fails), so the 2.3% focal difference is about 2σ. More varied views would
tighten it.
