# Camera intrinsics — evidence log

Evidence types: **synthetic** (known ground truth), **reference comparison** (a published or
earlier calibration of the same data), **hardware** (our own devices; none yet).
Numbers below were observed on the dates given; they are not acceptance tolerances (P-03 open).

## Synthetic (automated, `ctest`)

- `test_camera_intrinsics`: pinhole-radtan and pinhole-equi recovered from 40 synthetic views
  with 0.1 px noise (fx within 0.3% / 0.5%, principal point within 1 px).
- `test_engine`: distortion-free rendered checkerboard images (fx = fy = 500, cx = 320,
  cy = 240) through import → run → validate → adopt → export; each intrinsic within 3σ of the
  solver's reported standard deviation.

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

### TUM-VI `dataset-calib-cam1_512_16` (cam0, AprilGrid 6×6 with 2-bit tag borders, pinhole-equi)

Reference: Kalibr result shipped by TUM (`pinhole-equi-512/camchain-imucam-imucalib.yaml`):
fx 190.978, fy 190.973, cx 254.932, cy 256.897.

| settings | views (cal/hold) | fx, fy | cx, cy | RMS cal / held-out |
|---|---|---|---|---|
| defaults | 34 / — | 193.07, 193.03 | 255.22, 256.93 | 0.294 / 0.638 px |
| all frames, max_views 150 | 79 / 21 | 193.09, 192.96 | 255.28, 257.09 | 0.590 / 0.474 px |

**Reference comparison on the same detected corners** (pose re-solved per view): ours 0.597 px
vs Kalibr 0.602 px (calibration views), ours 0.474 vs Kalibr 0.473 px (held-out). The 1% focal
difference is the focal/distortion trade-off of the equidistant model, not a worse fit.
TUM-VI tags use a 2-bit black border (Kalibr generator default); detection needed the 2-bit
decoder (`tag_border_bits`, auto by default).

### Own `camera_checkerboard_smoke_002` (left camera, checkerboard 9×8 inner, 60 mm)

Reference: earlier OpenCV calibration in the dataset (`ref_result/cam_left_0607.yml`,
5 coefficients incl. k3): fx 531.89, fy 534.78, cx 629.14, cy 380.78.

| settings | fx, fy | cx, cy | RMS cal / held-out | reference on same corners |
|---|---|---|---|---|
| defaults (k3 fixed) | 576.97, 579.88 | 636.61, 382.66 | 0.655 / 0.655 px | 0.555 / 0.549 px |
| `estimate_k3=true` | 544.15, 546.40 | 637.72, 378.32 | 0.520 / 0.523 px | 0.555 / 0.549 px |

This lens needs k3: without it radtan underfits (worse than the reference on the same corners).
With k3 the fit is slightly better than the reference; focal std is ~1.1% (advisory check
`focal_std_ratio` fails), so the 2.3% focal difference is about 2σ. More varied views would
tighten it.
