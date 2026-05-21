# Run notes: camera_checkerboard_smoke_001 view filtering review (M4o)

| Field | Value |
|-------|-------|
| Branch | `wave/phase1-m4o-camera-view-filtering-review` |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_001` |
| Baseline detection/calibration | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4l` |
| M4o work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4o` |
| Prior reviews | [M4m calibration](camera_checkerboard_smoke_001_review.md), [M4n detection](camera_checkerboard_smoke_001_detection_review.md) |

**No production view filtering was implemented.** Filtered observation YAML and
calibration outputs under `/tmp` were **not** committed.

## Task 1: Baseline metrics (M4l outputs)

Source: `${BASE_OUT}/calibration/{result,quality,reprojection_report}.yaml` with
observations from `${BASE_OUT}/detection/target_observations.yaml` (23 views).

### `result.yaml`

| Quantity | Value |
|----------|-------|
| fx / fy | 1545.65 / 1535.61 px |
| cx / cy | 516.58 / 413.67 px |
| Distortion k1–k5 | −0.643, 2.957, 0.00078, 0.0150, −6.350 |
| Solver RMS | 1.177 px |
| view_count / observation_count | 23 / 1656 |

Matches [M4m review](camera_checkerboard_smoke_001_review.md) (minor float
rounding on reprojection report rmse: 1.176 vs 1.177).

### `quality.yaml` (profile: default)

| Field | Value |
|-------|-------|
| **status** | **passed** |
| warnings | (none) |
| rejection_reasons | (none) |

All checks true: `result_success_ok`, `intrinsics_finite_ok`,
`principal_point_in_image_ok`, `focal_length_positive_ok`,
`distortion_finite_ok`, `rms_reprojection_error_ok` (≤ 2.0 px),
`minimum_view_count_ok`, `minimum_observation_count_ok`.

### `reprojection_report.yaml`

| Metric | Value |
|--------|-------|
| rmse_px | 1.176 |
| mean_error_px | 0.905 |
| median_error_px | 0.714 |
| max_error_px | **7.482** |

**Top 5 by max_error_px:** left9 (7.48), left8 (6.40), left18 (6.00), left7
(4.87), left19 (4.23).

**Top 5 by rmse_px:** left9 (2.50), left8 (2.30), left7 (1.78), left18 (1.68),
left19 (1.16).

## Task 2: Filtered observation variants (/tmp only)

Created from `target_observations.yaml` via one-off Python (PyYAML); schema
`mscal.target_observations.v1` preserved; `successful_frame_count` updated.

| Variant | Excluded frames | Views kept |
|---------|-----------------|------------|
| A `drop_left7_9` | left7, left8, left9 | 20 |
| B `drop_left7_9_left18_19` | left7–left9, left18, left19 | 18 |
| C `drop_left9` | left9 only | 22 |

Paths:

- `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4o/observations_drop_left7_9.yaml`
- `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4o/observations_drop_left7_9_left18_19.yaml`
- `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4o/observations_drop_left9.yaml`

All variants read successfully by `camera-calibrate` (≥ 5 views, ≥ 100 points).

## Task 3: Commands run

Baseline (pre-existing M4l):

```bash
# detection + calibration already at camera_checkerboard_smoke_001_m4l
```

Filtered calibrations (M4o):

```bash
CLI=build/headless-ci/apps/mscal_cli/mscal-cli
OUT=/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4o

for variant in drop_left9 drop_left7_9 drop_left7_9_left18_19; do
  $CLI camera-calibrate \
    --observations "$OUT/observations_${variant}.yaml" \
    --image-width 1280 --image-height 720 --sensor-id cam0 \
    --solver opencv_pinhole --camera-model pinhole --profile default \
    --out "$OUT/calibration_${variant}"
done
```

All runs: **exit 0**, quality **passed**, no warnings or rejection reasons.

## Task 4: Comparison table

| Variant | views | fx | fy | cx | cy | k1 | k5 | RMS | reproj RMSE | mean | median | max | status |
|---------|------:|---:|---:|---:|---:|---:|---:|----:|------------:|-----:|-------:|----:|--------|
| **baseline** | 23 | 1546 | 1536 | 517 | 414 | −0.643 | −6.350 | 1.177 | 1.176 | 0.905 | 0.714 | **7.482** | passed |
| drop_left9 | 22 | 1123 | 1116 | 520 | 391 | −0.331 | −0.940 | 0.885 | 0.885 | 0.658 | 0.510 | 6.610 | passed |
| drop_left7_9 | 20 | 934 | 930 | 560 | 387 | −0.237 | −0.396 | 0.611 | 0.611 | 0.513 | 0.453 | 4.755 | passed |
| drop_left7_9_left18_19 | 18 | 883 | 880 | 577 | 385 | −0.251 | −0.539 | 0.517 | 0.517 | 0.426 | 0.370 | 3.079 | passed |

### Deltas vs baseline (selected)

| Variant | Δfx | Δfy | Δk5 | Δmax | ΔRMSE |
|---------|-----|-----|------|------|-------|
| drop_left9 | −423 | −419 | +5.41 | −0.87 | −0.29 |
| drop_left7_9 | −612 | −605 | +5.95 | −2.73 | −0.57 |
| drop_left7_9_left18_19 | −663 | −656 | +5.81 | −4.40 | −0.66 |

### Worst views after filtering

**drop_left7_9 (20 views):** max errors shift to left18 (4.76), left6 (2.88) —
degraded-segment neighbor remains influential.

**drop_left7_9_left18_19 (18 views):** max left6 (3.08); RMSE/mean improve further
but **fx/fy still ~883** (~43% below baseline).

## Interpretation

### 1. Does excluding left7–left9 help reprojection?

**Yes, on paper:** RMS/RMSE drop (~48% for variant A); max error falls from 7.48
to 4.76 px. Excluding left18–left19 as well brings max to ~3.08 px and RMSE ~0.52.

### 2. Does excluding left7–left9 plus left18–left19 help further?

**Yes for error metrics; no for intrinsic stability.** Variant B improves RMSE
and max versus variant A, but intrinsics continue to shift (fx ~883 vs 1546
baseline).

### 3. Should we add manual/automatic view filtering later?

**Not as the primary fix for this dataset.** Dropping weak views **re-optimizes**
intrinsics on a subset that **omits the problematic pose segment** (left7–left17
corridor). Focal length and k5 change by large fractions while quality still
**passed** — default gates do not detect this instability. The baseline 23-view
solution is likely **biased by** those hard views, but the filtered solutions are
**not** trustworthy alternate calibrations without independent validation (e.g.
known focal length, second dataset, or recaptured segment).

Removing only **left9** still leaves max **6.61 px** (left8 dominates); single-view
exclusion is insufficient.

### 4. Recapture vs filter?

**Recapture (or replace left7–left17 segment) is the substantive fix.** Eight
frames remain undetected (left10–17); six weak detected frames anchor poor
geometry. Filtering cannot restore pose diversity from missing/failed captures.

### Pose diversity

Filtered sets retain 18–22 views spread across other filenames, but excise the
entire **left** segment transition where the dataset’s worst detection and
reprojection cluster. Remaining views may be **geometrically biased** relative to
the full capture intent.

## Task 5: Recommendation

| Choice | Verdict |
|--------|---------|
| **A. View exclusion tooling** | **Not recommended next** — metrics improve but **intrinsics shift wildly**; quality stays passed. |
| **B. Data recapture guidance** | **Recommended primary** — `wave/phase1-m4p-camera-data-recapture-guidance` |
| **C. Reprojection quality gates** | **Recommended secondary** — `wave/phase1-m4p-camera-quality-reprojection-gates` (warn/fail on high **max** or per-view RMSE while RMS gate passes) |
| **D. No action** | **Rejected** — baseline max 7.48 px with passed status is misleading for production trust |

## Regression (Task 8)

- Build: `cmake --preset headless-ci` — OK  
- CTest: **33/33** passed  
- Boundary scanner: **0 violations**

## Known limitations

- Manual YAML filtering only; no CLI exclusion flags.
- No visual inspection of excluded frames in this note.
- Pinhole radtan model only; no cross-validation against known camera specs.
- Filtered YAML paths are machine-local absolute `frame_path` entries from M4l.

## Summary

| Question | Answer |
|----------|--------|
| RMSE/max improved by filtering? | **Yes** |
| Intrinsics stable? | **No** (fx −40% to −57%, k5 from −6.35 toward ~−0.4) |
| Quality remained passed? | **Yes** (all variants) |
| Enough views after filter? | **Yes** (18–22), but segment diversity harmed |
| Next branch | **`wave/phase1-m4p-camera-data-recapture-guidance`** (primary), **`wave/phase1-m4p-camera-quality-reprojection-gates`** (secondary) |
