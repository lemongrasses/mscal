# Review: camera_checkerboard_smoke_001 calibration (M4m)

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_001` |
| Images | 31 × PNG, 1280×720 |
| Official geometry | inner **rows=8**, **cols=9**, square size **0.06 m** (physical board: 10×9 squares) |
| Outputs reviewed | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4l` |
| Prior runs | [M4k discovery](camera_checkerboard_smoke_001.md), [M4l official](camera_checkerboard_smoke_001_m4l.md) |

No real images or generated YAML from `/tmp` are committed to the repository. This note is **text-only**.

## Artifact verification

| Path | Status |
|------|--------|
| `detection/target_detection_summary.yaml` | present |
| `detection/target_observations.yaml` | present |
| `detection/artifacts.yaml` | present, indexed files exist |
| `calibration/result.yaml` | present |
| `calibration/quality.yaml` | present |
| `calibration/reprojection_report.yaml` | present |
| `calibration/artifacts.yaml` | present, indexed files exist |

Pipeline was **not** re-run for M4m; M4l outputs were used as-is.

## Global calibration metrics

| Quantity | Value |
|----------|-------|
| solver / model | `opencv_pinhole` / `pinhole` (radtan) |
| Image size | 1280 × 720 |
| fx | 1545.65 px |
| fy | 1535.61 px |
| cx | 516.58 px |
| cy | 413.67 px |
| Distortion k1–k5 | −0.643, 2.957, 0.00078, 0.0150, −6.350 |
| Solver RMS (`result.yaml`) | 1.177 px |
| view_count / observation_count | 23 / 1656 (23 × 72 corners) |

## Quality report (`profile: default`)

| Field | Value |
|-------|-------|
| **status** | **passed** |
| warnings | (none) |
| rejection_reasons | (none) |

| Check | Result |
|-------|--------|
| result_success_ok | true |
| intrinsics_finite_ok | true |
| principal_point_in_image_ok | true |
| focal_length_positive_ok | true |
| distortion_finite_ok | true |
| rms_reprojection_error_ok | true (≤ 2.0 px) |
| minimum_view_count_ok | true (≥ 5) |
| minimum_observation_count_ok | true (≥ 100) |

**Note:** `passed` means default **gates** were satisfied on the **23 detected views only**. It does **not** mean production approval (see [smoke workflow](../camera_checkerboard_smoke.md)).

## Reprojection summary (diagnostic report)

| Metric | Value |
|--------|-------|
| rmse_px | 1.176 |
| mean_error_px | 0.905 |
| median_error_px | 0.714 |
| min_error_px | 0.003 |
| max_error_px | **7.482** |
| total_point_count | 1656 |
| view_count | 23 |

Global max error (7.48 px) exceeds the default quality RMS gate (2.0 px) on a **per-point** basis; the gate uses solver RMS over the fit, not per-report max.

## Top 5 worst views (by max_error_px)

| Rank | Frame | view_index | points | rmse_px | mean_px | max_px | pose_ok |
|------|-------|------------|--------|---------|---------|--------|---------|
| 1 | left9.png | 30 | 72 | 2.50 | 2.10 | **7.48** | true |
| 2 | left8.png | 29 | 72 | 2.30 | 1.93 | 6.40 | true |
| 3 | left18.png | 10 | 72 | 1.68 | 1.38 | 6.00 | true |
| 4 | left7.png | 28 | 72 | 1.78 | 1.52 | 4.87 | true |
| 5 | left19.png | 11 | 72 | 1.16 | 0.98 | 4.23 | true |

Same five views top the list when sorted by **rmse_px** (left9, left8, left7, left18, left19).

### Comparison to failed detection block

| Region | Frames | Detection | Reprojection (detected only) |
|--------|--------|-----------|------------------------------|
| Before failure block | left7, left8, left9 | **OK** | **Highest errors** (RMSE 1.8–2.5 px, max 4.9–7.5 px) |
| Failure block | left10 … left17 | **Failed** (8 frames) | N/A (no observations) |
| After failure block | left18, left19, … | Mostly OK | left18 still in top-3 worst |

**Confirmed:** The weak area **continues immediately before** the all-fail block: **left7–left9** are the worst **detected** frames and sit directly adjacent to **left10–left17** (undetected). This suggests one contiguous **capture segment** (pose/lighting/blur/visibility) that degrades from high reprojection error into total detection loss.

## Failed detection frames (metadata only)

**Confirmed facts:**

- Frames: left10.png, left11.png, left12.png, left13.png, left14.png, left15.png, left16.png, left17.png
- Count: **8 / 31** (25.8% of dataset)
- Reason in summary: `checkerboard not found` for each
- Each file exists as 1280×720 RGB PNG (~1.4–1.5 MB); dimensions match the rest of the set (per M4l `file` inspection)

**Hypotheses (not confirmed without visual inspection):**

- Board partially outside image or strong perspective at this pose segment
- Motion blur or defocus in this segment
- Glare, overexposure, or low contrast on inner corners
- Board foreshortening beyond OpenCV `findChessboardCorners` reliability

**Visual inspection is required** to determine whether failure is caused by blur, partial board visibility, glare, or pose. This review does **not** claim a single root cause.

## Plausibility diagnostics

Computed from calibrated intrinsics (not pass/fail thresholds):

| Diagnostic | Value |
|------------|-------|
| Approx. horizontal FOV | **45.0°** (`2·atan(640/fx)`) |
| Approx. vertical FOV | **26.4°** (`2·atan(360/fy)`) |
| Principal point offset Δx | **−123.4 px** (cx left of center 640) |
| Principal point offset Δy | **+53.7 px** (cy below center 360) |

Interpretation:

- FOV is moderate-narrow for 1280×720; plausible for many machine-vision lenses but should be checked against lens datasheet.
- Principal point offset from center is sizable but can be valid depending on lens axis vs. sensor crop.
- Large radtan coefficients may be real for distorted lenses or may reflect coupling with weak views; not automatically invalid.

## Smoke-test vs production verdict

| Criterion | Verdict |
|-----------|---------|
| End-to-end pipeline (inspect → detect → calibrate) | **Smoke success** |
| Quality gates on 23-view subset | **Passed** |
| Dataset coverage | **Insufficient** (74% detection rate) |
| Reprojection uniformity | **Weak** (max 7.5 px, tail views left7–left9) |
| Production intrinsics sign-off | **Not recommended** without further review |

## Decision (Task 6)

| Option | Assessment |
|--------|------------|
| **A. Detection robustness** (`wave/phase1-m4n-checkerboard-detection-robustness`) | **Recommended primary.** Eight contiguous undetected frames (left10–17) are the largest coverage gap; view filtering cannot recover them. Worst detected errors occur on frames **immediately before** that block, consistent with one bad segment rather than random outliers. |
| **B. View filtering / outlier review** (`wave/phase1-m4n-camera-view-filtering-review`) | **Recommended secondary** after or in parallel with A. For the current 23 views, excluding left7–left9 (and possibly left18) would likely lower RMS and max error; manual or scripted re-calibration experiments only—**not implemented in this wave**. |
| **C. One-shot pipeline design** | **Defer.** Manual three-step workflow is validated; detector/coverage and outlier views should be addressed before UX consolidation. |

## Recommended next branch

**Primary:** `wave/phase1-m4n-checkerboard-detection-robustness` — investigate left10–left17 failures (and whether left7–left9 share the same capture issue).

**Secondary:** `wave/phase1-m4n-camera-view-filtering-review` — quantify calibration change if worst detected views are withheld; compare RMS/max error vs. full 23-view set.

## Known limitations of this review

- No visual inspection of PNGs in-repo or in notes
- Reprojection report uses per-view solvePnP; diagnostic only
- No IMU/extrinsic/time-sync concerns (camera-only smoke)
- No code or threshold changes in M4m
