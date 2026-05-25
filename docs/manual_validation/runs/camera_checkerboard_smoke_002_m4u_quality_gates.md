# Run notes: smoke_002 rerun with M4t reprojection quality gates (M4u)

| Field | Value |
|-------|-------|
| Date | 2026-05-25 |
| Branch | `wave/phase1-m4u-real-data-reference-rerun-with-quality-gates` |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002` |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m4u` |
| Frozen reference | [smoke_002 freeze (M4s)](camera_checkerboard_smoke_002_reference_freeze.md) |
| Prior run | [M4q pipeline](camera_checkerboard_smoke_002.md) |

No images or generated YAML under `/tmp` are committed.

## Dataset

| Item | Value |
|------|-------|
| Images | **104** PNG, **1280×720** |
| Board | physical 10×9 squares → inner **rows=8**, **cols=9**, **0.06 m** |
| `sensor_id` | `cam0` |

## Commands run

```bash
MSCAL_CLI=build/headless-ci/apps/mscal_cli/mscal-cli
IMG=/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/images
OUT=/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m4u

rm -rf "$OUT" && mkdir -p "$OUT"

$MSCAL_CLI inspect-dataset --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --out "$OUT/inspect"

$MSCAL_CLI detect-targets-debug --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --target checkerboard \
  --checkerboard-rows 8 --checkerboard-cols 9 --square-size 0.06 \
  --detector opencv_checkerboard --checkerboard-profile default \
  --out "$OUT/detection"

$MSCAL_CLI camera-calibrate \
  --observations "$OUT/detection/target_observations.yaml" \
  --image-width 1280 --image-height 720 --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out "$OUT/calibration"
```

Built with `wave/phase1-m4t-camera-quality-reprojection-gates` (commit `2eee18c`).

## inspect-dataset

| Field | Value |
|-------|-------|
| Exit | **0** |
| frame_count | 104 |
| Extensions | `.png`: 104 |
| Timestamps | placeholder (2 warnings) |
| Artifacts | `diagnostics.yaml`, `artifacts.yaml` OK |

## detect-targets-debug

| Field | Value |
|-------|-------|
| Exit | **0** |
| successful / failed | **104 / 0** (unchanged vs M4q) |
| observation_count | 104 |
| Artifacts | summary + `target_observations.yaml` + `artifacts.yaml` OK |

## camera-calibrate (M4t gates)

| Field | Value |
|-------|-------|
| Exit | **0** |
| **Quality status (M4u)** | **`passed`** |
| Quality status (M4q/M4s) | `passed` |
| fx / fy | 578.15 / 580.01 px |
| cx / cy | 635.35 / 374.19 px |
| Distortion k1–k5 | −0.077, 0.070, −0.00063, −0.00080, −0.035 |
| Solver RMS | 0.535 px |
| Reproj RMSE | 0.535 px |
| Mean / median / max | 0.447 / 0.389 / **3.648** px |
| view_count / observation_count | 104 / 7488 |
| Warnings | (none) |
| Rejection reasons | (none) |
| Outputs | `result.yaml`, `quality.yaml`, `reprojection_report.yaml`, `artifacts.yaml` |

Calibration numerics match the frozen M4q reference (same solver path and observations).

## quality.yaml — reprojection_metrics

| Metric | Value |
|--------|-------|
| reprojection_rmse_px | 0.535 |
| reprojection_mean_error_px | 0.447 |
| reprojection_median_error_px | 0.389 |
| reprojection_max_error_px | 3.648 |
| reprojection_view_count | 104 |
| reprojection_total_point_count | 7488 |
| worst_view_rmse_px | 1.397 |
| worst_view_max_error_px | 3.648 |
| views_over_max_error_threshold | **4** (> 3.0 px) |
| views_over_rmse_threshold | **0** (> 2.0 px RMSE) |

## quality.yaml — reprojection checks (all true)

| Check | Result |
|-------|--------|
| reprojection_report_available_ok | true |
| reprojection_rmse_ok | true (≤ 2.0 px) |
| reprojection_max_error_ok | true (≤ 5.0 px) |
| reprojection_worst_view_rmse_ok | true (worst RMSE 1.40 ≤ 2.0 px) |
| reprojection_outlier_view_count_ok | true (**4/104 = 3.85%** ≤ 5% limit) |

### Why status stayed `passed` (not `passed_with_warnings`)

M4t pre-run expectation noted max **3.648 px** might trigger warnings. Under **default** thresholds:

- Global max **3.648 ≤ 5.0** → `reprojection_max_error_ok` **passes** (warning only above 5.0 px).
- Worst-view RMSE **1.40 ≤ 2.0** → passes (left6 has high RMSE but below gate).
- Only **four** views exceed **3.0 px** per-view threshold → **3.85% < 5%** outlier fraction → passes.

So reprojection-aware gates **add diagnostics** without downgrading smoke_002 on this run.

### Views with max error > 3.0 px

| Frame | max (px) | rmse (px) |
|-------|----------|-----------|
| left18.png | 3.648 | 0.979 |
| left273.png | 3.517 | 0.837 |
| left6.png | 3.415 | 1.397 |
| left274.png | 3.207 | 0.765 |

## Comparison to frozen reference (M4q/M4s)

| Item | M4q/M4s | M4u | Changed? |
|------|---------|-----|----------|
| Detection | 104/104 | 104/104 | No |
| fx / fy | 578.15 / 580.01 | 578.15 / 580.01 | No |
| RMSE | 0.535 | 0.535 | No |
| Max error | 3.648 | 3.648 | No |
| Quality status | passed | **passed** | No |
| quality.yaml shape | no reprojection block | **reprojection_metrics + checks** | Yes (content only) |

## Interpretation

| Question | Answer |
|----------|--------|
| Remains Phase 1 reference? | **Yes** — detection, calibration, and quality **passed** with new gates |
| Status vs M4q | Still **`passed`**; gates surface metrics without warnings on this dataset |
| GUI / signoff | GUI should still show per-view max (~3.6 px) even when status is green; signoff review should read `reprojection_report.yaml`, not status alone |
| Threshold tuning | **Not required** for smoke_002; behavior matches M4t design (warnings, not fail, for moderate max error) |

## Regression (M4u wave)

- CTest: **33/33** (unchanged code in this wave)
- Boundary scanner: **0 violations**

## Recommended next branch

**`wave/phase1-m5a-gui-artifact-viewer-skeleton`** — visualize `quality.yaml` reprojection block and per-view report alongside intrinsics.
