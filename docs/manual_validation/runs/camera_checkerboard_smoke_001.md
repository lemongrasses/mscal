# Run notes: camera_checkerboard_smoke_001

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_001` |
| Images | `.../images` (31 × `.png`, 1280×720) |
| mscal-cli | `build/headless-ci/apps/mscal_cli/mscal-cli` |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001` |

## Checkerboard interpretation

User stated **10 columns × 9 rows** with square size **0.06 m**.

mscal/OpenCV expect **inner-corner** counts (`patternSize` width × height):

| Run | `--checkerboard-cols` | `--checkerboard-rows` | Meaning |
|-----|----------------------|----------------------|---------|
| Primary | 10 | 9 | User layout as inner corners |
| Diagnostic | 9 | 8 | Square-count hypothesis (10−1 × 9−1) |

## Commands run

```bash
# Manifest (local, not in repo): dataset.yaml under dataset root
python3 tools/run_camera_checkerboard_smoke.py \
  --manifest .../camera_checkerboard_smoke_001/dataset.yaml

mscal-cli inspect-dataset \
  --images .../images --image-format image_folder --sensor-id cam0 \
  --out .../inspect

# Primary detection (10×9 inner)
mscal-cli detect-targets-debug \
  --checkerboard-rows 9 --checkerboard-cols 10 --square-size 0.06 \
  --out .../detection

# Diagnostic detection (9×8 inner)
mscal-cli detect-targets-debug \
  --checkerboard-rows 8 --checkerboard-cols 9 --square-size 0.06 \
  --out .../detection_9x8_diagnostic

# Calibration (diagnostic observations only — primary had zero detections)
mscal-cli camera-calibrate \
  --observations .../detection_9x8_diagnostic/target_observations.yaml \
  --image-width 1280 --image-height 720 --profile default \
  --out .../calibration_diagnostic_9x8
```

## Inspect summary

| Metric | Value |
|--------|-------|
| Exit | 0 |
| frame_count | 31 |
| accepted_frame_count | 31 |
| timestamps_provided | no (placeholder) |
| extensions | `.png`: 31 |
| warnings | `timestamps_not_provided`, `timestamps_are_placeholder` |

## Detection summary

### Primary (inner 10×9)

| Metric | Value |
|--------|-------|
| Exit | **3** (no successful frames) |
| frame_count | 31 |
| successful_frame_count | **0** |
| failed_frame_count | 31 |
| observation_count | 0 |
| Failure reason | `checkerboard not found` on all frames |

### Diagnostic (inner 9×8)

| Metric | Value |
|--------|-------|
| Exit | **0** |
| successful_frame_count | **23** |
| failed_frame_count | 8 |
| observation_count | 23 views |
| corner_count | **72** per successful view (8×9 inner) |
| Failed frames | `left10.png` … `left17.png` (8 consecutive) |

**Conclusion:** The user's **10 col × 9 row** description matches **square** counts, not inner corners. Use **`--checkerboard-cols 9 --checkerboard-rows 8`** for this dataset unless remeasured on the physical board.

## Calibration summary (diagnostic 9×8 only)

Official primary calibration was **not run** (zero observations). Results below are **diagnostic**, labeled `calibration_diagnostic_9x8`.

| Metric | Value |
|--------|-------|
| Exit | **0** |
| quality status | **passed** |
| view_count | 23 |
| observation_count | 1656 (23 × 72) |
| fx | 1545.65 |
| fy | 1535.61 |
| cx | 516.58 |
| cy | 413.67 |
| distortion (radtan k1…k5) | −0.643, 2.957, 0.00078, 0.0150, −6.350 |
| rms_reprojection_error (solver) | 1.177 px |

### Reprojection report (diagnostic)

| Metric | Value |
|--------|-------|
| rmse_px | 1.176 |
| mean_error_px | 0.905 |
| median_error_px | 0.714 |
| max_error_px | 7.48 |
| min_error_px | 0.0028 |

Per-view max error up to ~7.5 px on some frames; review failed-adjacent views and motion/blur on `left10`–`left17`.

## Artifacts

All `artifacts.yaml` files indexed existing outputs for successful stages. Generated YAML under `/tmp` was **not** committed.

## Known issues

1. Primary inner 10×9 detection fails on all 31 images.
2. Eight frames fail even with correct 9×8 inner geometry (`left10`–`left17`).
3. Placeholder timestamps only (expected for this CLI path).
4. Large radial distortion coefficients — plausible for wide FOV but worth sanity-checking on more views.

## Next recommended action

- **Branch:** `wave/phase1-m4l-camera-real-data-polish` — document that this dataset uses **9×8 inner corners**; update user-facing examples; optionally retry detection on failed eight frames.
- Re-run primary pipeline after confirming physical board inner-corner counts with a single known-good image.
- Do not treat diagnostic calibration as production-signed until primary 10×9 path is reconciled or explicitly waived.
