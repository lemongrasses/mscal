# smoke_002 — M5z residual-aware quality gates

**Branch:** `wave/phase1-m5z-camera-residual-quality-gates`  
**Dataset:** `camera_checkerboard_smoke_002` (reuse M5x detection)  
**Run dir:** `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5z/calibration` (not committed)

## Command

```bash
mscal-cli camera-calibrate \
  --observations /tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x/detection/target_observations.yaml \
  --image-width 1280 --image-height 720 --sensor-id cam0 \
  --out /tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5z/calibration
```

## Result

| Item | Value |
|------|-------|
| Exit code | 0 |
| Quality status | **passed** |
| `residual_metrics` in quality.yaml | yes |
| `residual_max_error_px` | ~3.648 px |
| Compact/residual global metrics | match (tol 1e−6) |
| `checkerboard_cols` warning | none |

Metrics unchanged vs M5y/M5x freeze (RMSE ~0.535 px). Corner-level gates pass under default thresholds.
