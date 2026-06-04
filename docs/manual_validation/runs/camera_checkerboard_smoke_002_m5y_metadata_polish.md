# smoke_002 — M5y checkerboard_cols metadata polish

**Branch:** `wave/phase1-m5y-camera-checkerboard-cols-metadata-polish`  
**Dataset:** `camera_checkerboard_smoke_002` (reuse M5x detection output)  
**Run dir:** `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5y/calibration` (not committed)

## Command

```bash
mscal-cli camera-calibrate \
  --observations /tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x/detection/target_observations.yaml \
  --image-width 1280 --image-height 720 --sensor-id cam0 \
  --out /tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5y/calibration
```

## Result

| Item | M5y | M5x (prior) |
|------|-----|-------------|
| Exit code | 0 | 0 |
| Quality status | **passed** | passed_with_warnings |
| `checkerboard_cols` warning | none | unsupported option ignored |
| RMS / max (quality) | 0.535 / 3.648 px | same |
| Five output files | yes | yes |
| Residual row/col | present | present |

Detection was not rerun; calibration-only using frozen M5x `target_observations.yaml`.
