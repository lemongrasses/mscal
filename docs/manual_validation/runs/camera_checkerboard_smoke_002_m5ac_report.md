# Run notes: smoke_002 calibration markdown report (M5ac)

| Field | Value |
|-------|-------|
| Date | 2026-06-04 |
| Branch | `wave/phase1-m5ac-camera-calibration-report-polish` |
| Dataset | `camera_checkerboard_smoke_002` (104 × 1280×720) |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5ac` |
| Observations | Reused from `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x/detection/target_observations.yaml` |

No images or generated YAML/Markdown under `/tmp` are committed.

## camera-calibrate (calibrate-only)

```bash
OUT=/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5ac
mscal-cli camera-calibrate \
  --observations /tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x/detection/target_observations.yaml \
  --image-width 1280 --image-height 720 --sensor-id cam0 --profile default \
  --out "$OUT"
```

| Item | Value |
|------|-------|
| Exit code | **0** |
| Output files | **6** (`result.yaml`, `quality.yaml`, `reprojection_report.yaml`, `reprojection_residuals.yaml`, `calibration_report.md`, `artifacts.yaml`) |
| `artifacts.yaml` | indexes `calibration_report` → `calibration_report.md` |
| Quality status | **passed** |
| `checkerboard_cols` warning | **absent** |

## calibration_report.md summary (smoke_002)

| Metric | Value |
|--------|-------|
| fx / fy | 578.15 / 580.01 |
| cx / cy | 635.35 / 374.19 |
| view_count | 104 |
| observation_count | 7488 |
| reprojection rmse_px | ~0.535 |
| reprojection max_error_px | ~3.648 |
| residual max (quality) | consistent with M5z gates; status **passed** |

Report sections present: Summary, Intrinsics, Dataset counts, Quality, Reprojection Metrics, Residual Metrics, Top Views, Notes.
