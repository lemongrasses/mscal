# Run notes: camera_checkerboard_smoke_001 (M4l official)

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Wave | M4l — corrected geometry, official smoke path |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_001` |
| Images | 31 × PNG, **1280×720** |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_001_m4l` |
| Prior discovery | [`camera_checkerboard_smoke_001.md`](camera_checkerboard_smoke_001.md) (M4k) |

## Corrected checkerboard interpretation

| Description | Rows | Cols |
|-------------|------|------|
| Physical board (user) | 9 **square** rows | 10 **square** cols |
| **Official CLI** (inner corners) | `--checkerboard-rows 8` | `--checkerboard-cols 9` |
| Rejected (M4k primary) | 9 inner | 10 inner → **0/31** detections |

Square size: **0.06 m**. Sensor: **cam0**.

## Commands run

```bash
# Local manifest (not in repo): .../dataset.yaml with inner_rows=8, inner_cols=9

mscal-cli inspect-dataset \
  --images .../images --image-format image_folder --sensor-id cam0 \
  --out .../m4l/inspect

mscal-cli detect-targets-debug \
  --checkerboard-rows 8 --checkerboard-cols 9 --square-size 0.06 \
  --out .../m4l/detection

mscal-cli camera-calibrate \
  --observations .../m4l/detection/target_observations.yaml \
  --image-width 1280 --image-height 720 --profile default \
  --out .../m4l/calibration
```

Dry-run: `python3 tools/run_camera_checkerboard_smoke.py --manifest .../dataset.yaml`

## Inspect summary

| Metric | Value |
|--------|-------|
| Exit | **0** |
| frame_count | 31 |
| extensions | `.png`: 31 |
| timestamps_provided | no |
| warnings | `timestamps_not_provided`, `timestamps_are_placeholder` |
| artifacts | `diagnostics.yaml`, `artifacts.yaml` — indexed paths exist |

## Detection summary (official 8×9 inner)

| Metric | Value |
|--------|-------|
| Exit | **0** |
| successful_frame_count | **23** / 31 |
| failed_frame_count | **8** |
| observation_count | 23 views × **72** corners (8×9 inner) |
| artifacts | `target_observations.yaml`, `target_detection_summary.yaml`, `artifacts.yaml` OK |

### Failed frames (unchanged from M4k diagnostic)

Contiguous block **left10.png** through **left17.png** — all `checkerboard not found`.

| Frame | File size | Notes |
|-------|-----------|-------|
| left10–left17 | ~1.40–1.48 MB each | Valid 1280×720 RGB PNG; not corrupt |
| left9, left18 | detect OK | Neighbors bracket the failed block |

**Lightweight analysis (no code changes):**

- Grayscale mean/std similar across left9–left19 (~100–109 mean, ~50–57 std); failure is **not** explained by obvious decode/size issues.
- The eight failures form a **contiguous index block**, suggesting a **pose segment** (e.g. board too oblique, partially out of frame, motion blur, glare, or low contrast) rather than wrong geometry.
- **Visual inspection** of left10–left17 is recommended; CLI cannot classify root cause from metadata alone.
- OpenCV `findChessboardCorners` can fail on heavy perspective or incomplete boards even when geometry metadata is correct.

## Calibration summary (official path)

| Metric | Value |
|--------|-------|
| Exit | **0** |
| quality status | **passed** (default profile) |
| view_count | 23 |
| observation_count | 1656 |
| fx / fy | 1545.65 / 1535.61 |
| cx / cy | 516.58 / 413.67 |
| distortion k1–k5 | −0.643, 2.957, 0.00078, 0.0150, −6.350 |
| solver RMS | 1.177 px |

### Reprojection report

| Metric | Value |
|--------|-------|
| rmse_px | 1.176 |
| mean_error_px | 0.905 |
| median_error_px | 0.714 |
| max_error_px | **7.48** (global) |
| min_error_px | 0.0028 |

Highest per-view max errors (not the undetected left10–17 block):

| View | Frame | view max px | view RMSE |
|------|-------|-------------|-----------|
| 30 | left9.png | 7.48 | 2.50 |
| 29 | left8.png | 6.40 | 2.30 |
| 10 | left18.png | 6.00 | 1.68 |

Weak corners likely on **detected** views at sequence ends (left7–left9), not only on failed detections.

### Plausibility review (smoke vs production)

Marked as **pipeline smoke success**, **not** signed-off production calibration:

- **fx/fy ≈ 1546** on a 1280 px wide image implies a relatively **narrow FOV** lens; plausible but should be checked against lens datasheet.
- **cx** left of center (516 vs 640); **cy** below center (414 vs 360) — consistent with principal point offset; verify against lens/image crop.
- **Large radtan coefficients** (especially k2, k5) — can occur for wide-angle/distorted lenses but warrant review with more views and a calibration reference.
- **RMSE ~1.18 px** — acceptable for smoke; not necessarily final quality.
- **Max error ~7.5 px** — indicates outlier views/points; consider dropping or re-capturing weak frames before production use.

## Artifacts consistency

All stages: every `artifacts.yaml` named entry resolves to an existing file under `/tmp/..._m4l/`. No generated YAML committed to the repo.

## Conclusion

- **Official geometry for smoke_001:** inner **8×9**, square size **0.06 m**, 1280×720.
- **End-to-end smoke:** inspect OK → 23/31 detections → calibration **passed**.
- **Remaining gap:** eight undetected frames (left10–17); detector robustness is a **separate** follow-up, not fixed in M4l.
- **Calibration:** numerically stable repeat of M4k diagnostic; treat as **workflow validation**, then perform human review before production.

## Recommended next action

| Priority | Branch / action |
|----------|-----------------|
| Review intrinsics & outliers | `wave/phase1-m4m-camera-real-data-review` |
| Improve left10–17 detection | `wave/phase1-m4m-checkerboard-detection-robustness` |
| Tune quality gates / drop bad views | `wave/phase1-m4m-camera-calibration-data-quality-review` |

Update lab `dataset.yaml` (local) to keep `inner_rows: 8`, `inner_cols: 9` for future runs.
