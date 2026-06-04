# Run notes: smoke_002 residual artifact validation (M5x)

| Field | Value |
|-------|-------|
| Date | 2026-06-05 |
| Branch | `wave/phase1-m5x-real-camera-residual-smoke` |
| Commit | `99f7969` — gui: draw camera residual vectors |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002` |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x` |
| Frozen reference | [smoke_002 freeze (M4s)](camera_checkerboard_smoke_002_reference_freeze.md) |

No images or generated YAML under `/tmp` are committed. This note records
**text-only** validation that `camera-calibrate` (M5u+) emits a real-data
`reprojection_residuals.yaml` consistent with `reprojection_report.yaml`.

## Dataset

| Item | Value |
|------|-------|
| Image count | **104** PNG |
| Image size | **1280 × 720** |
| Inner corners (CLI) | **rows=8**, **cols=9** |
| `square_size_m` | **0.06** |
| `sensor_id` | `cam0` |

## Commands (headless-ci build)

```bash
export VCPKG_ROOT=/home/point001/lemongrass/vcpkg
export CC=gcc-9 CXX=g++-9
cmake --preset headless-ci && cmake --build --preset headless-ci

IMG=/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/images
OUT=/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m5x
CLI=./build/headless-ci/apps/mscal_cli/mscal-cli

rm -rf "$OUT" && mkdir -p "$OUT"/{inspect,detection,calibration}

$CLI inspect-dataset --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --out "$OUT/inspect"

$CLI detect-targets-debug --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --target checkerboard --checkerboard-rows 8 \
  --checkerboard-cols 9 --square-size 0.06 --detector opencv_checkerboard \
  --checkerboard-profile default --out "$OUT/detection"

$CLI camera-calibrate \
  --observations "$OUT/detection/target_observations.yaml" \
  --image-width 1280 --image-height 720 --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out "$OUT/calibration"
```

## Inspect summary

| Item | Value |
|------|-------|
| Exit code | **0** |
| frame_count | **104** |
| timestamps_provided | no |
| warnings | 2 (placeholder timestamps) |

Artifacts: `diagnostics.yaml`, `artifacts.yaml`.

## Detection summary

| Item | Value |
|------|-------|
| Exit code | **0** |
| Frames | 104 |
| Successful | **104** |
| Failed | **0** |
| Observations | **104** |
| Corner count | **7488** (72 corners × 104 views) |

Artifacts: `target_observations.yaml` (~1.4 MB), `target_detection_summary.yaml`, `artifacts.yaml`.

## Calibration summary

| Item | Value |
|------|-------|
| Exit code | **0** |
| Quality status | **passed_with_warnings** |
| Profile | default |
| fx / fy | **578.15 / 580.01** px |
| cx / cy | **635.35 / 374.19** px |
| Distortion k1–k5 | −0.077, 0.070, −0.00063, −0.00080, −0.035 |
| Solver RMS | **0.535** px |
| view_count / observation_count | **104 / 7488** |

**M5x quality warning (fixed in M5y):** `unsupported option ignored: checkerboard_cols`
was a metadata-plumbing false positive — `checkerboard_cols` is copied into
`request.options` for residual `row`/`col` derivation, not passed to OpenCV.
Calibration metrics were unaffected. M5y treats it as reserved target metadata.

Reprojection metrics in `quality.yaml` match the frozen reference within rounding:

| Metric | M5x | M4s freeze |
|--------|-----|------------|
| reprojection_rmse_px | 0.535 | 0.535 |
| mean / median / max | 0.447 / 0.389 / **3.648** px | same |
| views_over_max_error_threshold | 4 (3.85%) | — |

## Output files (`calibration/`)

| File | Size (approx.) | Present |
|------|----------------|---------|
| `result.yaml` | 745 B | yes |
| `quality.yaml` | 1.5 KB | yes |
| `reprojection_report.yaml` | 33 KB | yes |
| `reprojection_residuals.yaml` | **2.4 MB** | yes |
| `artifacts.yaml` | 285 B | yes |

No extra production files. No logs committed.

## `artifacts.yaml` indexing

`named` keys (all paths exist):

- `result` → `result.yaml`
- `quality` → `quality.yaml`
- `reprojection_report` → `reprojection_report.yaml`
- `reprojection_residuals` → `reprojection_residuals.yaml`

## Residual artifact (`reprojection_residuals.yaml`)

| Field | Value |
|-------|-------|
| schema | `mscal.camera_reprojection_residuals.v1` |
| sensor_id | `camera:cam0` |
| solver_name | `opencv_pinhole` |
| camera_model | `pinhole` |
| image_size | 1280 × 720 |
| residual_convention | `projected_x_minus_observed_x`, `projected_y_minus_observed_y` |
| view_count | **104** |
| observation_count | **7488** |
| total_point_count | **7488** |
| rmse_px | **0.5350626037374786** |
| mean_error_px | 0.44725730554719134 |
| median_error_px | 0.3894920230253963 |
| max_error_px | **3.647969965926177** |

Validation (automated parse):

- All **7488** corners present (72 per view).
- **0** non-finite values, **0** negative `residual_norm_px`.
- `residual_x = projected_x − observed_x`, `residual_y = projected_y − observed_y` within tolerance.
- `residual_norm_px ≈ hypot(residual_x, residual_y)` within tolerance.

## Compact report vs residual report

Global metrics **match exactly** between `reprojection_report.yaml` and
`reprojection_residuals.yaml`:

| Metric | Match |
|--------|-------|
| view_count | 104 = 104 |
| total_point_count | 7488 = 7488 |
| rmse_px | identical |
| mean_error_px | identical |
| median_error_px | identical |
| max_error_px | identical |

Per-view `max_error_px`: **0 / 104** mismatches (tolerance 0.01 px).

## Top residual corners / views

**Largest corner** (`residual_norm_px` ≈ **3.648** px):

- view `left18.png` (view_index 15), corner id 8  
- observed (1213.4, 71.7) → projected (1210.2, 73.4)

**Top views by max corner norm** (same as compact `max_error_px`):

| view_index | frame (basename) | max norm / max_error_px |
|------------|------------------|-------------------------|
| 15 | left18.png | 3.648 |
| 47 | left273.png | 3.517 |
| 102 | left6.png | 3.415 |
| 48 | left274.png | 3.207 |
| 49 | left275.png | 2.960 |

## Native GUI status

- **desktop-dev** build: **OK** (`mscal-gui` present).
- **Runtime smoke:** not performed (no display in automation environment).
- **Expected manual workflow** (when display available):
  1. Load artifact dir: `$OUT/calibration`
  2. Load observations: `$OUT/detection/target_observations.yaml`
  3. Image dir: dataset `images/`
  4. Load residuals: `$OUT/calibration/reprojection_residuals.yaml`
  5. Select reprojection view (e.g. view_index 15 / `left18.png`)
  6. Use selected view and load image; enable **Show residual overlay**

Artifact size (~2.4 MB for 7488 corners) is suitable for manual GUI load; overlay
drawing was not visually verified in this run.

## Conclusion

**smoke_002 remains an accepted Phase 1 camera real-data reference** with **M5u/M5w**
residual artifact support:

1. Full pipeline (inspect → detect → calibrate) succeeds on 104/104 frames.
2. **Five** production calibration files are emitted, including **`reprojection_residuals.yaml`**.
3. Residual schema, convention, counts, and global metrics are valid and **match** the compact reprojection report.
4. Intrinsics and reprojection errors match the **M4s/M4u frozen** baseline (~0.54 px RMSE, ~3.65 px max).

## Caveats

- Real generated YAML and images are **not** in git (`/tmp` only).
- M5x run used **`passed_with_warnings`** only because of the `checkerboard_cols` metadata warning (fixed M5y); exit code **0**.
- GUI residual overlay **not** manually exercised here (build-only).
- Residual file is large (~2.4 MB); acceptable for diagnostics, not for long-term repo storage.
