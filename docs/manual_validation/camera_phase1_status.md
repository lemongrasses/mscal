# Camera calibration — Phase 1 status

Last updated: **2026-06-05** (M5y: `checkerboard_cols` no longer triggers solver option warning).

## Real-data reference

**Frozen reference run:** [`camera_checkerboard_smoke_002`](runs/camera_checkerboard_smoke_002_reference_freeze.md)

| Item | Value |
|------|-------|
| Dataset | `camera_checkerboard_smoke_002` (104 × 1280×720, 8×9 inner, 0.06 m) |
| Detection | 104/104 |
| Quality | **passed** (M4u rerun with M4t reprojection gates; see [M4u note](runs/camera_checkerboard_smoke_002_m4u_quality_gates.md)) |
| Reproj RMSE | ~0.54 px |
| Residual artifact (M5x) | `reprojection_residuals.yaml` validated on smoke_002 — see [M5x note](runs/camera_checkerboard_smoke_002_m5x_residuals.md) |
| Metadata polish (M5y) | `checkerboard_cols` in `request.options` is target metadata for residual row/col; not an unsupported solver option |

Prior exploratory run: `camera_checkerboard_smoke_001` (detection gaps, higher errors).

## Implemented (Phase 1)

| Capability | Notes |
|------------|-------|
| `image_folder` adapter | PNG/BMP image directories |
| Timestamp sidecar | Optional CSV for `inspect-dataset` |
| `inspect-dataset --images` | Frame count, extensions, timestamp diagnostics |
| Target detector interface | Checkerboard backend registered |
| `detect-targets-debug` | → `target_observations.yaml`; optional `checkerboard_profile` |
| `camera-calibrate` | Observations → `opencv_pinhole` solver |
| `result.yaml` | `mscal.camera_intrinsics.v1` |
| `quality.yaml` | `passed` / `passed_with_warnings` / `failed`; **reprojection-aware checks** (M4t) |
| `reprojection_report.yaml` | Global + per-view metrics |
| `reprojection_residuals.yaml` | Per-corner residuals (M5u); validated on smoke_002 (M5x) |
| `artifacts.yaml` | Indexed outputs (includes `reprojection_residuals` when written) |
| Manual validation docs | Smoke workflow, recapture guidance, run notes M4j–M4s |
| Real-data reference | **smoke_002** frozen (M4s) |

## Not implemented (Phase 1)

| Item |
|------|
| One-shot image-folder → calibration CLI |
| GUI artifact viewer |
| Fisheye model |
| AprilGrid / ArUco / ChArUco detectors |
| Camera–IMU extrinsic calibration |
| Production sign-off workflow |
| Automatic view filtering |
| Workflow-equivalent external tool bridge |

## External comparison stance

Third-party calibration on smoke_002 board geometry is a **sanity check only**.
The known external reference used a **different image subset** than mscal’s full
104-frame run — comparisons are **not workflow-equivalent** and must not be read
as solver defects. See
[`camera_checkerboard_smoke_002_external_reference_comparison.md`](runs/camera_checkerboard_smoke_002_external_reference_comparison.md).

## Recommended next engineering directions

1. **GUI artifact viewer** — inspect `result` / `quality` / `reprojection_report` without hand-editing YAML.
2. **One-shot pipeline design** — document optional fused workflow; keep detect/calibrate split until requirements are clear.
3. **Workflow-equivalent external compare** — only if same images, views, model, and flags are documented.

Reprojection quality gates (M4t) are implemented in `evaluate_camera_intrinsics_quality`
when a reprojection report is supplied by `camera-calibrate`. **M4u** reran smoke_002:
status remains **`passed`** (4/104 views with max > 3.0 px → 3.85% ≤ 5% outlier limit;
global max 3.65 px ≤ 5.0 px warning threshold).

## Regression baseline

- `headless-ci`: **33/33** CTest
- Core boundary scanner: **0 violations**
