# Camera calibration — Phase 1 status

Last updated: **2026-06-04** (M5ah: Phase 1 camera + native GUI signoff review).

**Signoff:** [`camera_phase1_gui_signoff.md`](camera_phase1_gui_signoff.md) — MVP freeze verdict for CLI + native GUI review workflow.

**External dataset review:** [`euroc_calibration_dataset_review.md`](euroc_calibration_dataset_review.md) — EuRoC MAV bundle compatibility (M5ai).

**EuRoC adapter design:** [`../euroc_dataset_adapter_design.md`](../euroc_dataset_adapter_design.md) — `euroc_camera` / `euroc_imu` (M5aj).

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
| Residual quality gates (M5z) | `quality.yaml` `residual_metrics` + corner-level checks when `reprojection_residuals.yaml` is generated |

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
| `calibration_report.md` | Human-readable summary (M5ac); YAML remains authoritative |
| `artifacts.yaml` | Indexed outputs (includes `reprojection_residuals`, `calibration_report` when written) |
| Manual validation docs | Smoke workflow, recapture guidance, run notes M4j–M4s |
| Real-data reference | **smoke_002** frozen (M4s) |
| Native GUI workbench (`mscal-gui`) | Read-only camera bundle review, overlays, session load/save (M5f–M5ag); see [GUI signoff](camera_phase1_gui_signoff.md) |
| JS artifact viewer (`mscal_viewer`) | Lightweight browser inspection (M5a–M5e); coexists with native GUI |

## Not implemented (Phase 1)

| Item |
|------|
| One-shot image-folder → calibration CLI |
| Native file dialog / workflow runner in GUI |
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

1. **Native GUI polish** — file dialog design, workflow runner design, or display manual smoke (see [GUI signoff](camera_phase1_gui_signoff.md) §8).
2. **One-shot pipeline design** — document optional fused workflow; keep detect/calibrate split until requirements are clear.
3. **Workflow-equivalent external compare** — only if same images, views, model, and flags are documented.

Reprojection quality gates (M4t) and residual corner gates (M5z) run in
`evaluate_camera_intrinsics_quality` when `camera-calibrate` supplies the compact and
residual reports. **smoke_002** is expected **`passed`** under default thresholds
(max residual ~3.65 px; outlier fraction well below 1%).

## Regression baseline

- `headless-ci`: **38/38** CTest (M5ag)
- `desktop-dev`: **53/53** CTest when GUI preset is built (M5ag)
- Core boundary scanner: **0 violations**
