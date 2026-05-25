# Phase 1 reference freeze: camera_checkerboard_smoke_002 (M4s)

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Branch | `wave/phase1-m4s-camera-real-data-reference-freeze` |
| Status | **Frozen** as Phase 1 camera real-data validation reference |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002` |
| Work dir (local) | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002` |

No images or generated YAML from `/tmp` are committed. This note is the
authoritative **text summary** for Phase 1 camera intrinsic MVP review closure.

Related: [M4q run](camera_checkerboard_smoke_002.md),
[M4r external comparison](camera_checkerboard_smoke_002_external_reference_comparison.md),
[Phase 1 status](../camera_phase1_status.md).

## Dataset

| Item | Value |
|------|-------|
| Image count | **104** PNG |
| Image size | **1280 × 720** |
| Physical board | **10 columns × 9 rows** of squares |
| Inner corners (CLI) | **rows=8**, **cols=9** |
| `square_size_m` | **0.06** |
| `sensor_id` | `cam0` |

## Detection (default profile)

| Metric | Value |
|--------|-------|
| Frames | 104 |
| Successful | **104** |
| Failed | **0** |
| Contiguous failed segment | **None** |

## Calibration (default profile, `opencv_pinhole` / pinhole radtan)

| Metric | Value |
|--------|-------|
| Quality | **passed** |
| fx / fy | **578.15 / 580.01** px |
| cx / cy | **635.35 / 374.19** px |
| Distortion k1–k5 | −0.077, 0.070, −0.00063, −0.00080, −0.035 |
| Solver RMS | **0.535** px |
| Reproj RMSE | **0.535** px |
| Mean / median / max error | **0.447 / 0.389 / 3.648** px |
| view_count / observation_count | **104 / 7488** |

## Artifact outputs (schema)

Produced under `${OUT_ROOT}/calibration/` (and detection/inspect siblings):

| File | Schema / role |
|------|----------------|
| `result.yaml` | `mscal.camera_intrinsics.v1` |
| `quality.yaml` | `mscal.quality_report.v1` |
| `reprojection_report.yaml` | `mscal.camera_reprojection_report.v1` |
| `artifacts.yaml` | `mscal.artifacts.v1` |

Detection stage: `target_observations.yaml` (`mscal.target_observations.v1`),
`target_detection_summary.yaml`, `artifacts.yaml`.

## Why this run is the Phase 1 reference

| Criterion | smoke_002 | smoke_001 (prior) |
|-----------|-----------|-------------------|
| Detection rate | **100%** (104/104) | 74% (23/31) |
| Failed segment | None | left10–17 (8 frames) |
| Reproj RMSE | **~0.54 px** | ~1.18 px |
| Max reprojection | **~3.65 px** | ~7.48 px |
| Pipeline stability | Full artifact chain OK | Usable for debug only |

smoke_002 demonstrates the **intended Phase 1 workflow** on real data: inspect →
detect → calibrate with quality and per-view reprojection diagnostics.

## Quality gates (M4t)

`camera-calibrate` quality reports may include **reprojection-aware** checks derived
from `reprojection_report.yaml` (global RMSE, max error, worst-view RMSE, outlier
view fraction). High per-view error can yield **`passed_with_warnings`** even when
solver RMS gates pass. smoke_002 (max ~3.65 px) may warn on default per-view
thresholds (~3.0 px); review both `quality.yaml` and `reprojection_report.yaml`.

## Caveats (explicit)

- **Not production hardware sign-off** — no independent focal-length validation in mscal alone.
- **External reference is non-equivalent** — third-party calibration used a **subset** of images, not the full 104-frame set; see M4r/M4s clarification. Do **not** treat ~8–9% focal delta as a confirmed solver bug.
- **Placeholder timestamps** — `inspect-dataset` warns; fine for intrinsics smoke, not for time-synced workflows.
- **Scope** — checkerboard + pinhole/radtan only; no fisheye, AprilGrid, ArUco, GUI, extrinsic, or one-shot CLI.

## Phase 1 camera MVP closure

With this freeze, **Phase 1 camera intrinsic calibration MVP review is closed** for
documentation purposes. Further work is **engineering enhancement** (GUI, gates,
one-shot design), not blocking validation of the current pipeline on smoke_002.

## Recommended next branches

| Priority | Branch | Focus |
|----------|--------|--------|
| Tooling | `wave/phase1-m5a-gui-artifact-viewer-skeleton` | Visual review of YAML artifacts |
| Quality | `wave/phase1-m4t-camera-quality-reprojection-gates` | Max / per-view warnings beyond RMS gate |
| Design | `wave/phase1-m4t-camera-calibration-one-shot-design` | Optional fused detect+calibrate (design only) |

Workflow-equivalent external comparison is **deferred** unless full reference
metadata and the **same image/view set** become available.
