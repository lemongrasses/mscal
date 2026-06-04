# Native GUI camera residual overlay — design (M5s)

## Status

**Design-only (M5s).** No residual drawing, no projection math in the GUI, no schema
or CLI changes in this wave. This document decides *how* mscal should support
**per-corner reprojection residual overlay** in future waves (M5t+).

The native GUI today (M5n–M5r) draws **detected** corners (`image_x` / `image_y`
from `target_observations.yaml`) over a loaded image and can sync a reprojection view
to an observation frame. It cannot yet draw **residual vectors** (observed → projected)
because no committed artifact stores projected points.

---

## 1. Purpose

A **residual overlay** draws, per corner, a vector from the **observed** image point to
the **projected** point (model point projected through the calibrated intrinsics +
per-view pose). It is the single most useful camera-calibration debugging view:

- **Detect outlier corners** — a few long vectors reveal mis-detections or a bad board.
- **Diagnose poor views** — spot whether high view RMSE is uniform or driven by a region
  (e.g. image borders, motion blur).
- **Verify calibration fit visually** — short, randomly-oriented residuals indicate a
  good fit; systematic radial patterns suggest distortion-model mismatch.
- **Support calibration signoff** — reviewers can confirm quality before accepting a
  calibration, beyond a single scalar RMSE.

This is a **diagnostic, read-only** view, consistent with the rest of the workbench. It
must never run `camera-calibrate` or `detect-targets-debug`.

---

## 2. Current limitation

| Artifact | Has | Missing for residuals |
|----------|-----|------------------------|
| `target_observations.yaml` (`mscal.target_observations.v1`) | per-corner `image_x/y`, `object_x/y/z` | projected points, residuals |
| `reprojection_report.yaml` (`mscal.camera_reprojection_report.v1`) | global + **per-view** metrics (`rmse_px`, `mean_error_px`, `max_error_px`, `pose_ok`, `point_count`) | **per-corner** observed/projected/residual data |
| `result.yaml` | intrinsics `fx/fy/cx/cy`, distortion coefficients | per-view pose |

**Backend (M5u).** `opencv_camera_reprojection_report.cpp::compute_view_reprojection`
shares one solvePnP + projectPoints path for both the compact report and
`reprojection_residuals.yaml`. Per view it:

1. Builds paired `object_pts` / `image_pts` from the observation.
2. `cv::solvePnP(...)` → per-view pose (`rvec`, `tvec`).
3. `cv::projectPoints(...)` → `projected` 2D points.
4. Emits per-corner residuals (`projected − observed`) and aggregates `errors_px` for metrics.

`camera-calibrate` writes `reprojection_residuals.yaml` on success; GUI loading is M5v+.

This strongly favors a **CLI/backend-produced** artifact (Options A/B) over GUI-side
recomputation (Option C).

---

## 3. Option A — Extend `reprojection_report.yaml`

Add an optional per-view `corners:` sequence to each entry in `views[]`.

```yaml
views:
  - view_index: 1
    frame_path: /data/sample/frame_b_worst.png
    timestamp_ns: 2000000000
    pose_ok: true
    point_count: 70
    rmse_px: 2.10
    mean_error_px: 1.80
    max_error_px: 5.20
    warnings: []
    corners:                      # NEW, optional
      - id: 0
        row: 0
        col: 0
        observed_x: 125.0
        observed_y: 100.0
        projected_x: 126.4
        projected_y: 101.1
        residual_x: -1.4
        residual_y: -1.1
        residual_norm_px: 1.78
```

**Pros**
- GUI visualizes residuals without recomputing projection.
- Report is reproducible; CLI/backend owns the calibration math (single source of truth).
- Residuals live next to the per-view metrics they explain.
- Easy cross-tool comparison (JS viewer could read the same fields).

**Cons**
- Larger report files (≈ N_views × N_corners rows; thousands for big datasets).
- Schema bump (`v1` → `v2`, or additive-optional within `v1`).
- Needs writer/reader tests and backward-compatibility handling.
- Partly duplicates `observed_*` already present in `target_observations.yaml`.

---

## 4. Option B — Separate residual artifact

Emit a dedicated optional file alongside the bundle, indexed by `artifacts.yaml`.

Either a structured YAML (`reprojection_residuals.yaml`, e.g.
`mscal.camera_reprojection_residuals.v1`):

```yaml
schema: mscal.camera_reprojection_residuals.v1
sensor_id: camera:cam0
solver_name: opencv_pinhole
views:
  - view_index: 1
    frame_path: /data/sample/frame_b_worst.png
    corners:
      - {id: 0, row: 0, col: 0, observed_x: 125.0, observed_y: 100.0,
         projected_x: 126.4, projected_y: 101.1,
         residual_x: -1.4, residual_y: -1.1, residual_norm_px: 1.78}
```

…or a flat CSV (`corner_residuals.csv`) for easy external plotting:

```csv
view_index,frame_path,id,row,col,observed_x,observed_y,projected_x,projected_y,residual_x,residual_y,residual_norm_px
1,/data/sample/frame_b_worst.png,0,0,0,125.0,100.0,126.4,101.1,-1.4,-1.1,1.78
```

**Pros**
- Keeps `reprojection_report.yaml` compact and unchanged.
- Trivially optional — generate only when a `--residuals` flag is set.
- CSV is friendly to spreadsheets / pandas / plotting.

**Cons**
- One more artifact to produce, index in `artifacts.yaml`, and load in the GUI.
- New schema (YAML variant) to version and test.
- Slightly looser coupling to the per-view metrics.

---

## 5. Option C — GUI computes residuals

GUI reads `result.yaml` (intrinsics + distortion) and `target_observations.yaml`
(object/image pairs), then per view runs `solvePnP` + `projectPoints` itself.

**Pros**
- No schema or CLI change to get started.
- Interactive experimentation (e.g. live distortion-model what-ifs).

**Cons**
- GUI duplicates calibration/backend math → two implementations to keep in sync.
- Requires OpenCV `calib3d` on the GUI path (currently GUI only links
  `opencv_core/imgcodecs/imgproc` for image decode).
- Needs per-view pose estimation in the GUI; results can subtly differ from the CLI
  (solver flags, initialization), undermining "signoff" trust.
- Higher risk of GUI/CLI residual mismatch — the opposite of what a verification tool
  should provide.

---

## 6. Recommended approach

**Primary recommendation: Option B — a separate, optional residual artifact produced by
`camera-calibrate`, written by the backend that already computes the data.**

Rationale:

- The backend (`compute_view_errors`) already has `projected`, `rvec`, `tvec`, and the
  paired points at the moment metrics are computed — capturing them is low-risk and
  authoritative (avoids Option C's duplicate-math/mismatch risk).
- Keeping `reprojection_report.yaml` **compact and stable** preserves backward
  compatibility for the existing GUI/JS readers (Option A would inflate every report).
- Optional emission (behind a flag, default off) keeps standard bundles small; large
  datasets opt in only when debugging.

**Format choice:** structured YAML `mscal.camera_reprojection_residuals.v1`
(`reprojection_residuals.yaml`), indexed in `artifacts.yaml`. YAML keeps mscal's
schema-versioned, validate-first conventions; a CSV companion can be added later if
external plotting demand appears. (If the team decides residuals are conceptually *part
of* the reprojection report, fall back to **Option A** as additive-optional `corners:`
within a `v2` report — but Option B is preferred for compactness and optionality.)

**Overlay session (M5ab):** The Image overlay section summarizes whether bundle,
observations, image directory, residual artifact, selected views, and loaded image are
ready (`camera_overlay_session_status`). Missing residual artifact does not block
detected-corner overlay readiness.

**Native GUI auto-load (M5aa):** Loading a camera-calibrate artifact directory in the
workbench calls `find_residual_artifact_path_for_bundle()` then
`autoload_camera_residuals_for_bundle()`. Discovery order: artifacts index path, then
`reprojection_residuals.yaml` in the bundle root. Manual load remains available.

**Quality integration (M5z):** When `camera-calibrate` generates residuals, `quality.yaml`
also includes a `residual_metrics` block and named checks (`residual_max_error_ok`,
`residual_corner_outlier_count_ok`, etc.). These are corner-level diagnostics; compact
`reprojection_metrics` (M4t) remain authoritative for view-level gates. Global residual
metrics must match the compact report within 1e−6 tolerance.

---

## 7. Proposed schema (recommended Option B)

```yaml
# mscal.camera_reprojection_residuals.v1
#
# Optional per-corner reprojection residuals from camera-calibrate.
# Emitted only when residual output is requested. Diagnostic; does not
# affect calibration result. Poses estimated per view via solvePnP.

schema: mscal.camera_reprojection_residuals.v1
sensor_id: camera:cam0
solver_name: opencv_pinhole
camera_model: pinhole
image_width: 1280
image_height: 720
view_count: 6

views:
  - view_index: 0
    frame_path: /data/sample/frame_a.png
    timestamp_ns: 1000000000
    pose_ok: true
    corner_count: 70
    corners:
      - id: 0
        row: 0
        col: 0
        observed_x: 120.5
        observed_y: 98.2
        projected_x: 120.7
        projected_y: 98.0
        residual_x: -0.2
        residual_y: 0.2
        residual_norm_px: 0.28
```

Notes:
- `views[]` mirrors `reprojection_report.yaml` keys for easy join (`view_index`,
  `frame_path`, `timestamp_ns`, `pose_ok`).
- `residual_norm_px == sqrt(residual_x^2 + residual_y^2)`; stored for convenience.
- `residual_(x,y) = observed_(x,y) - projected_(x,y)` (document sign convention).
- Views with `pose_ok: false` may omit `corners` (no pose → no projection).

---

## 8. GUI behavior after residuals exist

Once a residual artifact is loadable, the **Image overlay** section gains:

- **Residual vectors** drawn from observed → projected point (`ImDrawList::AddLine`).
- **Color by residual norm** (e.g. green → yellow → red), with a threshold control.
- **Threshold slider** (px): highlight corners with `residual_norm_px >= threshold`.
- Independent toggles: **show observed corners**, **show projected points**,
  **show residual vectors**.
- **Selected corner details** (hover/click): id, row/col, observed, projected,
  residual_x/y, residual_norm_px.
- **Per-view residual summary** reusing report metrics (rmse/mean/max) plus
  count over threshold.

All consistent with M5p drawing (image-pixel → display mapping in
`camera_overlay_draw.*`) and M5r consistency states.

---

## 9. Implementation waves (proposed)

| Wave | Scope |
|------|--------|
| **M5t** | ✅ Residual artifact **schema + YAML writer** (`mscal.camera_reprojection_residuals.v1`, `camera_reprojection_residuals_yaml.cpp`) |
| **M5u** | ✅ Generate residual artifact from `camera-calibrate` (`compute_camera_reprojection_residual_report_opencv`; `artifacts.yaml` index) |
| **M5v** | ✅ GUI **load** residual artifact (`camera_residual_artifact_loader.cpp`); global metrics + selected-view corner table; does not draw vectors yet |
| **M5w** | ✅ GUI **draw** residual vectors (`draw_camera_residual_overlay`; observed→projected; color by norm) |
| **M5x** | ✅ Real-data validation: smoke_002 emits `reprojection_residuals.yaml`; metrics match compact report ([run note](../manual_validation/runs/camera_checkerboard_smoke_002_m5x_residuals.md)) |
| **M5x** | Residual **threshold + selected corner details** + per-view residual summary |

---

## 10. Backward compatibility

- The residual artifact is **optional**. Bundles without it must load and behave exactly
  as today.
- `reprojection_report.yaml` is **unchanged** under the recommendation (Option B), so all
  existing M5h/M5k readers keep working.
- The GUI residual overlay section shows **"Residual overlay not available: load
  reprojection_residuals.yaml."** when no artifact is loaded (M5v). Bundles without the
  file remain valid.
- If Option A is ever chosen instead, `corners:` must be **additive-optional** so older
  parsers ignore it; a schema version bump would be required if it becomes mandatory.

---

## 11. Relationship to current overlay

This design extends, and does not replace, the M5n–M5r detected-corner overlay. Detected
corners come from `target_observations.yaml`; residuals come from the new artifact. The
existing M5q association (view → observation) and M5r consistency block provide the
frame/image alignment that residual overlay will reuse.

---

## References

- `backends/opencv_intrinsics/src/opencv_camera_reprojection_report.cpp` (shared view reprojection + residual emission)
- `calibration/camera_intrinsics/include/.../camera_reprojection_report.hpp`
- `schema/mscal.camera_reprojection_report.v1.yaml`
- `schema/mscal.camera_reprojection_residuals.v1.yaml`
- `schema/mscal.target_observations.v1.yaml`
- `docs/native_gui_camera_overlay_design.md`
- `docs/camera_intrinsics_layer.md`
- `gui/workbench/camera_overlay_draw.*`, `gui/workbench/camera_panel.cpp`
