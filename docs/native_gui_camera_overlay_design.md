# Native GUI camera image / corner overlay — design (M5m)

## Status

**M5n** adds GUI-side loading and inspection of `target_observations.yaml`
(see `gui/workbench/camera_target_observations_loader.cpp`). **M5o** adds image path resolution, OpenCV decode, and OpenGL texture preview.
**M5p** draws detected 2D corners on the loaded image (`camera_overlay_draw.cpp`).
**M5q** syncs a selected reprojection view to the matching observation frame
(`camera_overlay_association.cpp`). **M5r** adds one-click sync+load and an overlay
consistency diagnostic block (`camera_overlay_consistency.cpp`). **M5ab** adds an
**Overlay session** readiness block and **Load sample overlay session** for demo paths
(in-memory only; no workflow execution).
**M5m** added design and model stubs. The native workbench does **not** draw
**M5w** draws residual vectors from loaded `reprojection_residuals.yaml` (observed →
projected) alongside detected corners when enabled.
Current camera panel features (M5h–M5k) remain: artifact summary, reprojection
metrics, full reprojection view table, read-only loading UX.

This document defines how a future overlay will connect detection output,
calibration artifacts, and on-screen inspection.

---

## 1. Purpose

A **camera image overlay view** helps operators:

- Confirm that detected checkerboard corners align with the image.
- Relate **weak reprojection views** (from `reprojection_report.yaml`) to the
  underlying frames and corner patterns.
- Debug path mismatches between detection output and image folders before
  re-running CLI calibration.

The overlay is **diagnostic and read-only** in early phases: it must not run
`detect-targets-debug` or `camera-calibrate` from the GUI.

---

## 2. Inputs

| Input | Role | Typical source |
|-------|------|----------------|
| **Image directory** | Files to display (`CameraFrame` paths) | Dataset folder or symlink tree |
| **`target_observations.yaml`** | Per-frame corners (`mscal.target_observations.v1`) | `detect-targets-debug` output |
| **Camera-calibrate bundle** | Intrinsics, quality, global reproj metrics | `camera-calibrate` output dir |
| **`reprojection_report.yaml`** (optional but recommended) | Per-view RMSE / max error / `pose_ok` | Same bundle or sibling path |

**Not in camera-calibrate bundle today:** `target_observations.yaml` is produced
by a separate detection stage. The GUI must accept **three paths** (artifact dir,
image dir, observations YAML) until product packaging merges them.

**`target_detection_summary.yaml`:** useful for failed-frame context; optional in
v1 overlay (successful frames only are in `target_observations.yaml`).

---

## 3. Existing formats (reviewed)

### `mscal.target_observations.v1` (schema + writer)

Per-frame entries under `observations[]`:

| Field | Present | Notes |
|-------|---------|-------|
| `frame_index` | Yes | `std::size_t`, monotonic in writer |
| `frame_path` | Yes | Absolute or dataset-relative string from `CameraFrame.image.path` |
| `timestamp_ns` | Yes | From frame sidecar when available |
| `corners[]` | Yes | `id`, `row`, `col`, `image_x`, `image_y`, `object_x/y/z` |

Writer: `backends/target_detection/src/target_observation_yaml.cpp`  
Reader: `calibration/camera_intrinsics/target_observations_reader.cpp` (core lib;
GUI will **not** depend on this in M5m — future GUI-side or thin wrapper parser).

### `mscal.camera_reprojection_report.v1`

Per-view entries under `views[]`:

| Field | Present | Notes |
|-------|---------|-------|
| `view_index` | Yes | Aligns with calibration view ordering |
| `frame_path` | Yes | Same logical frame as observations when pipeline is consistent |
| `timestamp_ns` | Yes | Optional match key |
| `pose_ok`, `point_count`, `rmse_px`, `mean_error_px`, `max_error_px` | Yes | View-level only |
| Per-corner residuals | **No** | Not in current report struct (`CameraReprojectionViewReport`) |

GUI today parses views into `CameraReprojectionViewSummary` (M5h/M5k).

---

## 4. Data association policy

### Primary key: normalized `frame_path`

1. Normalize paths for comparison:
   - Prefer **basename** match when image directory is flat.
   - Else **relative path** from a known root (image directory or observations
     `input_path` if recorded).
   - Case-insensitive compare on Linux GUI (document as option).
2. Build a map: `normalized_key → CameraObservationFrame`.
3. For each `reprojection_report.views[]` entry, lookup the same key.

**Why basename-first:** Sample bundles use absolute paths like
`/data/sample/frame_b_worst.png` while users often point the GUI at a local folder
containing `frame_b_worst.png`.

### Fallback keys (in order)

1. **`frame_index`** — when paths differ but indices match (fragile if frames
   were filtered between detect and calibrate).
2. **`timestamp_ns`** — when both sides have it and paths are ambiguous.

### Match result type (GUI-side, future)

```text
CameraOverlayMatch:
  observation_frame  (optional)
  reprojection_view  (optional)
  image_file_path    (resolved under image_directory)
  match_quality: exact_path | basename | frame_index | timestamp | unmatched
```

### Validation rules (before showing overlay)

- Image directory exists and is readable.
- `target_observations.yaml` parses and has ≥1 observation.
- For selected view: resolved image file exists on disk.
- Warn (non-fatal) when observation count ≠ reproj `point_count` for matched view.

---

## 5. Proposed GUI workflow

1. User loads **camera-calibrate** artifact bundle (existing M5g path).
2. User sets **image directory** (text + future browse).
3. User sets **`target_observations.yaml`** path (defaults under detection output
   dir when discoverable).
4. GUI validates paths and builds association map; shows summary:
   matched / unmatched views, missing images.
5. User selects a row in **Reprojection views** table (M5k).
6. Main panel shows **image viewport** with detected corners overlaid.
7. Optional: highlight corners using view-level severity colors until per-point
   residuals exist.

---

## 6. Proposed UI layout

```text
┌─ Sessions / Artifacts ─────────────┐  ┌─ Welcome / Camera ─────────────────────┐
│ Artifact directory (existing)    │  │ [existing camera sections]              │
│ Image directory        [new]     │  │                                         │
│ target_observations    [new]     │  │ ┌─ Image viewport (future) ─────────┐  │
│ Validation: N/M matched          │  │ │  [image + corner overlay]         │  │
│ Recent paths (existing)          │  │ └───────────────────────────────────┘  │
└──────────────────────────────────┘  │ Selected view: metrics + corner count  │
                                      └────────────────────────────────────────┘
```

**Overlay controls (future):**

- Show detected corners (on/off)
- Show corner IDs (on/off)
- Color mode: uniform / by row-col / by severity
- Show target bounding box (optional)
- Zoom / pan (later)

---

## 7. Required GUI-side model extensions (not in `mscal_core` yet)

Planned headers under `gui/workbench/` only:

| Type | Purpose |
|------|---------|
| `CameraCornerObservation` | One detected corner |
| `CameraObservationFrame` | One frame + corners |
| `CameraOverlayInputs` | Paths: image dir, observations YAML |
| `CameraOverlaySource` | Loaded observations + match index |
| `CameraOverlayMatch` | Join observation + reproj view + image path |

M5m adds minimal stubs in `camera_overlay_model.hpp` (no parser).

**Do not** add these to `mscal_core/public` until formats and association policy
are stable.

---

## 8. Implementation phases (recommended waves)

| Wave | Scope |
|------|--------|
| **M5n** | ✅ Load `target_observations.yaml` into GUI model (yaml-cpp) |
| **M5o** | ✅ Image decode (OpenCV `imread`, GUI-private) + OpenGL RGBA texture + `ImGui::Image` preview |
| **M5p** | ✅ Draw detected corner overlay (`ImDrawList` circles on `ImGui::Image`) |
| **M5q** | ✅ Sync reprojection table selection → observation frame + image path resolve |
| **M5r** | ✅ One-click sync+load; overlay consistency / mismatch diagnostics |
| **M5s** | ✅ Residual overlay **design** (`docs/native_gui_residual_overlay_design.md`) |
| **M5t–M5v** | ✅ Residual artifact schema, CLI emission, GUI load + table |
| **M5w** | ✅ Draw residual vectors on image (`draw_camera_residual_overlay`) |
| **M5aa** | ✅ Residual auto-load from camera bundle |
| **M5ab** | ✅ Overlay session readiness summary + sample session loader |
| **M5x+** | Residual overlay polish, selected-corner details, real-data smoke |

Optional parallel tracks: native folder picker (separate from M5l fallback), bundle
packaging that copies `target_observations.yaml` into calibration artifacts.

---

## 9. Risks and open questions

| Topic | Risk / question |
|-------|------------------|
| Path matching | Absolute vs relative `frame_path`; Windows vs POSIX separators |
| Bundle layout | Should `target_observations.yaml` ship inside camera-calibrate output? |
| Large directories | Thousands of images — lazy load, thumbnail cache |
| Image decoder | **M5o:** OpenCV `imread` linked only into `mscal_gui_workbench` (not `mscal_core`) |
| Texture memory | High-resolution RGB frames on GPU |
| Per-point residuals | **Not available today** — per-corner residual overlay needs future report fields or on-GUI projection math (M5s+ design) |
| Failed detections | Only in `target_detection_summary.yaml`, not in observations file |
| Headless CI | Image/GL code must remain behind `MSCAL_WITH_GUI` |

---

## 10. Relationship to JS viewer

`apps/mscal_viewer/` remains a lightweight browser companion. Native overlay will
eventually offer tighter integration with the reprojection table and local image
folders; corner overlay (M5p+) will differentiate native preview from JS viewer.

---

## References

- `schema/mscal.target_observations.v1.yaml`
- `docs/target_detection_layer.md`
- `docs/camera_intrinsics_layer.md`
- `docs/native_gui_workbench.md`
- `gui/workbench/camera_panel.cpp` (current camera UI)
