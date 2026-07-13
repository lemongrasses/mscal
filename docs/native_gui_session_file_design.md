# Native GUI session file design (M5ae)

**Status:** **Load** implemented in M5af (`session_file_loader.cpp`,
`apply_camera_calibration_review_session`); **save** implemented in M5ag
(`session_file_writer.cpp`, covered by `unit_session_file_writer`). The GUI
exposes both under Artifact Review → Advanced / Session File, with native
open/save dialogs (M6j6).  
**Target schema:** `mscal.gui_session.v1`  
**Recommended extension:** `.mscal-session.yaml`

---

## 1. Purpose

The native mscal workbench keeps camera/IMU review state **in memory** today. Users must
re-enter artifact bundle paths, `target_observations.yaml`, image directories, and overlay
options on every launch.

A **session file** will:

- **Reopen** a manual calibration-debugging layout (bundle + auxiliary paths + UI prefs).
- **Avoid retyping** long absolute paths (especially on real-data smoke trees under `/tmp`).
- Support **reproducible manual review** (share a small YAML alongside run notes).
- Reserve fields for a future **workflow runner** (inspect → detect → calibrate) without
  executing commands from the session file itself.

Session files store **references** only. They do **not** replace authoritative
`camera-calibrate` / `imu-calibrate` YAML artifacts.

---

## 2. Scope

| In scope | Out of scope |
|----------|----------------|
| Paths to artifact bundle directories | Embedded `result.yaml`, `quality.yaml`, residuals |
| Paths to auxiliary inputs (observations, images) | Image pixels or texture data |
| Overlay display toggles and thresholds | Parsed observation/residual corner tables |
| Selected reprojection view identity | Derived overlay session readiness (recomputed on load) |
| Optional explicit residual/report paths | CLI command lines or shell execution |
| Future IMU plot selection (reserved) | Network URLs or remote paths |

**Derived data** (parsed bundle summaries, loaded images, association results, readiness
enum) must be **recomputed** after load — never serialized.

---

## 3. Schema name

```yaml
schema: mscal.gui_session.v1
```

- Version is explicit in `schema` for forward compatibility.
- Future `mscal.gui_session.v2` may add workflow history, multi-sensor blocks, or GUI layout.

---

## 4. File extension

**Recommendation:** `.mscal-session.yaml`

| Option | Rationale |
|--------|-----------|
| **`.mscal-session.yaml`** (chosen) | Human-readable YAML; extension signals “mscal GUI session” without colliding with calibration artifact names (`result.yaml`, etc.). Double suffix keeps YAML tooling happy. |
| `.mscal_session.yaml` | Valid alternative; slightly less readable in directory listings. |

Convention: one session document per file. Example:
`examples/sessions/camera_review_minimal.mscal-session.yaml`.

---

## 5. Path policy

| Rule | Detail |
|------|--------|
| **Relative paths** | Resolved relative to the **session file’s parent directory** (not cwd). Enables portable sessions checked into `examples/sessions/`. |
| **Absolute paths** | Allowed for machine-local smoke trees (e.g. `/tmp/mscal_camera_smoke/...`). |
| **Save preference (future)** | Prefer relative paths when the target lies under or near the session file directory; store absolute otherwise. |
| **Load normalization** | Resolve to `std::filesystem::path` canonical/absolute for opening files; optionally keep original string for display. |
| **Existence** | No path is required to exist at **design** time. Future loader warns per missing optional/required reference; bundle load may still fail on missing required artifacts. |
| **No embedding** | Never copy artifact YAML, CSV, markdown reports, or images into the session file. |

---

## 6. Top-level document shape

```yaml
schema: mscal.gui_session.v1
session_type: camera_calibration_review   # or imu_allan_review | multi_sensor (future)
name: smoke_002_review                  # human label
created_utc: "2026-06-04T12:00:00Z"     # optional, informational
notes: "Optional free text for run notes."

camera: { ... }   # present for camera_calibration_review
imu: { ... }      # optional / future imu_allan_review
workflow: null    # reserved — must be absent or ignored in v1
```

### `session_type` values (v1)

| Value | Meaning |
|-------|---------|
| `camera_calibration_review` | Camera bundle + overlay aux paths (primary M5ae use case) |
| `imu_allan_review` | IMU bundle + Allan plot prefs (reserved, no loader yet) |
| `multi_sensor` | Future: camera + IMU + extrinsics (reserved) |

Unknown `session_type` → future loader warns and loads what it understands.

---

## 7. Camera session block

Maps to current workbench state (`workbench_shell`, `camera_panel`, overlay session status).

```yaml
camera:
  artifact_bundle_dir: path/to/camera-calibrate/out

  target_observations: path/to/target_observations.yaml
  image_dir: path/to/images/

  # Optional — if omitted, future loader uses bundle discovery (M5aa/M5ad).
  residual_artifact: path/to/reprojection_residuals.yaml
  calibration_report: path/to/calibration_report.md

  selected_reprojection:
    view_index: 1              # optional; 0-based index into reprojection_report views[]
    frame_path: frame_b.png    # preferred stable key when index may change
    timestamp_ns: 0            # optional; used for association when present

  overlay:
    show_detected_corners: true
    show_corner_ids: false
    marker_radius: 3.0

    show_residual_overlay: true
    show_projected_points: true
    show_residual_vectors: true
    color_by_residual_norm: true
    vector_scale: 1.0
    warning_threshold_px: 2.0
    severe_threshold_px: 5.0
    residual_observed_radius: 3.0
    residual_projected_radius: 3.0
    residual_vector_thickness: 1.5

  # Optional future — not in v1 loader
  reprojection_table:
    max_error_min: null
    rmse_min: null
    pose_ok_only: false
```

#### Field notes

| Field | GUI source today | Required on load (future) |
|-------|------------------|---------------------------|
| `artifact_bundle_dir` | `workbench_shell` `path_input` / bundle `directory` | Yes for camera sessions |
| `target_observations` | `target_obs_ui.path_input` | No (warn if missing) |
| `image_dir` | `image_overlay_ui.image_dir_input` | No |
| `residual_artifact` | `residual_overlay_ui.path_input` or auto-discovery | No |
| `calibration_report` | `calibration_report_ui.path_input` or auto-discovery | No |
| `selected_reprojection` | `reproj_views_ui.selected_view` + view row | No |
| `overlay.*` | `ImageOverlayUiState` | No (defaults match GUI defaults) |

**Not stored:** parsed `CameraArtifactSummary`, `CameraTargetObservations`, loaded
`LoadedCameraImage`, residual tables, association results, `CameraOverlaySessionStatus`
(readiness is **derived** via `compute_camera_overlay_session_status`).

---

## 8. IMU session block (reserved)

```yaml
imu:
  artifact_bundle_dir: path/to/imu-calibrate/out
  selected_adev_column: gyro_x_adev    # maps to imu_panel ADEV combo
  allan_plot_log_scale: true           # future ImPlot axis mode
```

No IMU session loader in v1. Field names are provisional for `imu_allan_review` sessions.

---

## 9. Multi-sensor future

Brief reserved directions (no v1 fields):

- Single session referencing **camera** + **imu** bundles and a shared `dataset_manifest`.
- **Extrinsic** artifact directories (`camera_imu_extrinsics` outputs).
- **Synchronized** image/IMU paths via adapter manifests.
- **`workflow.runs[]`**: ordered steps with CLI argv snapshots — **disabled by default**;
  must never auto-run in v1/v2 without explicit user confirmation.

---

## 10. Load behavior (future — M5af+)

Proposed order:

1. Parse YAML; require `schema: mscal.gui_session.v1`.
2. Ignore unknown top-level keys with **warning** (forward compatibility).
3. Resolve all paths relative to session file directory.
4. **Load `artifact_bundle_dir` first** (`load_artifact_bundle_summary`).
5. Auto-load residuals/report from bundle when session paths omitted (existing M5aa/M5ad).
6. Load `target_observations`, set `image_dir`, apply `overlay` toggles.
7. Select reprojection view by `frame_path` (fallback `view_index`).
8. Optionally load image for matched observation frame (user may still click
   “Use selected view and load image”).
9. Run `compute_camera_overlay_session_status`; surface missing paths as warnings in UI.
10. **Never** execute shell commands or spawn `camera-calibrate` / `detect-targets-debug`.

Missing optional files → warning, continue. Missing bundle required files → bundle errors
as today.

---

## 11. Save behavior (future — M5af+)

1. Write `schema`, `session_type`, `name`.
2. Snapshot current GUI path inputs and overlay booleans/floats.
3. Write `selected_reprojection` from selected table row (`frame_path`, `view_index`,
   `timestamp_ns` if known).
4. Prefer relative paths when targets are under session directory.
5. **Never** copy artifacts, images, or large reports into the session file.

---

## 12. Backward compatibility

| Situation | Behavior |
|-----------|----------|
| Unknown YAML keys | Warn; ignore |
| Missing optional camera fields | Use GUI defaults + bundle discovery |
| Missing `overlay` block | Apply current default overlay options |
| Wrong `schema` | Fail load with clear error |
| `workflow` block present | Warn “not implemented”; ignore |

---

## 13. Security / safety

- Session load only after **explicit user** File → Open Session (future).
- Read **local filesystem paths** only; no URL schemes.
- **No automatic command execution** — no `command`, `argv`, `exec`, or `shell` fields in v1.
- **No network access** from session format.
- Session files from untrusted sources should be treated like any YAML: parse with size
  limits in future loader.

---

## 14. GUI state inventory (M5ae baseline)

| Category | Examples | Store in session? |
|----------|----------|-------------------|
| Bundle paths | `artifact_bundle_dir` | Yes |
| Auxiliary paths | observations, `image_dir`, residual, report | Yes |
| Display options | overlay toggles, thresholds, radii | Yes |
| Selections | reprojection view, observation frame index | Yes (reprojection); frame index derivable |
| Recent paths | `SessionRecentPaths` | No (session file replaces for reopen) |
| Parsed artifacts | quality/result summaries | No |
| Loaded images/textures | OpenCV/GL textures | No |
| Readiness / next action | overlay session block | No (recompute) |

---

## 15. Related docs

- [`native_gui_workbench.md`](native_gui_workbench.md) — current workbench behavior
- [`native_gui_camera_overlay_design.md`](native_gui_camera_overlay_design.md) — overlay inputs
- Example session: [`../examples/sessions/camera_review_minimal.mscal-session.yaml`](../examples/sessions/camera_review_minimal.mscal-session.yaml)
- Model stubs (no I/O): `gui/workbench/session_file_model.hpp`

**Implemented (M5af):** File → **Open Session...**, Sessions panel **Load session** /
**Load sample session** (`examples/sessions/camera_review_minimal.mscal-session.yaml`).

**Implemented (M5ag):** Sessions panel **Save session path**, **Save session**,
**Prefer relative paths** (default on), File → **Save Session...**. Writer:
`session_file_writer.cpp` (`save_gui_session_file`, `build_camera_gui_session_document`).
Round-trips through the M5af loader. No native file dialog; no autosave.

**Next wave:** polish (native picker, IMU save, session name UX).
