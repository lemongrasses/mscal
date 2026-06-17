# Camera intrinsics calibration layer (M4a–M4b)

Camera intrinsic estimation is separate from image loading, target detection,
observation export, and the future `camera-calibrate` CLI orchestration.

| Layer | Responsibility |
|-------|----------------|
| `adapters/camera_image_folder` | Image path index |
| `backends/target_detection` | Target detection (`TargetObservation`) |
| `backends/opencv_detectors` | Checkerboard detector (M3g) |
| `calibration/camera_intrinsics` | **Intrinsics solver API + validation** (M4a) |
| `backends/opencv_intrinsics` | OpenCV `calibrateCamera` solver (`opencv_pinhole`, M4b) |

## Library

`calibration/camera_intrinsics` — depends only on `mscal_core` (including
`TargetObservation`). **No OpenCV** in this wave.

| Type | Role |
|------|------|
| `CameraIntrinsicsCalibrationRequest` | `sensor_id`, `target_type`, `observations[]`, image size, options |
| `CameraIntrinsicsCalibrationResult` | Pinhole-like intrinsics + distortion vector + RMS placeholder |
| `ICameraIntrinsicsSolver` | `solver_name`, `supports_camera_model`, `solve()` |
| `CameraIntrinsicsSolverRegistry` | Explicit registration, `resolve_solver`, `resolve_for_camera_model` |
| `validate_camera_intrinsics_request()` | Pre-solve validation |

## Input model

Solvers consume in-memory `TargetObservation` vectors — the same logical content
written to `target_observations.yaml` by `detect-targets-debug`:

- Per-view image points (`image_points_px`)
- Target-frame object points (`object_points_target`)
- Corner ids (`target_point_ids`, row-major for checkerboards)

### Target observations YAML reader (M4c)

`read_target_observations_yaml()` / `read_target_observations_yaml_from_string()`
parse **`mscal.target_observations.v1`** (from `detect-targets-debug`) into
`TargetObservationsYamlDocument`, then `make_camera_intrinsics_request()` builds
`CameraIntrinsicsCalibrationRequest`.

| Detail | Behavior |
|--------|----------|
| Schema | `mscal.target_observations.v1` only |
| Targets | Checkerboard **and** AprilGrid (M5as) |
| Failed frames | `success: false` observations skipped |
| `timestamp_ns` | Parsed as **int64** nanoseconds (EuRoC-scale ~1.4×10¹⁸ ns supported; M5an) |
| Image size | **Required** caller args (`image_width`, `image_height`) — not in YAML |
| yaml-cpp | Private to `target_observations_reader.cpp` only |

Convenience: `read_camera_intrinsics_request_from_target_observations_yaml(path, w, h)`.

#### AprilGrid target model (M5as)

`target_type: aprilgrid` reuses schema v1 with an AprilGrid `target_config`:

```yaml
target_type: aprilgrid
target_config:
  aprilgrid_tag_family: tag36h11   # optional, defaults to tag36h11
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.088      # metres
  aprilgrid_tag_spacing: 0.3       # unitless ratio (gap = tag_spacing * tag_size_m)
```

- 3D object points are **built** from each corner's global id by
  `build_aprilgrid_object_points()` (`aprilgrid_object_points.hpp`), so AprilGrid
  corner entries carry only `id`, `image_x`, `image_y`.
- Corner id convention: `global_corner_id = tag_id * 4 + corner_k`, where
  `tag_id = tag_row * tag_cols + tag_col` and `corner_k` is `0=TL, 1=TR, 2=BR,
  3=BL`; pitch `= tag_size_m * (1 + tag_spacing)`; target plane `z = 0`.
- Partial views are allowed; duplicate ids, out-of-range ids, and non-finite
  image coordinates are rejected. The OpenCV solver path is unchanged.
- **AprilGrid image detector available (M5at):** `detect-targets-debug
  --target aprilgrid --detector apriltag_aprilgrid` emits
  `mscal.target_observations.v1` with `target_type: aprilgrid`, consumable
  directly by `camera-calibrate`. Built behind `MSCAL_WITH_APRILGRID=ON`
  (AprilRobotics `apriltag`, `tag36h11`).
- **Corner ordering fixed (M5av):** the detector maps apriltag's tag-local
  corner array to `corner_k` by **identity** (`out[k] = p[k]`), verified on real
  EuRoC data.
- **Kalibr target-config parsing (M5ax):** `detect-targets-debug --target-config
  <april_6x6.yaml>` supplies AprilGrid geometry from a Kalibr-style YAML, so the
  manual `--aprilgrid-*` flags are no longer required (they remain available but
  are mutually exclusive with `--target-config`). Field mapping
  `tagRows/tagCols/tagSize/tagSpacing` → AprilGridConfig; default family
  `tag36h11`. On real EuRoC data the target-config path reproduces the M5aw
  manual-flag calibration exactly (cam_april cam0: fx 456.1, RMS 0.749).
- **Real EuRoC AprilGrid calibration signoff (M5aw):** all evaluated streams
  pass with RMS ≈ 0.75 px (was 34–45 px, failed). Intrinsics within ~1% of
  checkerboard reference. See
  [M5aw calibration review](manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md),
  [M5av corner-ordering fix](manual_validation/runs/euroc_m5av_aprilgrid_corner_ordering_fix.md),
  and [`aprilgrid_detector_design.md`](aprilgrid_detector_design.md).

### Target observation view selection (M5aq)

Large detection logs (e.g. EuRoC ~1735 views) are impractical for full
`camera-calibrate`. Use **`select-target-observations`** before calibration:

```bash
mscal-cli select-target-observations \
  --observations <target_observations.yaml> \
  --out <dir> \
  --strategy uniform_by_observation_order \
  --max-views 100
```

Writes `target_observations.yaml`, `selection_report.yaml`, `artifacts.yaml`.
Strategies: `uniform_by_observation_order`, `uniform_by_frame_index`,
`uniform_by_timestamp`. Design: [`target_observation_view_selection_design.md`](target_observation_view_selection_design.md).
EuRoC smoke: [`euroc_m5aq_selector_cli_smoke.md`](manual_validation/runs/euroc_m5aq_selector_cli_smoke.md).
Checkerboard `--target-config` EuRoC smoke (M6b2):
[`euroc_m6b2_checkerboard_target_config_smoke.md`](manual_validation/runs/euroc_m6b2_checkerboard_target_config_smoke.md).
Target-config Phase 1 signoff (M6b3):
[`target_config_phase1_signoff.md`](manual_validation/target_config_phase1_signoff.md).
Native GUI target observation review (M6d1):
[`runs/m6d1_native_gui_target_observation_review.md`](manual_validation/runs/m6d1_native_gui_target_observation_review.md).
EuRoC camera-config real smoke (M6e2):
[`runs/euroc_m6e2_camera_config_smoke.md`](manual_validation/runs/euroc_m6e2_camera_config_smoke.md).
Phase 1 pipeline consolidation (M6f1):
[`camera_calibration_phase1_consolidation.md`](manual_validation/camera_calibration_phase1_consolidation.md).

### camera-calibrate CLI (M4e–M4h)

Production path: existing `target_observations.yaml` → `opencv_pinhole` →
`result.yaml` + `quality.yaml` + `reprojection_report.yaml` +
`reprojection_residuals.yaml` + `calibration_report.md` + `artifacts.yaml`.

```bash
mscal-cli camera-calibrate \
  --observations <target_observations.yaml> \
  --image-width 640 \
  --image-height 480 \
  [--sensor-id cam0] \
  [--solver opencv_pinhole] \
  [--camera-model pinhole] \
  [--profile default|relaxed] \
  --out <out_dir>

# EuRoC/Kalibr sensor.yaml alternative (M6e1):
mscal-cli camera-calibrate \
  --observations <target_observations.yaml> \
  --camera-config <DATASET_ROOT>/mav0/cam0/sensor.yaml \
  [--sensor-id cam0] \
  [--solver opencv_pinhole] \
  [--camera-model pinhole] \
  [--profile default|relaxed] \
  --out <out_dir>
```

| Behavior | Detail |
|----------|--------|
| Input | `mscal.target_observations.v1` only (no image folder, no detection) |
| Image size | `--image-width`/`--image-height` (explicit) **or** `--camera-config` (reads `resolution: [w, h]`) — one source required |
| `--camera-config` | Path to EuRoC/Kalibr `sensor.yaml`; Phase 1 reads `resolution` only (no intrinsics/distortion/extrinsics used as solver priors) |
| Both explicit + config | Allowed; explicit dimensions must match YAML resolution or exit 1 |
| `--sensor-id` | Optional; if set, must match observations YAML or exit 1 |
| Output | `result.yaml`, `quality.yaml`, `reprojection_report.yaml`, `reprojection_residuals.yaml`, `calibration_report.md`, `artifacts.yaml` |
| Defaults | `--solver opencv_pinhole`, `--camera-model pinhole`, `--profile default` |

**Output directory policy:** `--out` is created if missing. An existing empty or
non-empty directory is allowed. The command overwrites its six production
filenames when present and does not delete unrelated files. `artifacts.yaml`
indexes only files produced by this run (`result`, `quality`,
`reprojection_report`, `reprojection_residuals`, and `calibration_report` when
written).

For solver-run paths (including quality `failed` / exit code 3), camera-calibrate
writes and indexes the complete solver artifact set. For dataset/input errors
before solving (exit code 2), solver artifacts are not expected and
`artifacts.yaml` should not be written or should index no missing files.

**Human-readable report** (`calibration_report.md`, M5ac): concise markdown
summary derived from in-memory result, quality, reprojection, and residual data
after calibration — **not** reparsed from YAML. YAML artifacts remain the
authoritative machine-readable outputs; the markdown report is for manual
review, signoff, and documentation. Sections: summary, intrinsics, dataset counts,
quality summary (status, view/correspondence counts, RMS, decision explanation),
quality gate decisions table (measured value, threshold, pass/warning/fail, reason),
reprojection metrics, residual metrics (or unavailable note), top five views by max
error, and notes.
Writer: `save_camera_calibration_report_markdown_to_string` /
`save_camera_calibration_report_markdown_to_file` in
`camera_calibration_report_markdown.hpp`. The native GUI (M5ad) can auto-load and show a
plain-text preview of this file when inspecting a camera-calibrate bundle; see
[`native_gui_workbench.md`](native_gui_workbench.md).

**Quality profiles** (`evaluate_camera_intrinsics_quality()`):

| Check | default | relaxed |
|-------|---------|---------|
| `result.success` | required | required |
| fx, fy > 0; finite intrinsics/distortion/RMS | required | required |
| cx ∈ [0, width], cy ∈ [0, height] | failed if outside | passed_with_warnings if outside |
| RMS ≤ | 2.0 px | 10.0 px |
| view_count ≥ | 5 | 1 |
| observation_count ≥ | 100 | 4 |

When `camera-calibrate` supplies a reprojection report (M4t), additional
`reprojection_metrics` and checks are written to `quality.yaml`:

| Check / metric | default | relaxed |
|----------------|---------|---------|
| `reprojection_rmse_px` fail if > | 2.0 px | 10.0 px |
| `reprojection_max_error_px` warn if > | 5.0 px (fail if > 15 px severe) | 10.0 px (fail if > 50 px) |
| `worst_view_rmse_px` warn if > | 2.0 px | 5.0 px |
| Outlier views (max > per-view thresh) warn if fraction > | 5% @ 3.0 px | 20% @ 5.0 px |

Max-error and outlier failures are **warnings** on the default profile (exit 0);
global reprojection RMSE failure still **fails**. Without a reprojection report,
legacy checks only.

When `camera-calibrate` also supplies a residual report (M5z), `quality.yaml`
gains **`residual_metrics`** and corner-level checks. These complement — they do
not replace — compact `reprojection_metrics` (M4t). Residual convention remains
**projected − observed** (`residual_norm_px = hypot(residual_x, residual_y)`).

| Check / metric | default | relaxed |
|----------------|---------|---------|
| `residual_max_error_px` warn if > | 5.0 px (fail if > 15 px) | 10.0 px (fail if > 20 px) |
| Corner outlier fraction (norm > 3.0 px) warn if > | 1% | 5% |
| Any view with corner norm > 5.0 px | warning | warning |
| Corner severe fraction (norm > 10.0 px) fail if > | 1% | 1% |
| `residual_metrics_match_reprojection_ok` | fail if global metrics differ from compact report (tol 1e−6) | same |

Without a residual report, residual checks are omitted (not failed). Real-data
**smoke_002** (~3.65 px max residual, 7488 corners) is expected to stay **`passed`**
under default thresholds.

**Exit codes:**

| Code | Meaning |
|------|---------|
| 0 | Calibration succeeded; quality `passed` or `passed_with_warnings` |
| 1 | User/argument error (bad/partial dimensions, profile, sensor-id mismatch, unknown solver, dimension/config mismatch) |
| 2 | Observations file read/parse/schema error, malformed observation content, empty observation set, `--camera-config` read/parse/content error, or artifact write failure (result/quality/reprojection/residuals/report) |
| 3 | Solver failure, calibration quality `failed`, or reprojection/residual computation failure (partial artifacts may be written) |
| 4 | Backend unavailable |
| 5 | Unexpected internal failure |

**CLI diagnostics** (`camera-calibrate` stderr/stdout phase labels):

| Phase | When | Typical exit |
|-------|------|--------------|
| `(arguments)` | Missing/invalid CLI options, partial dimensions, dimension/config mismatch, bad `--out` creation, sensor-id mismatch | 1 |
| `(dataset)` | Unreadable observations path, malformed YAML, empty observations, invalid observation content, `--camera-config` file missing/invalid | 2 |
| `(solver)` | Backend/solver execution failure | 3 or 4 |
| `(quality)` | Calibration completed but quality gates failed; artifacts were written | 3 |
| `(artifacts)` | Output write or artifact indexing failure after solving | 2 |
| `(internal)` | Unexpected request/build failure | 5 |
| `(done)` | Successful completion summary on stdout | 0 |

Dataset/input errors before solving (exit **2**) do **not** write solver artifacts
or `artifacts.yaml`. Quality-gate failure after solving (exit **3**) writes the
full six-file artifact set; stderr directs operators to `quality.yaml` and
`calibration_report.md` for gate decisions.

Quality `failed` still writes all six production files when calibration
succeeds (including `calibration_report.md` when report data exists).
Reprojection or residual report failure writes `result.yaml` and
`quality.yaml` (and the other report when available) and indexes only artifacts
that exist. Markdown report write failure logs `camera-calibrate (artifacts): ...`
on stderr and exits **2** while leaving other artifacts indexed when written.
Residual failure logs `camera-calibrate (solver): ...` on stderr; the markdown
report omits residual metrics or notes unavailability when residual data is absent.

`quality.yaml` schema: `mscal.quality_report.v1` with canonical `status`:
`passed` | `passed_with_warnings` | `failed` (same as IMU calibration).

`quality.yaml` also includes **`quality_summary`** (view count, correspondence count,
solver RMS, optional reprojection/residual aggregates, severe-residual fraction,
and a short `decision_summary`) and **`gate_results`** (per-gate measured value,
threshold, `pass`/`warning`/`fail` decision, and reason). Existing `checks`,
`reprojection_metrics`, `residual_metrics`, `warnings`, and `rejection_reasons`
fields are preserved.

`calibration_report.md` mirrors the summary and gate decisions so operators can
see why calibration passed, warned, or failed without reading source code.
Exit codes are unchanged: exit **0** for `passed` or `passed_with_warnings`,
exit **2** for dataset/input/artifact errors, exit **3** when calibration ran but
quality `failed`.

**`passed_with_warnings` (exit 0):** solver-run path — writes the same six-file
production artifact set as `passed` and post-solve `failed`. Warning gate details
appear in `quality.yaml` (`gate_results`, `warnings`) and `calibration_report.md`
(Quality Gate Decisions table). E2E case M in `e2e_camera_calibrate.py` covers
this path with a deterministic synthetic outlier fixture.

**Reprojection report** (`reprojection_report.yaml`, schema
`mscal.camera_reprojection_report.v1`): diagnostic only — does not modify
calibration result. Uses pinhole/radtan intrinsics from `result.yaml`, estimates
per-view pose with OpenCV `solvePnP`, and reports aggregate plus per-view
reprojection metrics (`rmse_px`, `mean_error_px`, `median_error_px`, etc.).
Still no target detection and no image-folder loading in `camera-calibrate`.

### Reprojection residual report (M5t/M5u)

**`reprojection_residuals.yaml`** (schema **`mscal.camera_reprojection_residuals.v1`**) is
the optional per-corner residual artifact for GUI overlay and detailed diagnostics
(see [`schema/mscal.camera_reprojection_residuals.v1.yaml`](../schema/mscal.camera_reprojection_residuals.v1.yaml)
and [`docs/native_gui_residual_overlay_design.md`](native_gui_residual_overlay_design.md)).
`camera-calibrate` emits it on successful calibration alongside the compact
`reprojection_report.yaml`. The compact report remains view-level only.

| Item | Status |
|------|--------|
| C++ types | `CameraReprojectionResidualReport`, `CameraViewResiduals`, `CameraCornerResidual` |
| OpenCV generation | `compute_camera_reprojection_residual_report_opencv()` (shared solvePnP/projectPoints path with compact report) |
| YAML writer | `save_camera_reprojection_residual_report_to_string()` / `_to_file()` |
| Validation | `validate_camera_reprojection_residual_report_for_yaml()` — rejects non-finite values, negative `residual_norm_px`, `point_count` mismatch |
| Fixture | `tests/fixtures/camera_reprojection_residuals/minimal_residuals.yaml` |
| Emitted by `camera-calibrate` | **Yes** (M5u) |
| GUI consumption | **Yes** — native workbench loads/draws residuals (M5v–M5w, M5aa); see [`camera_phase1_gui_signoff.md`](manual_validation/camera_phase1_gui_signoff.md) |

**Residual convention** (recorded in YAML under `residual_convention`):

- `residual_x = projected_x - observed_x`
- `residual_y = projected_y - observed_y`
- `residual_norm_px = hypot(residual_x, residual_y)`

`reprojection_report.yaml` is unchanged. Existing bundles without
`reprojection_residuals.yaml` remain valid.

**Checkerboard row/col in residuals (M5u/M5y):** When building a request from
`target_observations.yaml`, `make_camera_intrinsics_request()` copies
`checkerboard_cols` from target config into `request.options` so the OpenCV
residual writer can derive `row` / `col` from corner ids. This is **target
metadata**, not an OpenCV `calibrateCamera` flag. The `opencv_pinhole` solver
ignores it for solving and does **not** emit an “unsupported option” warning
(M5y). Unknown solver options still warn as before.

### Result YAML writer (M4d)

`save_camera_intrinsics_result_to_string()` / `save_camera_intrinsics_result_to_file()`
write **`result.yaml`** with schema **`mscal.camera_intrinsics.v1`** (see
[`schema/mscal.camera_intrinsics.v1.yaml`](../schema/mscal.camera_intrinsics.v1.yaml)).

| Field group | Content |
|-------------|---------|
| Identity | `sensor_id`, `solver_name`, `camera_model`, `camera`, `success` |
| Intrinsics | `intrinsics.fx/fy/cx/cy`, `image_size` |
| Distortion | `distortion.type` (`radtan` for pinhole), `coefficients[]` |
| Quality | `quality.reprojection_rmse_px`, `quality.frames_used` (= view count) |
| Counts | `observation_count`, `view_count`, `rms_reprojection_error` |
| Diagnostics | `warnings`, `rejection_reasons` |

Non-finite numeric values are rejected before emit. `success: false` requires
non-empty `rejection_reasons`. yaml-cpp is private to `camera_intrinsics_result_yaml.cpp`.

## Validation (M4a)

`validate_camera_intrinsics_request()` checks:

- `sensor_id` is a camera with non-empty id
- `target_type` non-empty
- `image_width` / `image_height` > 0
- At least one non-empty observation view
- ≥ 4 point pairs per non-empty view
- Parallel vectors consistent
- Finite image and object coordinates
- No duplicate corner ids within a view

Quality gates check minimum view count: `default` profile requires ≥ 5 views;
`relaxed` profile requires ≥ 1 view. Both emit a rejection reason and exit 3 when
the gate fails.

## Registry

Registration matches IMU/camera/target-detector registries:

- Duplicate solver names **replace** the previous entry
- Unsupported names fail with a list of registered solvers
- No production solver registered by default

## Fake solver (tests only)

`fake_intrinsics_solver` in `unit_camera_intrinsics_solver_common` (M4a skeleton tests):

- Supports camera model `pinhole`
- Returns deterministic fx/fy/cx/cy and zero distortion
- `rms_reprojection_error = 0.25` (fixed test value; the production `opencv_pinhole` solver stores the actual `cv::calibrateCamera()` return value)

## OpenCV solver (M4b)

`backends/opencv_intrinsics` — `OpenCvCameraIntrinsicsSolver` registered as
**`opencv_pinhole`** via `register_opencv_camera_intrinsics_solver()`.

| Behavior | Detail |
|----------|--------|
| Input | In-memory `TargetObservation` vectors (same logical content as `target_observations.yaml`) |
| Validation | `validate_camera_intrinsics_request()` before OpenCV |
| OpenCV | `cv::calibrateCamera()` with default flags; pinhole only |
| Models | `pinhole` supported; `fisheye` rejected (`CameraModelUnsupported`) |
| Registration | Explicit only — unit tests register; wired into `camera-calibrate` CLI via `camera_calibrate.cpp` (M4e) |
| Exceptions | `cv::Exception` → `IntrinsicsBackendFailed` |

Conversion: each non-empty observation → one view of `cv::Point3f` /
`cv::Point2f` vectors; point order preserved; empty views skipped.

Result mapping: `fx/fy/cx/cy` from `camera_matrix`; distortion from OpenCV
vector; `rms_reprojection_error` = return value of `calibrateCamera()`.

Unit tests (`unit_opencv_camera_intrinsics_solver`) project synthetic
checkerboard corners with `cv::projectPoints` (8 views, zero noise) and
recover ground-truth intrinsics within tolerance.

## Future work

- One-shot image-folder → detect → calibrate pipeline (not in `camera-calibrate`)
- Tracked small real-data checkerboard fixture in CI

**Manual real-data smoke workflow (today):**
[`docs/manual_validation/camera_checkerboard_smoke.md`](../docs/manual_validation/camera_checkerboard_smoke.md)

**EuRoC MAV dataset compatibility (M5ai):**
[`docs/manual_validation/euroc_calibration_dataset_review.md`](../docs/manual_validation/euroc_calibration_dataset_review.md)

- Fisheye intrinsics model
- AprilGrid target model and image detector implemented (M5as/M5at): object
  points, reader/writer, AprilRobotics apriltag backend, and Kalibr-style
  `--target-config` YAML (M5ax). See
  [`aprilgrid_detector_design.md`](aprilgrid_detector_design.md).
  ArUco / ChArUco remain design-only.

## Boundaries

- OpenCV stays in `backends/opencv_intrinsics` only (not in `calibration/camera_intrinsics` headers)
- yaml-cpp only in `target_observations_reader.cpp`,
  `camera_intrinsics_result_yaml.cpp`, and `camera_intrinsics_quality.cpp`
  (not in public headers)
- `mscal_core` public headers remain free of OpenCV / Ceres / AprilTag

## Example artifact bundles (M6d4)

Committed example bundles under `examples/artifacts/` demonstrate the full Phase 1
six-file `camera-calibrate` output contract:

- `examples/artifacts/camera_checkerboard_synthetic/` — generated from
  `tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml`
- `examples/artifacts/camera_aprilgrid_synthetic/` — generated from
  `tests/fixtures/target_observations/aprilgrid_synthetic.yaml`

Both bundles contain `result.yaml`, `quality.yaml` (with `quality_summary` +
`gate_results`), `reprojection_report.yaml`, `reprojection_residuals.yaml`,
`calibration_report.md`, and `artifacts.yaml`. They are suitable for loading in the
native GUI workbench to test artifact display, quality summary widgets, and residual
overlays without real EuRoC data.

The `examples/artifacts/camera_calibrate_minimal/` bundle is a legacy handcrafted sample
(pre-M6d4) retained for GUI backward-compatibility testing; it lacks `quality_summary`
and `gate_results`.

## Related docs

- [`docs/target_detection_layer.md`](target_detection_layer.md)
- [`docs/camera_adapter_layer.md`](camera_adapter_layer.md)
- [`schema/mscal.camera_intrinsics.v1.yaml`](../schema/mscal.camera_intrinsics.v1.yaml)
- [`docs/manual_validation/camera_calibration_phase1_consolidation.md`](manual_validation/camera_calibration_phase1_consolidation.md)
- [`docs/manual_validation/camera_calibration_phase1_release_note.md`](manual_validation/camera_calibration_phase1_release_note.md)
