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
| Targets | Checkerboard only (M4c) |
| Failed frames | `success: false` observations skipped |
| Image size | **Required** caller args (`image_width`, `image_height`) — not in YAML |
| yaml-cpp | Private to `target_observations_reader.cpp` only |

Convenience: `read_camera_intrinsics_request_from_target_observations_yaml(path, w, h)`.

### camera-calibrate CLI (M4e–M4h)

Production path: existing `target_observations.yaml` → `opencv_pinhole` →
`result.yaml` + `quality.yaml` + `reprojection_report.yaml` + `artifacts.yaml`.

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
```

| Behavior | Detail |
|----------|--------|
| Input | `mscal.target_observations.v1` only (no image folder, no detection) |
| Image size | Required CLI args (not read from YAML) |
| `--sensor-id` | Optional; if set, must match observations YAML or exit 1 |
| Output | Exactly `result.yaml`, `quality.yaml`, `reprojection_report.yaml`, `artifacts.yaml` |
| Defaults | `--solver opencv_pinhole`, `--camera-model pinhole`, `--profile default` |

**Quality profiles** (`evaluate_camera_intrinsics_quality()`):

| Check | default | relaxed |
|-------|---------|---------|
| `result.success` | required | required |
| fx, fy > 0; finite intrinsics/distortion/RMS | required | required |
| cx ∈ [0, width], cy ∈ [0, height] | failed if outside | passed_with_warnings if outside |
| RMS ≤ | 2.0 px | 10.0 px |
| view_count ≥ | 5 | 1 |
| observation_count ≥ | 100 | 4 |

Exit codes: 0 calibration + quality `passed` / `passed_with_warnings`; 1
user/args/sensor/profile; 2 observations read/parse; 3 solver/validation/quality
`failed` (artifacts still written when calibration succeeds); 4 backend unavailable.

`quality.yaml` schema: `mscal.quality_report.v1` with canonical `status`:
`passed` | `passed_with_warnings` | `failed` (same as IMU calibration).

**Reprojection report** (`reprojection_report.yaml`, schema
`mscal.camera_reprojection_report.v1`): diagnostic only — does not modify
calibration result. Uses pinhole/radtan intrinsics from `result.yaml`, estimates
per-view pose with OpenCV `solvePnP`, and reports aggregate plus per-view
reprojection metrics (`rmse_px`, `mean_error_px`, `median_error_px`, etc.).
Still no target detection and no image-folder loading in `camera-calibrate`.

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

No minimum view count quality gate yet (later wave).

## Registry

Registration matches IMU/camera/target-detector registries:

- Duplicate solver names **replace** the previous entry
- Unsupported names fail with a list of registered solvers
- No production solver registered by default

## Fake solver (tests only)

`fake_intrinsics_solver` in `unit_camera_intrinsics_solver_common` (M4a skeleton tests):

- Supports camera model `pinhole`
- Returns deterministic fx/fy/cx/cy and zero distortion
- `rms_reprojection_error = 0.25` (placeholder, not computed)

## OpenCV solver (M4b)

`backends/opencv_intrinsics` — `OpenCvCameraIntrinsicsSolver` registered as
**`opencv_pinhole`** via `register_opencv_camera_intrinsics_solver()`.

| Behavior | Detail |
|----------|--------|
| Input | In-memory `TargetObservation` vectors (same logical content as `target_observations.yaml`) |
| Validation | `validate_camera_intrinsics_request()` before OpenCV |
| OpenCV | `cv::calibrateCamera()` with default flags; pinhole only |
| Models | `pinhole` supported; `fisheye` rejected (`CameraModelUnsupported`) |
| Registration | Explicit only — unit tests register; **no CLI wiring** in M4b |
| Exceptions | `cv::Exception` → `IntrinsicsBackendFailed` |

Conversion: each non-empty observation → one view of `cv::Point3f` /
`cv::Point2f` vectors; point order preserved; empty views skipped.

Result mapping: `fx/fy/cx/cy` from `camera_matrix`; distortion from OpenCV
vector; `rms_reprojection_error` = return value of `calibrateCamera()`.

Unit tests (`unit_opencv_camera_intrinsics_solver`) project synthetic
checkerboard corners with `cv::projectPoints` (8 views, zero noise) and
recover ground-truth intrinsics within tolerance.

## Future work

| Milestone | Deliverable |
|-----------|-------------|
| M4g | CLI polish, reprojection report |
| Later | Full pipeline (detect + calibrate in one command) |
| Later | Fisheye model, additional solvers |

Output will align with `mscal.camera_intrinsics.v1` (`mscal::CameraIntrinsicsResult` in core).

## Boundaries

- OpenCV stays in `backends/opencv_intrinsics` only (not in `calibration/camera_intrinsics` headers)
- yaml-cpp only in `target_observations_reader.cpp`,
  `camera_intrinsics_result_yaml.cpp`, and `camera_intrinsics_quality.cpp`
  (not in public headers)
- `mscal_core` public headers remain free of OpenCV / Ceres / AprilTag

## Related docs

- [`docs/target_detection_layer.md`](target_detection_layer.md)
- [`docs/camera_adapter_layer.md`](camera_adapter_layer.md)
- [`schema/mscal.camera_intrinsics.v1.yaml`](../schema/mscal.camera_intrinsics.v1.yaml)
