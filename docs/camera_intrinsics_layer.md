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

This wave does **not** read observation YAML from disk.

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
| M4c | Read `target_observations.yaml` from disk |
| Later | `camera-calibrate` CLI, `result.yaml`, quality gates, reprojection metrics |
| Later | Fisheye model, additional solvers |

Output will align with `mscal.camera_intrinsics.v1` (`mscal::CameraIntrinsicsResult` in core).

## Boundaries

- OpenCV stays in `backends/opencv_intrinsics` only (not in `calibration/camera_intrinsics` headers)
- No yaml-cpp in intrinsics solver modules
- No `target_observations.yaml` disk I/O in M4b
- `mscal_core` public headers remain free of OpenCV / Ceres / AprilTag

## Related docs

- [`docs/target_detection_layer.md`](target_detection_layer.md)
- [`docs/camera_adapter_layer.md`](camera_adapter_layer.md)
- [`schema/mscal.camera_intrinsics.v1.yaml`](../schema/mscal.camera_intrinsics.v1.yaml)
