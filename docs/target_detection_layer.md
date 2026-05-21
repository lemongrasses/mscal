# Target detection layer (M3f)

Calibration-target detection is a **separate concern** from camera dataset
loading and from camera intrinsic calibration.

| Layer | Responsibility |
|-------|----------------|
| `adapters/camera_image_folder` | Index `CameraFrame` locators (paths, timestamps) |
| `backends/target_detection` | Detect calibration targets in frames |
| `backends/opencv_intrinsics` (future wiring) | Fit intrinsics from observations |
| `mscal-cli camera-calibrate` (future) | Orchestrate load → detect → calibrate |

## Library

`backends/target_detection` — depends only on `mscal_core` canonical types.

| Type | Role |
|------|------|
| `ITargetDetector` | Virtual detector API (`detector_name`, `supports_target`, `detect`) |
| `TargetDetectorRegistry` | Explicit registration and resolution |
| `TargetDetectionRequest` | `sensor_id`, `TargetConfig`, `frames`, `options`, optional `input_path` |
| `TargetDetectionResult` | Counters, `TargetObservation` list, `failed_frames`, warnings |

## Registration

As with IMU/camera adapters, registration is **explicit** — no static
auto-registration. The registry ships **empty**; the CLI and tests register
detectors at startup.

```cpp
registry.register_detector(TargetDetectorRegistry::Entry{
    "checkerboard_opencv",
    []() { return std::make_unique<CheckerboardOpenCvDetector>(); },
    [](TargetType t) { return t == TargetType::Checkerboard; },
    "OpenCV findChessboardCorners backend"});
```

Resolution:

- `resolve_detector(name)` — explicit detector by name; unsupported names
  fail with a message listing registered detectors (no silent fallback).
- `resolve_for_target(target_type)` — first registered entry whose `supports`
  predicate matches; fails with `TargetDetectorUnavailable` when none match.

Duplicate names follow the adapter convention: **re-registering replaces** the
previous entry.

## Future detector backends (not in M3f)

| Target | Planned backend | Notes |
|--------|-----------------|-------|
| Checkerboard | OpenCV | `findChessboardCorners` in `backends/opencv_detectors` |
| AprilGrid | AprilRobotics/apriltag | BSD-2; **default** for AprilGrid in Phase 1 |
| ArUco / ChArUco | OpenCV | `aruco` module |

**AprilGrid default:** use [AprilRobotics/apriltag](https://github.com/AprilRobotics/apriltag)
(BSD-2). Kalibr ETH `apriltag2` may appear only as an optional reference bridge
(`MSCAL_WITH_KALIBR_BRIDGE`), not as the default production detector.

## Boundaries

- **No image decoding** in the registry module itself.
- **No OpenCV / AprilTag** types in `mscal_core` public headers.
- Detectors may use `ImageView` / internal `cv::Mat` inside backend `.cpp` files
  only (see ADR-0001 D7).
- **No CLI wiring** in M3f; **no** `target_observations.yaml` export yet.

## Tests

`tests/unit/test_target_detector_common.cpp` registers a **test-only**
`fake_detector` (checkerboard support, deterministic counters). It is not
linked into production `mscal-cli`.

## Related docs

- [`docs/camera_adapter_layer.md`](camera_adapter_layer.md) — dataset loading
- [`docs/08_camera_intrinsics_design.md`](08_camera_intrinsics_design.md) — calibration design
- [`docs/adr/0001_phase1_architecture.md`](adr/0001_phase1_architecture.md) — registration + `ImageView` policy
