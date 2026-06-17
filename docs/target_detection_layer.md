# Target detection layer (M3f)

Calibration-target detection is a **separate concern** from camera dataset
loading and from camera intrinsic calibration.

| Layer | Responsibility |
|-------|----------------|
| `adapters/camera_image_folder` | Index `CameraFrame` locators (paths, timestamps) |
| `backends/target_detection` | Detect calibration targets in frames |
| `backends/opencv_intrinsics` | Fit intrinsics from observations (M4b) |
| `mscal-cli camera-calibrate` | Orchestrate detect output → calibrate (M4e–M4h) |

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

## `opencv_checkerboard` (M3g)

Library: `backends/opencv_detectors`  
Registration: `register_opencv_checkerboard_detector(registry)`

| Behavior | Detail |
|----------|--------|
| Detector name | `opencv_checkerboard` |
| Target | `TargetType::Checkerboard` only |
| Input | `CameraFrame` / `ImageRef.path` — images loaded with `cv::imread` (grayscale) |
| Detection | `cv::findChessboardCorners` + `cv::cornerSubPix` |
| Profiles | `request.options["checkerboard_profile"]`: `default` (adaptive thresh + normalize) or `robust` (+ filter quads + clustering). Optional per-flag overrides: `adaptive_threshold`, `normalize_image`, `fast_check` (`true`/`false`). Does not guarantee detection. |
| Output | `TargetDetectionResult` with `TargetObservation` corners (row-major ids) |
| Calibration | **Not performed** — detection only; pass `target_observations.yaml` to `camera-calibrate` |
| CLI | `detect-targets-debug` (M3h); `camera-calibrate` consumes the resulting `target_observations.yaml` |

### CheckerboardConfig → OpenCV `patternSize`

`CheckerboardConfig::rows` and `::cols` are **inner-corner** counts (see
`docs/10_data_formats.md`). OpenCV expects `patternSize = cv::Size(cols, rows)` —
width = corners per row (horizontal), height = corners per column (vertical).

`object_points_target` uses a Z=0 grid with spacing `square_size_m`; corner ids
are row-major `id = row * cols + col`.

Per-frame decode or detection failures increment `failed_frame_count` and append
to `failed_frames`; request-level errors (wrong target type, invalid config,
empty frame list) return `InvalidArgument` / `TargetConfigInvalid` without
processing frames.

## Future detector backends

| Target | Backend | Notes |
|--------|---------|-------|
| Checkerboard | **Implemented** (M3g) | `opencv_checkerboard` |
| AprilGrid | AprilRobotics/apriltag | BSD-2; **default** for AprilGrid in Phase 1 |
| ArUco / ChArUco | OpenCV | `aruco` module |

**AprilGrid default:** use [AprilRobotics/apriltag](https://github.com/AprilRobotics/apriltag)
(BSD-2). Kalibr ETH `apriltag2` may appear only as an optional reference bridge
(`MSCAL_WITH_KALIBR_BRIDGE`), not as the default production detector.

## CLI: `detect-targets-debug` (M3h)

Developer command: load an image folder, run `opencv_checkerboard`, write debug
summary artifacts (not final observation YAML).

```bash
mscal-cli detect-targets-debug \
  --images <dir> \
  [--image-format auto|image_folder] \
  --sensor-id cam0 \
  --target checkerboard \
  --checkerboard-rows <inner_rows> \
  --checkerboard-cols <inner_cols> \
  --square-size <meters> \
  [--detector opencv_checkerboard] \
  [--checkerboard-profile default|robust] \
  --out <out_dir>
```

| Option | Default / notes |
|--------|-----------------|
| `--detector` | `opencv_checkerboard` when omitted |
| `--checkerboard-profile` | `default` — same as pre-M4n behavior (`CALIB_CB_ADAPTIVE_THRESH` + `CALIB_CB_NORMALIZE_IMAGE`). `robust` adds `FILTER_QUADS` and `CLUSTERING` for harder frames; diagnostic only. |
| `--image-format` | `auto` → `image_folder` today |

**Outputs:**

| File | Schema |
|------|--------|
| `target_detection_summary.yaml` | `mscal.target_detection_debug.v1` |
| `target_observations.yaml` | `mscal.target_observations.v1` |
| `artifacts.yaml` | `mscal.artifacts.v1` |

`target_observations.yaml` lists **successful frames only**, with per-corner
`image_x`/`image_y` and `object_x`/`object_y`/`object_z` (checkerboard Z=0 grid).
Corner `row`/`col` derive from row-major `id`: `row = id / cols`, `col = id % cols`.
Object spacing follows `square_size` and detector convention (`object_x = col *
square_size`, `object_y = row * square_size`).

**Exit codes:** `0` when at least one frame detects; `3` when every frame fails
detection (summary + empty observations still written); `1` user/args; `2`
dataset load (empty folder).

Does **not** calibrate intrinsics or compute reprojection error.

### `--target-config` (M5ax AprilGrid / M5ay Checkerboard)

A Kalibr-style YAML file can supply all target geometry instead of manual flags.
The `target_type:` field in the YAML controls which parser runs; `--target` may
be omitted (inferred from the config) or given (must match).
`--target-config` and any manual geometry flag are mutually exclusive (→ exit 1).

**Supported `target_type` values:**

| `target_type` | Required fields | Aliases accepted |
|---------------|-----------------|------------------|
| `aprilgrid` | `tagRows`, `tagCols`, `tagSize`, `tagSpacing` | `tag_rows`, `tag_cols`, `tagSize_m`; optional `tagFamily`/`tag_family`/`family` (default `tag36h11`) |
| `checkerboard` | rows, cols, square size | `targetRows`/`target_rows`; `targetCols`/`target_cols`; `squareSizeMeters`/`squareSize`/`square_size`/`square_size_meters` or `rowSpacingMeters`+`colSpacingMeters` (must be equal) |

**Committed fixture examples:**

```bash
# AprilGrid 3×3 synthetic fixture:
mscal-cli detect-targets-debug --images tests/fixtures/images/aprilgrid_synthetic \
  --sensor-id cam0 \
  --target-config tests/fixtures/target_configs/aprilgrid_3x3.yaml \
  --out out/

# Checkerboard 7×10 fixture (40 mm squares):
mscal-cli detect-targets-debug --images frames/ --sensor-id cam0 \
  --target-config tests/fixtures/target_configs/checkerboard_7x10.yaml \
  --out out/
```

**Known limitations:**

- Non-square checkerboard patterns are rejected: `CheckerboardConfig` stores a
  single `square_size_m`; `rowSpacingMeters ≠ colSpacingMeters` → `TargetConfigInvalid`.
- `inspect-dataset --target-config` validates and prints target geometry (M5bb); it does not run detection — use `detect-targets-debug` for that.
- EuRoC real-data smoke: [AprilGrid M5ax](../manual_validation/runs/euroc_m5ax_aprilgrid_target_config_smoke.md), [checkerboard M6b2](../manual_validation/runs/euroc_m6b2_checkerboard_target_config_smoke.md).
- Phase 1 signoff (M6b3): [target-config signoff](../manual_validation/target_config_phase1_signoff.md).
- Phase 1 pipeline consolidation (M6f1): [camera calibration consolidation](../manual_validation/camera_calibration_phase1_consolidation.md).

## Reading observations for calibration (M4c)

`calibration/camera_intrinsics` provides
`read_target_observations_yaml()` for **`mscal.target_observations.v1`** files
written by `detect-targets-debug`. Checkerboard only in M4c; image width/height
are caller-supplied (not stored in the YAML). See
[`docs/camera_intrinsics_layer.md`](camera_intrinsics_layer.md).

## Boundaries

- **No image decoding** in the registry module itself.
- **No OpenCV / AprilTag** types in `mscal_core` public headers.
- Detectors may use `ImageView` / internal `cv::Mat` inside backend `.cpp` files
  only (see ADR-0001 D7).
- Observation YAML writer: `save_target_observations_to_file()` in
  `backends/target_detection` (yaml-cpp confined to `.cpp`).
- OpenCV is confined to `backends/opencv_detectors` (not in `mscal_core` public headers).

## Tests

`tests/unit/test_target_detector_common.cpp` registers a **test-only**
`fake_detector` (checkerboard support, deterministic counters). It is not
linked into production `mscal-cli`.

## Related docs

- [`docs/camera_adapter_layer.md`](camera_adapter_layer.md) — dataset loading
- [`docs/08_camera_intrinsics_design.md`](08_camera_intrinsics_design.md) — calibration design
- [`docs/adr/0001_phase1_architecture.md`](adr/0001_phase1_architecture.md) — registration + `ImageView` policy
