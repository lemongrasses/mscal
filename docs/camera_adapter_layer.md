# Camera dataset adapter layer (M3a)

Phase 1 M3a introduces a **format-neutral camera dataset adapter surface**
in `adapters/common`, mirroring the IMU adapter layer from M1b. This wave
adds **no production image loader**, no target detection, and no camera
calibration.

## Architecture

```text
raw image source / external camera source
      ↓
format-specific camera adapter   (image_folder, video, rosbag, … — future)
      ↓
canonical mscal camera dataset   (CameraFrame + ImageRef locators)
      ↓
diagnostics / target detection / calibration / GUI / reports
```

A directory of PNG files on disk is **not** a core data model. Camera
sources must enter through an adapter that indexes frames and timestamps,
then hands back `mscal::adapters::common::CameraDataset`.

## Public types (`adapters/common`)

| Type | Role |
|------|------|
| `CameraDataSourceConfig` | Request: `input_path`, `sensor_id`, `requested_format`, optional timestamp hints |
| `CameraAdapterMetadata` | Provenance: adapter name, detected format, frame count, warnings, rejections |
| `CameraDataset` | `SensorId` + `std::vector<CameraFrame>` + metadata |
| `ICameraDatasetReader` | `read()`, `sniff()`, `format_name()` |
| `CameraAdapterRegistry` | Explicit registration, `auto` resolution, supported-format list |
| `load_camera_dataset()` | Registry dispatch + existence check |

`CameraFrame` and `ImageRef` live in `mscal_core` (`mscal/sensors/`).
Frames carry **locators only** (paths, declared size/format), not pixel
buffers. Loading pixels is an adapter or detector concern in later waves.

## Registration

As with IMU adapters, registration is **explicit** — no static
auto-registry. The production CLI does not register any camera adapter in
M3a. Future waves add libraries such as `adapters/image_folder` and call
`register_*_adapter(registry)` from `mscal_cli` when `--images` is wired.

## Planned concrete adapters

| Format | Purpose |
|--------|---------|
| `image_folder` | Sorted still images + optional timestamp CSV (M3b) |
| `video_file` | Single video container |
| `rosbag1` / `rosbag2` | ROS image topics |
| Kalibr-style export | Imported calibration datasets |

## Separation of concerns

| Layer | Responsibility |
|-------|----------------|
| **Dataset adapter** | Index frames, timestamps, `ImageRef` paths |
| **Target detection** | Find corners/tags in loaded images (later) |
| **Camera calibration** | Intrinsics / extrinsics optimization (later) |

Target detection and calibration must not be folded into dataset loading.

## Testing

`tests/unit/test_camera_adapter_common.cpp` registers a **test-only**
`fake_camera` adapter (not linked in production). It exercises registry
resolution, auto-sniff, and `CameraDataset` shape without reading real
image pixels.

## Related documents

- IMU adapter ADR: [`docs/adr/0003_dataset_adapter_layer.md`](adr/0003_dataset_adapter_layer.md)
- Canonical types: `mscal/sensors/camera_frame.hpp`, `mscal/sensors/image_ref.hpp`
