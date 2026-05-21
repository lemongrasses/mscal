# Camera dataset adapter layer (M3a)

Phase 1 M3a introduces a **format-neutral camera dataset adapter surface**
in `adapters/common`, mirroring the IMU adapter layer from M1b.

Phase 1 M3b adds the first production camera adapter:
`adapters/camera_image_folder` (`image_folder` format). It still does not
decode pixels, run target detection, or perform camera calibration.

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
auto-registry. The production CLI does **not** register `image_folder`
until a later wave wires `inspect-dataset --images`. Unit tests call
`register_camera_image_folder_adapter(registry)` directly.

## `image_folder` adapter (M3b)

Library: `adapters/camera_image_folder`  
Registration: `register_camera_image_folder_adapter(CameraAdapterRegistry&)`

| Behavior | Detail |
|----------|--------|
| Input | Single directory path (non-recursive scan) |
| Extensions | `.png`, `.jpg`, `.jpeg`, `.bmp`, `.tif`, `.tiff` (case-insensitive) |
| Output | One `CameraFrame` per image; `ImageRef.path` only — **no pixel decode** |
| Sorting | Lexicographic by filename |
| Dimensions | Not read or validated |
| Timestamps | Placeholder index-based ns + warning `timestamps_not_provided` |
| Ignored files | Unsupported files skipped; warning when any were ignored |

Timestamp sidecar CSV (`CameraDataSourceConfig::timestamp_file`) is
**not** parsed yet — planned for M3c.

## Planned concrete adapters

| Format | Status |
|--------|--------|
| `image_folder` | **Implemented** (M3b) |
| `video_file` | Planned |
| `rosbag1` / `rosbag2` | Planned |
| Kalibr-style export | Planned |

## Separation of concerns

| Layer | Responsibility |
|-------|----------------|
| **Dataset adapter** | Index frames, timestamps, `ImageRef` paths |
| **Target detection** | Find corners/tags in loaded images (later) |
| **Camera calibration** | Intrinsics / extrinsics optimization (later) |

Target detection and calibration must not be folded into dataset loading.

## Testing

- `tests/unit/test_camera_adapter_common.cpp` — M3a registry + **test-only**
  `fake_camera` adapter.
- `tests/unit/test_camera_image_folder.cpp` — M3b `image_folder` sniff/read
  and registry resolution (runtime temp dirs with dummy image files).

## Related documents

- IMU adapter ADR: [`docs/adr/0003_dataset_adapter_layer.md`](adr/0003_dataset_adapter_layer.md)
- Canonical types: `mscal/sensors/camera_frame.hpp`, `mscal/sensors/image_ref.hpp`
