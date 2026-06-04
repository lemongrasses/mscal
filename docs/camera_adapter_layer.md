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
format-specific camera adapter   (image_folder, euroc_camera, video, rosbag, … — future)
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
auto-registry. `mscal-cli` registers `image_folder` for
`inspect-dataset --images`. Unit tests also call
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
| Ignored files | Unsupported files skipped; warning when any were ignored |

### Timestamp sidecar (M3c)

Configure via `CameraDataSourceConfig`:

| Field | Values |
|-------|--------|
| `timestamp_source` | *(empty)* / `none` → placeholder timestamps; `sidecar_csv` → load `timestamp_file` |
| `timestamp_file` | Path to sidecar CSV when `timestamp_source=sidecar_csv` |

**Minimal sidecar format:**

```csv
filename,t
image_0001.png,0.000000000
image_0002.png,0.010000000
```

**Filename column aliases:** `filename`, `file`, `image`, `image_path`, `path`  
**Timestamp column aliases:** `t`, `timestamp`, `time`, `time_s`, `timestamp_ns`

**Unit inference:** `time_s` → seconds; `timestamp_ns` → nanoseconds; otherwise
value-based median inference (same thresholds as IMU CSV). Output is canonical
int64 nanoseconds in `CameraFrame::t`.

**Matching policy:** basename first, then path relative to `input_path`
(for sidecar entries like `subdir/frame.png`). No filename timestamp inference.

**Frame order:** still sorted by image filename; timestamps must be
**monotonic in that order** (not re-sorted by time).

**Without sidecar:** placeholder `Timestamp::from_nanoseconds(frame_index)` and
warning `timestamps_not_provided` (M3b behavior preserved).

**Not in this wave:** target detection, calibration, pixel decode, recursive
subdirectories.

### Dataset diagnostics (M3d)

Format-neutral summaries live in `adapters/common`:

| API | Role |
|-----|------|
| `CameraDatasetDiagnostics` | Flat diagnostic record (frames, timestamps, extensions, gaps) |
| `build_camera_diagnostics()` | Computes diagnostics from `CameraDataset` + `CameraAdapterMetadata` |

The builder does **not** read image folders directly — it operates on the
canonical dataset any adapter produces.

**Placeholder timestamps** (`timestamps_not_provided` / no `sidecar_csv`):
- `timestamps_provided=false`, `timestamps_placeholder=true`
- Warning `timestamps_are_placeholder`
- `duration_s`, `median_dt_s`, `mean_dt_s`, `sample_rate_hz`, `max_gap_s`, and
  `gap_count` are **not** reported as real acquisition timing (left at zero)

**Real timestamps** (`timestamp_source=sidecar_csv`):
- Duration and dt statistics from consecutive frames in **dataset order**
  (same order as image filename sort from `image_folder`)
- `sample_rate_hz = 1 / median_dt_s` when `median_dt_s > 0`
- Gap policy: `gap_threshold_s = 2.0 × median_dt_s`; `gap_count` counts
  consecutive intervals with `dt > gap_threshold_s`

### CLI: `inspect-dataset --images` (M3e)

```bash
mscal-cli inspect-dataset --images <dir> \
  [--image-format auto|image_folder|euroc_camera] \
  [--timestamp-source none|sidecar_csv] [--timestamp-file <csv>] \
  --sensor-id cam0 --out <out_dir>
```

| Option | Default / notes |
|--------|-----------------|
| `--image-format` | `auto` (sniffs `euroc_camera` then `image_folder`) |
| `--timestamp-source` | omitted → placeholder timestamps (`none`) |
| `--timestamp-file` | if set without `--timestamp-source`, **`sidecar_csv` is inferred** |

**Outputs:** `diagnostics.yaml` (`mscal.diagnostics.v1`, `has_camera_dataset`,
`camera_dataset` block) and `artifacts.yaml` (`mscal.artifacts.v1`). No target
observations, calibration results, or quality reports.

**Mutual exclusion:** `--imu` and `--images` cannot be combined in one run.

**Not yet:** image decode, dimension checks, target detection, calibration,
`camera-calibrate`.

## Planned concrete adapters

| Format | Status |
|--------|--------|
| `image_folder` | **Implemented** (M3b) |
| `euroc_camera` | **Implemented** (M5ak) — EuRoC `mav0/cam0` + `data.csv` + `data/`; see [`euroc_dataset_adapter_design.md`](euroc_dataset_adapter_design.md) |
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
- `tests/unit/test_camera_image_folder.cpp` — M3b/M3c `image_folder` sniff/read,
  timestamp sidecar, and registry resolution (runtime temp dirs).

## Related documents

- IMU adapter ADR: [`docs/adr/0003_dataset_adapter_layer.md`](adr/0003_dataset_adapter_layer.md)
- EuRoC MAV bundle: [`manual_validation/euroc_calibration_dataset_review.md`](manual_validation/euroc_calibration_dataset_review.md)
- EuRoC adapter design: [`euroc_dataset_adapter_design.md`](euroc_dataset_adapter_design.md)
- Canonical types: `mscal/sensors/camera_frame.hpp`, `mscal/sensors/image_ref.hpp`
