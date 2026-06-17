# EuRoC dataset adapter design (M5aj)

| Field | Value |
|-------|-------|
| Date | 2026-06-04 |
| Branch | `wave/phase1-m5aj-euroc-dataset-adapter-design` |
| Base commit | `9fa8733` (`wave/phase1-m5ai-euroc-calibration-dataset-review`) |
| Status | **Camera + IMU implemented** (M5ak `euroc_camera`, M5al `euroc_imu`) |
| Dataset reference | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Compatibility review | [`manual_validation/euroc_calibration_dataset_review.md`](manual_validation/euroc_calibration_dataset_review.md) |

This document defines how mscal will ingest **EuRoC MAV calibration-style**
camera and IMU exports without breaking the existing generic adapter layer
(`image_folder`, `imu_csv`). Implementation is split into small follow-on waves.

---

## 0. Current adapter architecture (summary)

### Shared pattern (camera + IMU)

```text
CLI command
  → format-neutral config (CameraDataSourceConfig / ImuDataSourceConfig)
  → AdapterRegistry (explicit registration, no static auto-register)
  → create_reader(requested_format)  // "auto" runs sniff() in registration order
  → I*DatasetReader::read()
  → canonical CameraDataset / ImuDataset
  → diagnostics builders → YAML artifacts
```

Libraries live under `adapters/common` (interfaces + registries + diagnostics).
Concrete formats are separate CMake targets (`adapters/camera_image_folder`,
`adapters/imu_csv`). **No GUI or calibration logic** in adapters.

### Camera

| Item | Location / behavior |
|------|-------------------|
| Interface | `ICameraDatasetReader` — `read()`, `sniff()`, `format_name()` |
| Registry | `CameraAdapterRegistry` — `register_adapter`, `load_camera_dataset()` |
| Production adapter | `camera_image_folder` → format name **`image_folder`** |
| Registration | `register_camera_image_folder_adapter()` in CLI `make_default_camera_registry()` |
| CLI | `inspect-dataset --images <dir> --image-format auto\|image_folder` |
| Detect CLI | `detect-targets-debug` uses the same registry (`detect_targets_debug.cpp`) |
| Timestamps | Optional **`sidecar_csv`** via `timestamp_source` + `timestamp_file` on config |
| Sidecar parser | `camera_timestamp_sidecar.cpp` — separate from folder scan |
| Auto-detect | First registered adapter whose `sniff(path)` returns true |
| `image_folder` sniff | Directory contains supported images **non-recursively** in `input_path` |

**Important for EuRoC:** EuRoC images live in `cam0/data/`, not in `cam0/`.
Passing `mav0/cam0` to `image_folder` today finds **no images** (only `data.csv`,
`sensor.yaml`). Auto may fail or require explicit format once `euroc_camera` exists.

### IMU

| Item | Location / behavior |
|------|-------------------|
| Interface | `IImuDatasetReader` |
| Registry | `ImuAdapterRegistry` |
| Production adapter | `imu_csv` → format name **`csv`** |
| Registration | `register_imu_csv_adapter()` in CLI startup |
| CLI | `inspect-dataset --imu`, `imu-calibrate --imu`, `imu-allan-debug --imu` |
| Formats today | `--imu-format auto\|csv` (rosbag not implemented) |
| Column aliases | `t`, `timestamp`, `timestamp_ns`, `wx`/`gyro_x`, `ax`/`accel_x`, … |
| Auto-detect | `sniff_imu_csv()` — first line looks like IMU header with time + axes |

### Extension points for EuRoC

1. New libraries: `adapters/euroc_camera`, `adapters/euroc_imu` (names tentative).
2. Register in CLI beside existing adapters; **do not modify** `image_folder` / `imu_csv` behavior.
3. Register **`euroc_*` before generic sniffers** so `auto` resolves EuRoC layout first.
4. Keep `mscal_core` unchanged; adapters use existing `CameraFrame`, `ImuSample`, `Timestamp`.

---

## 1. Purpose

- Use EuRoC MAV calibration bundles as **reference datasets** for inspect, detect,
  calibrate, and IMU noise workflows.
- Provide **real timestamps** from EuRoC `data.csv` without manual CSV conversion.
- Parse EuRoC IMU `data.csv` column names into canonical gyro/accel samples.
- Preserve the generic adapter architecture for non-EuRoC data (smoke_002, fixtures).

**Out of scope for EuRoC adapter waves (separate designs):**

- ROS `.bag` loading
- AprilGrid / AprilTag detection
- Kalibr `sensor.yaml` / `T_BS` consumption for stereo extrinsics
- Automatic target-config → CLI mapping (future)

---

## 2. Phase 1 minimal support target

| Capability | In scope | Out of scope |
|------------|----------|--------------|
| Camera stream `mav0/cam0` or `cam1` | yes | sequence-root magic paths in v1 |
| EuRoC `data.csv` timestamps | yes | — |
| Images under `data/*.png` | yes | other extensions if present |
| `sensor.yaml` | optional sniff hint; `resolution: [w,h]` consumed by `camera-calibrate --camera-config` (M6e1) | intrinsics / extrinsics import as solver priors |
| IMU `imu0/data.csv` | yes | — |
| Target YAML (`checkerboard_7x6.yaml`, `april_6x6.yaml`) | `--target-config` on detect/inspect (M5ax/M6b1) | auto-wire beyond CLI flags |
| ROS bag | no | separate future adapter |
| AprilGrid detect | no | `wave/phase1-m5an-aprilgrid-detector-design` |

---

## 3. Dataset layout assumptions

Verified on the user bundle (see compatibility review). Expected paths:

```text
<sequence>/
  checkerboard_7x6.yaml | april_6x6.yaml   # Kalibr target (--target-config)
  <sequence>.bag                              # ignored
  mav0/
    cam0/
      data.csv                                # #timestamp [ns],filename
      data/<timestamp>.png
      sensor.yaml                             # optional; 752x480, rate_hz, T_BS
    cam1/
      data.csv
      data/                                   # may be empty (imu_april cam1)
    imu0/
      data.csv                                # EuRoC IMU columns
      sensor.yaml                             # noise metadata; not required for adapter
```

**Stream caveats (from M5ai):**

| Sequence | Issue |
|----------|-------|
| `cam_checkerboard` cam1 | CSV rows > PNG count on disk |
| `imu_april` cam1 | `data.csv` present, **0** images in `data/` |
| All sequences | Motion-style logs; board not visible in every frame |

Adapter must **warn** on CSV/image mismatches; **reject** duplicate or non-monotonic timestamps.

---

## 4. Camera adapter: `euroc_camera`

### 4.1 Input path contract (v1)

**Recommended CLI input:** EuRoC **camera directory** (not `data/` alone):

```text
<sequence>/mav0/cam0
<sequence>/mav0/cam1
```

**Deferred:** `<sequence>` + `--camera-id cam0` indirection (CLI sugar only).

**Not supported as `euroc_camera` input in v1:** path to `data/` only — that layout
should continue to use `image_folder` (no `data.csv` sibling at parent level).

### 4.2 Files read

| File | Required | Role |
|------|----------|------|
| `data.csv` | yes | Authoritative frame list + timestamps |
| `data/<filename>` | per row | Image locator |
| `sensor.yaml` | no | Sniff optional; resolution not required for index |

### 4.3 `data.csv` parsing

**Header (exact EuRoC export):**

```csv
#timestamp [ns],filename
1403708994187836928,1403708994187836928.png
```

**Rules:**

- Strip `#` from first header cell if present → normalize to `timestamp [ns]` token.
- Recognize timestamp column when lowercased name **starts with** `timestamp` and
  contains `ns` (or equals normalized `timestamp_ns`).
- Filename column: `filename` (existing sidecar alias).
- Parse timestamp as int64 nanoseconds → `Timestamp::from_nanoseconds`.
- Image path: `input_path / "data" / filename` (must exist for accepted frame).
- Sort order: **CSV row order** (not lexicographic filename sort). Diagnostics
  use consecutive rows for dt/gap stats.
- Extensions: `.png`, `.jpg`, `.jpeg`, `.bmp`, `.tif`, `.tiff` (same set as
  `image_folder`).

### 4.4 Warnings vs hard errors

| Condition | Severity |
|-----------|----------|
| Missing `data.csv` | **reject** |
| Missing required columns | **reject** |
| Duplicate timestamp | **reject** |
| Non-monotonic timestamp (CSV order) | **reject** |
| CSV row references missing image file | **reject** row or whole load (prefer **reject load** with clear path) |
| Image in `data/` not listed in CSV | **warning** `orphan_image_files` |
| Ignored non-image files in `data/` | **warning** (mirror `image_folder`) |
| Empty `data/` with non-empty CSV | **reject** |

Metadata: `adapter_name=euroc_camera`, `detected_format=euroc_camera`,
`timestamps_provided=true`, no placeholder warning.

### 4.5 Sniff (`euroc_camera`)

Return true when `input_path` is a directory and:

- `data.csv` exists beside `data/` subdirectory, and
- First non-empty line of `data.csv` matches EuRoC camera header pattern
  (`#timestamp` + `filename` columns), and
- `data/` contains at least one supported image **or** CSV has ≥1 data row
  (allow sniff before images extracted — prefer ≥1 image for positive sniff).

**Registry order:** register `euroc_camera` **before** `image_folder` so
`--image-format auto` on `mav0/cam0` selects EuRoC, not “empty folder”.

### 4.6 Library layout (implementation wave)

```text
adapters/euroc_camera/
  include/mscal/adapters/euroc_camera/euroc_camera_reader.hpp
  src/euroc_camera_reader.cpp
  src/euroc_data_csv.cpp          # shared CSV header helpers (optional)
  CMakeLists.txt
```

Depends on `adapters_common` + `mscal_core` only (no OpenCV).

---

## 5. Camera sidecar compatibility

### Why `sidecar_csv` fails today

EuRoC `cam0/data.csv` uses header `#timestamp [ns],filename`.

Current `camera_timestamp_sidecar` only accepts timestamp columns whose
lowercased name is exactly: `t`, `timestamp`, `time`, `time_s`, `timestamp_ns`.

`#timestamp [ns]` normalizes to `#timestamp [ns]` — **no match** →
`missing timestamp column` (M5ai exit 2).

### Design choice

| Option | Decision |
|--------|----------|
| Widen generic `sidecar_csv` for `#timestamp [ns]` | **Defer** — risks breaking strict header tests; EuRoC is a distinct layout |
| Dedicated `euroc_camera` adapter | **Preferred** — owns CSV + `data/` layout |
| Operator converts CSV to `timestamp_ns,filename` | Works today with `image_folder` + `sidecar_csv` on `data/` path — **not** committed |

Optional later: add `#timestamp [ns]` alias to sidecar if low risk and unit-tested.

---

## 6. IMU adapter: `euroc_imu`

### 6.1 Input path contract (v1)

Either:

- `<sequence>/mav0/imu0` (directory), or
- `<sequence>/mav0/imu0/data.csv` (file)

Sniff resolves to the same parser.

### 6.2 Header and column mapping

**EuRoC header:**

```text
#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],
a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]
```

**Canonical mapping:**

| EuRoC column (normalized) | Canonical field | Unit |
|---------------------------|-----------------|------|
| `#timestamp [ns]` → timestamp ns | `ImuSample::t` | ns |
| `w_RS_S_x [rad s^-1]` | `gyro.x` (`wx`) | rad/s |
| `w_RS_S_y [rad s^-1]` | `gyro.y` | rad/s |
| `w_RS_S_z [rad s^-1]` | `gyro.z` | rad/s |
| `a_RS_S_x [m s^-2]` | `accel.x` (`ax`) | m/s² |
| `a_RS_S_y [m s^-2]` | `accel.y` | m/s² |
| `a_RS_S_z [m s^-2]` | `accel.z` | m/s² |

**Header normalization algorithm:**

1. Trim cells; strip leading `#` on column name.
2. Lowercase; strip bracketed unit suffix `[...]` for role detection.
3. Match gyro/accel roles by prefix: `w_rs_s_` → wx/wy/wz, `a_rs_s_` → ax/ay/az.

`metadata.timestamp_unit_inferred = "ns"` (explicit from header).

### 6.3 Validation

| Check | Action |
|-------|--------|
| Missing required column | **reject** |
| Non-finite value | **reject** row / load |
| Duplicate timestamp | **reject** (align with Allan defaults) |
| Non-monotonic timestamp | **reject** |
| Empty file | **reject** |

Diagnostics: sample rate from mean Δt (same as `imu_csv` builder).

### 6.4 Sniff (`euroc_imu`)

True when path is `imu0/` with `data.csv` or path is `data.csv` whose first
line matches EuRoC IMU header (`w_rs_s` + `a_rs_s` pattern).

Register **before** `imu_csv` so generic CSV sniff does not mis-parse EuRoC
headers as invalid `csv`.

### 6.5 `sensor.yaml`

Static noise parameters in EuRoC `imu0/sensor.yaml` are **informational**.
`imu-calibrate` continues to **estimate** noise from motion data. Document that
EuRoC calibration sequences may be **poorly suited** to Allan noise estimation
(non-static motion). Adapter does not read YAML in v1.

### 6.6 Library layout

```text
adapters/euroc_imu/
  include/mscal/adapters/euroc_imu/euroc_imu_reader.hpp
  src/euroc_imu_reader.cpp
  CMakeLists.txt
```

---

## 7. CLI integration (future)

### Camera inspect

```bash
mscal-cli inspect-dataset \
  --images /path/to/cam_checkerboard/mav0/cam0 \
  --image-format euroc_camera \
  --sensor-id cam0 \
  --out /tmp/euroc_inspect_cam0
```

- `--image-format auto` → `euroc_camera` when sniff matches.
- **No** `--timestamp-file` / `--timestamp-source sidecar_csv` required.
- `validate_camera_image_format()` extended when adapter registered.

### Detect / calibrate (unchanged flags, new format)

```bash
mscal-cli detect-targets-debug \
  --images /path/to/.../mav0/cam0 \
  --image-format euroc_camera \
  --checkerboard-rows 7 --checkerboard-cols 6 --square-size 0.06 \
  ...
```

Target geometry remains **manual CLI flags** (see §8).

**Camera calibration with `sensor.yaml` image-size (M6e1):** pass
`--camera-config` to `camera-calibrate` to read `resolution: [width, height]`
from EuRoC `sensor.yaml` instead of requiring `--image-width`/`--image-height`:

```bash
mscal-cli camera-calibrate \
  --observations <selected_out>/target_observations.yaml \
  --camera-config /path/to/.../mav0/cam0/sensor.yaml \
  --sensor-id cam0 \
  --profile default \
  --out <calib_out>
```

Phase 1 reads `resolution` only; intrinsics and extrinsics from `sensor.yaml`
are **not** used as solver priors.

### IMU

```bash
mscal-cli imu-calibrate \
  --imu /path/to/.../mav0/imu0 \
  --imu-format euroc_imu \
  --sensor-id imu0 \
  --profile relaxed \
  --out /tmp/euroc_imu_cal
```

`inspect-dataset --imu` and `imu-allan-debug` gain `--imu-format euroc_imu` and
auto sniff parity.

**CLI help strings** list new formats alongside `auto`, `image_folder`, `csv`.

---

## 8. Target config and AprilGrid

| File | Target | mscal today |
|------|--------|-------------|
| `checkerboard_7x6.yaml` | 7×6 inner corners, 0.06 m | Manual `--checkerboard-rows 7 --checkerboard-cols 6 --square-size 0.06` |
| `april_6x6.yaml` | 6×6 AprilGrid | Parsed directly via `--target-config` (M5ax) **or** manual `--aprilgrid-*` flags + `apriltag_aprilgrid` (M5at). Real detect + calibrate **pass** post-M5av ([M5aw review](../manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md)). |

**Design:**

- **AprilGrid target YAML is parsed** via `detect-targets-debug --target-config`
  (M5ax): Kalibr `april_6x6.yaml` → `AprilGridConfig`. Checkerboard target-config
  parsing is still future work (map Kalibr checkerboard fields →
  `CheckerboardConfig`); checkerboard uses manual flags today.
- **AprilGrid** detector implemented (M5at); real EuRoC smoke (M5au); corner
  ordering fixed (M5av); formal calibration signoff (M5aw). All evaluated
  streams pass with RMS ≈ 0.75 px — see
  [`euroc_m5aw_aprilgrid_calibration_review.md`](../manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md).

**AprilGrid conclusion:** EuRoC camera adapter enables **inspect + detect +
calibrate** on April sequences. Calibration is **usable** on all evaluated
streams post-M5av. Remaining gaps: Kalibr YAML parser, low `cam_april` detection
yield, `imu_april/cam1` dataset gap.

---

## 9. Testing plan (future implementation)

### Synthetic fixtures (committed, tiny)

Under `tests/fixtures/euroc/` (proposed — **not added in M5aj**):

```text
euroc_camera_minimal/
  data.csv          # 3 rows, valid header
  data/f0.png       # minimal 1×1 or small PNG placeholders
  ...

euroc_imu_minimal/
  data.csv          # 5 rows, valid EuRoC IMU header
```

No real EuRoC images or full CSVs committed.

### Unit tests

**`euroc_camera`:**

- valid minimal directory
- missing image for CSV row
- duplicate timestamp
- non-monotonic timestamp
- missing `filename` column
- orphan image warning
- sniff positive / negative (plain `image_folder` dir)

**`euroc_imu`:**

- valid CSV
- missing gyro column
- duplicate / non-monotonic timestamp
- non-finite value
- sniff positive / negative (M1 `simple_static_imu.csv`)

### E2E tests

| Test | Command |
|------|---------|
| `e2e_inspect_dataset_euroc_camera` | `inspect-dataset --image-format euroc_camera` on fixture |
| `e2e_imu_calibrate_euroc` or extend `e2e_inspect_dataset_imu_formats` | `imu-calibrate --imu-format euroc_imu` on fixture |

**Real-data smoke (M5am):** [`docs/manual_validation/runs/euroc_m5am_real_dataset_smoke.md`](manual_validation/runs/euroc_m5am_real_dataset_smoke.md) — `/tmp` outputs only, not committed.
**Camera-config smoke (M6e2):** [`docs/manual_validation/runs/euroc_m6e2_camera_config_smoke.md`](manual_validation/runs/euroc_m6e2_camera_config_smoke.md) — validates `--camera-config` reads `resolution: [752, 480]` from real `sensor.yaml` and produces byte-identical results to explicit dimensions.
**Phase 1 consolidation (M6f1):** [`docs/manual_validation/camera_calibration_phase1_consolidation.md`](manual_validation/camera_calibration_phase1_consolidation.md) — end-to-end workflow, artifact contract, validation matrix, and signoff.

---

## 10. Recommended implementation waves

| Order | Branch | Deliverable |
|------:|--------|-------------|
| 1 | `wave/phase1-m5ak-euroc-camera-adapter` | **Done** — `euroc_camera` lib, CLI, fixtures, unit + e2e inspect |
| 2 | `wave/phase1-m5al-euroc-imu-adapter` | **Done** — `euroc_imu` lib, CLI `--imu-format`, fixture, unit + e2e inspect |
| 3 | `wave/phase1-m5am-euroc-real-dataset-smoke` | **Done** — real-bundle inspect + detect; [smoke note](manual_validation/runs/euroc_m5am_real_dataset_smoke.md) |
| 4 | `wave/phase1-m5an-target-observations-int64-timestamp` | **Done** — int64 `timestamp_ns` reader ([note](manual_validation/runs/euroc_m5an_int64_timestamp_fix.md)) |
| 5 | `wave/phase1-m5ao-euroc-checkerboard-calibration-review` | **Done** — subset calibrate review ([note](manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md)) |
| 6 | `wave/phase1-m5ap-euroc-checkerboard-frame-selection-design` | **Done** — [view selection design](target_observation_view_selection_design.md) |
| 7 | `wave/phase1-m5aq-target-observation-selector-cli` | **Done** — `select-target-observations` ([smoke](manual_validation/runs/euroc_m5aq_selector_cli_smoke.md)) |
| 8 | `wave/phase1-m5ar-aprilgrid-detector-design` | **Done** — [AprilGrid design](../aprilgrid_detector_design.md) |
| 9 | `wave/phase1-m5as-aprilgrid-target-model` | Object points + observations YAML reader |

**Next branch after M5aj:** `wave/phase1-m5ak-euroc-camera-adapter`

---

## 11. Risks and open questions

| Risk | Mitigation |
|------|------------|
| Motion sequences — low checkerboard detection rate | Document; not adapter bug; optional frame filtering later |
| cam1 CSV/image count mismatch | Strict row validation + warnings |
| `image_folder` on `cam0/data` bypasses EuRoC CSV | Document preferred path `mav0/cam0`; auto sniff on `data/` stays `image_folder` |
| IMU Allan on dynamic EuRoC logs | Warn in docs; `relaxed` profile; compare to `sensor.yaml` only manually |
| Stereo / `T_BS` in `sensor.yaml` | Phase 2 extrinsics; intrinsics CLI stays single-camera |
| Competing sniff with future rosbag adapter | Keep sniff functions narrow and ordered |
| Widening `sidecar_csv` vs dedicated adapter | Stay dedicated unless alias change is trivially tested |

**Open questions:**

1. Reject entire load vs skip row when image missing? **Proposal: reject load** for determinism.
2. Should `detect-targets-debug` accept `mav0/cam0` before inspect parity? **Yes** — same registry.
3. Share `euroc_data_csv.cpp` between camera and IMU? **Optional** internal helper in `adapters/common` private detail — only if duplication is large.

---

## 12. CMake / dependency sketch (implementation)

```cmake
# adapters/euroc_camera/CMakeLists.txt
add_library(mscal_adapter_euroc_camera ...)
target_link_libraries(mscal_adapter_euroc_camera PUBLIC adapters_common mscal_core)

# apps/mscal_cli — link and register alongside existing adapters
```

No new `mscal_core` public headers required.

---

## Appendix A — Compatibility matrix (target state)

| Component | After `euroc_camera` | After `euroc_imu` | Still blocked |
|-----------|----------------------|-------------------|-----------------|
| Inspect cam0/cam1 with real timestamps | yes | — | — |
| Inspect IMU CSV | — | yes | — |
| `imu-calibrate` on EuRoC IMU | — | yes | quality on dynamic motion |
| Checkerboard detect on `cam_checkerboard` | yes (format) | — | visibility / motion |
| Checkerboard calibrate after EuRoC detect | yes (M5an int64 `timestamp_ns`) | — | use ~100-view subset; full 1735 slow ([M5ao](manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md)) |
| AprilGrid calibrate | — | — | detector |
| ROS bag | — | — | bag adapter |
| Target YAML auto | — | — | future parser |

---

## Appendix B — Related documents

- [`camera_adapter_layer.md`](camera_adapter_layer.md) — `image_folder` + sidecar
- [`imu_allan_algorithm.md`](imu_allan_algorithm.md) — timestamp requirements for Allan
- [`euroc_calibration_dataset_review.md`](manual_validation/euroc_calibration_dataset_review.md) — M5ai findings
- [`euroc_m5am_real_dataset_smoke.md`](manual_validation/runs/euroc_m5am_real_dataset_smoke.md) — M5am real-data validation
- [`euroc_m5an_int64_timestamp_fix.md`](manual_validation/runs/euroc_m5an_int64_timestamp_fix.md) — M5an timestamp reader fix
- [`euroc_m5ao_checkerboard_calibration_review.md`](manual_validation/runs/euroc_m5ao_checkerboard_calibration_review.md) — M5ao subset calibration review
- [`euroc_m6b2_checkerboard_target_config_smoke.md`](manual_validation/runs/euroc_m6b2_checkerboard_target_config_smoke.md) — M6b2 checkerboard `--target-config` smoke
- [`target_config_phase1_signoff.md`](manual_validation/target_config_phase1_signoff.md) — M6b3 Phase 1 signoff (AprilGrid + checkerboard)
- [`target_observation_view_selection_design.md`](target_observation_view_selection_design.md) — M5ap view selection design
- [`aprilgrid_detector_design.md`](aprilgrid_detector_design.md) — M5ar AprilGrid detector design
