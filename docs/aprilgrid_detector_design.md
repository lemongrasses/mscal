# AprilGrid detector — design (M5ar)

| Field | Value |
|-------|-------|
| Date | 2026-06-12 |
| Branch | `wave/phase1-m5ar-aprilgrid-detector-design` |
| Base | `0a62c11` (`wave/phase1-m5aq-target-observation-selector-cli`) |
| Status | **Implemented** (M5ar design; M5as target model; M5at detector; M5ax target-config parsing) |

> **Update (M5as — `wave/phase1-m5as-aprilgrid-target-model`):** The AprilGrid
> *target model* path is now implemented (object point builder, reader/writer,
> synthetic `camera-calibrate`). See [§14 Implemented in M5as](#14-implemented-in-m5as-target-model-only)
> for the as-built field names and conventions, which take precedence over the
> proposals in §5/§8.

> **Update (M5at — `wave/phase1-m5at-aprilgrid-detector`):** The AprilGrid image
> detector is now implemented (`apriltag_aprilgrid` backend,
> `detect-targets-debug --target aprilgrid --detector apriltag_aprilgrid`). Real
> EuRoC `cam_april` / `imu_april` calibration is unblocked. Built behind
> `MSCAL_WITH_APRILGRID=ON` (AprilRobotics `apriltag`, `tag36h11`).

> **Update (M5ax — `wave/phase1-m5ax-aprilgrid-target-config-parser`):**
> Kalibr-style `--target-config` YAML parsing added to `detect-targets-debug`;
> manual `--aprilgrid-*` flags are no longer required (they remain available but
> mutually exclusive with `--target-config`). Field mapping:
> `tagRows/tagCols/tagSize/tagSpacing` → `AprilGridConfig`; default family
> `tag36h11`. Real EuRoC cam_april cam0: 378/1450 frames, RMS 0.749 px,
> byte-identical to the manual-flag path. See
> [`euroc_m5ax_aprilgrid_target_config_smoke.md`](manual_validation/runs/euroc_m5ax_aprilgrid_target_config_smoke.md).

Related:

- [EuRoC dataset review](manual_validation/euroc_calibration_dataset_review.md) (M5ai)
- [EuRoC adapter design](euroc_dataset_adapter_design.md)
- [Camera intrinsics layer](camera_intrinsics_layer.md)
- [View selection design](target_observation_view_selection_design.md)

---

## 1. Problem statement

EuRoC AprilGrid sequences **`cam_april`** and **`imu_april`** are **inspectable** today
(`euroc_camera`, `euroc_imu`) but **not calibratable**:

| Capability | cam_checkerboard | cam_april / imu_april |
|------------|------------------|------------------------|
| `euroc_camera` inspect | yes | yes |
| `euroc_imu` inspect | yes | yes (imu_april) |
| Target detection | `opencv_checkerboard` | **none** |
| `camera-calibrate` | yes (with view selection) | **blocked** |

M5am negative control: checkerboard detector on 10 `cam_april` frames → **0/10**.
Blocker is **detector support**, not adapters.

---

## 2. Scope

### In scope (initial AprilGrid path)

| Item | Detail |
|------|--------|
| Monocular detection | `image_folder` / `euroc_camera` image streams |
| Export | `target_observations.yaml` via `detect-targets-debug` |
| Calibration | `camera-calibrate` on AprilGrid observations (after reader/builder work) |
| EuRoC config | Map `april_6x6.yaml` fields to mscal `AprilGridConfig` |
| Backend | AprilRobotics `apriltag` (existing vcpkg feature / project plan) |

### Out of scope

- Stereo extrinsics / multi-camera joint calibration
- IMU–camera spatiotemporal calibration
- ROS bag loading
- GUI AprilGrid tooling
- Online tracking / BA changes
- External Kalibr as required runtime dependency

---

## 3. Local EuRoC AprilGrid YAML (`april_6x6.yaml`)

Verified on disk (`cam_april` and `imu_april` — **identical content**):

```yaml
target_type: 'aprilgrid'
tagCols: 6
tagRows: 6
tagSize: 0.088              # metres, edge to edge
tagSpacing: 0.3             # ratio: gap_between_tags / tagSize
```

Comments in file (Kalibr-style):

- `tagSpacing: 0.3` means physical gap = `0.3 × tagSize` = **0.0264 m** when
  `tagSize = 0.088 m`.
- Centre-to-centre pitch = `tagSize × (1 + tagSpacing)` = **0.1144 m** per axis.

No `tag_family` field in EuRoC YAML; EuRoC MAV calibration bundles conventionally use
**`tag36h11`** (matches mscal `AprilGridConfig` default).

---

## 4. Current architecture baseline

### Already present in mscal

| Layer | AprilGrid status |
|-------|------------------|
| `TargetType::AprilGrid` | enum value `"aprilgrid"` |
| `AprilGridConfig` | `tag_family`, `tag_rows/cols`, `tag_size_m`, `tag_spacing`, `min_detected_tags` |
| `TargetConfig` variant + YAML I/O | `type: aprilgrid` in `yaml_io.cpp` |
| `ITargetDetector` | detector-neutral; checkerboard only registered |
| `backends/apriltag_detector/` | **placeholder** when `MSCAL_WITH_APRILGRID=ON` |
| `MSCAL_WITH_APRILGRID` + vcpkg `aprilgrid` feature | pulls **`apriltag`** port |
| Capability registry | `aprilgrid_detector` when feature ON |

### Checkerboard path (reference)

1. `detect-targets-debug` → `OpenCvCheckerboardDetector`
2. Builds `TargetObservation` with image points + **inline object points** from board geometry
3. `save_target_observations_to_file` → `mscal.target_observations.v1`
4. `read_target_observations_yaml` → **checkerboard only** today
5. `camera-calibrate` → OpenCV `calibrateCamera`

### Gaps for AprilGrid

| Component | Gap |
|-----------|-----|
| Detector | No `ITargetDetector` for `TargetType::AprilGrid` |
| `target_observation_yaml` writer | Checkerboard-only API |
| `target_observations_reader` | Rejects non-checkerboard `target_type` |
| `target_config` in observations YAML | Checkerboard fields only (`checkerboard_rows`, …) |
| `detect-targets-debug` CLI | `--target checkerboard` only |
| Object point builder | No AprilGrid 3D corner layout helper |

---

## 5. AprilGrid target model (mscal)

Align with existing `AprilGridConfig` (`target_config.hpp`):

| Field | mscal | Kalibr `april_6x6.yaml` |
|-------|-------|-------------------------|
| `target_type` | `aprilgrid` | `target_type: aprilgrid` |
| `tag_rows` | int | `tagRows` |
| `tag_cols` | int | `tagCols` |
| `tag_size_m` | metres | `tagSize` |
| `tag_spacing` | **unitless ratio** | `tagSpacing` |
| `tag_family` | e.g. `tag36h11` | *(not in EuRoC file; default)* |
| `min_detected_tags` | per-view threshold | *(mscal policy; default 4)* |

### Coordinate convention (proposed, Kalibr-compatible)

- Target frame **Z = 0** plane.
- Tag grid index `(tr, tc)` with `0 ≤ tr < tag_rows`, `0 ≤ tc < tag_cols`.
- Tag **centre** at:
  - `x = tc × tagSize × (1 + tagSpacing)`
  - `y = tr × tagSize × (1 + tagSpacing)`
- Tag corners in tag frame (before translation), **edge length = tagSize**,
  origin at tag centre, +X right, +Y down (image-aligned target frame).

### Corner ID convention (proposed)

**Global corner id** (stable across views):

```
tag_id = tr * tag_cols + tc          # 0 .. (tag_rows*tag_cols - 1)
corner_id = tag_id * 4 + k           # k in {0,1,2,3} CCW from bottom-left
```

`row` / `col` in YAML corners (optional metadata):

- `row` = `tr * 2 + local_row` (if using half-tag grid) **or** store `tag_row`, `tag_col`, `corner_k` in report only.
- **v1 recommendation:** keep `id` as global corner id; set YAML `row`/`col` to
  tag grid indices `(tr, tc)` for GUI/debug; document `corner_k` in `selection_report`-style notes if needed.

Detector may return **partial** tag sets per frame; only detected corners are exported.

---

## 6. Detector backend options

### Option A — OpenCV ArUco / built-in AprilTag dictionaries

| Check (headless-ci, `/tmp` probe, not committed) | Result |
|--------------------------------------------------|--------|
| `libopencv_aruco` in vcpkg OpenCV build | **No** — not in linked modules |
| OpenCV modules present | `calib3d`, `core`, `imgproc`, `objdetect`, … |
| `opencv2/aruco.hpp` include | Header may exist but **AprilTag dict constants unavailable** in current build |
| `DICT_APRILTAG_36h11` | **Compile error** — not a member of `cv::aruco` |

**Conclusion:** OpenCV ArUco is **not** a drop-in backend without enabling additional
OpenCV features / modules in vcpkg and validating AprilTag dictionary support per OpenCV version.

### Option B — AprilRobotics `apriltag` (recommended)

| Check | Result |
|-------|--------|
| vcpkg `apriltag` port (via `aprilgrid` manifest feature) | **Installed** in headless-ci |
| `libapriltag.a` | **Present** |
| `tag36h11` compile + link (`/tmp` probe) | **Success** |
| Project wiring | `MSCAL_WITH_APRILGRID`, `backends/apriltag_detector/` placeholder |

**Pros:** Matches ADR / README; explicit `tag36h11`; already a declared dependency;
detector backend isolated from OpenCV module matrix.

**Cons:** C library wrapper work; quad-to-corner ordering must match object-point builder.

### Option C — External Kalibr / Python preprocessor

**Pros:** Zero in-tree detector.  
**Cons:** Breaks integrated `detect → select → calibrate` CLI story; not recommended for Phase 1.

### Recommendation

**First backend: AprilRobotics `apriltag`** in `backends/apriltag_detector/`, registered as
e.g. **`apriltag_aprilgrid`** or **`apriltag36h11_aprilgrid`**.

Design `ITargetDetector` implementation so a future OpenCV ArUco backend could be added
without changing observation export format.

When `MSCAL_WITH_APRILGRID=OFF`: fail with existing `AprilgridDetectorUnavailable` /
`TargetDetectorUnavailable` (no silent fallback).

---

## 7. Detector interface impact

**No change to `ITargetDetector` signature required.**

Add concrete detector:

```cpp
class ApriltagAprilGridDetector final : public ITargetDetector {
  std::string_view detector_name() const override;  // "apriltag_aprilgrid"
  bool supports_target(TargetType t) const override {
    return t == TargetType::AprilGrid;
  }
  Expected<TargetDetectionResult> detect(const TargetDetectionRequest&) override;
};
```

Registration in `detect_targets_debug` when `MSCAL_WITH_APRILGRID`:

```cpp
#if MSCAL_WITH_APRILGRID
  register_apriltag_aprilgrid_detector(registry);
#endif
```

Detection loop mirrors checkerboard: load grayscale image per `CameraFrame`, run
`apriltag_detector_detect`, map quads to grid tags, filter by `min_detected_tags`,
build `TargetObservation` with partial corner sets.

---

## 8. `target_observations.yaml` compatibility

### Can schema v1 be preserved?

**Yes**, with **extended `target_config` map** and **`target_type: aprilgrid`** on
observations — no new top-level schema version required for v1.

Proposed `target_config` for AprilGrid (alongside checkerboard keys):

```yaml
target_config:
  aprilgrid_tag_rows: 6
  aprilgrid_tag_cols: 6
  aprilgrid_tag_size: 0.088
  aprilgrid_tag_spacing: 0.3
  aprilgrid_tag_family: tag36h11
```

Per-observation entries remain:

```yaml
  - frame_index: ...
    timestamp_ns: ...
    target_type: aprilgrid
    corner_count: N
    corners:
      - id: <global_corner_id>
        image_x: ...
        image_y: ...
        object_x: ...
        object_y: ...
        object_z: 0.0
```

**Reader/writer changes required:**

- `target_observations_reader`: accept `target_type: aprilgrid`; parse aprilgrid
  `target_config`; **do not** require checkerboard row/col derivation from id unless
  checkerboard.
- `target_observation_yaml` writer: generalize beyond `CheckerboardConfig` parameter.

**`row` / `col` YAML fields:** optional for AprilGrid; if present, document as tag grid
indices, not inner-corner indices.

### `camera-calibrate` impact

Solver already consumes parallel `image_points_px` + `object_points_target` per view.
**No OpenCV flag change required** for partial point sets per view.

Required new library: **`aprilgrid_object_points.hpp`** — given `AprilGridConfig` + corner
`id`, return 3D point (or validate id range).

Validation updates:

- `kMinPointsPerView = 4` remains valid.
- Recommend **≥ 12–16 points** per view for stable intrinsics (document in quality notes).
- Duplicate corner id rejection already exists.

---

## 9. CLI design

### `detect-targets-debug` (v1 — manual flags)

```bash
mscal-cli detect-targets-debug \
  --images <seq>/mav0/cam0 \
  --image-format euroc_camera \
  --target aprilgrid \
  --aprilgrid-tag-rows 6 \
  --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 \
  --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 \
  --detector apriltag_aprilgrid \
  --out <out_dir>
```

### Optional follow-on: `--target-config`

```bash
--target-config <seq>/april_6x6.yaml
```

**v1 priority:** manual flags (matches checkerboard EuRoC workflow today).  
**v2:** thin Kalibr YAML mapper (`tagRows` → `aprilgrid_tag_rows`, etc.) — low risk but
not required for first detector wave.

### Pipeline with view selection (unchanged)

```bash
detect-targets-debug ... --out detect_out/
select-target-observations --observations detect_out/target_observations.yaml \
  --strategy uniform_by_observation_order --max-views 100 --out select_out/
camera-calibrate --observations select_out/target_observations.yaml \
  --image-width 752 --image-height 480 ...
```

---

## 10. Kalibr YAML mapping

| Kalibr field | mscal CLI / config |
|--------------|-------------------|
| `target_type: aprilgrid` | `--target aprilgrid` |
| `tagRows` | `--aprilgrid-tag-rows` |
| `tagCols` | `--aprilgrid-tag-cols` |
| `tagSize` | `--aprilgrid-tag-size` (metres) |
| `tagSpacing` | `--aprilgrid-tag-spacing` (ratio, **not** metres) |
| *(implicit)* | `--aprilgrid-family tag36h11` default |

**Units:** metres for `tagSize`; `tagSpacing` is dimensionless ratio per Kalibr comment in
local EuRoC files.

---

## 11. Testing plan

### Unit tests (synthetic, no EuRoC images)

| Area | Cases |
|------|-------|
| Kalibr YAML → `AprilGridConfig` | `april_6x6.yaml` field mapping |
| Object point builder | 6×6 grid, known `tag_size`/`tag_spacing`; corner ids 0..143; Z=0 |
| Partial observations | subset of tags; min point count |
| Reader/writer round-trip | `target_type: aprilgrid` YAML |
| `camera-calibrate` | synthetic AprilGrid `target_observations` fixture (no detector) |

### Detector tests (implementation wave)

| Area | Cases |
|------|-------|
| `ITargetDetector` | mocked quads → observations |
| Synthetic AprilGrid images | generate PNGs with `apriltag` library or pre-rendered tiny grid |
| Capability OFF | `MSCAL_WITH_APRILGRID=OFF` → clear error |

### E2E (future)

1. `detect-targets-debug` on synthetic AprilGrid folder → exit 0, observations YAML
2. `select-target-observations` + `camera-calibrate` on synthetic AprilGrid observations
3. EuRoC `cam_april` real-data smoke under `/tmp` only ([`euroc_m5am` pattern](manual_validation/runs/euroc_m5am_real_dataset_smoke.md))

**Do not commit** real EuRoC images or `/tmp` outputs.

---

## 12. Recommended implementation waves

| Order | Branch | Deliverable |
|------:|--------|-------------|
| **A** | `wave/phase1-m5as-aprilgrid-target-model` | `AprilGridConfig` in observations YAML; object point builder; reader/writer; synthetic `target_observations` → `camera-calibrate` unit/e2e **without** image detector |
| **B** | `wave/phase1-m5at-aprilgrid-detector-backend` | Wire `apriltag` in `backends/apriltag_detector/`; `detect-targets-debug --target aprilgrid`; synthetic image fixture |
| **C** | `wave/phase1-m5au-euroc-aprilgrid-real-smoke` | `cam_april` / `imu_april` cam0 under `/tmp`; detection yield + calibrate notes |

**Do not combine A+B** if apriltag integration investigation risks scope creep; A is
valuable alone (unblocks calibration math path with hand-crafted observations).

Alternative parallel track: `wave/phase1-m5as-target-observation-coverage-selection-design`
(checkerboard-only improvement).

**Next branch:** `wave/phase1-m5as-aprilgrid-target-model`

---

## 13. Risks and open questions

| Risk | Mitigation |
|------|------------|
| OpenCV ArUco unavailable in current vcpkg feature set | Use AprilRobotics `apriltag` (verified) |
| Tag family mismatch vs EuRoC | Default `tag36h11`; document override flag |
| Corner order / object-point convention vs Kalibr | Unit tests with known 3D layout; compare to Kalibr export if needed |
| Partial tag visibility | Export only detected corners; `min_detected_tags` gate per view |
| `target_observations_reader` checkerboard-only | Wave A reader extension |
| GUI overlay assumes checkerboard `row`/`col` | Later: label `target_type` in GUI session |
| `calibration_report.md` | Include `target_type: aprilgrid` in template |
| Quality thresholds | Mostly target-agnostic; tune min views/points in smoke |
| EuRoC `cam_april` cam1 image gap | Same as checkerboard cam1 — adapter strictness, not detector |

---

## 14. Implemented in M5as (target model only)

The `wave/phase1-m5as-aprilgrid-target-model` wave landed the AprilGrid **target
model** end of the pipeline. No image detector was added.

### As-built `target_config` (schema stays `mscal.target_observations.v1`)

```yaml
target_type: aprilgrid
target_config:
  aprilgrid_tag_family: tag36h11   # optional; defaults to tag36h11
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.088      # metres (note: *_m suffix, not *_tag_size)
  aprilgrid_tag_spacing: 0.3       # unitless ratio
```

Field names follow the project `*_m` metres convention; this supersedes the
`aprilgrid_tag_size` spelling proposed in §8.

### As-built corner id / object point convention

`aprilgrid_object_points.{hpp,cpp}` (camera intrinsics layer) builds Z=0 target
points from the **global corner id**:

```
tag_id           = tag_row * tag_cols + tag_col     # row-major
global_corner_id = tag_id * 4 + corner_k            # corner_k in 0..3
pitch            = tag_size_m * (1 + tag_spacing)   # physical gap = tag_spacing * tag_size_m
x0 = tag_col * pitch,   y0 = tag_row * pitch         # tag top-left origin
```

Corner order (`corner_k`), with +x across columns and +y down across rows:

| `corner_k` | position | object point |
|-----------:|----------|--------------|
| 0 | top-left | `(x0, y0, 0)` |
| 1 | top-right | `(x0 + tag_size_m, y0, 0)` |
| 2 | bottom-right | `(x0 + tag_size_m, y0 + tag_size_m, 0)` |
| 3 | bottom-left | `(x0, y0 + tag_size_m, 0)` |

This +y-down ordering matches the checkerboard object-point convention
(`object = (col*square, row*square, 0)`) already used by `camera-calibrate`.

### Reader / writer behavior

- Reader accepts `target_type: aprilgrid`, parses the AprilGrid `target_config`,
  and **rebuilds object points from the global corner id** — AprilGrid corner
  entries only need `id`, `image_x`, `image_y` (no inline `object_*`).
- Partial views are allowed (only detected corners); duplicate ids and
  non-finite image coordinates are rejected; out-of-range ids are rejected.
- Writer emits the AprilGrid `target_config` and round-trips reader → writer →
  reader. Checkerboard reading/writing is byte-for-byte unchanged.
- `camera-calibrate` is target-type aware via the reader/builder; the OpenCV
  solver path and flags are unchanged. `calibration_report.md` now prints
  `target_type`.

### Synthetic result

`tests/fixtures/target_observations/aprilgrid_synthetic.yaml` (4×4 grid, 9
views, 64 corners/view) recovers the ground-truth intrinsics
(`fx≈500, fy≈505, cx≈320, cy≈240`, RMS ≈ 1e-5 px) with quality `passed`.

### Still blocked

- AprilGrid image detector (`backends/apriltag_detector/` remains a placeholder).
- `detect-targets-debug --target aprilgrid`.
- Real EuRoC `cam_april` / `imu_april` calibration (needs the detector).

---

## Update (M5at): apriltag AprilGrid detector backend implemented

The AprilGrid **image detector** is now implemented and wired into
`detect-targets-debug`. `backends/apriltag_detector/` is no longer a
placeholder.

### Backend

- New detector `apriltag_aprilgrid` (`backends/apriltag_detector/`), registered
  via `register_apriltag_aprilgrid_detector()`.
- Built only when `MSCAL_WITH_APRILGRID=ON` (the default for the `headless-ci`
  preset; `aprilgrid` vcpkg manifest feature pulls `apriltag` 3.4.x). When the
  flag is OFF (`no-aprilgrid` preset) the backend target does not exist and the
  CLI returns a clear *backend not available* error (exit 4).
- AprilTag C headers (`apriltag.h`, `tag36h11.h`) and OpenCV image loading are
  confined to `apriltag_aprilgrid_detector.cpp`; no apriltag/OpenCV types appear
  in any public header, and both deps are PRIVATE (never transitive through
  `mscal::core`).
- Supported family v1: **`tag36h11`** only. Other families are rejected with a
  clear `TargetConfigInvalid` error.
- Resource management: `apriltag_detector_create/destroy`,
  `tag36h11_create/destroy`, `image_u8_create/destroy`,
  `apriltag_detections_destroy` are all RAII-scoped (no leaks). Blank /
  no-detection / missing / undecodable images are handled as failed frames with
  no crash.

### Detection → observation mapping

- The decoded AprilTag `id` is used directly as the grid `tag_id`. Detections
  with `tag_id < 0` or `tag_id >= tag_rows * tag_cols` are rejected and counted
  in `rejection_reasons`. Duplicate tag ids within a frame are dropped.
- Global corner id = `tag_id * 4 + corner_k`, matching the M5as object-point
  builder.
- **Corner ordering (fixed in M5av):** apriltag returns four corners in a fixed,
  tag-local (orientation-aware) array `det->p[0..3]` — the detector decodes the
  tag payload, so the indices are locked to the tag's own frame regardless of
  image rotation. The backend maps them to the M5as global-corner index by
  **identity**: `corner_k = apriltag p[k]` (`out[k] = p[k]`). This index map was
  determined empirically against real EuRoC `cam_april`/`imu_april` data: of all
  eight dihedral assignments, only identity yields a geometrically consistent
  object↔image correspondence (planar homography residual ≈ 1–3 px, i.e. lens
  distortion only); every other assignment leaves ≈ 30–100 px residual and
  destroys calibration. Because `p[]` is tag-local, the mapping is fully
  rotation-invariant; unit tests assert it on synthetic grids rotated 0/90/180/270°.
  - The earlier M5at heuristic reclassified corners **by image position**
    (`TL=min(x+y)`, `BR=max(x+y)`, `TR=max(x−y)`, `BL=min(x−y)`). It happens to
    agree with the correct map only for near-upright tags, so it produced the
    same (wrong) result on the original synthetic fixture but mislabeled corners
    on rotated/perspective views — and, more importantly, it encoded the wrong
    board convention, causing the M5au calibration failure (RMS ≈ 35–45 px).
  - The synthetic fixtures lay tags out **bottom-row-first** (tag id 0 at the
    image bottom-left) to match the real EuRoC/Kalibr board convention the
    object-point builder expects; a top-row-first layout would be the vertical
    mirror of a real board and would invert the corner mapping.
- Partial AprilGrid visibility is allowed. For the debug CLI the per-frame
  minimum is 1 decoded tag; `camera-calibrate` enforces its own
  minimum-correspondence gate.
- Object points are populated in-memory using the M5as convention so the
  observation is internally consistent; the emitted `target_observations.yaml`
  carries only `id`/`image_x`/`image_y` per corner (the calibration reader
  rebuilds object points from the global id).

### CLI

Manual flags:

```
mscal-cli detect-targets-debug \
  --images <dir> --image-format image_folder \
  --sensor-id cam0 \
  --target aprilgrid \
  --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 \
  --detector apriltag_aprilgrid \
  --out <out>
```

Kalibr-style target config (M5ax) — no manual geometry flags needed:

```
mscal-cli detect-targets-debug \
  --images <euroc>/cam_april/mav0/cam0 --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config <euroc>/cam_april/april_6x6.yaml \
  --detector apriltag_aprilgrid \
  --out <out>
```

- New options: `--target aprilgrid`, `--aprilgrid-tag-rows`,
  `--aprilgrid-tag-cols`, `--aprilgrid-tag-size`, `--aprilgrid-tag-spacing`,
  `--aprilgrid-family`. `--detector` now defaults per target.
- **`--target-config <path>` (M5ax/M5ay):** parses a Kalibr-style target YAML
  and supplies the geometry. Supported `target_type` values: `aprilgrid` (M5ax)
  and `checkerboard` (M5ay). AprilGrid field mapping: `tagRows→tag_rows`,
  `tagCols→tag_cols`, `tagSize→tag_size_m`, `tagSpacing→tag_spacing`, optional
  `tagFamily→tag_family` (default `tag36h11`). Checkerboard field mapping:
  `targetRows/target_rows`, `targetCols/target_cols`, and either a unified size
  key (`squareSizeMeters`/`squareSize`/`square_size`) or the Kalibr spacing pair
  `rowSpacingMeters`+`colSpacingMeters` (must be equal; unequal → `TargetConfigInvalid`).
  Target type is inferred from the config, so `--target` may be omitted; if given
  it must match the config's `target_type`. **Precedence policy (v1):
  `--target-config` and manual geometry flags are mutually exclusive** (mixing →
  exit 1). The parser lives in `backends/target_detection` and is built in every
  preset, so in a no-AprilGrid build `--target-config` still parses, then the
  AprilGrid backend check returns exit 4.
- Errors: `--target aprilgrid` without the AprilGrid backend → exit 4 with
  *rebuild with MSCAL_WITH_APRILGRID=ON*; `--detector apriltag_aprilgrid` with a
  non-aprilgrid target → exit 1; missing/invalid `--target-config` → exit 2;
  `--target`/config mismatch or flag mixing → exit 1. Checkerboard CLI behavior
  is unchanged.
- Outputs (unchanged shape): `target_detection_summary.yaml` (now with
  AprilGrid config fields), `target_observations.yaml`
  (`target_type: aprilgrid`), `artifacts.yaml`.

### Synthetic fixture

`tests/fixtures/images/aprilgrid_synthetic/aprilgrid_3x3.png` — a committed
tag36h11 3×3 grid (ids 0..8, row-major) rendered via the apriltag renderer.
The committed generator `generate_aprilgrid_images.cpp` (+ standalone
`CMakeLists.txt`) reproduces it; it is **not** part of the main build.

### Still blocked (for M5au)

- No target-config YAML parser yet (manual AprilGrid flags only).
- No EuRoC real-data AprilGrid signoff (detector now exists; real smoke is M5au).
- No GUI AprilGrid overlay handling; no stereo / IMU-camera calibration.

---

## Update (M5au): EuRoC AprilGrid real-data smoke

Real-data validation on EuRoC `cam_april` and `imu_april` sequences.
Full report: [`manual_validation/runs/euroc_m5au_aprilgrid_real_smoke.md`](manual_validation/runs/euroc_m5au_aprilgrid_real_smoke.md).

### Detection (real data)

| Stream | Frames | Detection success | Yield | Median tags/view |
|--------|-------:|------------------:|------:|-----------------:|
| cam_april cam0 | 1450 | 378 | 26% | 5 |
| cam_april cam1 | 1449 | 422 | 29% | 5 |
| imu_april cam0 | 1439 | 1376 | **96%** | 9 |
| imu_april cam1 | — | — | — | inspect failed (0 images) |

**Conclusion:** `apriltag_aprilgrid` decodes real EuRoC AprilGrid tags. Yield is
high on the IMU-focused sequence and low on stereo calibration trajectories
(board often out of view). `target_observations.yaml` validates cleanly (schema,
IDs, no duplicates).

### Calibration (real data)

**M5au (pre-fix):** `camera-calibrate` ran end-to-end but **quality failed** on
all tested streams (RMS 34–45 px). Root cause: wrong corner-ordering map (M5at
image-position heuristic).

**M5av/M5aw (post-fix):** all evaluated streams **pass** with RMS ≈ 0.75 px.
Formal signoff review:
[`euroc_m5aw_aprilgrid_calibration_review.md`](manual_validation/runs/euroc_m5aw_aprilgrid_calibration_review.md).

| Stream | M5au RMS | M5au quality | M5aw RMS | M5aw quality | fx/fy/cx/cy (M5aw) |
|--------|---------:|--------------|---------:|--------------|--------------------|
| cam_april cam0 | 44.9 | failed | **0.749** | **passed** | 456.1 / 454.3 / 364.2 / 255.5 |
| cam_april cam1 | 44.0 | failed | **0.746** | **passed** | 453.1 / 451.2 / 377.0 / 262.7 |
| imu_april cam0 | 34.4 | failed | **0.749** | **passed** | 450.9 / 450.5 / 357.7 / 240.3 |

Checkerboard reference (M5ao, same hardware): cam_april cam0 fx/fy ≈ 461/460,
RMS ≈ 0.56 px. AprilGrid intrinsics within ~1%.

**Root cause (resolved in M5av):** the corner-ordering mapping, not the solver or
target model. The M5at image-position heuristic encoded the wrong apriltag→M5as
corner convention; replacing it with the empirically-verified identity tag-local
map (`out[k] = p[k]`) drops RMS from 34–45 px to ≈ 0.75 px. See
[`euroc_m5av_aprilgrid_corner_ordering_fix.md`](manual_validation/runs/euroc_m5av_aprilgrid_corner_ordering_fix.md).

### Still blocked (post-M5aw)

- Formal multi-stream signoff: **done** (M5aw); remaining gap is `imu_april/cam1`
  dataset (0 images).
- Kalibr target-config YAML auto-import: **done** — M5ax (AprilGrid) and M5ay
  (Checkerboard); see [Update (M5ax/M5ay)](#update-m5axm5ay-target-config-yaml-parser)
  below.
- AprilGrid detection-quality / coverage filtering for low-yield stereo
  trajectories (`cam_april`, 26–29% yield).
- GUI AprilGrid overlay; stereo / IMU-camera calibration.

---

## Update (M5ax/M5ay): target-config YAML parser

### M5ax — AprilGrid target-config parser

`load_target_config_from_file()` (in `backends/target_detection`) parses a
Kalibr-style YAML and returns `Expected<TargetConfig>`. For `target_type:
aprilgrid`, field mapping:

| YAML key | `AprilGridConfig` field | Aliases |
|----------|------------------------|---------|
| `tagRows` | `tag_rows` | `tag_rows` |
| `tagCols` | `tag_cols` | `tag_cols` |
| `tagSize` | `tag_size_m` | `tagSize_m` |
| `tagSpacing` | `tag_spacing` | `tag_spacing` |
| `tagFamily` | `tag_family` | `tag_family`, `family`; default `tag36h11` |

`detect-targets-debug --target-config april_6x6.yaml` infers `target_type:
aprilgrid` and selects the `apriltag_aprilgrid` backend automatically. Manual
`--aprilgrid-*` flags cannot be combined with `--target-config` (exit 1).

Committed fixture: `tests/fixtures/target_configs/aprilgrid_3x3.yaml`
(3×3, `tag36h11`, `tagSize 0.088 m`, `tagSpacing 0.3`).

### M5ay — Checkerboard target-config parser

Extended `load_target_config_from_file()` to handle `target_type: checkerboard`.
Field aliases accepted (priority order):

| Category | Aliases |
|----------|---------|
| Rows (inner corners) | `targetRows`, `target_rows` |
| Cols (inner corners) | `targetCols`, `target_cols` |
| Unified size key | `squareSizeMeters`, `squareSize`, `square_size_meters`, `square_size` |
| Spacing pair (Kalibr) | `rowSpacingMeters` + `colSpacingMeters` (must be equal) |

Non-square patterns (`rowSpacingMeters ≠ colSpacingMeters`) are rejected with
`TargetConfigInvalid`. `CheckerboardConfig::validate()` enforces rows ≥ 2,
cols ≥ 2, `square_size_m > 0`.

`detect-targets-debug --target-config checkerboard.yaml` infers the checkerboard
target type and selects `opencv_checkerboard` automatically. Available in the
`system-deps` preset (no vcpkg required).

Committed fixture: `tests/fixtures/target_configs/checkerboard_7x10.yaml`
(7 inner-corner rows × 10 inner-corner cols, 40 mm squares, Kalibr spacing-pair
format).

### M5az — e2e CLI smoke

E2e tests S and T in `tests/e2e/e2e_detect_targets_debug.py` verify:

- **S**: `--target-config checkerboard_7x10.yaml` on a synthetic BMP → exit 0;
  summary `target_type: checkerboard`, `checkerboard_rows: 7`,
  `checkerboard_cols: 10`, `square_size ≈ 0.04`.
- **T**: `--target aprilgrid --target-config checkerboard_7x10.yaml` →
  exit 1 (type mismatch).

No binary image fixture was added; the existing `write_checkerboard_bmp()`
helper generates the synthetic image at test runtime.

---

## Appendix A — Dependency availability summary

| Backend | Available in headless-ci today? | Notes |
|---------|--------------------------------|-------|
| OpenCV `aruco` module | **No** | Not linked; AprilTag dict API not usable without manifest change |
| AprilRobotics `apriltag` | **Yes** | vcpkg + `MSCAL_WITH_APRILGRID=ON`; `tag36h11` probe OK |
| External Kalibr | N/A | Out of scope |

**Recommended first backend:** **AprilRobotics `apriltag`**.

---

## Appendix B — Related documents

- [`euroc_calibration_dataset_review.md`](manual_validation/euroc_calibration_dataset_review.md)
- [`euroc_m5am_real_dataset_smoke.md`](manual_validation/runs/euroc_m5am_real_dataset_smoke.md)
- [`euroc_dataset_adapter_design.md`](euroc_dataset_adapter_design.md)
- [`camera_intrinsics_layer.md`](camera_intrinsics_layer.md)
