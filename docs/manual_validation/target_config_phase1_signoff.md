# Target-config Phase 1 signoff — M6b3

| Field | Value |
|-------|-------|
| Date | 2026-06-17 |
| Branch | `wave/phase1-m6b3-target-config-phase1-signoff` |
| Base commit | `bce25f8` (`wave/phase1-m6b2-checkerboard-target-config-real-smoke`) |
| Status | **Phase 1 usable** for monocular AprilGrid and checkerboard intrinsics |

Related smoke notes:
[AprilGrid M5ax](runs/euroc_m5ax_aprilgrid_target_config_smoke.md),
[AprilGrid calibration M5aw](runs/euroc_m5aw_aprilgrid_calibration_review.md),
[Checkerboard M6b2](runs/euroc_m6b2_checkerboard_target_config_smoke.md),
[target detection layer](../target_detection_layer.md),
[camera intrinsics layer](../camera_intrinsics_layer.md).

---

## 1. Scope

### In scope (Phase 1)

- Kalibr-style YAML parsing for **AprilGrid** and **checkerboard** target configs.
- `detect-targets-debug --target-config` target-type inference and geometry wiring.
- `inspect-dataset --target-config` parse/print validation (no detection).
- Downstream workflow: **detect → select-target-observations → camera-calibrate**.
- Committed fixtures under `tests/fixtures/target_configs/`.
- Unit tests (`unit_target_config_yaml`) and E2E CLI smoke (`e2e_detect_targets_debug`).

### Out of scope (Phase 1)

- Circle grid, ChArUco, or ArUco target-config YAML.
- Checkerboard **profile** (`default` / `robust`) from YAML — remains a CLI flag.
- Image width/height from `sensor.yaml` — still supplied to `camera-calibrate`.
- Stereo calibration, IMU-camera extrinsics, camchain import.
- ROS bag parsing or automatic target-config discovery from dataset roots.
- Native GUI target-config review or residual overlays.

---

## 2. Supported CLI workflow

Generic monocular intrinsics path (EuRoC or `image_folder`):

```bash
# 1. Detect targets from images using Kalibr YAML geometry
mscal-cli detect-targets-debug \
  --images <image_source> \
  --image-format <image_folder|euroc_camera|auto> \
  --sensor-id cam0 \
  --target-config <target_config.yaml> \
  [--checkerboard-profile default|robust] \
  --out <detect_out>

# 2. Subsample views (recommended for large sequences)
mscal-cli select-target-observations \
  --observations <detect_out>/target_observations.yaml \
  --out <selected_out> \
  --strategy uniform_by_observation_order \
  --max-views 100

# 3. Calibrate intrinsics
mscal-cli camera-calibrate \
  --observations <selected_out>/target_observations.yaml \
  --image-width <width> \
  --image-height <height> \
  --sensor-id cam0 \
  --solver opencv_pinhole \
  --camera-model pinhole \
  --profile default \
  --out <calib_out>
```

EuRoC example configs ship at sequence root: `april_6x6.yaml`, `checkerboard_7x6.yaml`.

---

## 3. AprilGrid support

### Field mapping

| YAML field | Internal field | Notes |
|------------|----------------|-------|
| `target_type` / `targetType` | `aprilgrid` | required |
| `tagRows` / `tag_rows` | `tag_rows` | |
| `tagCols` / `tag_cols` | `tag_cols` | |
| `tagSize` / `tagSize_m` | `tag_size_m` | metres |
| `tagSpacing` / `tag_spacing` | `tag_spacing` | unitless ratio |
| `tagFamily` / `tag_family` / `family` | `tag_family` | default `tag36h11` |

Parser: `parse_aprilgrid_target_config()` in `target_config_yaml.hpp`.

### Validated real datasets

| Stream | Detection | Select (100) | Calibrate | Quality | Reference |
|--------|-----------|--------------|-----------|---------|-----------|
| `cam_april/cam0` | pass (378/1450) | pass | pass | **passed** | [M5aw](runs/euroc_m5aw_aprilgrid_calibration_review.md) |
| `cam_april/cam1` | pass (422/1449) | pass | pass | **passed** | M5aw |
| `imu_april/cam0` | pass (1376/1439) | pass | pass | **passed** | M5aw |
| `imu_april/cam1` | **blocked** | — | — | — | dataset gap (0 images) |

### Reference calibration results (M5aw, uniform 100, default profile)

| Stream | fx / fy | RMS (px) | Quality |
|--------|--------:|---------:|---------|
| cam_april/cam0 | 456.12 / 454.34 | 0.749 | passed |
| cam_april/cam1 | 453.06 / 451.23 | 0.746 | passed |
| imu_april/cam0 | 450.90 / 450.48 | 0.749 | passed |

### Target-config vs manual flags (M5ax)

`detect-targets-debug --target-config cam_april/april_6x6.yaml` on **cam_april/cam0**
produces detection and calibration results **byte-identical** to manual
`--aprilgrid-*` flags (378/1450 frames; fx/fy/RMS match M5aw).

---

## 4. Checkerboard support

### Field mapping

| YAML field | Internal field | Notes |
|------------|----------------|-------|
| `target_type` / `targetType` | `checkerboard` | required |
| `targetRows` / `target_rows` | `checkerboard_rows` | inner corner rows |
| `targetCols` / `target_cols` | `checkerboard_cols` | inner corner cols |
| `rowSpacingMeters` | `square_size_m` | must equal col spacing |
| `colSpacingMeters` | `square_size_m` | must equal row spacing |
| `squareSizeMeters` / `squareSize` / `square_size` | `square_size_m` | alternative single-field form |

**Semantics:** `targetRows` / `targetCols` are **inner corner** counts, matching
`--checkerboard-rows` / `--checkerboard-cols`. Non-square cell patterns
(`rowSpacingMeters ≠ colSpacingMeters`) are rejected (`TargetConfigInvalid`).

**Profile:** `--checkerboard-profile default|robust` remains CLI-only (not parsed
from YAML). EuRoC smokes used `robust`.

Parser: `parse_checkerboard_target_config()` in `target_config_yaml.hpp`.

### Validated real dataset

| Stream | Detection | Select (100) | Calibrate | Quality | Reference |
|--------|-----------|--------------|-----------|---------|-----------|
| `cam_checkerboard/cam0` | pass (1727/2376) | pass | pass | **passed_with_warnings** | [M6b2](runs/euroc_m6b2_checkerboard_target_config_smoke.md) |
| `cam_checkerboard/cam1` | not evaluated | — | — | — | dataset gap (M5am) |

Config file: `cam_checkerboard/checkerboard_7x6.yaml` (7×6 inner, 0.06 m).

### Reference results (M6b2, `--target-config`, uniform 100)

| Step | Result |
|------|--------|
| Inspect | 2376 frames, ~20 Hz, exit 0 |
| Detection | 1727 / 2376 successful; **byte-identical** to manual flags on same host |
| Selection | 1727 → 100 views |
| Calibration | exit 0; fx/fy **461.44 / 460.01**; RMS **0.550 px**; residual max 9.30 px |

### Comparison with manual-flags reference (M5ao / M5aq, point001 host)

| Metric | M5ao manual | M6b2 target-config |
|--------|------------:|-------------------:|
| Detection yield | 1735 / 2376 | 1727 / 2376 (lemongrass host) |
| fx / fy | 461.20 / 459.73 | 461.44 / 460.01 |
| RMS (px) | 0.562 | 0.550 |
| Quality | passed_with_warnings | passed_with_warnings |

Small host-to-host detection count variance (8 frames) does not affect usability;
target-config and manual paths agree on the same host.

---

## 5. CLI precedence policy

| Rule | Behavior |
|------|----------|
| `--target-config` | Supplies all target geometry; target type inferred from YAML |
| `--target` | Optional; if set, must match `target_type` in config (else exit 1) |
| Manual geometry flags | **Cannot** be combined with `--target-config` (exit 1) |
| `--detector` | Defaults: `apriltag_aprilgrid` (AprilGrid), `opencv_checkerboard` (checkerboard) |
| AprilGrid backend | Requires `MSCAL_WITH_APRILGRID=ON` build; parse may succeed then exit 4 if unavailable |
| `inspect-dataset --target-config` | Validates and prints geometry only; does not run detection |

---

## 6. Artifact contract

### Detection (`detect-targets-debug`)

| File | Purpose |
|------|---------|
| `target_observations.yaml` | `mscal.target_observations.v1` observations |
| `target_detection_summary.yaml` | Per-run detection statistics |
| `artifacts.yaml` | Indexes summary + observations |

### Selection (`select-target-observations`)

| File | Purpose |
|------|---------|
| `target_observations.yaml` | Subset observations |
| `selection_report.yaml` | Strategy, counts, selected indices |
| `artifacts.yaml` | Indexes observations + report |

### Calibration (`camera-calibrate`, solver-run paths)

| File | Purpose |
|------|---------|
| `result.yaml` | Intrinsics + solver summary |
| `quality.yaml` | Quality gates + metrics |
| `reprojection_report.yaml` | Compact reprojection diagnostics |
| `reprojection_residuals.yaml` | Per-corner residuals |
| `calibration_report.md` | Human-readable summary |
| `artifacts.yaml` | Indexes all files written this run |

**Exit semantics (unchanged):**

- Exit **0** / **3** (quality failed after solve): full six-file calibration set written and indexed.
- Exit **2** (dataset/input before solve): **no** solver artifacts or `artifacts.yaml`.

See [camera intrinsics layer](../camera_intrinsics_layer.md) for CLI diagnostics phases.

---

## 7. Validation matrix

| Target | Dataset stream | detect `--target-config` | select | calibrate | Status |
|--------|----------------|--------------------------|--------|-----------|--------|
| AprilGrid | cam_april/cam0 | pass | pass | pass | **usable** |
| AprilGrid | cam_april/cam1 | pass | pass | pass | **usable** |
| AprilGrid | imu_april/cam0 | pass | pass | pass | **usable** |
| AprilGrid | imu_april/cam1 | blocked | — | — | dataset gap |
| Checkerboard | cam_checkerboard/cam0 | pass | pass | pass_with_warnings | **usable** |
| Checkerboard | cam_checkerboard/cam1 | not evaluated | — | — | dataset gap / deferred |

**Automated CI:** `unit_target_config_yaml`, `e2e_detect_targets_debug` (cases S/T + AprilGrid),
`e2e_target_config_phase1_signoff` (this document presence).

---

## 8. Known limitations

The following known limitations apply to Phase 1 target-config support:

- Checkerboard **profile** is CLI-only (`--checkerboard-profile`).
- **Image size** can now be read from EuRoC/Kalibr `sensor.yaml` via `camera-calibrate --camera-config` (M6e1); explicit `--image-width`/`--image-height` still work. Phase 1 reads `resolution` only; intrinsics/extrinsics are not used as solver priors.
- **Full-sequence** calibration is impractical (checkerboard 1700+ views, ≥45 min); use selector.
- AprilGrid detector supports **tag36h11** only in Phase 1.
- No native GUI observation/residual review for target-config workflows.
- No stereo, IMU-camera, or ROS bag integration.
- Host-to-host checkerboard detection yield may differ slightly (1727 vs 1735 documented).
- `sensor.yaml` intrinsics/extrinsics are not imported; no camchain phase.
- `system-deps` preset builds lack AprilGrid backend (parse OK, detect exit 4).

---

## 9. Signoff conclusion

**Target-config Phase 1 is signed off** for monocular camera intrinsics workflows:

1. **AprilGrid** and **checkerboard** Kalibr YAML configs are parsed and wired to `detect-targets-debug`.
2. The validated end-to-end workflow is:
   **`--target-config` detect → `select-target-observations` → `camera-calibrate`**.
3. Real EuRoC validation covers:
   - AprilGrid: `cam_april/cam0`, `cam_april/cam1`, `imu_april/cam0`.
   - Checkerboard: `cam_checkerboard/cam0`.
4. Target-config paths match manual-flag geometry on validated streams (byte-identical
   observations for checkerboard on M6b2 host; byte-identical calibration for AprilGrid M5ax).
5. Remaining work is **workflow polish and coverage** (warnings fixture, GUI review,
   image-size defaults), not basic target-config functionality.

---

## 10. Suggested next waves

| Priority | Wave | Rationale |
|----------|------|-----------|
| **A** | **M6c1** — dedicated `passed_with_warnings` fixture | Checkerboard target-config calibrate returns warnings; direct artifact/report coverage |
| **B** | **M6d1** — native GUI target observation review | Visual review of AprilGrid/checkerboard observations and residuals |
| **C** | ~~**M6e1** — `camera-calibrate` image-size defaults from EuRoC `sensor.yaml`~~ | **Done** — `--camera-config` reads `resolution: [w, h]` from EuRoC/Kalibr `sensor.yaml` |
| **D** | ~~**M6e2** — real EuRoC camera-config smoke~~ | **Done** — byte-identical results to explicit dims on `cam_april` and `cam_checkerboard`; see [`euroc_m6e2_camera_config_smoke.md`](runs/euroc_m6e2_camera_config_smoke.md) |
| **E** | ~~**M6f1** — calibration pipeline Phase 1 consolidation~~ | **Done** — see [`camera_calibration_phase1_consolidation.md`](camera_calibration_phase1_consolidation.md) |
