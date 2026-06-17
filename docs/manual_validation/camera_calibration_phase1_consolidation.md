# Camera calibration pipeline Phase 1 consolidation

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6f1-calibration-pipeline-phase1-consolidation` |
| Base commit | `f8f640d` (`wave/phase1-m6e2-euroc-camera-config-real-smoke`) |
| Status | **Phase 1 signoff** — monocular camera intrinsics workflow is usable |

Related wave notes:
[Target-config signoff](target_config_phase1_signoff.md),
[AprilGrid M5ax](runs/euroc_m5ax_aprilgrid_target_config_smoke.md),
[AprilGrid calibration M5aw](runs/euroc_m5aw_aprilgrid_calibration_review.md),
[Checkerboard M6b2](runs/euroc_m6b2_checkerboard_target_config_smoke.md),
[Camera-config M6e2](runs/euroc_m6e2_camera_config_smoke.md),
[GUI observation review M6d1](runs/m6d1_native_gui_target_observation_review.md),
[GUI AprilGrid overlay M6d2](runs/m6d2_native_gui_aprilgrid_overlay_polish.md),
[GUI quality widgets M6d3](runs/m6d3_native_gui_quality_summary_widgets.md),
[camera intrinsics layer](../camera_intrinsics_layer.md),
[target detection layer](../target_detection_layer.md),
[native GUI workbench](../native_gui_workbench.md),
[**Phase 1 release note (M6f2)**](camera_calibration_phase1_release_note.md).

---

## 1. Scope

Phase 1 covers the **monocular camera intrinsics calibration workflow**:

- image folder / EuRoC camera loading (`image_folder`, `euroc_camera`)
- target detection (`detect-targets-debug`)
- Kalibr-style **target-config** YAML (AprilGrid and checkerboard)
- `target_observations.yaml` (`mscal.target_observations.v1`)
- observation selection (`select-target-observations`)
- camera calibration (`camera-calibrate`)
- quality/report artifacts (`quality.yaml`, `calibration_report.md`, residuals)
- EuRoC/Kalibr **camera-config** (`sensor.yaml` image size via `--camera-config`)
- native GUI review (observations, residuals, quality widgets)

### Explicitly out of scope

- stereo / multi-camera calibration
- IMU-camera extrinsic calibration
- LiDAR-camera calibration
- ROS bag ingestion
- solver priors from `sensor.yaml` intrinsics, distortion, or `T_BS`
- full visual-inertial calibration
- production-grade GUI runtime validation on every host / CI preset

---

## 2. Recommended workflow

Use **target-config detect → select 100 views → camera-calibrate with camera-config →
inspect artifacts / native GUI**.

### AprilGrid (EuRoC example)

```bash
mscal-cli detect-targets-debug \
  --images <DATASET_ROOT>/cam_april/mav0/cam0 \
  --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config <DATASET_ROOT>/cam_april/april_6x6.yaml \
  --out <detect_out>

mscal-cli select-target-observations \
  --observations <detect_out>/target_observations.yaml \
  --out <selected_out> \
  --strategy uniform_by_observation_order \
  --max-views 100

mscal-cli camera-calibrate \
  --observations <selected_out>/target_observations.yaml \
  --camera-config <DATASET_ROOT>/cam_april/mav0/cam0/sensor.yaml \
  --sensor-id cam0 \
  --solver opencv_pinhole \
  --camera-model pinhole \
  --profile default \
  --out <calib_out>
```

### Checkerboard (EuRoC example)

```bash
mscal-cli detect-targets-debug \
  --images <DATASET_ROOT>/cam_checkerboard/mav0/cam0 \
  --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config <DATASET_ROOT>/cam_checkerboard/checkerboard_7x6.yaml \
  --checkerboard-profile robust \
  --out <detect_out>

mscal-cli select-target-observations \
  --observations <detect_out>/target_observations.yaml \
  --out <selected_out> \
  --strategy uniform_by_observation_order \
  --max-views 100

mscal-cli camera-calibrate \
  --observations <selected_out>/target_observations.yaml \
  --camera-config <DATASET_ROOT>/cam_checkerboard/mav0/cam0/sensor.yaml \
  --sensor-id cam0 \
  --solver opencv_pinhole \
  --camera-model pinhole \
  --profile default \
  --out <calib_out>
```

**Notes:**

- `--image-width` / `--image-height` remain supported as an alternative to `--camera-config`.
- `--camera-config` reads only `resolution: [width, height]` from EuRoC/Kalibr `sensor.yaml`.
- Checkerboard **profile** (`default` / `robust`) remains a CLI-only flag (`--checkerboard-profile`).

---

## 3. Input contracts

### Image source

| Format | CLI flag | Notes |
|--------|----------|-------|
| `image_folder` | `--image-format image_folder` | Generic directory of images |
| `euroc_camera` | `--image-format euroc_camera` | EuRoC `mav0/camN/data/` + `data.csv` |

### Target-config YAML

**AprilGrid** (Kalibr-style):

| YAML field | Notes |
|------------|-------|
| `target_type` / `targetType` | `aprilgrid` |
| `tagRows`, `tagCols` | grid dimensions |
| `tagSize` | tag edge length (metres) |
| `tagSpacing` | unitless spacing ratio |
| `tagFamily` | default `tag36h11` |

**Checkerboard** (Kalibr-style):

| YAML field | Notes |
|------------|-------|
| `target_type` / `targetType` | `checkerboard` |
| `targetRows`, `targetCols` | inner corner counts |
| `rowSpacingMeters`, `colSpacingMeters` | must match for square boards |
| `squareSizeMeters` | alternative single-field form |

### Camera-config YAML

EuRoC / Kalibr `sensor.yaml`:

```yaml
resolution: [width, height]
```

**Consumed in Phase 1:** `resolution` only.

**Not consumed:** `intrinsics`, `distortion_coefficients`, `T_BS`, `camera_model`,
`distortion_model`, `rate_hz`, and all other fields.

---

## 4. Output artifact contract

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
| `quality.yaml` | Quality gates + `quality_summary` + `gate_results` |
| `reprojection_report.yaml` | Compact reprojection diagnostics |
| `reprojection_residuals.yaml` | Per-corner residuals |
| `calibration_report.md` | Human-readable summary |
| `artifacts.yaml` | Indexes all files written this run |

**Exit semantics:**

- Exit **0** (`passed` or `passed_with_warnings`) or **3** (quality failed after solve):
  full six-file calibration set written and indexed.
- Exit **2** (dataset/input before solve): **no** solver artifacts or `artifacts.yaml`.

---

## 5. camera-calibrate exit-code and diagnostic contract

| Code | Meaning |
|------|---------|
| 0 | Calibration succeeded; quality `passed` or `passed_with_warnings` |
| 1 | Argument misuse (missing dimensions, profile error, dimension/config mismatch) |
| 2 | Dataset/input error, `--camera-config` read failure, artifact write failure |
| 3 | Quality gate failure after solving |
| 4 | Backend unavailable |
| 5 | Internal/unexpected failure |

**Diagnostic phases** (stderr/stdout labels):

| Phase | Typical exit |
|-------|--------------|
| `(arguments)` | 1 |
| `(dataset)` | 2 |
| `(validation)` | 2 |
| `(solver)` | 3 or 4 |
| `(artifacts)` | 2 |
| `(quality)` | 3 |
| `(done)` | 0 |

---

## 6. Quality and report behavior

- `quality.yaml` includes structured `quality_summary` and `gate_results` (M6a2).
- `calibration_report.md` includes human-readable quality gate decisions.
- `passed_with_warnings` returns exit **0** (not a failure).
- Failed quality gates return exit **3** with full artifact set written.
- M6c1 adds direct E2E coverage for the `residual_max_error_px` warning path
  (synthetic +8 px outlier → `passed_with_warnings`, exit 0, full artifacts).
- Native GUI (M6d3) displays structured `quality_summary` and `gate_results` tables.

---

## 7. Native GUI status

Summary of M6d1–M6d3:

| Capability | Status |
|------------|--------|
| Load `target_observations.yaml` (checkerboard + AprilGrid) | **Yes** (M6d1) |
| Load `reprojection_residuals.yaml`; autoload from `artifacts.yaml` | **Yes** (M6d1) |
| `calibration_report.md` plain-text preview | **Yes** (unchanged) |
| AprilGrid overlay labels: `t<tag_id> r<row>c<col> <TL\|TR\|BR\|BL>` | **Yes** (M6d2) |
| Checkerboard overlay: numeric corner IDs | **Yes** (unchanged) |
| Structured `quality_summary` / `gate_results` widgets | **Yes** (M6d3) |

Desktop runtime validation depends on `desktop-dev` / GUI build preset (`MSCAL_WITH_GUI=ON`).
Headless `system-deps` CI validates loaders and docs via E2E tests; visual overlay
behavior may not be exercised on every host.

---

## 8. Real-data validation matrix

| Area | Dataset / case | Result | Reference |
|------|----------------|--------|-----------|
| AprilGrid target-config | cam_april/cam0 | usable, **passed** | M5ax / M6b3 |
| AprilGrid target-config | cam_april/cam1 | usable, **passed** | M5aw / M6b3 |
| AprilGrid target-config | imu_april/cam0 | usable, **passed** | M5aw / M6b3 |
| AprilGrid target-config | imu_april/cam1 | dataset gap (0 images) | M6b3 |
| Checkerboard target-config | cam_checkerboard/cam0 | usable, **passed_with_warnings** | M6b2 |
| Camera-config sensor.yaml | cam_april/cam0 | byte-identical to explicit dimensions | M6e2 |
| Camera-config sensor.yaml | cam_checkerboard/cam0 | byte-identical to explicit dimensions | M6e2 |
| Warning artifact path | synthetic +8 px outlier | `passed_with_warnings`, exit 0, full artifacts | M6c1 |
| GUI observation review | checkerboard + AprilGrid synthetic | loader compatible | M6d1 |
| GUI AprilGrid labels | synthetic AprilGrid | tag-aware label source/test coverage | M6d2 |
| GUI quality widgets | `quality_summary` / `gate_results` fixtures | structured display source/test coverage | M6d3 |

---

## 9. Reference numeric results

### AprilGrid — cam_april/cam0 (M6e2 host, uniform 100, default profile)

| Metric | Value |
|--------|------:|
| Detection | 378 / 1450 |
| fx / fy | 456.12 / 454.34 |
| RMS (px) | 0.749 |
| Quality | **passed** |
| Image size | 752×480 |

### Checkerboard — cam_checkerboard/cam0 (M6e2 host, uniform 100, robust profile)

| Metric | Value |
|--------|------:|
| Detection | 1735 / 2376 |
| fx / fy | 461.20 / 459.73 |
| RMS (px) | 0.562 |
| Quality | **passed_with_warnings** |
| Image size | 752×480 |

**Host variance:** M6b2 reported 1727 detections on one host; M6e2 reported 1735 on
another. Manual-flag and target-config paths agree within host; small cross-host
detection count differences do not affect usability.

---

## 10. Known limitations

- No stereo calibration.
- No IMU-camera calibration.
- No ROS bag pipeline.
- No image-file resolution inference (must supply dimensions or `--camera-config`).
- `sensor.yaml` intrinsics, distortion, and extrinsics (`T_BS`) are not used as solver priors.
- Checkerboard profile remains CLI-only (`--checkerboard-profile`).
- AprilGrid supports **tag36h11** only in Phase 1.
- Full-sequence calibration remains slow; **select 100 views** is recommended.
- EuRoC `cam1` gaps for some datasets (`imu_april/cam1` has 0 images).
- GUI runtime validation depends on `desktop-dev` / GUI dependencies.
- `system-deps` preset may lack AprilGrid detector backend depending on build options
  (parse succeeds; detect may exit 4 if backend unavailable).
- ~~Example artifact bundles under `examples/artifacts/` may predate the current six-file output set.~~ **Fixed in M6d4** — `camera_checkerboard_synthetic/` and `camera_aprilgrid_synthetic/` are now committed with the full six-file set.
- Developer machines must satisfy the [environment baseline](../developer_environment.md)
  (CMake >= 3.23, system-deps validation). Do not downgrade `CMakePresets.json`.

---

## 11. Phase 1 signoff conclusion

**Phase 1 monocular camera intrinsics workflow is usable.**

The recommended end-to-end path is:

1. `detect-targets-debug --target-config …`
2. `select-target-observations --max-views 100`
3. `camera-calibrate --camera-config <sensor.yaml> …`
4. Inspect `artifacts.yaml`, `quality.yaml`, `reprojection_residuals.yaml`, and/or native GUI

Remaining work is **expansion and polish** (stereo, IMU-camera, ROS ingestion, example
bundle refresh), not basic pipeline viability.

---

## 12. Suggested Phase 2 / next waves

| Priority | Wave | Rationale |
|----------|------|-----------|
| **A** | ~~**M6d4** — refresh `examples/artifacts` camera bundles~~ | **Done** — `camera_checkerboard_synthetic/` and `camera_aprilgrid_synthetic/` committed with full six-file set; see [`m6d4_refresh_camera_example_bundles.md`](runs/m6d4_refresh_camera_example_bundles.md) |
| **B** | **M7a1** — stereo / multi-camera calibration design | Next calibration expansion |
| **C** | **M7b1** — IMU-camera calibration design | Extrinsic calibration path |
| **D** | **M7c1** — camera-config parser extension | Only if solver priors from `sensor.yaml` are needed |
| **E** | **M7d1** — ROS bag / dataset ingestion design | Broader dataset support |

**GUI direction (M6h0):** Current GUI is Phase 1 artifact review baseline. Planned
direction is a full calibration workflow workbench (data source selection → detection →
calibration run → result export). See
[`../native_gui_calibration_workflow_design.md`](../native_gui_calibration_workflow_design.md).
