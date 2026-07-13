# Camera calibration Phase 1 release note

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Based on | `wave/phase1-m6f2-phase1-release-readiness` |
| Status | **Camera CLI pipeline complete** — superseded in scope by the GUI release note |

> **Scope note (M6j11).** This note covers the camera **CLI** pipeline as of
> M6f2 and predates all native GUI work (M6g–M6j). Its camera content remains
> accurate, but it is **not** the current Phase 1 release note. For the
> consolidated Phase 1 scope, validation matrix, and integration strategy — Camera
> *and* IMU, GUI included — see
> [Phase 1 release note](phase1_gui_release_note.md).

---

## 1. Release scope

Phase 1 covers **monocular camera intrinsics calibration** end-to-end:

- Image loading: `image_folder` and `euroc_camera` adapters
- Target detection: checkerboard (`opencv_checkerboard`) and AprilGrid (`apriltag` backend)
- Target geometry: Kalibr-style **target-config** YAML (`--target-config`) for both
  checkerboard and AprilGrid targets
- Observation export: `target_observations.yaml` (`mscal.target_observations.v1`)
- Observation selection: `select-target-observations --max-views 100`
- Intrinsics solver: `opencv_pinhole` via `camera-calibrate`
- Image-size input: explicit `--image-width`/`--image-height`, or EuRoC/Kalibr
  **camera-config** YAML (`--camera-config <sensor.yaml>` reads `resolution: [w, h]`)
- Quality gate artifacts: `quality.yaml` with `quality_summary` and `gate_results`
- Human-readable report: `calibration_report.md`
- Native GUI review: target observation viewer, residual scatter panel, quality summary
  widgets, calibration report panel

### Explicitly out of scope

- Stereo / multi-camera calibration
- IMU-camera extrinsic calibration
- LiDAR-camera calibration
- ROS bag ingestion
- Solver priors from `sensor.yaml` intrinsics, distortion, or `T_BS`
- Full visual-inertial calibration
- Image-file resolution auto-detection (dimensions must be supplied explicitly or via
  `--camera-config`)

---

## 2. Recommended workflow

```bash
# 1. Detect targets using Kalibr YAML geometry
mscal-cli detect-targets-debug \
  --images <image_source> \
  --image-format <image_folder|euroc_camera|auto> \
  --sensor-id cam0 \
  --target-config <target_config.yaml> \
  [--checkerboard-profile default|robust] \
  --out <detect_out>

# 2. Subsample to ~100 views
mscal-cli select-target-observations \
  --observations <detect_out>/target_observations.yaml \
  --out <selected_out> \
  --strategy uniform_by_observation_order \
  --max-views 100

# 3. Calibrate using EuRoC sensor.yaml for image size
mscal-cli camera-calibrate \
  --observations <selected_out>/target_observations.yaml \
  --camera-config <dataset>/mav0/cam0/sensor.yaml \
  --sensor-id cam0 \
  --solver opencv_pinhole \
  --camera-model pinhole \
  --profile default \
  --out <calib_out>

# 4. Inspect artifacts
cat <calib_out>/quality.yaml
mscal-gui   # load <calib_out>/ in native workbench
```

Explicit `--image-width`/`--image-height` is supported and remains the fallback when no
`sensor.yaml` is available. If both are provided they must match the YAML `resolution`;
a mismatch exits 1 with `(arguments)`.

---

## 3. Validation status

| Capability | Result | Reference |
|------------|--------|-----------|
| Target-config YAML: AprilGrid | **signed off** — real EuRoC, 3 streams | [target_config_phase1_signoff.md](target_config_phase1_signoff.md) |
| Target-config YAML: checkerboard | **signed off** — real EuRoC, 1 stream | [target_config_phase1_signoff.md](target_config_phase1_signoff.md) |
| Camera-config `sensor.yaml` image size | **signed off** — byte-identical to explicit dims | [euroc_m6e2_camera_config_smoke.md](runs/euroc_m6e2_camera_config_smoke.md) |
| `passed_with_warnings` exit-0 path | **covered** — synthetic +8 px outlier, E2E | M6c1 |
| Quality gate failure: exit 3, full artifacts | **covered** — E2E | M6c1 / e2e_camera_calibrate |
| GUI observation review (checkerboard + AprilGrid) | **documented** | [m6d1_native_gui_target_observation_review.md](runs/m6d1_native_gui_target_observation_review.md) |
| GUI AprilGrid corner labels | **documented** | [m6d2_native_gui_aprilgrid_overlay_polish.md](runs/m6d2_native_gui_aprilgrid_overlay_polish.md) |
| GUI quality summary widgets | **documented** | [m6d3_native_gui_quality_summary_widgets.md](runs/m6d3_native_gui_quality_summary_widgets.md) |
| Example artifact bundles: full six-file set | **refreshed M6d4** | [m6d4_refresh_camera_example_bundles.md](runs/m6d4_refresh_camera_example_bundles.md) |
| Native GUI EuRoC demo baseline | **documented M6g1** | [m6g1_native_gui_euroc_demo_baseline.md](runs/m6g1_native_gui_euroc_demo_baseline.md) |
| Native GUI headless smoke | **validated M6g2** | [m6g2_native_gui_demo_polish.md](runs/m6g2_native_gui_demo_polish.md) |
| Native GUI report preview crash | **fixed M6g4** | [m6g4_fix_gui_report_preview_child_crash.md](runs/m6g4_fix_gui_report_preview_child_crash.md) |
| Developer environment baseline | **enforced M6env1** | [developer_environment.md](../developer_environment.md) |

---

## 4. Artifact contract

`camera-calibrate` writes exactly these six files under `--out` on all solver-run paths
(exit 0 / 3; not on exit 2 input errors):

| File | Schema / description |
|------|----------------------|
| `result.yaml` | `mscal.camera_intrinsics.v1` — intrinsics, distortion, solver summary |
| `quality.yaml` | `mscal.quality_report.v1` — gates, `quality_summary`, `gate_results` |
| `reprojection_report.yaml` | `mscal.camera_reprojection_report.v1` — compact per-view diagnostics |
| `reprojection_residuals.yaml` | `mscal.camera_reprojection_residuals.v1` — per-corner residuals |
| `calibration_report.md` | Human-readable summary with quality gate decisions |
| `artifacts.yaml` | `mscal.artifacts.v1` — indexes all five above files |

Exit-code summary:

| Code | Meaning | Artifacts written |
|------|---------|------------------|
| 0 | Quality `passed` or `passed_with_warnings` | Full six-file set |
| 1 | Argument misuse | None |
| 2 | Dataset / input / parse / write failure | None (before solve) |
| 3 | Quality gate failure | Full six-file set |
| 4 | Backend unavailable | None |
| 5 | Internal failure | None |

---

## 5. Committed example bundles

| Bundle | Source fixture | Six-file set | quality_summary |
|--------|---------------|-------------|-----------------|
| `examples/artifacts/camera_checkerboard_synthetic/` | `checkerboard_calibration_synthetic.yaml` | ✓ | ✓ |
| `examples/artifacts/camera_aprilgrid_synthetic/` | `aprilgrid_synthetic.yaml` | ✓ | ✓ |
| `examples/artifacts/camera_calibrate_minimal/` | Handcrafted (legacy, M5a) | ✓ (M6d4) | ✗ (by design) |

All committed examples:

- generated from committed synthetic fixtures — no real EuRoC data committed
- no `/tmp` or machine-specific paths
- `artifacts.yaml` indexes files by relative path
- suitable for GUI artifact loader, report preview, and quality widget demos

The `camera_calibrate_minimal` bundle omits `quality_summary` intentionally — the GUI
loader backward-compatibility test (`e2e_native_gui_quality_summary_widgets`) uses it
to verify the loader handles old-format bundles gracefully.

---

## 6. Environment baseline

The canonical developer setup guide is
[`docs/developer_environment.md`](../developer_environment.md).

- **CMake >= 3.23** required — do not downgrade `CMakePresets.json`
- `system-deps` preset is the minimum validation baseline (no vcpkg required)
- `desktop-dev` preset is required for GUI build and runtime testing
- `bash scripts/check_env.sh` verifies all required system libraries
- `bash scripts/build_and_test.sh system-deps` is the CI-equivalent gate

If `libcli11-dev` is missing, `build_and_test.sh` sets `MSCAL_BUILD_APPS=OFF` and skips
CLI smoke tests. Install `libcli11-dev` and reconfigure with `-DMSCAL_BUILD_APPS=ON` to
restore the full CLI test suite.

---

## 7. Merge readiness checklist

- [x] Working tree clean (verified M6f2)
- [x] Production code stable — no schema or CLI behavior changes in release-note wave
- [x] `system-deps` passes on compliant host — 58/58 (M6d4), 59/59 expected (M6f2 adds 1)
- [x] `camera-calibrate` exit-code contract documented
- [x] Six-file artifact contract documented and covered by E2E tests
- [x] Target-config real-data smoke documented (M6b3 / target_config_phase1_signoff.md)
- [x] Camera-config real-data smoke documented (M6e2 / euroc_m6e2_camera_config_smoke.md)
- [x] Native GUI compatibility documented (M6d1–M6d3 / camera_phase1_gui_signoff.md)
- [x] Example artifact bundles refreshed with full six-file sets (M6d4)
- [x] Developer environment baseline documented and enforced (M6env1)
- [x] Phase 1 release note present (this document, M6f2)

---

## 8. Known limitations

- No stereo calibration.
- No IMU-camera calibration.
- No LiDAR-camera calibration.
- No ROS bag ingestion.
- No image-file resolution auto-detection; must supply dimensions via `--camera-config`
  or explicit `--image-width`/`--image-height`.
- `sensor.yaml` intrinsics, distortion, and `T_BS` extrinsics are not imported as solver
  priors; Phase 1 reads `resolution` only.
- Checkerboard profile is CLI-only (`--checkerboard-profile default|robust`); not parsed
  from target-config YAML.
- AprilGrid supports **tag36h11** family only in Phase 1.
- Full-sequence calibration is slow (checkerboard 1700+ views, ≥45 min); use
  `select-target-observations --max-views 100`.
- `imu_april/cam1` in the reference EuRoC dataset has 0 images; that stream is blocked.
- Native GUI runtime testing requires `desktop-dev` build (`MSCAL_WITH_GUI=ON`); headless
  CI (`system-deps`) validates loaders and docs only.
- Example artifact residuals files are ~156–160 KB (full per-corner data from synthetic
  fixtures); not representative of real-world error magnitudes.
- `system-deps` AprilGrid backend unavailable without `libapriltag-dev`; `camera-calibrate`
  still works (it consumes `target_observations.yaml`, not the detector).

---

## 9. Suggested Phase 2 entry points

| Priority | Wave | Rationale |
|----------|------|-----------|
| **A** | **M7a1** — stereo / multi-camera calibration design | Natural next step after monocular |
| **B** | **M7b1** — IMU-camera extrinsic calibration design | Complete visual-inertial setup |
| **C** | **M7c1** — ROS bag / dataset ingestion design | Broader hardware support |
| **D** | **M7d1** — camera-config intrinsics/distortion as optional solver priors | Only if needed |
| **E** | **M7e1** — native GUI session workflow polish | Smooth end-to-end GUI UX |

**GUI workflow architecture (M6h0):** The native GUI direction has been clarified as a
calibration workflow workbench (not only artifact review). See
[`../native_gui_calibration_workflow_design.md`](../native_gui_calibration_workflow_design.md)
for proposed camera and IMU workflow stages, missing GUI models, and the M6h1–M6j1
implementation roadmap.
