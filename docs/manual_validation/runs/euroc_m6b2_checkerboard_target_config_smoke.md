# EuRoC checkerboard target-config smoke — M6b2

| Field | Value |
|-------|-------|
| Date | 2026-06-16 |
| Branch | `wave/phase1-m6b2-checkerboard-target-config-real-smoke` |
| Base commit | `8c9d402` (`wave/phase1-m6b1-checkerboard-target-config-parser`) |
| Dataset root (documented) | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Dataset root (this run) | `/home/lemongrass/datasets/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m6b2` |
| CLI | `build/system-deps/apps/mscal_cli/mscal-cli` |

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed.
This note records real-data smoke validating the checkerboard `--target-config`
workflow end-to-end: inspect → detect → select → calibrate.

Related: [M5am real smoke](euroc_m5am_real_dataset_smoke.md),
[M5ao calibration review](euroc_m5ao_checkerboard_calibration_review.md),
[M5aq selector smoke](euroc_m5aq_selector_cli_smoke.md),
[M5ax AprilGrid target-config smoke](euroc_m5ax_aprilgrid_target_config_smoke.md),
[Checkerboard target-config parser (M6b1)](../../target_detection_layer.md).
Phase 1 signoff (M6b3): [target-config signoff](../target_config_phase1_signoff.md).

---

## 1. Target-config source

The EuRoC `cam_checkerboard` bundle ships a Kalibr-style checkerboard YAML at
sequence root:

**Path:** `cam_checkerboard/checkerboard_7x6.yaml`

```yaml
target_type: 'checkerboard' #gridtype
targetCols: 6               #number of internal chessboard corners
targetRows: 7               #number of internal chessboard corners
rowSpacingMeters: 0.06      #size of one chessboard square [m]
colSpacingMeters: 0.06      #size of one chessboard square [m]
```

| Parsed field | Value |
|--------------|------:|
| `target_type` | `checkerboard` |
| Inner rows / cols | 7 / 6 |
| Square spacing | 0.06 m (from equal row/col spacing) |
| Matches M5am manual flags | yes (`--checkerboard-rows 7 --checkerboard-cols 6 --square-size 0.06`) |

No temporary `/tmp` config was required on this host.

---

## 2. Camera inspect (`euroc_camera`)

```bash
mscal-cli inspect-dataset \
  --images "$DATASET_ROOT/cam_checkerboard/mav0/cam0" \
  --image-format euroc_camera \
  --sensor-id cam0 \
  --out "$OUT_ROOT/cam_checkerboard_cam0_inspect"
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Frames | **2376** |
| Duration (s) | 118.75 |
| Rate (Hz) | ~20.0 |
| Warnings | 0 |

Matches M5am cam_checkerboard cam0 inspect.

---

## 3. Detection (`detect-targets-debug --target-config`)

```bash
mscal-cli detect-targets-debug \
  --images "$DATASET_ROOT/cam_checkerboard/mav0/cam0" \
  --image-format euroc_camera \
  --sensor-id cam0 \
  --target-config "$DATASET_ROOT/cam_checkerboard/checkerboard_7x6.yaml" \
  --checkerboard-profile robust \
  --out "$OUT_ROOT/cam_checkerboard_cam0_detection_target_config"
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Runtime (s) | **107** |
| Frames processed | 2376 |
| Successful | **1727** (72.7%) |
| Failed | 649 |
| `target_type` in output | `checkerboard` |
| `target_config` in output | rows 7, cols 6, square 0.06 m |
| `target_observations.yaml` | present (1727 views) |
| `artifacts.yaml` | indexes `target_detection_summary`, `target_observations` |

**vs M5am manual flags (same host, this run):**

| Path | Successful frames |
|------|------------------:|
| `--target-config` (M6b2) | **1727** |
| Manual flags (M5am equivalent) | **1727** |

`diff` of the two `target_observations.yaml` files: **identical** (byte-for-byte).

**vs M5am documented count (point001 host):** M5am reported **1735** / 2376.
This host reports **1727** / 2376 (8 fewer successes). Both manual and
target-config paths agree on this host; the delta is likely dataset copy or
environment variance, not target-config parsing.

---

## 4. `target_observations.yaml` validation

| Check | Result |
|-------|--------|
| `schema` | `mscal.target_observations.v1` |
| `target_type` | `checkerboard` |
| `sensor_id` | `camera:cam0` |
| `target_config` | `checkerboard_rows: 7`, `checkerboard_cols: 6`, `square_size: 0.06` |
| Corners per view | 42 (7×6) |
| Duplicate corner IDs per view | **0** |
| `timestamp_ns` | present (int64-scale EuRoC nanoseconds) |
| `artifacts.yaml` indexes observations | yes |

---

## 5. View selection (`select-target-observations`)

```bash
mscal-cli select-target-observations \
  --observations "$OUT_ROOT/.../target_observations.yaml" \
  --out "$OUT_ROOT/cam_checkerboard_cam0_selected100" \
  --strategy uniform_by_observation_order \
  --max-views 100
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Input views | 1727 |
| Selected views | **100** |
| `selection_report.yaml` | valid |
| `artifacts.yaml` | indexes selection report + observations |

---

## 6. Calibration (`camera-calibrate`, uniform 100)

```bash
mscal-cli camera-calibrate \
  --observations "$OUT_ROOT/.../selected100/target_observations.yaml" \
  --image-width 752 --image-height 480 \
  --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out "$OUT_ROOT/cam_checkerboard_cam0_calibration_target_config_selected100"
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Runtime (s) | **115** |
| Quality status | **passed_with_warnings** |
| fx / fy | 461.44 / 460.01 |
| cx / cy | 361.81 / 247.88 |
| RMS reprojection (px) | **0.550** |
| Residual max (px) | 9.30 |
| Severe residual fraction | 0 |
| Artifacts | all six production files + `artifacts.yaml` indexed |

Warnings: `residual_max_error_px` > 5 px (default profile warning); same class
as M5ao subset runs.

---

## 7. Comparison with M5ao / M5aq manual-flags reference

M5ao `uniform100` used M5am detection (1735 views) on the point001 host:

| Metric | M5ao (manual flags) | M6b2 (`--target-config`) |
|--------|--------------------:|---------------------------:|
| Detection successful | 1735 / 2376 | 1727 / 2376 (this host) |
| Selected views | 100 | 100 |
| Calibration exit / quality | 0 / passed_with_warnings | **0 / passed_with_warnings** |
| fx / fy | 461.20 / 459.73 | **461.44 / 460.01** |
| RMS (px) | 0.562 | **0.550** |

On this host, target-config detection is **byte-identical** to manual flags.
Calibration intrinsics and RMS are within ~0.3% of the M5ao reference despite
the 8-frame detection count difference vs the older point001 run.

---

## 8. Conclusions

| Question | Answer |
|----------|--------|
| Can `detect-targets-debug` use `--target-config` on EuRoC checkerboard? | **Yes** |
| Does output match manual flags? | **Yes** — identical `target_observations.yaml` on this host |
| Can observations be selected and calibrated? | **Yes** — full pipeline exit 0 |
| Is calibration close to M5ao reference? | **Yes** — fx/fy ~461/460, RMS ~0.55 px, `passed_with_warnings` |
| Workflow aligned with AprilGrid target-config? | **Yes** — same `--target-config` → detect → select → calibrate pattern as [M5ax](euroc_m5ax_aprilgrid_target_config_smoke.md) |

**Production code changes:** none required for this smoke.

---

## 9. Known limitations

- `--checkerboard-profile robust` is still passed explicitly; not part of the YAML config.
- Full 1727-view calibration remains impractical (~45 min+); use `select-target-observations`.
- Detection yield may differ slightly by host/dataset copy (1727 vs documented 1735).
- `cam_checkerboard` cam1 still has missing-image dataset gaps (M5am); not exercised here.
- Non-square checkerboard spacing (`rowSpacingMeters ≠ colSpacingMeters`) is rejected by design.

---

## 10. Suggested follow-up

- **M6b3** — target-config phase-1 signoff (AprilGrid + checkerboard workflows).
- **M6c1** — dedicated `passed_with_warnings` fixture for artifact/report coverage.
