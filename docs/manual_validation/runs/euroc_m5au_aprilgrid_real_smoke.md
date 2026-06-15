# EuRoC AprilGrid real-data smoke — M5au

| Field | Value |
|-------|-------|
| Date | 2026-06-15 |
| Branch | `wave/phase1-m5au-euroc-aprilgrid-real-smoke` |
| Base commit | `662ab7b` (`wave/phase1-m5at-aprilgrid-detector-backend`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5au` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |

> **Resolved in M5av; formal signoff in M5aw.** The calibration failures recorded
> below were caused by the AprilGrid corner-ordering map. After the M5av identity
> fix, all evaluated streams pass with RMS ≈ 0.75 px. See
> [M5av corner-ordering fix](euroc_m5av_aprilgrid_corner_ordering_fix.md) and
> [M5aw calibration review](euroc_m5aw_aprilgrid_calibration_review.md).

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed. This note
records **actual command results** on real EuRoC AprilGrid sequences using the
`apriltag_aprilgrid` backend from M5at.

Related: [AprilGrid detector design](../../aprilgrid_detector_design.md),
[EuRoC compatibility review](../euroc_calibration_dataset_review.md),
[EuRoC adapter design](../../euroc_dataset_adapter_design.md).

---

## 1. Build configuration

```bash
export VCPKG_ROOT=/home/point001/lemongrass/vcpkg
export CC=gcc-9 CXX=g++-9
cmake --preset headless-ci
cmake --build --preset headless-ci -j$(nproc)
```

| Setting | Value |
|---------|-------|
| Preset | `headless-ci` (Release, `-Werror`) |
| `MSCAL_WITH_APRILGRID` | **ON** |
| vcpkg feature | `aprilgrid` → AprilRobotics `apriltag` 3.4.5 |
| Backend | `apriltag_aprilgrid` registered in CLI |
| Pre-smoke tests | **50/50** passed (`ctest --preset headless-ci`) |

---

## 2. AprilGrid target config (manual CLI flags)

From `cam_april/april_6x6.yaml` and `imu_april/april_6x6.yaml` (Kalibr format; transcribed manually):

| Field | Kalibr YAML | mscal CLI flag | Value |
|-------|-------------|----------------|-------|
| `target_type` | `aprilgrid` | `--target` | `aprilgrid` |
| `tagRows` | 6 | `--aprilgrid-tag-rows` | 6 |
| `tagCols` | 6 | `--aprilgrid-tag-cols` | 6 |
| `tagSize` | 0.088 m | `--aprilgrid-tag-size` | 0.088 |
| `tagSpacing` | 0.3 | `--aprilgrid-tag-spacing` | 0.3 |
| family | (default) | `--aprilgrid-family` | `tag36h11` |
| detector | — | `--detector` | `apriltag_aprilgrid` |

Image size for calibration: **752×480** (from `sensor.yaml` `resolution`).

---

## 3. Dataset structure

| Stream | Images on disk | `data.csv` rows | Notes |
|--------|---------------:|----------------:|-------|
| `cam_april/mav0/cam0` | 1450 | 1450 | Full stereo April sequence |
| `cam_april/mav0/cam1` | 1449 | 1449 | 1 fewer image than cam0 |
| `imu_april/mav0/cam0` | 1439 | 1439 | IMU-focused April sequence |
| `imu_april/mav0/cam1` | **0** | present | **Dataset gap** — CSV references PNGs not on disk |

---

## 4. Camera inspect (`euroc_camera`)

```bash
mscal-cli inspect-dataset --images <stream> --image-format euroc_camera \
  --sensor-id <cam0|cam1> --out $OUT_ROOT/<name>_inspect
```

| Sequence | Stream | Exit | Frames | Duration (s) | Rate (Hz) | Warnings |
|----------|--------|-----:|-------:|-------------:|----------:|---------:|
| cam_april | cam0 | **0** | 1450 | 72.45 | 20.00 | 0 |
| cam_april | cam1 | **0** | 1449 | 72.40 | 20.00 | 0 |
| imu_april | cam0 | **0** | 1439 | 71.90 | 20.00 | 0 |
| imu_april | cam1 | **2** | — | — | — | missing image for first CSV row |

Timestamps: **real ns** from `data.csv` (`timestamps_provided: yes`). No adapter warnings on the three working streams.

---

## 5. AprilGrid detection (`apriltag_aprilgrid`)

Full-sequence detection (no frame limiting; 20 min timeout not reached):

```bash
mscal-cli detect-targets-debug \
  --images <stream> --image-format euroc_camera --sensor-id <id> \
  --target aprilgrid --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 --detector apriltag_aprilgrid \
  --out $OUT_ROOT/<name>_detection
```

| Sequence | Stream | Exit | Runtime | Frames | Success | Failed | Yield | Tags/view (med) | Tags/view (max) | Total corners | Frame index range |
|----------|--------|-----:|--------:|-------:|--------:|-------:|------:|----------------:|----------------:|--------------:|-------------------|
| cam_april | cam0 | **0** | 27 s | 1450 | 378 | 1072 | 26.1% | 5 | 16 | 8420 | 454–1263 |
| cam_april | cam1 | **0** | 28 s | 1449 | 422 | 1027 | 29.1% | 5 | 16 | 9464 | 449–1261 |
| imu_april | cam0 | **0** | 21 s | 1439 | 1376 | 63 | **95.6%** | 9 | 24 | 51876 | 0–1438 |
| imu_april | cam1 | — | — | — | — | — | — | — | — | — | inspect failed; not run |

**Detection yield interpretation:**

- **imu_april cam0:** High yield (~96%). Failures are mostly `detected 0 tag(s)` on 63 frames at sequence boundaries.
- **cam_april cam0/cam1:** Low yield (~26–29%). The stereo calibration trajectory spends long segments with the AprilGrid out of view; successful frames cluster in the middle of the sequence (frame indices ~450–1260). Median **5 tags** per successful view (partial grid visibility).
- **Primary failure mode:** `detected 0 tag(s) < min_detected_tags 1` (no tags decoded). No `rejection_reasons` for out-of-grid tag ids on successful streams.

`target_observations.yaml` and `artifacts.yaml` produced for all three detection runs.

---

## 6. `target_observations` validation

Automated checks on detection outputs:

| Check | cam_april cam0 | cam_april cam1 | imu_april cam0 |
|-------|:--------------:|:--------------:|:--------------:|
| `schema: mscal.target_observations.v1` | pass | pass | pass |
| `target_type: aprilgrid` | pass | pass | pass |
| `aprilgrid_tag_rows/cols = 6` | pass | pass | pass |
| `aprilgrid_tag_size_m ≈ 0.088` | pass | pass | pass |
| `aprilgrid_tag_spacing ≈ 0.3` | pass | pass | pass |
| `timestamp_ns` int64-safe | pass | pass | pass |
| corner `id` in `[0, 144)` | pass | pass | pass |
| no duplicate ids per view | pass | pass | pass |
| partial views allowed | yes | yes | yes |
| `artifacts.yaml` indexes observations | pass | pass | pass |

**Conclusion:** Detector mapping and YAML writer behave correctly on real data. No schema or ID-mapping bugs observed.

---

## 7. Camera calibration (`camera-calibrate`)

Pipeline: `select-target-observations` (uniform, 100 views) → `camera-calibrate` (default profile).

```bash
mscal-cli select-target-observations \
  --observations <detection>/target_observations.yaml \
  --out <selected100> --strategy uniform_by_observation_order --max-views 100

mscal-cli camera-calibrate \
  --observations <selected100>/target_observations.yaml \
  --image-width 752 --image-height 480 \
  --sensor-id <id> --solver opencv_pinhole --camera-model pinhole \
  --profile default --out <calibration>
```

| Sequence | Stream | Select exit | Views | Cal exit | Runtime | Quality | fx | fy | cx | cy | RMS (px) | Reproj max (px) |
|----------|--------|------------:|------:|---------:|--------:|---------|---:|---:|---:|---:|---------:|----------------:|
| cam_april | cam0 | 0 | 100 / 378 | **3** | 142 s | **failed** | 431.5 | 376.3 | 408.8 | 161.1 | 44.91 | 96099.8 |
| cam_april | cam1 | 0 | 100 / 422 | **3** | 139 s | **failed** | 339.2 | 351.9 | 428.4 | 240.4 | 43.97 | 4682104.0 |
| imu_april | cam0 | 0 | 100 / 1376 | **3** | 141 s | **failed** | 169.0 | 143.0 | 360.4 | 281.5 | 34.37 | 415.3 |

**Reference (checkerboard on same hardware, M5ao uniform100):** cam0 fx/fy ≈ **461 / 460**, RMS ≈ **0.56 px**, quality `passed_with_warnings`.

All three AprilGrid calibrations:

- Solver completes (`success: true` in `result.yaml`).
- Exit code **3** (quality gate failure).
- Six output files + `artifacts.yaml` present and indexed.
- RMS 34–45 px vs profile limit 2 px; 90–94% of corners exceed severe residual threshold.
- Recovered intrinsics are **not credible** compared to checkerboard reference on the same camera body.

---

## 8. Failure classification

| Symptom | Classification | Notes |
|---------|----------------|-------|
| imu_april cam1 inspect exit 2 | **Dataset gap** | 0 images; pre-existing (M5am) |
| cam_april low detection yield (~27%) | **Dataset / trajectory** | Board out of view for ~74% of stereo calibration motion |
| imu_april cam0 high detection yield (~96%) | **Detector works** | Real tags decoded on IMU-focused sequence |
| YAML / ID validation passes | **Not a mapping bug** | Schema, range, duplicates all clean |
| Calibration RMS 34–45 px, quality failed | **Poor observation quality for solve** | Likely corner-ordering errors on rotated partial views + sparse tag coverage |
| Synthetic M5as AprilGrid calibrate passes | **Not solver / target-model bug** | Pipeline works on clean synthetic data |
| Intrinsics far from checkerboard reference | **Not acceptable signoff** | fx/fy off by 2–3× on imu_april cam0 |

**Primary blocker for real AprilGrid calibration signoff:** detector observation quality on rotated/partial real views — specifically the geometric TL/TR/BR/BL corner reclassification (M5at) likely mis-orders corners when tag rotation exceeds ~45°. Secondary factor: sparse partial views in `cam_april` (median 5 tags).

**Not the cause:** dataset adapter, timestamp parsing, target_config fields, YAML schema, or OpenCV solver availability.

---

## 9. Artifact validation

| Stage | Expected files | Status |
|-------|------------------|--------|
| Detection | `target_detection_summary.yaml`, `target_observations.yaml`, `artifacts.yaml` | **3/3** for each working stream |
| Selection | `target_observations.yaml`, `selection_report.yaml`, `artifacts.yaml` | **3/3** for each calibration attempt |
| Calibration | `result.yaml`, `quality.yaml`, `reprojection_report.yaml`, `reprojection_residuals.yaml`, `calibration_report.md`, `artifacts.yaml` | **6/6** for each calibration attempt |

---

## 10. Conclusions

1. **`apriltag_aprilgrid` detects real EuRoC AprilGrid tags** — confirmed on three camera streams (1450, 1449, 1439 frames).
2. **Detection yield is sequence-dependent:** `imu_april` cam0 ~96% success; `cam_april` stereo streams ~27% (motion log with long no-board segments).
3. **`target_observations.yaml` from real detections is schema-valid** and consumable by `camera-calibrate`.
4. **`camera-calibrate` runs end-to-end on real AprilGrid detections** but **quality fails** on all tested streams (RMS 34–45 px). Real AprilGrid intrinsic signoff is **not** achieved.
5. **Root cause is observation quality**, not missing backend/model: synthetic AprilGrid calibration still passes (M5as); checkerboard on same hardware passes (M5ao).
6. **Recommended next wave:** `wave/phase1-m5av-aprilgrid-detection-polish` — robust corner ordering (homography-based or apriltag-native order mapping), optional subpixel refinement, and/or view-quality filtering before calibration. Alternative: `wave/phase1-m5av-aprilgrid-target-config-parser` for Kalibr YAML import (does not fix calibration quality alone).

---

## 11. Caveats

- No Kalibr `april_6x6.yaml` auto-import (manual CLI flags only).
- No frame filtering or coverage scoring in `detect-targets-debug`.
- No GUI AprilGrid overlay.
- No stereo or IMU-camera calibration.
- No ROS bag loading.
- Corner ordering assumes rotation < 45° (M5at limitation); real EuRoC views likely exceed this.
- `cam_april` successful frames are a contiguous mid-sequence band — uniform100 selection may not represent full motion diversity.

---

## 12. Commands reference

Inspect + detect + calibrate for `imu_april` cam0 (best yield):

```bash
OUT_ROOT=/tmp/mscal_euroc_review/m5au
DATASET_ROOT=/home/point001/lemongrass/datasets/mscal/calibration_datasets
CLI=build/headless-ci/apps/mscal_cli/mscal-cli

$CLI inspect-dataset --images $DATASET_ROOT/imu_april/mav0/cam0 \
  --image-format euroc_camera --sensor-id cam0 --out $OUT_ROOT/imu_april_cam0_inspect

$CLI detect-targets-debug --images $DATASET_ROOT/imu_april/mav0/cam0 \
  --image-format euroc_camera --sensor-id cam0 --target aprilgrid \
  --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 --detector apriltag_aprilgrid \
  --out $OUT_ROOT/imu_april_cam0_detection

$CLI select-target-observations \
  --observations $OUT_ROOT/imu_april_cam0_detection/target_observations.yaml \
  --out $OUT_ROOT/imu_april_cam0_selected100 \
  --strategy uniform_by_observation_order --max-views 100

$CLI camera-calibrate \
  --observations $OUT_ROOT/imu_april_cam0_selected100/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out $OUT_ROOT/imu_april_cam0_calibration_selected100
```
