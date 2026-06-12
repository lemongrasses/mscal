# EuRoC MAV real-data smoke — M5am

| Field | Value |
|-------|-------|
| Date | 2026-06-05 |
| Branch | `wave/phase1-m5am-euroc-real-dataset-smoke` |
| Base commit | `84337f4` (`wave/phase1-m5al-euroc-imu-adapter`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5am` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed. This note
records **actual command results** on the user EuRoC MAV calibration bundle after
`euroc_camera` (M5ak) and `euroc_imu` (M5al) adapters.

Related: [EuRoC compatibility review](../euroc_calibration_dataset_review.md),
[EuRoC adapter design](../../euroc_dataset_adapter_design.md).

---

## 1. Dataset presence

| Sequence | Target config | Notes |
|----------|---------------|-------|
| `cam_checkerboard` | `checkerboard_7x6.yaml` (7×6 inner, 0.06 m) | Full stereo + IMU |
| `cam_april` | `april_6x6.yaml` (AprilGrid) | Full stereo + IMU |
| `imu_april` | `april_6x6.yaml` | cam0 + empty cam1 images |

---

## 2. Commands run (summary)

All outputs under `$OUT_ROOT=/tmp/mscal_euroc_review/m5am`.

| Step | Command surface |
|------|-----------------|
| Camera inspect | `inspect-dataset --images …/mav0/cam0\|cam1 --image-format euroc_camera` |
| IMU inspect | `inspect-dataset --imu …/mav0/imu0 --imu-format euroc_imu` |
| Checkerboard detect | `detect-targets-debug` on `cam_checkerboard/mav0/cam0`, 7×6, 0.06 m, **robust** |
| Camera calibrate | `camera-calibrate` on detection `target_observations.yaml` (blocked — see §7) |
| April negative | `detect-targets-debug` on 10-frame `cam_april` subset with checkerboard params |
| IMU calibrate | `imu-calibrate --profile relaxed` on `cam_checkerboard/mav0/imu0` |

---

## 3. Camera inspect (`euroc_camera`)

| Sequence | Stream | Exit | Frames | Duration (s) | Rate (Hz) | Warnings | Classification |
|----------|--------|-----:|-------:|-------------:|----------:|----------|----------------|
| cam_checkerboard | cam0 | **0** | 2376 | 118.75 | ~20.0 | 0 | Adapter OK |
| cam_checkerboard | cam1 | **2** | — | — | — | — | **Dataset gap** — CSV references PNG missing on disk (first failure at `1403709066487836928.png`; ~929 rows without images per M5ai inventory) |
| cam_april | cam0 | **0** | 1450 | 72.45 | ~20.0 | 0 | Adapter OK |
| cam_april | cam1 | **0** | 1449 | 72.40 | ~20.0 | 0 | Adapter OK (1 fewer image than CSV rows; adapter accepts present files only) |
| imu_april | cam0 | **0** | 1439 | 71.90 | ~20.0 | 0 | Adapter OK |
| imu_april | cam1 | **2** | — | — | — | — | **Dataset gap** — `data.csv` present, **0** images in `data/` (M5ai) |

**Conclusion:** `euroc_camera` works on real EuRoC cam0 streams and on cam1 when CSV and images are consistent. Failures on `cam_checkerboard` cam1 and `imu_april` cam1 are **strict missing-image rejection** (adapter-by-design), not timestamp or sniff defects.

---

## 4. IMU inspect (`euroc_imu`)

| Sequence | Exit | Samples | Duration (s) | Rate (Hz) | Monotonic | Warnings |
|----------|-----:|--------:|-------------:|----------:|:---------:|---------:|
| cam_checkerboard | **0** | 23761 | 118.8 | ~200.0 | yes | 0 |
| cam_april | **0** | 14490 | 72.4 | ~200.0 | yes | 0 |
| imu_april | **0** | 14381 | 71.9 | ~200.0 | yes | 0 |

**Conclusion:** `euroc_imu` loads all three real `imu0/data.csv` streams with correct ~200 Hz timing.

---

## 5. Checkerboard detection (`cam_checkerboard` / cam0)

```bash
detect-targets-debug \
  --images …/cam_checkerboard/mav0/cam0 \
  --image-format euroc_camera \
  --checkerboard-rows 7 --checkerboard-cols 6 --square-size 0.06 \
  --checkerboard-profile robust \
  --out $OUT_ROOT/cam_checkerboard_cam0_detection
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Frames processed | 2376 |
| Successful | **1735** (73.0%) |
| Failed | 641 |
| Observations written | 1735 |
| Runtime | ~68 s (headless-ci host) |

**Notes:**

- Motion-style calibration log: many frames have no visible board (expected; matches M5ai mid-sequence subset behavior).
- **Robust** profile used; full-sequence **default** profile not re-run in M5am (time budget).
- CLI has **no frame filtering**; full sequence was processed.

Artifacts: `target_observations.yaml`, `target_detection_summary.yaml`, `artifacts.yaml` — paths verified under `/tmp`.

---

## 6. Camera calibration (`cam_checkerboard` / cam0)

```bash
camera-calibrate \
  --observations $OUT_ROOT/cam_checkerboard_cam0_detection/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id cam0 --profile default \
  --out $OUT_ROOT/cam_checkerboard_cam0_calibration
```

| Result | Detail |
|--------|--------|
| Exit | **2** |
| Error | `camera-calibrate (observations): timestamp_ns: yaml-cpp: error at line 15, column 19: bad conversion` |

**Root cause (existing reader, not EuRoC adapters):** EuRoC `euroc_camera` preserves true **nanosecond** timestamps (~1.4×10¹⁸) in `target_observations.yaml`. `target_observations_reader.cpp` parses `timestamp_ns` with **`require_int` (32-bit)**, which overflows for EuRoC-scale values.

**Impact (M5am):** End-to-end checkerboard **calibration was blocked** after successful detection until observations YAML load accepts int64 timestamps.

**Update (M5an):** Fixed in `wave/phase1-m5an-target-observations-int64-timestamp` — see [euroc_m5an_int64_timestamp_fix.md](euroc_m5an_int64_timestamp_fix.md). EuRoC 20-view subset calibrate exit 0.

**Not attempted:** Re-run with truncated timestamps; that would not reflect real EuRoC adapter output.

---

## 7. AprilGrid sequences (inspect-only for calibration)

| Item | Status |
|------|--------|
| Target | `april_6x6.yaml` on `cam_april` and `imu_april` |
| `euroc_camera` inspect | **Works** (cam0; cam1 where images exist) |
| Checkerboard detect on April images | **0/10** on first 10 `cam_april` frames with 7×6 checkerboard + robust (negative control) |
| Full April calibration | **Blocked** — no AprilGrid / AprilTag detector in Phase 1 |

**Conclusion:** AprilGrid limitation is **detector support**, not `euroc_camera` / `euroc_imu` adapter support.

---

## 8. IMU calibration (`imu-calibrate`, exploratory)

```bash
imu-calibrate \
  --imu …/cam_checkerboard/mav0/imu0 \
  --imu-format euroc_imu --sensor-id imu0 --profile relaxed \
  --out $OUT_ROOT/cam_checkerboard_imu0_calibrate_relaxed
```

| Metric | Value |
|--------|------:|
| Exit | **0** |
| Quality | **passed** |
| Samples | 23761 |
| Duration | ~118.8 s |
| Artifacts | `result.yaml`, `quality.yaml`, `diagnostics.yaml`, `allan_curve.csv`, `allan_noise_summary.csv`, `artifacts.yaml` |

**Caveats (do not over-interpret):**

- EuRoC calibration sequences are **dynamic** (MAV motion), not a static Allan bench capture.
- **`passed`** means pipeline + relaxed gates completed; coefficients are **not** validated against EuRoC `sensor.yaml` noise parameters in this wave.
- `sensor.yaml` gyro/accel noise densities were **not** consumed (by design in v1 adapters).

---

## 9. Artifact validation (`/tmp`)

| Output dir | artifacts.yaml | Indexed files exist |
|------------|----------------|---------------------|
| `cam_checkerboard_cam0_detection` | yes | `target_observations.yaml`, `target_detection_summary.yaml` |
| `cam_checkerboard_imu0_calibrate_relaxed` | yes | result, quality, diagnostics, Allan CSVs |

No `cam_checkerboard_cam0_calibration` directory (calibrate failed).

---

## 10. Conclusions

| Component | Real-data status |
|-----------|----------------|
| **euroc_camera** | **Ready** for inspect on cam0 and consistent cam1 streams; fails predictably on CSV/image gaps |
| **euroc_imu** | **Ready** for inspect and `imu-calibrate` CLI path on all three `imu0` logs |
| **Checkerboard detect** | **Works** on `cam_checkerboard` cam0 with robust profile (~73% success); needs frame selection strategy for higher yield |
| **Checkerboard calibrate** | **Blocked** on EuRoC ns timestamps until observations reader accepts int64 `timestamp_ns` |
| **AprilGrid calibrate** | **Blocked** — detector not implemented |

---

## 11. Caveats and non-goals (unchanged)

- No committed `/tmp` outputs or EuRoC dataset files
- No ROS bag loading
- No stereo / extrinsic calibration
- No `sensor.yaml` → result ingestion
- No Kalibr target YAML auto-wire to CLI flags
- Dynamic IMU logs ≠ ideal static Allan reference
- No GUI or display validation in this wave

---

## 12. Recommended next branches

| Priority | Branch suggestion | Rationale |
|----------|-------------------|-----------|
| 1 | `wave/phase1-m5ap-euroc-checkerboard-frame-selection-design` | View sampling after [M5ao](euroc_m5ao_checkerboard_calibration_review.md) subset review |
| 2 | `wave/phase1-m5ao-aprilgrid-detector-design` | Unblock `cam_april` / `imu_april` camera calibration |
| 3 | `wave/phase1-m5ao-euroc-checkerboard-frame-selection-design` | Raise detection yield on motion logs (optional filtering / view picking) |
