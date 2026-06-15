# EuRoC MAV calibration dataset — mscal compatibility review (M5ai)

| Field | Value |
|-------|-------|
| Date | 2026-06-04 |
| Branch | `wave/phase1-m5ai-euroc-calibration-dataset-review` |
| Base commit | `92c21b8` (`wave/phase1-m5ah-phase1-camera-gui-signoff-review`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| CLI build | `build/headless-ci/apps/mscal_cli/mscal-cli` |

This wave **inspects** the user-provided EuRoC-style MAV calibration bundle and records
compatibility with current Phase 1 mscal. **No adapters, detectors, schemas, or
algorithms were changed.** `/tmp/mscal_euroc_review` smoke outputs are not committed.

Related Phase 1 references:

- [Camera Phase 1 GUI signoff](camera_phase1_gui_signoff.md) — frozen smoke_002 workflow (not used here)
- [Camera Phase 1 status](camera_phase1_status.md)
- **Adapter design (M5aj):** [`../euroc_dataset_adapter_design.md`](../euroc_dataset_adapter_design.md)
- **AprilGrid detector design (M5ar):** [`../../aprilgrid_detector_design.md`](../../aprilgrid_detector_design.md)
- **Real-data smoke (M5am):** [`runs/euroc_m5am_real_dataset_smoke.md`](runs/euroc_m5am_real_dataset_smoke.md)
- **Int64 timestamp fix (M5an):** [`runs/euroc_m5an_int64_timestamp_fix.md`](runs/euroc_m5an_int64_timestamp_fix.md)
- **Checkerboard calibration review (M5ao):** [`runs/euroc_m5ao_checkerboard_calibration_review.md`](runs/euroc_m5ao_checkerboard_calibration_review.md)

---

## 1. Dataset path and layout

### Top-level structure

Three calibration sequences (plus macOS extract junk):

| Sequence | Role (inferred) | `mav0/` | Camera target config |
|----------|-----------------|---------|----------------------|
| `cam_april` | Stereo camera + IMU, **AprilGrid** | yes | `april_6x6.yaml` |
| `cam_checkerboard` | Stereo camera + IMU, **checkerboard** | yes | `checkerboard_7x6.yaml` |
| `imu_april` | IMU-focused + cam0, **AprilGrid** on cam0 | yes | `april_6x6.yaml` |

Each sequence follows the standard EuRoC export layout:

```text
<sequence>/
  <sequence>.bag          # ROS bag (not consumed by mscal CLI today)
  <target>.yaml           # Kalibr-style target definition
  mav0/
    cam0/data/*.png
    cam0/data.csv
    cam0/sensor.yaml
    cam1/data/*.png       # may be empty (imu_april cam1)
    cam1/data.csv
    cam1/sensor.yaml
    imu0/data.csv
    imu0/sensor.yaml
```

`__MACOSX/` trees and `.DS_Store` are present from archive extraction; ignore for mscal.

### File counts (entire tree)

| Type | Count |
|------|------:|
| All files | 8200 |
| Images (png/jpg/jpeg) | 8161 |
| CSV | 9 |
| YAML | 12 |

No `camchain.yaml`, ground-truth trajectory, or separate IMU calibration result YAML
was found under this root (only per-sensor `sensor.yaml` + target YAML).

---

## 2. Camera streams

EuRoC VI-Sensor MT9M034, **752×480** grayscale PNG, timestamps in nanoseconds.
Image filenames match timestamp (e.g. `1403708994187836928.png`).

| Sequence | Stream | Image dir | `data.csv` rows | Images on disk | `sensor.yaml` resolution |
|----------|--------|-----------|----------------:|---------------:|-------------------------|
| cam_april | cam0 | `mav0/cam0/data` | 1450 (+header) | 1450 | 752×480 |
| cam_april | cam1 | `mav0/cam1/data` | 1450 | 1449 | 752×480 |
| cam_checkerboard | cam0 | `mav0/cam0/data` | 2376 | 2376 | 752×480 |
| cam_checkerboard | cam1 | `mav0/cam1/data` | 2376 | 1447 | 752×480 |
| imu_april | cam0 | `mav0/cam0/data` | 1439 | 1439 | 752×480 |
| imu_april | cam1 | `mav0/cam1/data` | 1440 | **0** | 752×480 |

**Notes:**

- `cam_checkerboard` cam1: CSV lists 2376 frames but only **1447** PNGs exist (sync gap).
- `imu_april` cam1: **no images** in `data/` despite `data.csv` (IMU-only subset for cam1).

### Camera `data.csv` format

```text
#timestamp [ns],filename
1403708994187836928,1403708994187836928.png
```

- Timestamp unit: **nanoseconds** (header documents `[ns]`).
- One row per image; filename is basename under `data/`.

---

## 3. IMU streams

| Sequence | Path | Data rows (+header) | Rate in `sensor.yaml` |
|----------|------|--------------------:|----------------------|
| cam_april | `mav0/imu0/data.csv` | 14490 | 200 Hz |
| cam_checkerboard | `mav0/imu0/data.csv` | 23761 | 200 Hz |
| imu_april | `mav0/imu0/data.csv` | 14381 | 200 Hz |

### IMU `data.csv` header

```text
#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],
a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]
```

Units match mscal expectations (rad/s, m/s²) per EuRoC / `sensor.yaml` noise model comments.

### IMU `sensor.yaml`

Contains `T_BS`, `rate_hz: 200`, and static noise parameters
(`gyroscope_noise_density`, `accelerometer_noise_density`, etc.) — **not** read by
current `imu-calibrate` (mscal estimates noise from CSV only).

---

## 4. Calibration target assessment

| Sequence | Config file | `target_type` | mscal detector today |
|----------|-------------|---------------|----------------------|
| cam_checkerboard | `checkerboard_7x6.yaml` | `checkerboard` | `opencv_checkerboard` — **compatible in principle** |
| cam_april | `april_6x6.yaml` | `aprilgrid` (6×6 tags) | `apriltag_aprilgrid` — **detects** (~27% yield); calibrate **quality fails** ([M5au](runs/euroc_m5au_aprilgrid_real_smoke.md)) |
| imu_april | `april_6x6.yaml` | `aprilgrid` | `apriltag_aprilgrid` — **detects** (~96% cam0 yield); calibrate **quality fails** ([M5au](runs/euroc_m5au_aprilgrid_real_smoke.md)) |

### Checkerboard geometry (`checkerboard_7x6.yaml`)

| Kalibr field | Value | Maps to mscal CLI |
|--------------|------:|-------------------|
| `targetRows` | 7 | `--checkerboard-rows 7` (inner corners) |
| `targetCols` | 6 | `--checkerboard-cols 6` |
| `rowSpacingMeters` / `colSpacingMeters` | 0.06 | `--square-size 0.06` |

### AprilGrid (`april_6x6.yaml`)

| Field | Value |
|-------|------|
| `tagCols` / `tagRows` | 6 / 6 |
| `tagSize` | 0.088 m |
| `tagSpacing` | 0.3 (ratio) |

**Conclusion:** `detect-targets-debug` supports both **checkerboard** and
**aprilgrid** (`apriltag_aprilgrid`, `MSCAL_WITH_APRILGRID=ON`). Real EuRoC
AprilGrid detection works ([M5au](runs/euroc_m5au_aprilgrid_real_smoke.md));
calibration quality fails on tested streams (corner-ordering / partial-view
issue). Kalibr YAML still requires manual `--aprilgrid-*` flags.

---

## 5. Current mscal compatibility matrix

| Component | EuRoC data | Current mscal | Result |
|-----------|------------|---------------|--------|
| Flat image folder inspect | `mav0/cam*/data` PNG | `inspect-dataset` + `image_folder` | **Works** — placeholder timestamps, 2 warnings |
| EuRoC camera directory (M5ak) | `mav0/cam0` or `cam1` | `euroc_camera` | **Works** — `data.csv` ns timestamps |
| Real image timestamps via sidecar | `cam*/data.csv` alone | `sidecar_csv` | **Fails** — use `euroc_camera` on parent `mav0/cam*` |
| Checkerboard detection | `cam_checkerboard` | `opencv_checkerboard` | **Partial** — geometry 7×6 works; many frames have no visible board |
| Camera intrinsics calibrate | needs `target_observations.yaml` | `camera-calibrate` | **Works** — int64 reader (M5an); **uniform100** subset ~110 s, `passed_with_warnings` ([M5ao](runs/euroc_m5ao_checkerboard_calibration_review.md)); full 1735 views impractical |
| AprilGrid detection | `cam_april`, `imu_april` cam0 | `apriltag_aprilgrid` | **Works** — [M5au smoke](runs/euroc_m5au_aprilgrid_real_smoke.md); calibrate quality fails |
| Kalibr target YAML | `*.yaml` at sequence root | CLI flags manual | **No auto-import** — operator must transcribe rows/cols/size |
| Stereo / extrinsics | cam0 + cam1 + `T_BS` in YAML | intrinsics-only Phase 1 | **Not in scope** — single-camera path only |
| IMU CSV load | `imu0/data.csv` | `imu_csv` adapter | **Fails as-is** — use `euroc_imu` on `mav0/imu0` |
| EuRoC IMU directory (M5al) | `mav0/imu0` | `euroc_imu` | **Works** — canonical wx/wy/wz, ax/ay/az, ns timestamps |
| IMU Allan / noise | long EuRoC IMU logs | `imu-calibrate` with `euroc_imu` | **Runs** on real logs — relaxed profile can pass; not a static Allan reference ([M5am](runs/euroc_m5am_real_dataset_smoke.md)) |
| ROS `.bag` | per sequence | none | **Not consumed** |
| `sensor.yaml` intrinsics | factory / prior | not used by CLI | Informational only |

---

## 6. Commands attempted

All outputs under `/tmp/mscal_euroc_review` (not committed).

| Command | Input | Exit | Summary |
|---------|-------|-----:|---------|
| `inspect-dataset` | `cam_checkerboard/mav0/cam0/data` | 0 | 2376 PNG, placeholder timestamps |
| `inspect-dataset` + sidecar | same + `data.csv` | 2 | `missing timestamp column` |
| `inspect-dataset` | `cam_april/mav0/cam0/data` | 0 | 1450 PNG |
| `inspect-dataset` | `imu_april/mav0/cam0/data` | 0 | 1439 PNG |
| `imu-calibrate` | `cam_checkerboard/mav0/imu0/data.csv` | 2 | missing timestamp, wx, ax, … |
| `detect-targets-debug` | cam_checkerboard first 30 frames, 7×6 default | 3 | 0/30 detected |
| `detect-targets-debug` | cam_checkerboard mid 30 frames, 7×6 **robust** | 0 | 10/30 detected |
| `camera-calibrate` | mid-30 observations, 752×480 | 0 | quality **passed**, 10 views |
| `detect-targets-debug` | cam_april 10 frames, 7×6 (negative) | 3 | 0/10 (wrong target) |

### inspect-dataset (no sidecar)

Representative diagnostics (`cam_checkerboard` cam0):

- `frame_count`: 2376
- `timestamps_provided`: false
- `timestamps_placeholder`: true
- warnings: `timestamps_not_provided`, `timestamps_are_placeholder`

### sidecar_csv direct use

EuRoC `data.csv` header column normalizes to `#timestamp [ns]` (leading `#`, unit suffix).
mscal `camera_timestamp_sidecar` only accepts exact time aliases:
`t`, `timestamp`, `time`, `time_s`, `timestamp_ns` — so **direct load fails**.

**Workaround today:** convert header to `timestamp_ns,filename` (or `timestamp,filename`)
without committing converted files.

### Checkerboard detection / calibration

- Board size **7×6 inner corners**, **0.06 m** square — matches `checkerboard_7x6.yaml`.
- Early sequence frames often have **no board** → 0% detection on first 30 frames.
- Mid-sequence 30-frame sample with `--checkerboard-profile robust`: **10/30** success.
- `camera-calibrate` on those 10 views: **exit 0**, six files, `quality.status: passed`,
  RMS reproj ~0.068 px (small subset; not a sign-off run).

### IMU

`imu-calibrate --profile relaxed` fails at header parse:

```text
IMU CSV header missing required columns: timestamp, wx/gyro_x, wy/gyro_y, wz/gyro_z,
ax/accel_x, ay/accel_y, az/accel_z
```

Proposed future column aliases (no code in this wave):

| EuRoC column | mscal alias |
|--------------|-------------|
| `#timestamp [ns]` | `timestamp_ns` |
| `w_RS_S_x [rad s^-1]` | `wx` / `gyro_x` |
| `w_RS_S_y [rad s^-1]` | `wy` |
| `w_RS_S_z [rad s^-1]` | `wz` |
| `a_RS_S_x [m s^-2]` | `ax` / `accel_x` |
| `a_RS_S_y [m s^-2]` | `ay` |
| `a_RS_S_z [m s^-2]` | `az` |

---

## 7. Gaps vs current supported formats

1. **EuRoC CSV headers** — `#` comment prefix and bracketed unit suffixes on column names.
2. **Camera timestamp sidecar** — same header issue; filename column is compatible.
3. **Kalibr target YAML** — not ingested; manual CLI flags required.
4. **AprilGrid target** — detector works on real data ([M5au](runs/euroc_m5au_aprilgrid_real_smoke.md)); calibration quality fails; corner-ordering polish needed.
5. **Dataset layout helper** — no first-class `mav0/cam0/data` discovery or bag import.
6. **Partial board visibility** — calibration sequences are motion logs; detection rate
   depends on trajectory (not a format bug).
7. **cam1 image/sync mismatches** — especially `cam_checkerboard` cam1 and empty `imu_april` cam1.
8. **Stereo / IMU extrinsics** — `T_BS` in `sensor.yaml` unused by intrinsics-only CLI.

---

## 8. What is testable now vs later

| Workflow | cam_checkerboard | cam_april | imu_april |
|----------|------------------|-----------|-----------|
| `inspect-dataset` images | yes | yes | cam0 yes |
| Real timestamps via sidecar | after conversion | after conversion | after conversion |
| Checkerboard detect + calibrate | yes (with robust profile / frame selection) | no (wrong target) | no |
| AprilGrid detect + calibrate | n/a | detect OK; calibrate quality **failed** ([M5au](runs/euroc_m5au_aprilgrid_real_smoke.md)) | detect OK (cam0); calibrate quality **failed** |
| `imu-calibrate` | needs CSV adapter | needs CSV adapter | needs CSV adapter |

---

## 9. Recommended next wave

**Completed (M5aj):** [`../euroc_dataset_adapter_design.md`](../euroc_dataset_adapter_design.md)
defines `euroc_camera` and `euroc_imu` adapters and implementation wave order.

**Implemented (M5ak):** `euroc_camera` adapter — `inspect-dataset --image-format euroc_camera`
on `mav0/cam0` uses EuRoC `data.csv` timestamps (no sidecar conversion).

**M5ak real-data inspect smoke** (`cam_checkerboard/mav0/cam0`, `/tmp` only):

| Item | Value |
|------|-------|
| Exit | **0** |
| `frame_count` | **2376** |
| `timestamps_provided` | **true** |
| `timestamps_placeholder` | **false** |
| `sample_rate_hz` | **~20** |
| Warnings | **0** |

**Implemented (M5al):** `euroc_imu` adapter — `inspect-dataset --imu-format euroc_imu` on `mav0/imu0`.

**M5al real-data inspect smoke** (`cam_checkerboard/mav0/imu0`, `/tmp` only):

| Item | Value |
|------|-------|
| Exit | **0** |
| `sample_count` | **23761** |
| `duration_s` | **~118.8** |
| `sample_rate_hz` | **~200** |
| `timestamp_monotonic` | **yes** |
| Warnings | **0** |

**Done (M5am):** [`runs/euroc_m5am_real_dataset_smoke.md`](runs/euroc_m5am_real_dataset_smoke.md) — full-bundle inspect, checkerboard detect on `cam_checkerboard` cam0.

**Done (M5an):** [`runs/euroc_m5an_int64_timestamp_fix.md`](runs/euroc_m5an_int64_timestamp_fix.md) — int64 `timestamp_ns` reader.

**Done (M5ao):** [`runs/euroc_m5ao_checkerboard_calibration_review.md`](runs/euroc_m5ao_checkerboard_calibration_review.md) — subset calibrate review; `uniform100` recommended; full run timed out at 45 min.

**Done (M5au):** [`runs/euroc_m5au_aprilgrid_real_smoke.md`](runs/euroc_m5au_aprilgrid_real_smoke.md) — real AprilGrid detect + calibrate; detection works; calibration quality fails.

**Next:** `wave/phase1-m5av-aprilgrid-detection-polish` per [AprilGrid design](../../aprilgrid_detector_design.md).

---

## Appendix — Stream tables (verified)

### Camera summary

| Sequence | cam0 images | cam1 images | cam0 CSV lines | Notes |
|----------|------------:|------------:|---------------:|-------|
| cam_april | 1450 | 1449 | 1451 | AprilGrid |
| cam_checkerboard | 2376 | 1447 | 2377 / 2377 | Checkerboard; cam1 PNG gap |
| imu_april | 1439 | 0 | 1440 / 1440 | cam1 empty |

### IMU summary

| Sequence | Rows | Approx. duration @ 200 Hz |
|----------|-----:|---------------------------|
| cam_april | 14490 | ~72 s |
| cam_checkerboard | 23761 | ~119 s |
| imu_april | 14381 | ~72 s |
