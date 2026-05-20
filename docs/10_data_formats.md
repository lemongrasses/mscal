# Data Formats

## 1. 原則

`mscal` 應支援可重現、可檢查、可由 CLI / GUI 共用的資料格式。

每個輸入格式都應有：

- parser
- diagnostics
- error messages
- example
- tests

## 2. IMU CSV

必要欄位：

```text
t,wx,wy,wz,ax,ay,az
```

或允許 header alias：

```text
#timestamp[ns],wx,wy,wz,ax,ay,az
```

單位：

- gyro: rad/s
- accel: m/s^2
- timestamp: seconds / ns / us，需要 parser 記錄推斷結果

建議輸出 diagnostics：

- timestamp_unit
- sample_rate_hz
- gap_count
- monotonic
- duration

## 3. Camera Image Dataset

支援：

```text
images/
  1715200000.000.png
  1715200000.033.png
```

或：

```text
data.csv
#timestamp [ns],filename
...
```

支援格式：

- png
- jpg
- jpeg

## 4. Camera Intrinsics YAML

輸出格式：

```yaml
schema: mscal.camera_intrinsics.v1
camera_id: cam0
model: pinhole_radtan
image_size: [1280, 1024]
intrinsics:
  fx: ...
  fy: ...
  cx: ...
  cy: ...
distortion:
  type: radtan
  coefficients: [...]
```

## 5. Target Config YAML

### Checkerboard

```yaml
target:
  type: checkerboard
  rows: 7
  cols: 10
  square_size_m: 0.04
```

### AprilGrid

```yaml
target:
  type: aprilgrid
  tag_family: tag36h11
  tag_rows: 6
  tag_cols: 6
  tag_size_m: 0.066
  tag_spacing: 0.303
  min_detected_tags: 8
```

### ChArUco

```yaml
target:
  type: charuco
  squares_x: 7
  squares_y: 10
  square_length_m: 0.04
  marker_length_m: 0.03
  dictionary: DICT_6X6_250
```

## 6. IMU Noise YAML

```yaml
schema: mscal.imu_noise.v1
sensor_id: imu0
sample_rate_hz: 200.0
gyro:
  noise_density: ...
  random_walk: ...
  bias_instability: ...
accel:
  noise_density: ...
  random_walk: ...
  bias_instability: ...
quality:
  duration_s: ...
  warnings: []
```

## 7. Calibration Request

Phase 1 camera request：

```yaml
schema: mscal.calibration_request.v1
calibration:
  type: camera_intrinsics
  mode: offline
camera:
  id: cam0
  image_dir: ./images
  model: pinhole_radtan
target:
  type: aprilgrid
  tag_family: tag36h11
  tag_rows: 6
  tag_cols: 6
  tag_size_m: 0.066
  tag_spacing: 0.303
quality_gate:
  profile: relaxed_sample_validation
```

Phase 1 IMU request：

```yaml
schema: mscal.calibration_request.v1
calibration:
  type: imu_noise
imu:
  id: imu0
  csv: ./imu.csv
allan:
  min_tau_s: 0.01
  max_tau_s: 1000
```

## 8. Quality Report

```yaml
schema: mscal.quality_report.v1
status: passed
warnings: []
metrics:
  reprojection_rmse_px: ...
target_detection:
  target_type: aprilgrid
  detector: aprilgrid
  frames_total: ...
  frames_detected: ...
```

## 9. Artifact Index

每次 calibration run 建議輸出：

```text
out/
  result.yaml
  quality.yaml
  diagnostics.yaml
  artifacts.yaml
  logs.txt
```

`artifacts.yaml`：

```yaml
schema: mscal.artifacts.v1
artifacts:
  result: result.yaml
  quality: quality.yaml
  diagnostics: diagnostics.yaml
  plots:
    - allan_gyro.csv
```
