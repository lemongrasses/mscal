# Phase 1 Requirements

## 1. Phase 1 目標

Phase 1 要交付一個可用的單一感測器率定工作台：

```text
IMU calibration + Camera intrinsics + CLI + GUI + reports
```

## 2. IMU Calibration 需求

### 2.1 輸入

支援：

- IMU CSV
- optional future ROS bag adapter

CSV 欄位：

```text
t, wx, wy, wz, ax, ay, az
```

單位：

- gyro: rad/s
- accel: m/s^2
- timestamp: seconds / nanoseconds，需要 parser 記錄推斷結果

### 2.2 診斷

必須產生：

- sample count
- duration
- sample rate estimate
- timestamp monotonicity
- timestamp gaps
- gyro norm statistics
- accel norm statistics
- static / dynamic segment hints

### 2.3 Allan variance

必須支援：

- gyro x/y/z Allan deviation
- accel x/y/z Allan deviation
- log-log plot data
- fitting range
- noise density estimation
- random walk estimation
- bias instability estimate

### 2.4 輸出

- imu_noise.yaml
- imu_quality.yaml
- allan_deviation.csv / yaml
- optional plots

### 2.5 GUI

- raw time series
- Allan plot
- fitting range selection
- axis toggle
- export button

## 3. Camera Intrinsics 需求

### 3.1 輸入

- image directory
- optional image timestamp CSV
- camera model config
- target config

支援 image：

- png
- jpg
- jpeg
- optional future: raw / tiff

### 3.2 Target types

Phase 1 baseline：

- checkerboard
- AprilGrid
- ArUco grid
- ChArUco

Optional：

- circle grid
- asymmetric circle grid

### 3.3 Camera models

Phase 1 baseline：

- pinhole + radtan
- pinhole + fisheye / equidistant

Optional：

- omni
- double sphere
- Kannala-Brandt
- rational polynomial

### 3.4 檢測與觀測

必須產生：

- frames_total
- frames_detected
- frames_rejected
- observations_count
- target type
- detector name
- per-frame detection stats
- target point IDs
- image points
- target frame object points

### 3.5 Calibration result

必須估計：

- fx
- fy
- cx
- cy
- distortion coefficients
- image size
- camera model
- reprojection RMSE
- per-image residuals

### 3.6 Quality metrics

至少包含：

- reprojection_rmse
- coverage_score
- observability_score
- per-image error
- failed detection ratio
- target pose diversity
- warning / rejection reasons

### 3.7 GUI

必須提供：

- image browser
- feature overlay
- rejected image list
- reprojection overlay
- coverage heatmap
- pose diversity plot
- quality summary

## 4. CLI 需求

最少提供：

```text
mscal-cli inspect-dataset
mscal-cli imu-calibrate
mscal-cli camera-calibrate
```

### inspect-dataset

用於：

- 檢查 image / IMU layout
- 檢查 timestamp
- 檢查 target config
- 輸出 diagnostics

### imu-calibrate

用於：

- 跑 Allan variance
- 輸出 imu_noise.yaml
- 輸出 report

### camera-calibrate

用於：

- 跑 target detection
- 跑 intrinsics solver
- 輸出 camera_intrinsics.yaml
- 輸出 quality report

## 5. GUI 需求

第一版 GUI 不是完整產品，但必須能：

- 開啟 dataset
- 顯示 IMU time series
- 顯示 Allan plot
- 顯示 camera images
- 顯示 target features
- 顯示 calibration report
- 匯出 YAML

## 6. 測試需求

每個模組要有：

- unit tests
- integration tests
- e2e smoke tests

Phase 1 最低 E2E：

- IMU CSV → Allan deviation → noise YAML
- checkerboard images → intrinsics
- AprilGrid images → intrinsics
- GUI starts without crashing
