# Roadmap

## Phase 0 — Project Scaffold

目標：

建立新的 `mscal` repo，不再以 Kalibr fork 為產品主體。

產出：

- repo layout
- CMake scaffold
- core library skeleton
- CLI skeleton
- GUI skeleton
- docs scaffold
- test scaffold

不實作完整 calibration algorithm。

## Phase 1 — Single-Sensor Calibration Workbench

目標：

先把單一感測器內參與資料品質檢查做穩。

### Phase 1A — IMU Calibration

功能：

- IMU CSV adapter
- timestamp diagnostics
- sample rate estimation
- raw gyro / accel time series
- Allan variance / Allan deviation
- noise parameter fitting
- imu_noise.yaml export
- IMU quality report
- GUI IMU panel

### Phase 1B — Camera Intrinsics

功能：

- image dataset adapter
- camera model abstraction
- target detector abstraction
- checkerboard detector
- AprilGrid detector
- ArUco / ChArUco detector
- OpenCV intrinsics backend
- camera quality report
- feature overlay GUI
- coverage heatmap
- reprojection error visualization

### Phase 1C — Targetless Camera Intrinsics Experimental

功能：

- SfM / feature matching architecture seam
- external COLMAP-like backend bridge design
- not Ready

## Phase 2 — Pairwise Extrinsic Calibration

目標：

在內參已可靠的基礎上做外參。

功能：

- Camera-IMU
- LiDAR-IMU
- Camera-LiDAR
- target-based / targetless modes
- backend bridges:
  - Kalibr
  - iKalibr
  - LI-Calib
  - native Ceres

## Phase 3 — Full-Rig Orchestration

目標：

統一 sensor rig。

功能：

- multi-sensor request
- sensor graph
- transform composition
- loop consistency
- pairwise result ingestion
- full-rig report
- validation campaign tooling

## Phase 4 — Advanced Solvers

功能：

- continuous-time trajectory
- joint optimization
- online calibration
- targetless camera-lidar
- rolling shutter / event camera, optional
- neural / differentiable calibration, research only

## Phase 5 — Productization

功能：

- GUI polish
- dataset project manager
- report comparison
- calibration history
- export formats
- optional ROS adapters
- installer / Docker / packaging

## 優先順序原則

1. 先做能讓使用者判斷資料品質的功能。
2. 先做單一感測器內參，再做外參。
3. 先做 target-based baseline，再做 targetless。
4. 先做 offline，再做 online。
5. 先做 bridge，再決定是否 clean-room rewrite。
