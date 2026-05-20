# mscal Product Charter

## 1. 專案定位

`mscal` 是一個新的 **Multi-Sensor Calibration Workbench**。

它不是 Kalibr rewrite，也不是單一 library 的現代化分支。

`mscal` 的目標是建立一個可視化、可擴充、可驗證的感測器率定工作台，能夠統一處理：

- 單一感測器內參率定
- 感測器資料品質檢查
- Target detection 與觀測品質檢查
- GUI 視覺化
- 後續 pairwise extrinsic calibration
- 後續 full-rig orchestration
- 後續多 library / solver backend 整合

## 2. 非目標

`mscal` 不是：

- Kalibr 2.0
- 只支援 Kalibr 方法的工具
- 只提供 CLI 的工具
- 只為某一組資料集設計的工具
- 一開始就做 full joint camera-IMU-LiDAR optimizer 的工具
- 一開始就把所有外部 library 完整 port 進 core 的工具

## 3. 產品第一階段目標

Phase 1 的產品目標是：

```text
單一感測器率定 + 資料檢查 + GUI 視覺化
```

包含：

1. IMU calibration
   - Allan variance / Allan deviation
   - raw IMU time-series inspection
   - timestamp diagnostics
   - noise model export

2. Camera intrinsic calibration
   - target-based calibration
   - checkerboard
   - AprilGrid
   - ArUco / ChArUco
   - image feature overlay
   - coverage / observability / reprojection quality report

3. GUI workbench
   - ImGui / GLFW / OpenGL
   - IMU raw data plot
   - Allan deviation plot
   - camera image viewer
   - feature overlay
   - calibration report viewer

4. CLI
   - reproducible command-line calibration
   - inspect-dataset
   - imu-calibrate
   - camera-calibrate

## 4. 後續階段目標

Phase 2：

```text
Pairwise extrinsic calibration
```

包含：

- Camera-IMU
- LiDAR-IMU
- Camera-LiDAR

Phase 3：

```text
Full-rig orchestration
```

包含：

- sensor graph
- transform composition
- loop consistency
- multi-sensor quality report
- optional joint optimization

Phase 4：

```text
Advanced / external algorithm integration
```

包含：

- iKalibr bridge
- LI-Calib bridge
- OA-LICalib bridge
- Kalibr backend
- targetless camera-lidar
- continuous-time solvers
- online calibration

## 5. 成功標準

Phase 1 成功標準：

- 使用者可以載入 IMU CSV，檢查時間戳與原始訊號，產生 Allan deviation 與 noise model。
- 使用者可以載入 camera image dataset，用 checkerboard / AprilGrid / ChArUco 等 target 估計 intrinsics。
- 使用者可以在 GUI 中看到：
  - IMU 原始資料
  - Allan deviation
  - 相機影像
  - 偵測到的角點 / tag
  - reprojection error
  - coverage heatmap
- CLI 和 GUI 共享同一套 core / report schema。
- `mscal_core` 不依賴 Kalibr-specific 型別。
- Kalibr fork 只作為 reference / backend source。

## 6. 產品語言

正式描述應使用：

```text
mscal — Multi-Sensor Calibration Workbench
```

避免使用：

```text
Kalibr rewrite
Kalibr 1.0
Modernized Kalibr
```

除非是在描述歷史來源或 backend reference。
