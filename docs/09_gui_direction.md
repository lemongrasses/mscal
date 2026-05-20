# GUI Direction

## 1. 技術選擇

第一版 GUI 使用：

```text
C++ + ImGui + GLFW + OpenGL
```

原因：

- 和 C++ core 整合容易
- 適合工程工具
- 適合即時互動
- 之後可畫 image overlay、time series、point cloud
- 不需要一開始就承擔 Qt 的複雜度

## 2. GUI 原則

GUI 不是 solver。

GUI 是：

- dataset inspector
- calibration runner
- report viewer
- visualization workbench
- interactive quality diagnosis tool

GUI 不應直接依賴 solver internals。

## 3. 架構

```text
mscal_gui
  application
  panels
  widgets
  renderers
  view_models

mscal_core
  data model
  diagnostics
  calibration reports

mscal_pipeline
  calibration tasks

mscal_backends
  solvers
```

GUI 透過 view model 讀取：

- dataset diagnostics
- detection observations
- calibration result
- quality report
- plot data

## 4. Main Window Layout

建議：

```text
Left panel:
  project / dataset tree

Center panel:
  image viewer / plot viewer

Right panel:
  settings / quality summary / warnings

Bottom panel:
  logs / progress / artifact list
```

## 5. IMU Panel

功能：

- load imu.csv
- show sample count / rate / duration
- plot gyro x/y/z
- plot accel x/y/z
- plot gyro norm
- plot accel norm
- timestamp gap plot
- Allan deviation plot
- fit line overlay
- select fitting range
- export imu_noise.yaml

## 6. Camera Panel

功能：

- load image dataset
- select target type
- configure target parameters
- run detection
- browse images
- show detected points
- show tag IDs
- show rejected frames
- run calibration
- show reprojection overlay
- show error vectors
- coverage heatmap
- board pose diversity visualization
- export intrinsics.yaml

## 7. Report Panel

顯示：

- result summary
- quality gates
- warnings
- failed frames
- detector stats
- output file paths

## 8. Plot Widgets

需要：

- line plot
- log-log plot
- histogram
- heatmap
- scatter plot
- image overlay

初版可以先用 ImPlot，如果授權與整合可接受。

## 9. OpenGL 用途

初版：

- image texture rendering
- 2D overlay
- plots via ImGui / ImPlot

後續：

- LiDAR point cloud viewer
- sensor rig graph
- 3D target pose visualization

## 10. GUI 與 CLI 的一致性

GUI 執行 calibration 時，應產生同樣的 request / result / quality YAML。

目標：

```text
CLI 跑出的結果 GUI 可以打開。
GUI 跑出的結果 CLI 可以檢查。
```

## 11. 初版 GUI Done Criteria

- GUI 可啟動
- 可載入 IMU CSV
- 可畫 gyro / accel
- 可載入 image folder
- 可顯示影像
- 可疊 target detection
- 可顯示 quality report
- 可匯出 YAML

不要求：

- 完整 project management
- polished UI
- 多視窗 layout
- LiDAR 3D viewer
- real-time streaming
