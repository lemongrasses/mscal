# Initial Repo Layout

## 1. 建議新 repo 路徑

```text
/home/point001/lemongrass/mscal
```

不要放在：

```text
/home/point001/lemongrass/kalibr/mscal
```

避免繼續被視為 Kalibr 子專案。

## 2. 初始目錄

```text
mscal/
  CMakeLists.txt
  README.md
  docs/
    01_product_charter.md
    02_architecture_principles.md
    03_reference_kalibr_boundary.md
    04_backend_policy.md
    05_roadmap.md
    06_phase1_requirements.md
    07_imu_calibration_design.md
    08_camera_intrinsics_design.md
    09_gui_direction.md
    10_data_formats.md
    11_testing_strategy.md
    12_licensing_policy.md
    13_initial_repo_layout.md

  apps/
    mscal_cli/
      CMakeLists.txt
      main.cpp
    mscal_gui/
      CMakeLists.txt
      main.cpp

  core/
    CMakeLists.txt
    include/mscal/
      core/
      geometry/
      time/
      sensors/
      reports/
      calibration/
    src/

  adapters/
    CMakeLists.txt
    imu_csv/
    image_filesystem/

  targets/
    CMakeLists.txt
    common/
    checkerboard/
    aprilgrid/
    aruco/
    charuco/

  backends/
    CMakeLists.txt
    allan_variance/
    opencv_intrinsics/
    kalibr_bridge/

  gui/
    CMakeLists.txt
    imgui_app/
    panels/
    widgets/
    view_models/

  tests/
    CMakeLists.txt
    unit/
    integration/
    e2e/

  examples/
    imu/
    camera/

  prompts/
    cursor_plan_mode_prompt.md
```

## 3. 初始 CMake Targets

建議：

```text
mscal_core
mscal_adapters_imu_csv
mscal_adapters_image_filesystem
mscal_targets_common
mscal_backend_allan_variance
mscal_backend_opencv_intrinsics
mscal_cli
mscal_gui
```

## 4. 初期不要建立的東西

不要一開始建立：

- full joint optimizer
- full rig orchestration
- iKalibr native port
- LI-Calib native port
- ROS adapters
- LiDAR point cloud viewer

這些放後面。

## 5. 第一個可跑 Demo

### IMU Demo

```bash
mscal-cli imu-calibrate \
  --input examples/imu/static_imu.csv \
  --out out/imu_demo
```

產出：

```text
out/imu_demo/
  imu_noise.yaml
  quality.yaml
  allan_gyro.csv
  allan_accel.csv
```

### Camera Demo

```bash
mscal-cli camera-calibrate \
  --request examples/camera/aprilgrid_intrinsics.yaml \
  --out out/camera_demo
```

產出：

```text
out/camera_demo/
  camera_intrinsics.yaml
  quality.yaml
  detections.yaml
```

## 6. 第一個 GUI Demo

```bash
mscal-gui
```

可做到：

- 開啟 IMU CSV
- 顯示 gyro / accel plot
- 開啟 image folder
- 顯示影像
- 顯示 dummy target overlay 或 detector output
