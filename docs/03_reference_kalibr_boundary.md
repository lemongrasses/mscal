# Reference Kalibr Boundary

## 1. 現有 Kalibr fork 的角色

現有 repo：

```text
/home/point001/lemongrass/kalibr
```

從現在開始應視為：

- reference implementation
- migration source
- backend candidate
- validation/testdata source
- historical prototype

它不再是新產品的主體。

新產品 repo：

```text
/home/point001/lemongrass/mscal
```

才是主線。

## 2. Kalibr repo 的預設狀態

Kalibr repo 預設為 read-only reference。

Agent 可以：

- 閱讀 Kalibr repo
- 查詢 Kalibr 中的演算法流程
- 查詢測試資料
- 查詢 YAML 範例
- 查詢 AprilGrid / checkerboard 行為
- 比較結果
- 抽象出設計概念

Agent 不可以：

- 在未經批准下繼續新增產品功能到 Kalibr repo
- 讓新 mscal core include Kalibr-specific headers
- 把 Kalibr namespace 當成新產品 API
- 直接把 Kalibr code 整批複製到 mscal core
- 讓 Kalibr 架構主導新 repo 的目錄與命名

## 3. 可以從 Kalibr 借鑑的東西

可以借鑑：

- camera-IMU pipeline flow
- target-based calibration data flow
- AprilGrid target config
- sparse target_point_ids 的處理概念
- Ceres / OpenCV backend 經驗
- quality report 欄位
- E2E test pattern
- Pylon EVK sample dataset
- Shalun / Livox / Basler campaign docs
- CLI request YAML concept

## 4. 可以作為 backend 的東西

以下應進入：

```text
backends/kalibr_bridge/
```

而非 core：

- Kalibr camera-IMU solver
- Kalibr camera models
- Kalibr native backend
- Kalibr AprilGrid implementation
- Kalibr multi-camera solver
- Kalibr legacy YAML loader

## 5. 可以作為 testdata 的東西

例如：

```text
/home/point001/lemongrass/kalibr/testdata/pylon_evk_rosbag2_sample
```

可以作為早期 reference dataset。

但若要正式放進新 repo，要檢查：

- size
- license
- 是否適合 CI
- 是否含有不該公開的資料

## 6. 不應搬入 mscal core 的東西

- Kalibr legacy ROS / catkin code
- old Python scripts
- Kalibr-specific namespace API
- backend-specific solver object
- ASLAM-specific internal object
- Ceres problem construction object
- AprilTag detector implementation details
- OpenCV Mat in public API，除非有明確 adapter

## 7. 建議在 Kalibr repo 加入的標記

可以在 Kalibr repo 加一份：

```text
MSCAL_MIGRATION_NOTES.md
```

內容說明：

```text
This repository is now a read-only reference and migration source for mscal.
Do not add new product features here unless explicitly approved.
```

## 8. 遷移原則

從 Kalibr 搬東西時，先問：

1. 這是平台核心概念，還是 Kalibr-specific？
2. 這個 code 的授權能否進 core？
3. 這個介面是否會阻礙 iKalibr / LI-Calib / OpenCV？
4. 能否用 backend adapter 包起來？
5. 是否可以只先做 bridge，而不是搬 code？

## 9. 長期目標

最終狀態應是：

```text
mscal
  core
  adapters
  targets
  backends
    kalibr_bridge
    opencv
    ikalibr_bridge
    licalib_bridge
  gui
  cli

kalibr
  reference only
```
