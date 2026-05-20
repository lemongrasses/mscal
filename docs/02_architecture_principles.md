# Architecture Principles

## 1. 核心原則

`mscal` 的架構必須服務於一個目標：

```text
讓不同感測器、不同資料來源、不同 target、不同 solver backend 能以統一方式接入、驗證、視覺化與輸出。
```

## 2. Core 必須乾淨

`mscal_core` 不應依賴：

- Kalibr-specific types
- iKalibr-specific types
- LI-Calib-specific types
- ROS message types
- PCL public types
- GUI types
- Ceres parameter blocks
- OpenCV public types in public API，除非經過明確包裝

Core 可以定義：

- Sensor identifiers
- Timestamp model
- IMU sample
- Camera frame metadata
- Image observation model
- Target observation model
- Calibration request
- Calibration result
- Quality report
- Backend interface
- Capability registry
- Geometry primitives

## 3. Backend 可以重

Backends 可以依賴外部 library，例如：

- OpenCV
- Ceres
- Kalibr
- iKalibr
- LI-Calib
- AprilTag libraries
- ROS adapters
- PCL

但 backend-specific types 不可以滲入 `mscal_core` public headers。

## 4. GUI 不直接依賴 solver internals

GUI 應該讀取：

- dataset diagnostics
- observations
- intermediate visualization data
- quality reports
- calibration results

GUI 不應該直接使用 solver parameter block 或 backend-specific object。

## 5. CLI 與 GUI 共用 core

CLI 和 GUI 不應該分別實作校正邏輯。

正確結構：

```text
CLI  ─┐
      ├── mscal_core / mscal_pipeline / backend interfaces
GUI  ─┘
```

錯誤結構：

```text
CLI 有一套校正流程
GUI 另外寫一套校正流程
```

## 6. Dataset inspection 是一等公民

率定工具不能只在最後輸出結果，還要在前期回答：

- timestamp 是否單調？
- sample rate 是否穩定？
- 是否有 missing frames？
- target detection 成功率是多少？
- 覆蓋度是否足夠？
- IMU 是否有足夠靜止段？
- LiDAR / IMU / camera 是否有 temporal overlap？

因此 dataset diagnostics 應該是 core 功能，不是 GUI 附屬功能。

## 7. Target detection 必須通用化

Camera calibration 不應硬寫成 checkerboard-only。

Target detection 應該支援：

- checkerboard
- AprilGrid
- AprilTag / ArUco grid
- ChArUco
- circle grid
- asymmetric circle grid
- future custom targets

Pipelines 應消費 canonical observations，而不是 detector-specific output。

## 8. Quality gate 必須可設定

不同用途需要不同門檻：

- sample / smoke validation
- production strict calibration
- field degraded validation
- research / experimental validation

因此 quality gate 應可由 YAML override，而不是硬寫在 C++ 中。

## 9. 實驗功能必須標記

功能狀態應明確標記：

- Ready
- Experimental
- Stub
- ExternalBridge
- Deprecated

不能因為能編譯就宣稱 Ready。

## 10. 報告必須可機器讀取

所有 calibration 結果與品質報告都應輸出 YAML / JSON：

- result.yaml
- quality.yaml
- diagnostics.yaml
- artifact index

GUI 可以讀這些檔案重現結果。

## 11. 不複製大塊外部 code 到 core

如果需要利用外部演算法：

先做：

```text
external backend bridge
```

而不是：

```text
copy third-party code into mscal_core
```

未來若有商用需求，再根據 paper / method 做 clean-room rewrite。

## 12. 每個模組都要能單獨測試

例如：

- IMU CSV parser
- Allan variance
- target detector
- camera intrinsics solver
- quality gate
- GUI data model
- report serialization

都要能不透過完整 GUI 或大 pipeline 單獨測。
