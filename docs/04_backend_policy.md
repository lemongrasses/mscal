# Backend Policy

## 1. Backend 的定義

Backend 是所有外部演算法、solver、第三方 library 或 legacy implementation 進入 `mscal` 的邊界。

Backend 可以負責：

- camera intrinsics estimation
- IMU noise model fitting
- camera-IMU calibration
- LiDAR-IMU calibration
- camera-LiDAR calibration
- target detection implementation
- targetless solver
- external CLI bridge
- result import / export

Backend 不可以定義平台的 canonical data model。

## 2. Backend 類型

### 2.1 Native backend

直接在 `mscal` 中實作，使用乾淨 API。

例：

```text
backends/opencv_intrinsics
backends/native_allan_variance
backends/native_ceres_camera_intrinsics
```

### 2.2 Library backend

直接 link 第三方 library，但隔離在 backend。

例：

```text
backends/opencv
backends/ceres
backends/apriltag
```

### 2.3 Bridge backend

透過外部 process / CLI 呼叫 library。

例：

```text
backends/ikalibr_bridge
backends/licalib_bridge
backends/kalibr_bridge
```

### 2.4 Future clean-room backend

根據 paper / method 自行重寫，不複製第三方 code。

例：

```text
backends/native_continuous_time
backends/native_lidar_imu
```

## 3. 建議整合策略

| Library | 初期策略 | 長期策略 |
|---|---|---|
| OpenCV | Native utility/backend | 保留 |
| Kalibr | Bridge / reference backend | 選擇性抽象或替換 |
| iKalibr | External bridge | 有價值後 clean-room rewrite |
| LI-Calib | External bridge | 有價值後 clean-room rewrite |
| OA-LICalib | External bridge | 有價值後 clean-room rewrite |
| Ceres | Native backend dependency | 保留，但不可進 public core API |
| AprilTag libraries | Target backend dependency | 隔離於 target detector backend |
| ROS1 / ROS2 | Adapter only | 不進 core |

## 4. Core / Backend 邊界

Core 提供：

```cpp
CalibrationRequest
CalibrationResult
QualityReport
SensorData
TargetObservationBatch
BackendContext
```

Backend 接收 canonical input，輸出 canonical result。

Backend 不回傳：

- Ceres parameter block
- OpenCV Mat
- PCL point cloud object
- ROS message
- Kalibr internal object
- iKalibr internal object

## 5. External bridge 優先策略

對研究型 codebase，例如 iKalibr / LI-Calib，第一階段採用 bridge：

```text
mscal
  export dataset
  write backend request
  call external executable
  parse backend output
  normalize result
  validate result
```

優點：

- 不污染 core
- 授權隔離
- 快速比較
- 可以保留原工具行為

缺點：

- 效能較差
- 即時互動較弱
- 錯誤處理較難
- 需要格式轉換

## 6. Clean-room rewrite 原則

若未來要商用或深度整合，對 GPL / 授權不明 library 應採用：

```text
paper / method understanding
→ clean API design
→ independent implementation
→ independent tests
```

不要直接複製原始碼再改 namespace。

## 7. Backend capability metadata

每個 backend 必須聲明：

- backend name
- version
- supported sensor combination
- supported target types
- supported input formats
- required dependencies
- license category
- build flag
- runtime availability
- quality metrics it can produce
- maturity status

例如：

```yaml
backend: opencv_intrinsics
supports:
  calibration_type: camera_intrinsics
  targets: [checkerboard, aprilgrid, charuco]
  camera_models: [pinhole_radtan, fisheye]
requires:
  - opencv
license: permissive-compatible
status: ready
```

## 8. Backend unavailable 行為

當 backend 不存在時，應該：

- 清楚報錯
- 指出缺少的 build flag / dependency
- 不 fallback 到錯誤 backend
- 不產生假結果

例如：

```text
aprilgrid_detector_unavailable:
  Build with MSCAL_WITH_APRILGRID=ON.
```

## 9. Backend 測試要求

每個 backend 至少需要：

- config parsing test
- unavailable behavior test
- minimal success test
- result serialization test
- quality report test

如果 backend 是 bridge，還需要：

- dry-run command generation test
- missing executable test
- output parsing test
- timeout/error handling test
