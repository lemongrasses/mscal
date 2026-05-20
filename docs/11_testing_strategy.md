# Testing Strategy

## 1. 測試目標

`mscal` 的測試不只確認程式不 crash，也要確認：

- parser 行為正確
- diagnostics 正確
- detector 正確
- solver 結果合理
- quality gates 正確
- GUI data model 可用
- backend unavailable 行為清楚

## 2. 測試分類

### Unit tests

測單一函式 / 類別。

例如：

- timestamp parser
- IMU CSV parser
- sample rate estimator
- Allan deviation computation
- target config parser
- target geometry
- quality gate
- YAML serializer

### Integration tests

測多個模組組合。

例如：

- IMU CSV → diagnostics
- IMU CSV → Allan → noise YAML
- image folder → detector → observations
- observations → OpenCV intrinsics backend
- quality report dump / load

### E2E tests

測完整流程。

例如：

- imu-calibrate fixture → imu_noise.yaml
- camera-calibrate checkerboard fixture → intrinsics.yaml
- camera-calibrate AprilGrid fixture → intrinsics.yaml

### GUI smoke tests

初版至少測：

- GUI app constructs
- panels can instantiate
- example report can load into view model

## 3. Fixture 原則

Fixture 應小而清楚。

類型：

- synthetic fixture
- semi-real fixture
- external real dataset

不要讓 CI 依賴大型 private dataset。

## 4. Evidence Level

每個 E2E 應標記 evidence level：

- synthetic_fixture
- semi_real_fixture
- external_real_dataset
- production_validation

不可用 synthetic evidence 宣稱 production readiness。

## 5. Backend Matrix

對 optional backend 要測：

- backend ON success
- backend OFF rejection
- no silent fallback
- dependency missing message

例如 AprilGrid：

- MSCAL_WITH_APRILGRID=ON → detector works
- MSCAL_WITH_APRILGRID=OFF → aprilgrid_detector_unavailable

## 6. GUI 測試策略

GUI 的 rendering 可先不做重度測試，但 view model 必須可測。

測：

- load dataset diagnostics
- load target observations
- load quality report
- convert plot data
- image overlay model

## 7. Regression Tests

每個 bug fix 都應加測試。

例如：

- timestamp non-monotonic
- missing target config
- unsupported tag family
- invalid IMU header
- insufficient AprilGrid detections
- production gate failure

## 8. CI 建議

初版 CI：

```text
linux-gcc
  build
  unit
  integration
  e2e-small
```

Optional matrix：

- with_aprilgrid
- without_aprilgrid
- with_ceres
- without_ceres
- gui_off
- gui_on, if headless possible

## 9. 測試輸出

E2E 應保留 artifact：

- result.yaml
- quality.yaml
- diagnostics.yaml
- logs

方便 debug。
