# IMU Calibration Design

## 1. Scope

Phase 1 的 IMU calibration 專注於：

```text
stochastic noise model calibration
```

也就是 Allan variance / Allan deviation。

不包含完整 deterministic IMU intrinsic calibration：

- scale factor
- axis misalignment
- non-orthogonality
- temperature compensation
- g-sensitivity

這些可放在 Phase 1b / Phase 2。

## 2. Data Model

### ImuSample

```cpp
struct ImuSample {
  Timestamp t;
  Vec3 gyro_rad_s;
  Vec3 accel_m_s2;
};
```

### ImuDataset

```cpp
struct ImuDataset {
  SensorId sensor_id;
  std::vector<ImuSample> samples;
  ImuMetadata metadata;
};
```

### ImuDiagnostics

包含：

- sample_count
- duration_s
- nominal_rate_hz
- median_dt_s
- max_gap_s
- gap_count
- gyro_norm_stats
- accel_norm_stats
- timestamp_monotonic
- warnings

## 3. Allan Deviation

### 輸入

- `std::vector<ImuSample>`
- axis selection
- cluster time range
- min / max tau
- sample rate

### 輸出

```cpp
struct AllanCurve {
  std::vector<double> tau_s;
  std::vector<double> deviation;
  Axis axis;
  Quantity quantity; // gyro or accel
};
```

### Fit Result

```cpp
struct ImuNoiseFit {
  double noise_density;
  double random_walk;
  double bias_instability;
  FitQuality quality;
};
```

## 4. Fitting Strategy

初版可採用：

- log-log Allan deviation curve
- slope -1/2 for white noise
- slope +1/2 for random walk
- flat minimum region for bias instability

允許 GUI 手動選取 fitting region。

## 5. Quality Gates

檢查：

- dataset duration 是否足夠
- sample rate 是否穩定
- timestamp gap 是否過多
- Allan curve 是否有足夠 tau samples
- fit residual 是否過大
- 三軸估計是否差異過大

## 6. Output YAML

建議：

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
diagnostics:
  duration_s: ...
  sample_count: ...
  warnings: []
```

## 7. GUI Data

GUI 需要：

- raw time series arrays
- Allan curve arrays
- fit line overlays
- selected tau ranges
- warnings
- export path

## 8. CLI

```bash
mscal-cli imu-calibrate \
  --input imu.csv \
  --sensor-id imu0 \
  --out out/
```

## 9. Test Plan

Unit：

- timestamp parser
- IMU CSV parser
- sample rate estimator
- Allan deviation on synthetic white noise
- fit known noise model

Integration：

- CSV → diagnostics → Allan → YAML

E2E：

- fixture IMU CSV → imu_noise.yaml → quality.yaml
