# Camera Intrinsics Calibration Design

## 1. Scope

Phase 1 的 camera calibration 先做：

```text
target-based camera intrinsics
```

可支援 targetless / self-calibration 的架構 seam，但不把它當作主線。

## 2. Camera Models

Baseline：

- pinhole_radtan
- pinhole_fisheye / equidistant

Optional：

- omni
- double_sphere
- rational_polynomial
- Kannala-Brandt

## 3. Data Model

### CameraFrame

```cpp
struct CameraFrame {
  SensorId camera_id;
  Timestamp t;
  ImageRef image;
  ImageMetadata metadata;
};
```

ImageRef 不應強制 public API 使用 OpenCV Mat。

可以是：

```cpp
struct ImageRef {
  std::string path;
  ImageFormat format;
  int width;
  int height;
};
```

Backend / detector 可在內部轉成 cv::Mat。

## 4. Target Model

```cpp
enum class TargetType {
  Checkerboard,
  AprilGrid,
  ArucoGrid,
  Charuco,
  CircleGrid,
  AsymmetricCircleGrid,
  Custom
};
```

### Checkerboard

- rows
- cols
- square_size_m

### AprilGrid

- tag_rows
- tag_cols
- tag_size_m
- tag_spacing
- tag_family
- min_detected_tags

### ChArUco

- squares_x
- squares_y
- square_length_m
- marker_length_m
- dictionary

## 5. Target Observation

```cpp
struct TargetObservation {
  SensorId camera_id;
  Timestamp t;
  TargetType target_type;
  std::vector<int> target_point_ids;
  std::vector<Vec2> image_points_px;
  std::vector<Vec3> object_points_target;
  DetectionQuality quality;
};
```

重要：AprilGrid / ArUco / ChArUco 必須保留 ID 對應。

## 6. Detector Interface

```cpp
class ITargetDetector {
public:
  virtual DetectorInfo info() const = 0;
  virtual DetectionResult detect(const ImageView& image,
                                 const TargetModel& target) = 0;
};
```

注意：public interface 盡量不要暴露 cv::Mat。

## 7. Calibration Backend

初版使用 OpenCV backend：

- calibrateCamera
- fisheye::calibrate
- solvePnP for pose preview
- projectPoints for residuals

未來可加 native Ceres backend。

## 8. Quality Metrics

- frames_total
- frames_detected
- frames_rejected
- total_observations
- reprojection_rmse
- per_frame_rmse
- coverage_score
- observability_score
- target_pose_diversity
- distortion plausibility
- warnings

## 9. Coverage Score

可以初步用：

- image plane 分格
- 觀測點分布到多少格
- 邊角是否有觀測
- 中心過度集中 warning

## 10. Observability Score

初步可用：

- board orientation diversity
- scale / distance diversity
- translation diversity
- image-space distribution
- number of valid views

## 11. Output YAML

```yaml
schema: mscal.camera_intrinsics.v1
camera_id: cam0
model: pinhole_radtan
image_size: [1280, 1024]
intrinsics:
  fx: ...
  fy: ...
  cx: ...
  cy: ...
distortion:
  type: radtan
  coefficients: [...]
quality:
  reprojection_rmse_px: ...
  coverage_score: ...
  observability_score: ...
target_detection:
  target_type: aprilgrid
  detector: aprilgrid
  frames_total: ...
  frames_detected: ...
```

## 12. GUI

- image browser
- target overlay
- tag/corner ID overlay
- reprojection overlay
- error vectors
- failed detections
- coverage heatmap
- per-image RMSE plot
- board pose distribution

## 13. CLI

```bash
mscal-cli camera-calibrate \
  --request camera_intrinsics.yaml \
  --out out/
```

## 14. Test Plan

Unit：

- target config parser
- target geometry
- observation ID mapping
- quality metric calculation

Integration：

- detector on fixture images
- OpenCV backend on synthetic observations
- report serialization

E2E：

- checkerboard image folder → intrinsics
- AprilGrid image folder → intrinsics
- ChArUco image folder → intrinsics, if available
