// camera_reprojection_residuals — optional per-corner residual artifact (M5t).
//
// Residual convention (documented in YAML as residual_convention):
//   residual_x = projected_x - observed_x
//   residual_y = projected_y - observed_y
//   residual_norm_px = hypot(residual_x, residual_y)
//
// YAML serialization: camera_reprojection_residuals_yaml.cpp.
// Generation from camera-calibrate arrives in a later wave (M5u+).

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mscal::calibration::camera_intrinsics {

struct CameraCornerResidual {
  int    id{-1};
  int    row{-1};
  int    col{-1};
  double observed_x{0.0};
  double observed_y{0.0};
  double projected_x{0.0};
  double projected_y{0.0};
  double residual_x{0.0};
  double residual_y{0.0};
  double residual_norm_px{0.0};
};

struct CameraViewResiduals {
  std::size_t              view_index{0};
  std::string              frame_path;
  std::optional<int64_t>   timestamp_ns;
  bool                     pose_ok{true};
  std::size_t              point_count{0};
  double                   rmse_px{0.0};
  double                   mean_error_px{0.0};
  double                   max_error_px{0.0};
  std::vector<CameraCornerResidual> corners;
  std::vector<std::string>          warnings;
};

struct CameraReprojectionResidualReport {
  std::string schema{"mscal.camera_reprojection_residuals.v1"};
  std::string sensor_id;
  std::string solver_name;
  std::string camera_model;
  int         image_width{0};
  int         image_height{0};
  std::size_t view_count{0};
  std::size_t observation_count{0};
  std::size_t total_point_count{0};
  double      rmse_px{0.0};
  double      mean_error_px{0.0};
  double      median_error_px{0.0};
  double      max_error_px{0.0};
  std::vector<CameraViewResiduals> views;
  std::vector<std::string>         warnings;
  std::vector<std::string>         rejection_reasons;
};

}  // namespace mscal::calibration::camera_intrinsics
