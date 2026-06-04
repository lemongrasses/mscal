// camera_residual_overlay_model.hpp — residual artifact GUI model (M5v).
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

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

struct CameraResidualConvention {
  std::string residual_x;
  std::string residual_y;
  std::string units;
};

struct CameraViewResiduals {
  std::size_t              view_index{0};
  std::string              frame_path;
  std::optional<int64_t>   timestamp_ns;
  bool                     pose_ok{false};
  bool                     has_pose_ok{false};
  std::size_t              point_count{0};
  double                   rmse_px{0.0};
  double                   mean_error_px{0.0};
  double                   max_error_px{0.0};
  bool                     has_rmse_px{false};
  bool                     has_mean_error_px{false};
  bool                     has_max_error_px{false};
  std::vector<CameraCornerResidual> corners;
  std::vector<std::string>          warnings;
};

struct CameraReprojectionResiduals {
  std::filesystem::path    source_path;
  std::string              schema;
  std::string              sensor_id;
  std::string              solver_name;
  std::string              camera_model;
  std::size_t              image_width{0};
  std::size_t              image_height{0};
  bool                     has_image_width{false};
  bool                     has_image_height{false};
  CameraResidualConvention convention;
  std::size_t              view_count{0};
  std::size_t              observation_count{0};
  std::size_t              total_point_count{0};
  double                   rmse_px{0.0};
  double                   mean_error_px{0.0};
  double                   median_error_px{0.0};
  double                   max_error_px{0.0};
  bool                     has_rmse_px{false};
  bool                     has_mean_error_px{false};
  bool                     has_median_error_px{false};
  bool                     has_max_error_px{false};
  std::vector<CameraViewResiduals> views;
  std::vector<std::string>         warnings;
  std::vector<std::string>         errors;
};

bool camera_residuals_load_ok(const CameraReprojectionResiduals& doc);

}  // namespace mscal::gui::workbench
