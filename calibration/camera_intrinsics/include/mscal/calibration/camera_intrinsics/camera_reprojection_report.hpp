// camera_reprojection_report — diagnostic reprojection metrics (M4h).
//
// YAML serialization is confined to camera_reprojection_report_yaml.cpp.
// OpenCV-backed computation lives in backends/opencv_intrinsics.

#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

struct CameraReprojectionViewReport {
  std::size_t view_index{0};
  std::string frame_path;
  std::int64_t timestamp_ns{0};
  bool         pose_ok{false};
  std::size_t  point_count{0};
  double       rmse_px{0.0};
  double       mean_error_px{0.0};
  double       max_error_px{0.0};
  std::vector<std::string> warnings;
};

struct CameraReprojectionReport {
  std::string schema{"mscal.camera_reprojection_report.v1"};
  std::string sensor_id;
  std::string solver_name;
  std::string camera_model;
  int         image_width{0};
  int         image_height{0};
  std::size_t view_count{0};
  std::size_t observation_count{0};
  std::size_t total_point_count{0};

  double rmse_px{0.0};
  double mean_error_px{0.0};
  double median_error_px{0.0};
  double max_error_px{0.0};
  double min_error_px{0.0};

  std::vector<CameraReprojectionViewReport> views;
  std::vector<std::string>                  warnings;
  std::vector<std::string>                  rejection_reasons;
};

::mscal::Expected<std::string> save_camera_reprojection_report_to_string(
    const CameraReprojectionReport& report);

::mscal::Status save_camera_reprojection_report_to_file(
    const CameraReprojectionReport& report,
    const std::filesystem::path&    path);

}  // namespace mscal::calibration::camera_intrinsics
