// CameraIntrinsicsCalibrationResult — solver output skeleton (M4a).

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "mscal/sensors/sensor_id.hpp"

namespace mscal::calibration::camera_intrinsics {

struct CameraIntrinsicsCalibrationResult {
  SensorId sensor_id{SensorKind::Camera, ""};
  std::string solver_name;
  std::string camera_model;
  std::string target_type;

  int image_width{0};
  int image_height{0};

  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};

  std::vector<double> distortion_coefficients;

  double rms_reprojection_error{0.0};
  std::size_t observation_count{0};
  std::size_t view_count{0};

  bool success{false};
  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
};

}  // namespace mscal::calibration::camera_intrinsics
