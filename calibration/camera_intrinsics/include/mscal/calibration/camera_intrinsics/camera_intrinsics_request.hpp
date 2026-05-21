// CameraIntrinsicsCalibrationRequest — solver input for camera calibration (M4a).

#pragma once

#include <map>
#include <string>
#include <vector>

#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_observation.hpp"

namespace mscal::calibration::camera_intrinsics {

struct CameraIntrinsicsCalibrationRequest {
  SensorId sensor_id{SensorKind::Camera, ""};
  std::string target_type;
  std::vector<TargetObservation> observations;

  int image_width{0};
  int image_height{0};

  std::map<std::string, std::string> options;
};

}  // namespace mscal::calibration::camera_intrinsics
