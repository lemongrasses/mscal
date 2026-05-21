// TargetDetectionRequest — format-neutral input for target detectors.
//
// Detectors consume canonical CameraFrame locators (no pixel buffers in the
// public contract). Concrete backends may load pixels internally.

#pragma once

#include <map>
#include <string>
#include <vector>

#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::target_detection {

struct TargetDetectionRequest {
  SensorId                    sensor_id{SensorKind::Camera, ""};
  TargetConfig                target;
  std::vector<CameraFrame>    frames;
  std::map<std::string, std::string> options;

  // Optional dataset provenance (image directory, bag path, …).
  std::string input_path;
};

}  // namespace mscal::backend::target_detection
