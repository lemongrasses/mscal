// TargetDetectionResult — format-neutral output from target detectors.

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::target_detection {

struct TargetDetectionResult {
  SensorId    sensor_id{SensorKind::Camera, ""};
  std::string detector_name;
  TargetType  target_type{TargetType::Custom};

  std::size_t frame_count{0};
  std::size_t processed_frame_count{0};
  std::size_t successful_frame_count{0};
  std::size_t failed_frame_count{0};

  std::vector<TargetObservation> observations;
  std::vector<std::string>       failed_frames;
  std::vector<std::string>       warnings;
  std::vector<std::string>       rejection_reasons;
};

}  // namespace mscal::backend::target_detection
