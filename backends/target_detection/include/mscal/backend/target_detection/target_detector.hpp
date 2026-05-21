// ITargetDetector — detector-neutral calibration-target detection API.
//
// Concrete backends (OpenCV checkerboard, AprilRobotics AprilGrid, …) implement
// this interface and register with TargetDetectorRegistry. No OpenCV or
// AprilTag types appear in these headers.

#pragma once

#include <string_view>

#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detection_result.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::target_detection {

class ITargetDetector {
 public:
  virtual ~ITargetDetector() = default;

  virtual std::string_view detector_name() const = 0;

  virtual bool supports_target(TargetType target_type) const = 0;

  virtual ::mscal::Expected<TargetDetectionResult> detect(
      const TargetDetectionRequest& request) = 0;
};

}  // namespace mscal::backend::target_detection
