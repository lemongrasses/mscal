// OpenCvCheckerboardDetector — OpenCV findChessboardCorners backend (M3g).
//
// OpenCV headers are confined to checkerboard_detector.cpp. Registers as
// "opencv_checkerboard" via register_opencv_checkerboard_detector().

#pragma once

#include <string_view>

#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detection_result.hpp"
#include "mscal/backend/target_detection/target_detector.hpp"
#include "mscal/backend/target_detection/target_detector_registry.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::opencv_detectors {

class OpenCvCheckerboardDetector final
    : public target_detection::ITargetDetector {
 public:
  std::string_view detector_name() const override;

  bool supports_target(TargetType target_type) const override;

  ::mscal::Expected<target_detection::TargetDetectionResult> detect(
      const target_detection::TargetDetectionRequest& request) override;
};

void register_opencv_checkerboard_detector(
    target_detection::TargetDetectorRegistry& registry);

}  // namespace mscal::backend::opencv_detectors
