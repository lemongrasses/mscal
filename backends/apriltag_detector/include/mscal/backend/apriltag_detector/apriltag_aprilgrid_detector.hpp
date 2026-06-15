// ApriltagAprilGridDetector — AprilRobotics apriltag backend for AprilGrid
// targets (M5at).
//
// AprilTag C headers are confined to apriltag_aprilgrid_detector.cpp; no
// apriltag types appear here. Registers as "apriltag_aprilgrid" via
// register_apriltag_aprilgrid_detector().
//
// Corner ordering note: apriltag returns four corners in a fixed, tag-local
// (orientation-aware) order. This backend maps that native order to the M5as
// AprilGrid convention (0=TL, 1=TR, 2=BR, 3=BL) via tag-local indices —
// mscal corner_k -> apriltag p[3 - corner_k] — so the emitted global corner
// ids line up with build_aprilgrid_object_points() even for rotated views.

#pragma once

#include <string_view>

#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detection_result.hpp"
#include "mscal/backend/target_detection/target_detector.hpp"
#include "mscal/backend/target_detection/target_detector_registry.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::apriltag_detector {

class ApriltagAprilGridDetector final
    : public target_detection::ITargetDetector {
 public:
  std::string_view detector_name() const override;

  bool supports_target(TargetType target_type) const override;

  ::mscal::Expected<target_detection::TargetDetectionResult> detect(
      const target_detection::TargetDetectionRequest& request) override;
};

void register_apriltag_aprilgrid_detector(
    target_detection::TargetDetectorRegistry& registry);

}  // namespace mscal::backend::apriltag_detector
