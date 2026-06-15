// target_observation_yaml.hpp — serialize TargetDetectionResult to YAML (M3i).
//
// yaml-cpp is confined to backends/target_detection/src.

#pragma once

#include <string>
#include <vector>

#include "mscal/backend/target_detection/target_detection_result.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::target_detection {

Status save_target_observations_to_file(
    const TargetDetectionResult&     result,
    const std::vector<CameraFrame>&  frames,
    const CheckerboardConfig&          checkerboard,
    const std::string&                 path);

// AprilGrid overload (M5at): emits target_type: aprilgrid with the AprilGrid
// target_config block. Corners carry only id/image_x/image_y; the calibration
// reader rebuilds object points from the global corner id (M5as). Partial
// views (subset of grid corners) are preserved.
Status save_target_observations_to_file(
    const TargetDetectionResult&     result,
    const std::vector<CameraFrame>&  frames,
    const AprilGridConfig&             aprilgrid,
    const std::string&                 path);

}  // namespace mscal::backend::target_detection
