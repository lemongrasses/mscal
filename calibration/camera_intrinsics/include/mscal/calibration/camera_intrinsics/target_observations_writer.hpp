// target_observations_writer — emit mscal.target_observations.v1 (M5aq).

#pragma once

#include <filesystem>

#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

Status save_target_observations_yaml(const TargetObservationsYamlDocument& document,
                                     const std::filesystem::path& path);

}  // namespace mscal::calibration::camera_intrinsics
