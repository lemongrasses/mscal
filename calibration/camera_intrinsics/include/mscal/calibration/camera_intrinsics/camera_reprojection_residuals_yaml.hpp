// camera_reprojection_residuals_yaml — serialize residual report (M5t).
//
// yaml-cpp is confined to camera_reprojection_residuals_yaml.cpp.

#pragma once

#include <filesystem>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

Status validate_camera_reprojection_residual_report_for_yaml(
    const CameraReprojectionResidualReport& report);

::mscal::Expected<std::string> save_camera_reprojection_residual_report_to_string(
    const CameraReprojectionResidualReport& report);

Status save_camera_reprojection_residual_report_to_file(
    const CameraReprojectionResidualReport& report,
    const std::filesystem::path&            path);

}  // namespace mscal::calibration::camera_intrinsics
