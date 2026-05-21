// camera_intrinsics_result_yaml — serialize CameraIntrinsicsCalibrationResult (M4d).
//
// yaml-cpp is confined to camera_intrinsics_result_yaml.cpp.

#pragma once

#include <filesystem>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

Status validate_camera_intrinsics_result_for_yaml(
    const CameraIntrinsicsCalibrationResult& result);

::mscal::Expected<std::string> save_camera_intrinsics_result_to_string(
    const CameraIntrinsicsCalibrationResult& result);

Status save_camera_intrinsics_result_to_file(
    const CameraIntrinsicsCalibrationResult& result,
    const std::filesystem::path& path);

}  // namespace mscal::calibration::camera_intrinsics
