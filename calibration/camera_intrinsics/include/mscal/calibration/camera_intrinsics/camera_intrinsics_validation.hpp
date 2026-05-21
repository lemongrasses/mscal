// validate_camera_intrinsics_request — request-level checks before solving (M4a).

#pragma once

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

Status validate_camera_intrinsics_request(
    const CameraIntrinsicsCalibrationRequest& request);

}  // namespace mscal::calibration::camera_intrinsics
