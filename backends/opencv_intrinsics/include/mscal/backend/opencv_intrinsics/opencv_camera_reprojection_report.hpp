// opencv_camera_reprojection_report — solvePnP + projectPoints diagnostics (M4h).
//
// OpenCV headers are confined to opencv_camera_reprojection_report.cpp.

#pragma once

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::backend::opencv_intrinsics {

::mscal::Expected<mscal::calibration::camera_intrinsics::CameraReprojectionReport>
compute_camera_reprojection_report_opencv(
    const mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest&
        request,
    const mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult&
        result);

}  // namespace mscal::backend::opencv_intrinsics
