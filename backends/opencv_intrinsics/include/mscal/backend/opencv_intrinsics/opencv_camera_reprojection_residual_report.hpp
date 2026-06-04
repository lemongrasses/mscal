// opencv_camera_reprojection_residual_report — per-corner residuals (M5u).
//
// OpenCV headers are confined to opencv_camera_reprojection_report.cpp.

#pragma once

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::backend::opencv_intrinsics {

::mscal::Expected<mscal::calibration::camera_intrinsics::CameraReprojectionResidualReport>
compute_camera_reprojection_residual_report_opencv(
    const mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest&
        request,
    const mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult&
        result);

}  // namespace mscal::backend::opencv_intrinsics
