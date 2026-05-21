// OpenCvCameraIntrinsicsSolver — OpenCV calibrateCamera backend (M4b).
//
// OpenCV headers are confined to opencv_camera_intrinsics_solver.cpp.
// Registers as "opencv_pinhole" via register_opencv_camera_intrinsics_solver().

#pragma once

#include <string_view>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::backend::opencv_intrinsics {

class OpenCvCameraIntrinsicsSolver final
    : public calibration::camera_intrinsics::ICameraIntrinsicsSolver {
 public:
  std::string_view solver_name() const override;

  bool supports_camera_model(std::string_view camera_model) const override;

  ::mscal::Expected<calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult>
  solve(const calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest&
            request) override;
};

void register_opencv_camera_intrinsics_solver(
    calibration::camera_intrinsics::CameraIntrinsicsSolverRegistry& registry);

}  // namespace mscal::backend::opencv_intrinsics
