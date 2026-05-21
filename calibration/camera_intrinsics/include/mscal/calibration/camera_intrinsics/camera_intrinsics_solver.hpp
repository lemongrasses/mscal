// ICameraIntrinsicsSolver — camera intrinsics calibration backend API (M4a).

#pragma once

#include <string_view>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::calibration::camera_intrinsics {

class ICameraIntrinsicsSolver {
 public:
  virtual ~ICameraIntrinsicsSolver() = default;

  virtual std::string_view solver_name() const = 0;

  virtual bool supports_camera_model(std::string_view camera_model) const = 0;

  virtual ::mscal::Expected<CameraIntrinsicsCalibrationResult> solve(
      const CameraIntrinsicsCalibrationRequest& request) = 0;
};

}  // namespace mscal::calibration::camera_intrinsics
