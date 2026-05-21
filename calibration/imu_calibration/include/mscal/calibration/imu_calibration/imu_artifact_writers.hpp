#pragma once

#include <string>

#include "mscal/calibration/imu_calibration/imu_calibration_runner.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::imu_calibration {

Status write_imu_calibration_artifacts_impl(const std::string& out_dir,
                                            const ImuCalibrationOutput& output);

}  // namespace mscal::calibration::imu_calibration
