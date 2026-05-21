// imu_calibration_runner.hpp — production IMU Allan calibration orchestration.

#pragma once

#include <string>

#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/calibration/imu_calibration/imu_calibration_options.hpp"
#include "mscal/calibration/result.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/reports/quality_report.hpp"
#include "mscal/sensors/imu_sample.hpp"

namespace mscal::calibration::imu_calibration {

struct ImuCalibrationOutput {
  ImuNoiseResult                          result;
  QualityReport                           quality;
  Diagnostics                             diagnostics;
  backend::allan_variance::ImuAllanResult allan;
};

// Run Allan computation, map coefficients, and evaluate quality.
// Does not write files; use write_imu_calibration_artifacts().
Expected<ImuCalibrationOutput> run_imu_calibration(
    const ImuDataset& dataset,
    const ImuDiagnostics& diagnostics,
    const ImuCalibrationOptions& options);

// Write result.yaml, quality.yaml, diagnostics.yaml, CSV artifacts, artifacts.yaml.
Status write_imu_calibration_artifacts(const std::string& out_dir,
                                     const ImuCalibrationOutput& output);

}  // namespace mscal::calibration::imu_calibration
