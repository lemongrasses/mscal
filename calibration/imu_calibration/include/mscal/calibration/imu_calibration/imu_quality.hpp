// imu_quality.hpp — quality gate for imu-calibrate (default / relaxed).

#pragma once

#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/calibration/imu_calibration/imu_calibration_options.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/reports/quality_report.hpp"

namespace mscal::calibration::imu_calibration {

QualityReport evaluate_imu_calibration_quality(
    const ImuDiagnostics& diagnostics,
    const backend::allan_variance::ImuAllanResult& allan,
    ImuQualityProfile profile);

}  // namespace mscal::calibration::imu_calibration
