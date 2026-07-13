// camera_calibration_report_markdown — human-readable calibration summary (M5ac).
//
// Markdown serialization is confined to camera_calibration_report_markdown.cpp.

#pragma once

#include <filesystem>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_quality_diagnostics.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

::mscal::Expected<std::string> save_camera_calibration_report_markdown_to_string(
    const CameraIntrinsicsCalibrationResult&   result,
    const CameraCalibrationQualityReport&      quality,
    const CameraReprojectionReport*            reprojection_report,
    const CameraReprojectionResidualReport*    residual_report,
    const CameraQualityDiagnostics*            quality_diagnostics = nullptr,
    const CameraDatasetPreflight*              dataset_preflight   = nullptr);

::mscal::Status save_camera_calibration_report_markdown_to_file(
    const CameraIntrinsicsCalibrationResult& result,
    const CameraCalibrationQualityReport&    quality,
    const CameraReprojectionReport*          reprojection_report,
    const CameraReprojectionResidualReport*  residual_report,
    const std::filesystem::path&             path,
    const CameraQualityDiagnostics*          quality_diagnostics = nullptr,
    const CameraDatasetPreflight*            dataset_preflight   = nullptr);

}  // namespace mscal::calibration::camera_intrinsics
