// camera_intrinsics_quality — quality gates for camera calibration (M4f).
//
// YAML serialization is confined to camera_intrinsics_quality.cpp.

#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"
#include "mscal/reports/quality_report.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal::calibration::camera_intrinsics {

enum class CameraCalibrationQualityProfile { Default, Relaxed };

constexpr const char* camera_calibration_quality_profile_name(
    CameraCalibrationQualityProfile profile) noexcept;

Expected<CameraCalibrationQualityProfile> parse_camera_calibration_quality_profile(
    std::string_view name);

struct CameraCalibrationQualityChecks {
  bool result_success_ok{false};
  bool intrinsics_finite_ok{false};
  bool principal_point_in_image_ok{false};
  bool focal_length_positive_ok{false};
  bool distortion_finite_ok{false};
  bool rms_reprojection_error_ok{false};
  bool minimum_view_count_ok{false};
  bool minimum_observation_count_ok{false};
  bool reprojection_report_available_ok{false};
  bool reprojection_rmse_ok{false};
  bool reprojection_max_error_ok{false};
  bool reprojection_worst_view_rmse_ok{false};
  bool reprojection_outlier_view_count_ok{false};
  bool residual_report_available_ok{false};
  bool residual_metrics_match_reprojection_ok{false};
  bool residual_max_error_ok{false};
  bool residual_corner_outlier_count_ok{false};
  bool residual_severe_corner_count_ok{false};
};

struct CameraCalibrationReprojectionMetrics {
  bool        populated{false};
  double      reprojection_rmse_px{0.0};
  double      reprojection_mean_error_px{0.0};
  double      reprojection_median_error_px{0.0};
  double      reprojection_max_error_px{0.0};
  std::size_t reprojection_view_count{0};
  std::size_t reprojection_total_point_count{0};
  double      worst_view_rmse_px{0.0};
  double      worst_view_max_error_px{0.0};
  std::size_t views_over_max_error_threshold{0};
  std::size_t views_over_rmse_threshold{0};
};

struct CameraCalibrationResidualMetrics {
  bool        populated{false};
  double      residual_rmse_px{0.0};
  double      residual_mean_error_px{0.0};
  double      residual_median_error_px{0.0};
  double      residual_max_error_px{0.0};
  std::size_t residual_view_count{0};
  std::size_t residual_total_point_count{0};
  std::size_t residual_corner_count{0};
  std::size_t residual_corners_over_warning_threshold{0};
  std::size_t residual_corners_over_severe_threshold{0};
  std::size_t residual_views_with_warning_corners{0};
  std::size_t residual_views_with_severe_corners{0};
  double      worst_corner_residual_norm_px{0.0};
  int         worst_corner_view_index{-1};
  std::string worst_corner_frame_path;
  int         worst_corner_id{-1};
  int         worst_corner_row{-1};
  int         worst_corner_col{-1};
};

struct CameraCalibrationQualityGateResult {
  std::string              name;
  std::string              decision;  // pass | warning | fail
  std::optional<double>    value;
  std::optional<double>    warning_threshold;
  std::optional<double>    failure_threshold;
  std::string              reason;
};

struct CameraCalibrationQualitySummary {
  std::size_t           view_count{0};
  std::size_t           correspondence_count{0};
  double                rms_reprojection_error_px{0.0};
  std::optional<double> max_reprojection_error_px;
  std::optional<double> mean_reprojection_error_px;
  std::optional<double> median_reprojection_error_px;
  std::size_t           severe_residual_count{0};
  std::optional<double> severe_residual_fraction;
  std::string           decision_summary;
};

struct CameraCalibrationQualityReport {
  std::string schema{"mscal.quality_report.v1"};
  SensorId    sensor_id{SensorKind::Camera, ""};
  std::string calibration_type{"camera_intrinsics"};
  std::string solver_name;
  std::string camera_model;
  std::string   profile;
  QualityStatus status{QualityStatus::Unknown};

  int         image_width{0};
  int         image_height{0};
  std::size_t observation_count{0};
  std::size_t view_count{0};

  bool   result_success{false};
  double rms_reprojection_error{0.0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  std::size_t distortion_coefficient_count{0};

  CameraCalibrationReprojectionMetrics reprojection_metrics{};
  CameraCalibrationResidualMetrics   residual_metrics{};
  CameraCalibrationQualityChecks     checks{};
  CameraCalibrationQualitySummary    quality_summary{};
  std::vector<CameraCalibrationQualityGateResult> gate_results;
  std::vector<std::string>           warnings;
  std::vector<std::string>           rejection_reasons;
};

bool camera_calibration_quality_passed(
    const CameraCalibrationQualityReport& report) noexcept;

CameraCalibrationQualityReport evaluate_camera_intrinsics_quality(
    const CameraIntrinsicsCalibrationResult&   result,
    CameraCalibrationQualityProfile            profile,
    const CameraReprojectionReport*            reprojection_report = nullptr,
    const CameraReprojectionResidualReport*    residual_report     = nullptr);

::mscal::Expected<std::string> save_camera_intrinsics_quality_to_string(
    const CameraCalibrationQualityReport& report);

Status save_camera_intrinsics_quality_to_file(
    const CameraCalibrationQualityReport& report,
    const std::filesystem::path&          path);

}  // namespace mscal::calibration::camera_intrinsics
