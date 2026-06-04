#include "mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"
#include "mscal/reports/quality_report.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::QualityStatus;
using ::mscal::Status;
using ::mscal::quality_status_name;

bool is_finite(double v) {
  return std::isfinite(v);
}

struct ProfileThresholds {
  double       max_rms_px;
  std::size_t  min_views;
  std::size_t  min_observations;
  bool         principal_outside_is_warning;
};

struct ReprojectionLimits {
  double max_global_rmse_px;
  double max_report_max_error_px;
  double severe_max_error_px;
  double max_worst_view_rmse_px;
  double per_view_max_error_px;
  double max_outlier_view_fraction;
  double per_view_rmse_px;
};

struct ResidualLimits {
  double max_warning_px;
  double max_severe_fail_px;
  double outlier_corner_px;
  double max_outlier_corner_fraction;
  double severe_warn_corner_px;
  double severe_fail_corner_px;
  double max_severe_fail_corner_fraction;
};

constexpr double kResidualMetricMatchTol = 1e-6;

ResidualLimits residual_limits_for(CameraCalibrationQualityProfile profile) {
  switch (profile) {
    case CameraCalibrationQualityProfile::Relaxed:
      return {10.0, 20.0, 3.0, 0.05, 5.0, 10.0, 0.01};
    case CameraCalibrationQualityProfile::Default:
      return {5.0, 15.0, 3.0, 0.01, 5.0, 10.0, 0.01};
  }
  return {5.0, 15.0, 3.0, 0.01, 5.0, 10.0, 0.01};
}

bool metrics_near(double a, double b) {
  return std::abs(a - b) <= kResidualMetricMatchTol;
}

ProfileThresholds thresholds_for(CameraCalibrationQualityProfile profile) {
  switch (profile) {
    case CameraCalibrationQualityProfile::Relaxed:
      return {10.0, 1, 4, true};
    case CameraCalibrationQualityProfile::Default:
      return {2.0, 5, 100, false};
  }
  return {2.0, 5, 100, false};
}

ReprojectionLimits reprojection_limits_for(
    CameraCalibrationQualityProfile profile) {
  switch (profile) {
    case CameraCalibrationQualityProfile::Relaxed:
      return {10.0, 10.0, 50.0, 5.0, 5.0, 0.20, 5.0};
    case CameraCalibrationQualityProfile::Default:
      return {2.0, 5.0, 15.0, 2.0, 3.0, 0.05, 2.0};
  }
  return {2.0, 5.0, 15.0, 2.0, 3.0, 0.05, 2.0};
}

Expected<std::string> emit(const YAML::Node& root) {
  try {
    std::ostringstream ss;
    ss << root;
    return ss.str();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError,
                        std::string{"YAML emit failed: "} + e.what());
  }
}

Status write_file(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  out << contents;
  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError,
                                   "write failed: " + path.string());
}

void add_rejection(CameraCalibrationQualityReport& report,
                   const std::string&              reason) {
  report.rejection_reasons.push_back(reason);
  report.status = QualityStatus::Failed;
}

void add_warning(CameraCalibrationQualityReport& report,
                 const std::string&              msg) {
  report.warnings.push_back(msg);
  if (report.status == QualityStatus::Passed) {
    report.status = QualityStatus::PassedWithWarnings;
  }
}

void populate_reprojection_metrics(CameraCalibrationQualityReport& report,
                                   const CameraReprojectionReport& reproj) {
  auto& m = report.reprojection_metrics;
  m.populated                      = true;
  m.reprojection_rmse_px           = reproj.rmse_px;
  m.reprojection_mean_error_px     = reproj.mean_error_px;
  m.reprojection_median_error_px   = reproj.median_error_px;
  m.reprojection_max_error_px      = reproj.max_error_px;
  m.reprojection_view_count        = reproj.view_count;
  m.reprojection_total_point_count = reproj.total_point_count;

  m.worst_view_rmse_px      = 0.0;
  m.worst_view_max_error_px = 0.0;
  for (const auto& view : reproj.views) {
    if (view.rmse_px > m.worst_view_rmse_px) {
      m.worst_view_rmse_px = view.rmse_px;
    }
    if (view.max_error_px > m.worst_view_max_error_px) {
      m.worst_view_max_error_px = view.max_error_px;
    }
  }
}

void evaluate_reprojection_quality(
    CameraCalibrationQualityReport& report,
    const CameraReprojectionReport& reproj,
    CameraCalibrationQualityProfile profile) {
  const auto lim = reprojection_limits_for(profile);
  populate_reprojection_metrics(report, reproj);

  auto& c = report.checks;
  c.reprojection_report_available_ok = true;

  auto& m = report.reprojection_metrics;

  const bool rmse_finite       = is_finite(m.reprojection_rmse_px);
  const bool max_finite        = is_finite(m.reprojection_max_error_px);
  const bool worst_rmse_finite = is_finite(m.worst_view_rmse_px);

  c.reprojection_rmse_ok =
      rmse_finite && m.reprojection_rmse_px <= lim.max_global_rmse_px;
  if (!rmse_finite) {
    add_rejection(report, "reprojection_rmse_px must be finite");
  } else if (!c.reprojection_rmse_ok) {
    add_rejection(report,
                  "reprojection_rmse_px " +
                      std::to_string(m.reprojection_rmse_px) +
                      " exceeds profile limit " +
                      std::to_string(lim.max_global_rmse_px) + " px");
  }

  c.reprojection_max_error_ok =
      max_finite && m.reprojection_max_error_px <= lim.max_report_max_error_px;
  if (!max_finite) {
    add_rejection(report, "reprojection_max_error_px must be finite");
  } else if (!c.reprojection_max_error_ok) {
    const std::string msg =
        "reprojection_max_error_px " +
        std::to_string(m.reprojection_max_error_px) +
        " exceeds profile limit " +
        std::to_string(lim.max_report_max_error_px) + " px";
    if (m.reprojection_max_error_px > lim.severe_max_error_px) {
      add_rejection(report, msg + " (severe)");
    } else {
      add_warning(report, msg);
    }
  }

  c.reprojection_worst_view_rmse_ok =
      worst_rmse_finite && m.worst_view_rmse_px <= lim.max_worst_view_rmse_px;
  if (!worst_rmse_finite) {
    add_rejection(report, "worst_view_rmse_px must be finite");
  } else if (!c.reprojection_worst_view_rmse_ok) {
    add_warning(report,
                "worst_view_rmse_px " + std::to_string(m.worst_view_rmse_px) +
                    " exceeds profile limit " +
                    std::to_string(lim.max_worst_view_rmse_px) + " px");
  }

  std::size_t over_max  = 0;
  std::size_t over_rmse = 0;
  for (const auto& view : reproj.views) {
    if (view.max_error_px > lim.per_view_max_error_px) {
      ++over_max;
    }
    if (view.rmse_px > lim.per_view_rmse_px) {
      ++over_rmse;
    }
  }
  m.views_over_max_error_threshold = over_max;
  m.views_over_rmse_threshold      = over_rmse;

  const std::size_t view_denom =
      reproj.view_count > 0 ? reproj.view_count : reproj.views.size();
  const double outlier_fraction =
      view_denom > 0 ? static_cast<double>(over_max) /
                           static_cast<double>(view_denom)
                     : 0.0;

  c.reprojection_outlier_view_count_ok =
      view_denom > 0 && outlier_fraction <= lim.max_outlier_view_fraction;
  if (view_denom == 0) {
    add_warning(report, "reprojection report has zero views for outlier check");
  } else if (!c.reprojection_outlier_view_count_ok) {
    add_warning(report,
                std::to_string(over_max) + " of " + std::to_string(view_denom) +
                    " views exceed per-view max error threshold " +
                    std::to_string(lim.per_view_max_error_px) + " px (" +
                    std::to_string(static_cast<int>(outlier_fraction * 100.0)) +
                    "% > " +
                    std::to_string(static_cast<int>(
                        lim.max_outlier_view_fraction * 100.0)) +
                    "% limit)");
  }
}

void populate_residual_metrics(CameraCalibrationQualityReport& report,
                               const CameraReprojectionResidualReport& residual) {
  auto& m = report.residual_metrics;
  m.populated                    = true;
  m.residual_rmse_px             = residual.rmse_px;
  m.residual_mean_error_px       = residual.mean_error_px;
  m.residual_median_error_px     = residual.median_error_px;
  m.residual_max_error_px        = residual.max_error_px;
  m.residual_view_count          = residual.view_count;
  m.residual_total_point_count   = residual.total_point_count;
  m.residual_corner_count        = residual.total_point_count;
}

void evaluate_residual_quality(
    CameraCalibrationQualityReport& report,
    const CameraReprojectionResidualReport& residual,
    CameraCalibrationQualityProfile profile) {
  const auto lim = residual_limits_for(profile);
  populate_residual_metrics(report, residual);

  auto& c = report.checks;
  c.residual_report_available_ok = true;

  auto& m = report.residual_metrics;

  const bool rmse_finite = is_finite(m.residual_rmse_px);
  const bool max_finite  = is_finite(m.residual_max_error_px);
  if (!rmse_finite) {
    add_rejection(report, "residual_rmse_px must be finite");
  }
  if (!max_finite) {
    add_rejection(report, "residual_max_error_px must be finite");
  }
  if (!is_finite(m.residual_mean_error_px) || !is_finite(m.residual_median_error_px)) {
    add_rejection(report, "residual mean/median error must be finite");
  }

  c.residual_max_error_ok =
      max_finite && m.residual_max_error_px <= lim.max_warning_px;
  if (!c.residual_max_error_ok && max_finite) {
    const std::string msg =
        "residual_max_error_px " + std::to_string(m.residual_max_error_px) +
        " exceeds profile warning limit " + std::to_string(lim.max_warning_px) +
        " px";
    if (m.residual_max_error_px > lim.max_severe_fail_px) {
      add_rejection(report, msg + " (severe)");
    } else {
      add_warning(report, msg);
    }
  }

  std::size_t over_warning = 0;
  std::size_t over_severe  = 0;
  std::size_t corner_total  = 0;
  std::size_t views_with_warning = 0;
  std::size_t views_with_severe  = 0;

  double worst_norm = -1.0;
  int    worst_view = -1;
  std::string worst_frame;
  int worst_id = -1;
  int worst_row = -1;
  int worst_col = -1;

  for (const auto& view : residual.views) {
    bool view_has_warning = false;
    bool view_has_severe  = false;
    for (const auto& corner : view.corners) {
      ++corner_total;
      const double norm = corner.residual_norm_px;
      if (!is_finite(norm)) {
        add_rejection(report, "residual_norm_px must be finite");
        continue;
      }
      if (norm > lim.outlier_corner_px) {
        ++over_warning;
        view_has_warning = true;
      }
      if (norm > lim.severe_fail_corner_px) {
        ++over_severe;
      }
      if (norm > lim.severe_warn_corner_px) {
        view_has_severe = true;
      }
      if (norm > worst_norm) {
        worst_norm  = norm;
        worst_view  = static_cast<int>(view.view_index);
        worst_frame = view.frame_path;
        worst_id    = corner.id;
        worst_row   = corner.row;
        worst_col   = corner.col;
      }
    }
    if (view_has_warning) {
      ++views_with_warning;
    }
    if (view_has_severe) {
      ++views_with_severe;
    }
  }

  if (corner_total == 0 && residual.total_point_count > 0) {
    corner_total = residual.total_point_count;
  }
  if (m.residual_corner_count == 0 && corner_total > 0) {
    m.residual_corner_count = corner_total;
  }

  m.residual_corners_over_warning_threshold = over_warning;
  m.residual_corners_over_severe_threshold  = over_severe;
  m.residual_views_with_warning_corners     = views_with_warning;
  m.residual_views_with_severe_corners      = views_with_severe;

  if (worst_norm >= 0.0) {
    m.worst_corner_residual_norm_px = worst_norm;
    m.worst_corner_view_index       = worst_view;
    m.worst_corner_frame_path       = worst_frame;
    m.worst_corner_id               = worst_id;
    m.worst_corner_row              = worst_row;
    m.worst_corner_col              = worst_col;
  }

  const std::size_t corner_denom =
      corner_total > 0 ? corner_total
                       : (residual.total_point_count > 0 ? residual.total_point_count
                                                         : 0);
  const double outlier_fraction =
      corner_denom > 0 ? static_cast<double>(over_warning) /
                             static_cast<double>(corner_denom)
                       : 0.0;
  const double severe_fail_fraction =
      corner_denom > 0 ? static_cast<double>(over_severe) /
                             static_cast<double>(corner_denom)
                       : 0.0;

  c.residual_corner_outlier_count_ok =
      corner_denom > 0 && outlier_fraction <= lim.max_outlier_corner_fraction;
  if (corner_denom == 0) {
    add_warning(report, "residual report has zero corners for outlier check");
  } else if (!c.residual_corner_outlier_count_ok) {
    add_warning(report,
                std::to_string(over_warning) + " of " +
                    std::to_string(corner_denom) +
                    " corners exceed residual outlier threshold " +
                    std::to_string(lim.outlier_corner_px) + " px (" +
                    std::to_string(static_cast<int>(outlier_fraction * 100.0)) +
                    "% > " +
                    std::to_string(static_cast<int>(
                        lim.max_outlier_corner_fraction * 100.0)) +
                    "% limit)");
  }

  c.residual_severe_corner_count_ok =
      corner_denom > 0 &&
      severe_fail_fraction <= lim.max_severe_fail_corner_fraction;
  if (corner_denom > 0 && views_with_severe > 0) {
    add_warning(report,
                std::to_string(views_with_severe) + " view(s) contain corner(s) "
                "with residual_norm_px > " +
                std::to_string(lim.severe_warn_corner_px) + " px");
  }
  if (corner_denom > 0 && !c.residual_severe_corner_count_ok) {
    add_rejection(report,
                  std::to_string(over_severe) + " of " +
                      std::to_string(corner_denom) +
                      " corners exceed severe residual threshold " +
                      std::to_string(lim.severe_fail_corner_px) + " px (" +
                      std::to_string(static_cast<int>(severe_fail_fraction * 100.0)) +
                      "% > " +
                      std::to_string(static_cast<int>(
                          lim.max_severe_fail_corner_fraction * 100.0)) +
                      "% limit)");
  }
}

void evaluate_residual_reprojection_consistency(
    CameraCalibrationQualityReport& report,
    const CameraReprojectionReport& reprojection,
    const CameraReprojectionResidualReport& residual) {
  auto& c = report.checks;
  c.residual_metrics_match_reprojection_ok = true;

  auto mismatch = [&](const char* field) {
    c.residual_metrics_match_reprojection_ok = false;
    add_rejection(report, std::string{"residual metrics mismatch: "} + field);
  };

  if (!metrics_near(reprojection.rmse_px, residual.rmse_px)) {
    mismatch("rmse_px");
  }
  if (!metrics_near(reprojection.mean_error_px, residual.mean_error_px)) {
    mismatch("mean_error_px");
  }
  if (!metrics_near(reprojection.median_error_px, residual.median_error_px)) {
    mismatch("median_error_px");
  }
  if (!metrics_near(reprojection.max_error_px, residual.max_error_px)) {
    mismatch("max_error_px");
  }
  if (reprojection.view_count != residual.view_count) {
    mismatch("view_count");
  }
  if (reprojection.total_point_count != residual.total_point_count) {
    mismatch("total_point_count");
  }
}

}  // namespace

constexpr const char* camera_calibration_quality_profile_name(
    CameraCalibrationQualityProfile profile) noexcept {
  switch (profile) {
    case CameraCalibrationQualityProfile::Default:
      return "default";
    case CameraCalibrationQualityProfile::Relaxed:
      return "relaxed";
  }
  return "default";
}

Expected<CameraCalibrationQualityProfile> parse_camera_calibration_quality_profile(
    std::string_view name) {
  if (name == "default") {
    return CameraCalibrationQualityProfile::Default;
  }
  if (name == "relaxed") {
    return CameraCalibrationQualityProfile::Relaxed;
  }
  return Status::fail(ErrorCode::InvalidArgument,
                      "unsupported camera calibration quality profile '" +
                          std::string{name} + "' (expected default or relaxed)");
}

bool camera_calibration_quality_passed(
    const CameraCalibrationQualityReport& report) noexcept {
  return report.status == QualityStatus::Passed ||
         report.status == QualityStatus::PassedWithWarnings;
}

CameraCalibrationQualityReport evaluate_camera_intrinsics_quality(
    const CameraIntrinsicsCalibrationResult& result,
    CameraCalibrationQualityProfile          profile,
    const CameraReprojectionReport*          reprojection_report,
    const CameraReprojectionResidualReport* residual_report) {
  const auto lim = thresholds_for(profile);

  CameraCalibrationQualityReport report;
  report.sensor_id    = result.sensor_id;
  report.solver_name  = result.solver_name;
  report.camera_model = result.camera_model;
  report.profile      = camera_calibration_quality_profile_name(profile);
  report.status       = QualityStatus::Passed;

  report.image_width  = result.image_width;
  report.image_height = result.image_height;
  report.observation_count = result.observation_count;
  report.view_count        = result.view_count;

  report.result_success           = result.success;
  report.rms_reprojection_error   = result.rms_reprojection_error;
  report.fx                       = result.fx;
  report.fy                       = result.fy;
  report.cx                       = result.cx;
  report.cy                       = result.cy;
  report.distortion_coefficient_count = result.distortion_coefficients.size();

  for (const auto& r : result.rejection_reasons) {
    report.rejection_reasons.push_back(r);
  }
  for (const auto& w : result.warnings) {
    report.warnings.push_back(w);
  }

  auto& c = report.checks;

  c.result_success_ok = result.success;
  if (!c.result_success_ok) {
    add_rejection(report, "calibration result success is false");
  }

  const bool fx_finite = is_finite(result.fx);
  const bool fy_finite = is_finite(result.fy);
  const bool cx_finite = is_finite(result.cx);
  const bool cy_finite = is_finite(result.cy);
  c.intrinsics_finite_ok =
      fx_finite && fy_finite && cx_finite && cy_finite;
  if (!c.intrinsics_finite_ok) {
    add_rejection(report, "camera intrinsics contain non-finite values");
  }

  c.focal_length_positive_ok = result.fx > 0.0 && result.fy > 0.0;
  if (!c.focal_length_positive_ok) {
    add_rejection(report, "focal lengths must be positive");
  }

  c.distortion_finite_ok = true;
  for (double d : result.distortion_coefficients) {
    if (!is_finite(d)) {
      c.distortion_finite_ok = false;
      break;
    }
  }
  if (!c.distortion_finite_ok) {
    add_rejection(report, "distortion coefficients must be finite");
  }

  c.rms_reprojection_error_ok =
      is_finite(result.rms_reprojection_error) &&
      result.rms_reprojection_error <= lim.max_rms_px;
  if (!is_finite(result.rms_reprojection_error)) {
    add_rejection(report, "rms_reprojection_error must be finite");
  } else if (result.rms_reprojection_error > lim.max_rms_px) {
    add_rejection(report,
                  "rms_reprojection_error " +
                      std::to_string(result.rms_reprojection_error) +
                      " exceeds profile limit " +
                      std::to_string(lim.max_rms_px) + " px");
  }

  const bool cx_in =
      cx_finite && result.cx >= 0.0 &&
      result.cx <= static_cast<double>(result.image_width);
  const bool cy_in =
      cy_finite && result.cy >= 0.0 &&
      result.cy <= static_cast<double>(result.image_height);
  c.principal_point_in_image_ok = cx_in && cy_in;
  if (!c.principal_point_in_image_ok) {
    const std::string msg =
        "principal point (" + std::to_string(result.cx) + ", " +
        std::to_string(result.cy) + ") outside image [0," +
        std::to_string(result.image_width) + "]x[0," +
        std::to_string(result.image_height) + "]";
    if (lim.principal_outside_is_warning) {
      add_warning(report, msg);
    } else {
      add_rejection(report, msg);
    }
  }

  c.minimum_view_count_ok = result.view_count >= lim.min_views;
  if (!c.minimum_view_count_ok) {
    add_rejection(report,
                  "view_count " + std::to_string(result.view_count) +
                      " below profile minimum " +
                      std::to_string(lim.min_views));
  }

  c.minimum_observation_count_ok =
      result.observation_count >= lim.min_observations;
  if (!c.minimum_observation_count_ok) {
    add_rejection(report,
                  "observation_count " +
                      std::to_string(result.observation_count) +
                      " below profile minimum " +
                      std::to_string(lim.min_observations));
  }

  if (reprojection_report != nullptr) {
    evaluate_reprojection_quality(report, *reprojection_report, profile);
  }

  if (residual_report != nullptr) {
    evaluate_residual_quality(report, *residual_report, profile);
  }

  if (reprojection_report != nullptr && residual_report != nullptr) {
    evaluate_residual_reprojection_consistency(report, *reprojection_report,
                                               *residual_report);
  }

  if (report.status != QualityStatus::Failed && !report.warnings.empty()) {
    report.status = QualityStatus::PassedWithWarnings;
  }

  return report;
}

Expected<std::string> save_camera_intrinsics_quality_to_string(
    const CameraCalibrationQualityReport& report) {
  YAML::Node root;
  root["schema"]            = report.schema;
  root["sensor_id"]         = report.sensor_id.to_string();
  root["calibration_type"]  = report.calibration_type;
  root["solver_name"]       = report.solver_name;
  root["camera_model"]      = report.camera_model;
  root["profile"]           = report.profile;
  root["status"]            = quality_status_name(report.status);

  YAML::Node input_metrics;
  input_metrics["image_width"]        = report.image_width;
  input_metrics["image_height"]       = report.image_height;
  input_metrics["observation_count"]  = static_cast<int>(report.observation_count);
  input_metrics["view_count"]         = static_cast<int>(report.view_count);
  root["input_metrics"]               = input_metrics;

  YAML::Node result_metrics;
  result_metrics["success"]                    = report.result_success;
  result_metrics["rms_reprojection_error"]     = report.rms_reprojection_error;
  result_metrics["fx"]                         = report.fx;
  result_metrics["fy"]                         = report.fy;
  result_metrics["cx"]                         = report.cx;
  result_metrics["cy"]                         = report.cy;
  result_metrics["distortion_coefficient_count"] =
      static_cast<int>(report.distortion_coefficient_count);
  root["result_metrics"] = result_metrics;

  if (report.reprojection_metrics.populated) {
    const auto& m = report.reprojection_metrics;
    YAML::Node reproj_metrics;
    reproj_metrics["reprojection_rmse_px"]     = m.reprojection_rmse_px;
    reproj_metrics["reprojection_mean_error_px"]   = m.reprojection_mean_error_px;
    reproj_metrics["reprojection_median_error_px"] = m.reprojection_median_error_px;
    reproj_metrics["reprojection_max_error_px"]    = m.reprojection_max_error_px;
    reproj_metrics["reprojection_view_count"] =
        static_cast<int>(m.reprojection_view_count);
    reproj_metrics["reprojection_total_point_count"] =
        static_cast<int>(m.reprojection_total_point_count);
    reproj_metrics["worst_view_rmse_px"]     = m.worst_view_rmse_px;
    reproj_metrics["worst_view_max_error_px"] = m.worst_view_max_error_px;
    reproj_metrics["views_over_max_error_threshold"] =
        static_cast<int>(m.views_over_max_error_threshold);
    reproj_metrics["views_over_rmse_threshold"] =
        static_cast<int>(m.views_over_rmse_threshold);
    root["reprojection_metrics"] = reproj_metrics;
  }

  if (report.residual_metrics.populated) {
    const auto& m = report.residual_metrics;
    YAML::Node residual_metrics;
    residual_metrics["residual_rmse_px"]       = m.residual_rmse_px;
    residual_metrics["residual_mean_error_px"] = m.residual_mean_error_px;
    residual_metrics["residual_median_error_px"] = m.residual_median_error_px;
    residual_metrics["residual_max_error_px"]  = m.residual_max_error_px;
    residual_metrics["residual_view_count"] =
        static_cast<int>(m.residual_view_count);
    residual_metrics["residual_total_point_count"] =
        static_cast<int>(m.residual_total_point_count);
    residual_metrics["residual_corner_count"] =
        static_cast<int>(m.residual_corner_count);
    residual_metrics["residual_corners_over_warning_threshold"] =
        static_cast<int>(m.residual_corners_over_warning_threshold);
    residual_metrics["residual_corners_over_severe_threshold"] =
        static_cast<int>(m.residual_corners_over_severe_threshold);
    residual_metrics["residual_views_with_warning_corners"] =
        static_cast<int>(m.residual_views_with_warning_corners);
    residual_metrics["residual_views_with_severe_corners"] =
        static_cast<int>(m.residual_views_with_severe_corners);
    if (m.worst_corner_view_index >= 0) {
      residual_metrics["worst_corner_residual_norm_px"] =
          m.worst_corner_residual_norm_px;
      residual_metrics["worst_corner_view_index"] = m.worst_corner_view_index;
      if (!m.worst_corner_frame_path.empty()) {
        residual_metrics["worst_corner_frame_path"] = m.worst_corner_frame_path;
      }
      if (m.worst_corner_id >= 0) {
        residual_metrics["worst_corner_id"] = m.worst_corner_id;
      }
      if (m.worst_corner_row >= 0) {
        residual_metrics["worst_corner_row"] = m.worst_corner_row;
      }
      if (m.worst_corner_col >= 0) {
        residual_metrics["worst_corner_col"] = m.worst_corner_col;
      }
    }
    root["residual_metrics"] = residual_metrics;
  }

  YAML::Node checks;
  checks["result_success_ok"]            = report.checks.result_success_ok;
  checks["intrinsics_finite_ok"]         = report.checks.intrinsics_finite_ok;
  checks["principal_point_in_image_ok"]  = report.checks.principal_point_in_image_ok;
  checks["focal_length_positive_ok"]     = report.checks.focal_length_positive_ok;
  checks["distortion_finite_ok"]         = report.checks.distortion_finite_ok;
  checks["rms_reprojection_error_ok"]    = report.checks.rms_reprojection_error_ok;
  checks["minimum_view_count_ok"]        = report.checks.minimum_view_count_ok;
  checks["minimum_observation_count_ok"] = report.checks.minimum_observation_count_ok;
  if (report.reprojection_metrics.populated) {
    checks["reprojection_report_available_ok"] =
        report.checks.reprojection_report_available_ok;
    checks["reprojection_rmse_ok"]           = report.checks.reprojection_rmse_ok;
    checks["reprojection_max_error_ok"]      = report.checks.reprojection_max_error_ok;
    checks["reprojection_worst_view_rmse_ok"] =
        report.checks.reprojection_worst_view_rmse_ok;
    checks["reprojection_outlier_view_count_ok"] =
        report.checks.reprojection_outlier_view_count_ok;
  }
  if (report.residual_metrics.populated) {
    checks["residual_report_available_ok"] =
        report.checks.residual_report_available_ok;
    checks["residual_max_error_ok"] = report.checks.residual_max_error_ok;
    checks["residual_corner_outlier_count_ok"] =
        report.checks.residual_corner_outlier_count_ok;
    checks["residual_severe_corner_count_ok"] =
        report.checks.residual_severe_corner_count_ok;
    if (report.reprojection_metrics.populated) {
      checks["residual_metrics_match_reprojection_ok"] =
          report.checks.residual_metrics_match_reprojection_ok;
    }
  }
  root["checks"] = checks;

  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : report.warnings) {
    warns.push_back(w);
  }
  root["warnings"] = warns;

  YAML::Node rejections{YAML::NodeType::Sequence};
  for (const auto& r : report.rejection_reasons) {
    rejections.push_back(r);
  }
  root["rejection_reasons"] = rejections;

  return emit(root);
}

Status save_camera_intrinsics_quality_to_file(
    const CameraCalibrationQualityReport& report,
    const std::filesystem::path&          path) {
  auto txt = save_camera_intrinsics_quality_to_string(report);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
