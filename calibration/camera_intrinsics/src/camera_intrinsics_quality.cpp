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

ProfileThresholds thresholds_for(CameraCalibrationQualityProfile profile) {
  switch (profile) {
    case CameraCalibrationQualityProfile::Relaxed:
      return {10.0, 1, 4, true};
    case CameraCalibrationQualityProfile::Default:
      return {2.0, 5, 100, false};
  }
  return {2.0, 5, 100, false};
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
    CameraCalibrationQualityProfile          profile) {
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

  YAML::Node checks;
  checks["result_success_ok"]            = report.checks.result_success_ok;
  checks["intrinsics_finite_ok"]         = report.checks.intrinsics_finite_ok;
  checks["principal_point_in_image_ok"]  = report.checks.principal_point_in_image_ok;
  checks["focal_length_positive_ok"]     = report.checks.focal_length_positive_ok;
  checks["distortion_finite_ok"]         = report.checks.distortion_finite_ok;
  checks["rms_reprojection_error_ok"]    = report.checks.rms_reprojection_error_ok;
  checks["minimum_view_count_ok"]        = report.checks.minimum_view_count_ok;
  checks["minimum_observation_count_ok"] = report.checks.minimum_observation_count_ok;
  root["checks"]                         = checks;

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
