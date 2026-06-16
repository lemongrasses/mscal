// Unit tests for camera intrinsics quality evaluation and YAML writer (M4f/M4g).

#include "check_macros.hpp"

#include <cmath>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/reports/quality_report.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::QualityStatus;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::calibration::camera_intrinsics::CameraCalibrationQualityProfile;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::CameraCornerResidual;
using mscal::calibration::camera_intrinsics::CameraReprojectionReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionResidualReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionViewReport;
using mscal::calibration::camera_intrinsics::CameraViewResiduals;
using mscal::calibration::camera_intrinsics::camera_calibration_quality_passed;
using mscal::calibration::camera_intrinsics::evaluate_camera_intrinsics_quality;
using mscal::calibration::camera_intrinsics::parse_camera_calibration_quality_profile;
using mscal::calibration::camera_intrinsics::save_camera_intrinsics_quality_to_string;

namespace {

CameraIntrinsicsCalibrationResult make_valid_result() {
  CameraIntrinsicsCalibrationResult r;
  r.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  r.solver_name  = "opencv_pinhole";
  r.camera_model = "pinhole";
  r.image_width  = 640;
  r.image_height = 480;
  r.fx           = 500.0;
  r.fy           = 505.0;
  r.cx           = 320.0;
  r.cy           = 240.0;
  r.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  r.rms_reprojection_error  = 0.25;
  r.observation_count       = 560;
  r.view_count              = 8;
  r.success                 = true;
  return r;
}

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

CameraReprojectionReport make_good_reprojection_report(std::size_t view_count = 8) {
  CameraReprojectionReport rep;
  rep.view_count         = view_count;
  rep.observation_count  = view_count * 70;
  rep.total_point_count  = rep.observation_count;
  rep.rmse_px            = 0.4;
  rep.mean_error_px      = 0.35;
  rep.median_error_px    = 0.3;
  rep.max_error_px       = 1.2;
  rep.min_error_px       = 0.01;
  for (std::size_t i = 0; i < view_count; ++i) {
    CameraReprojectionViewReport v;
    v.view_index    = i;
    v.point_count   = 70;
    v.pose_ok       = true;
    v.rmse_px       = 0.4;
    v.mean_error_px = 0.35;
    v.max_error_px  = 1.0;
    rep.views.push_back(v);
  }
  return rep;
}

CameraReprojectionResidualReport make_good_residual_report(
    std::size_t view_count = 8, std::size_t corners_per_view = 70,
    double corner_norm = 0.5) {
  CameraReprojectionResidualReport rep;
  rep.view_count         = view_count;
  rep.observation_count  = view_count * corners_per_view;
  rep.total_point_count  = rep.observation_count;
  rep.rmse_px            = 0.4;
  rep.mean_error_px      = 0.35;
  rep.median_error_px    = 0.3;
  rep.max_error_px       = 1.2;
  for (std::size_t i = 0; i < view_count; ++i) {
    CameraViewResiduals v;
    v.view_index  = i;
    v.frame_path  = "frame_" + std::to_string(i) + ".png";
    v.point_count = corners_per_view;
    v.rmse_px     = 0.4;
    v.max_error_px = corner_norm;
    for (std::size_t j = 0; j < corners_per_view; ++j) {
      CameraCornerResidual c;
      c.id               = static_cast<int>(j);
      c.row              = static_cast<int>(j / 10);
      c.col              = static_cast<int>(j % 10);
      c.residual_norm_px = corner_norm;
      v.corners.push_back(c);
    }
    rep.views.push_back(v);
  }
  return rep;
}

bool quality_status_line_is(const std::string& yaml, const std::string& status) {
  const std::string needle = "status: " + status;
  const auto pos = yaml.find(needle);
  if (pos == std::string::npos) {
    return false;
  }
  const auto after = pos + needle.size();
  if (after >= yaml.size()) {
    return true;
  }
  const char c = yaml[after];
  return c == '\n' || c == '\r';
}

}  // namespace

int main() {
  {
    auto q = evaluate_camera_intrinsics_quality(make_valid_result(),
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
    MSCAL_CHECK(q.checks.result_success_ok);
    MSCAL_CHECK(q.checks.minimum_view_count_ok);
    MSCAL_CHECK(q.checks.minimum_observation_count_ok);
  }

  {
    auto q = evaluate_camera_intrinsics_quality(make_valid_result(),
                                              CameraCalibrationQualityProfile::Relaxed);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(q.profile == std::string{"relaxed"});
  }

  {
    auto r = make_valid_result();
    r.fx = std::numeric_limits<double>::quiet_NaN();
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!camera_calibration_quality_passed(q));
    MSCAL_CHECK(!q.checks.intrinsics_finite_ok);
  }

  {
    auto r = make_valid_result();
    r.fx = -1.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.focal_length_positive_ok);
  }

  {
    auto r = make_valid_result();
    r.distortion_coefficients[0] = std::numeric_limits<double>::infinity();
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.distortion_finite_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.rms_reprojection_error = std::numeric_limits<double>::quiet_NaN();
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.rms_reprojection_error_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.rms_reprojection_error = 5.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.rms_reprojection_error_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.rms_reprojection_error = 5.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Relaxed);
    MSCAL_CHECK(q.checks.rms_reprojection_error_ok);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
  }

  {
    auto r = make_valid_result();
    r.view_count = 3;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.minimum_view_count_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.view_count = 2;
    r.observation_count = 140;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Relaxed);
    MSCAL_CHECK(q.checks.minimum_view_count_ok);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
  }

  {
    auto r = make_valid_result();
    r.observation_count = 50;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.minimum_observation_count_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.cx = 700.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.principal_point_in_image_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto r = make_valid_result();
    r.cx = 700.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Relaxed);
    MSCAL_CHECK(!q.checks.principal_point_in_image_ok);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
  }

  {
    auto r = make_valid_result();
    r.success = false;
    r.rejection_reasons = {"solver rejected"};
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Default);
    MSCAL_CHECK(!q.checks.result_success_ok);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(contains(q.rejection_reasons[0], "solver rejected") ||
                q.rejection_reasons.size() >= 2);
  }

  {
    MSCAL_CHECK(camera_calibration_quality_passed(
        evaluate_camera_intrinsics_quality(make_valid_result(),
                                           CameraCalibrationQualityProfile::Default)));
    auto r_fail = make_valid_result();
    r_fail.view_count = 1;
    MSCAL_CHECK(!camera_calibration_quality_passed(
        evaluate_camera_intrinsics_quality(r_fail,
                                           CameraCalibrationQualityProfile::Default)));
  }

  {
    auto txt = save_camera_intrinsics_quality_to_string(
        evaluate_camera_intrinsics_quality(make_valid_result(),
                                           CameraCalibrationQualityProfile::Default));
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "schema: mscal.quality_report.v1"));
    MSCAL_CHECK(contains(yaml, "calibration_type: camera_intrinsics"));
    MSCAL_CHECK(contains(yaml, "profile: default"));
    MSCAL_CHECK(quality_status_line_is(yaml, "passed"));
    MSCAL_CHECK(!quality_status_line_is(yaml, "pass"));
    MSCAL_CHECK(!quality_status_line_is(yaml, "warning"));
    MSCAL_CHECK(!quality_status_line_is(yaml, "fail"));
    MSCAL_CHECK(contains(yaml, "result_success_ok: true"));
    MSCAL_CHECK(contains(yaml, "minimum_view_count_ok: true"));
    MSCAL_CHECK(contains(yaml, "rejection_reasons:"));
    MSCAL_CHECK(contains(yaml, "quality_summary:"));
    MSCAL_CHECK(contains(yaml, "gate_results:"));
    MSCAL_CHECK(contains(yaml, "decision: pass"));
  }

  {
    auto r = make_valid_result();
    r.cx = 700.0;
    auto q = evaluate_camera_intrinsics_quality(r,
                                              CameraCalibrationQualityProfile::Relaxed);
    auto txt = save_camera_intrinsics_quality_to_string(q);
    MSCAL_CHECK(txt.ok());
    MSCAL_CHECK(quality_status_line_is(txt.value(), "passed_with_warnings"));
  }

  {
    MSCAL_CHECK(parse_camera_calibration_quality_profile("default").ok());
    MSCAL_CHECK(!parse_camera_calibration_quality_profile("unknown").ok());
  }

  // Reprojection-aware quality (M4t): no report preserves legacy pass.
  {
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(!q.reprojection_metrics.populated);
    MSCAL_CHECK(!q.checks.reprojection_report_available_ok);
  }

  {
    const auto rep = make_good_reprojection_report();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(q.reprojection_metrics.populated);
    MSCAL_CHECK(q.checks.reprojection_report_available_ok);
    MSCAL_CHECK(q.checks.reprojection_rmse_ok);
    MSCAL_CHECK(q.checks.reprojection_max_error_ok);
    MSCAL_CHECK(q.checks.reprojection_worst_view_rmse_ok);
    MSCAL_CHECK(q.checks.reprojection_outlier_view_count_ok);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
  }

  {
    auto rep = make_good_reprojection_report();
    rep.max_error_px = 6.0;
    rep.views[0].max_error_px = 6.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(!q.checks.reprojection_max_error_ok);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
  }

  {
    auto rep = make_good_reprojection_report();
    rep.views[0].rmse_px = 3.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(!q.checks.reprojection_worst_view_rmse_ok);
  }

  {
    auto rep = make_good_reprojection_report(20);
    rep.views[0].max_error_px = 4.0;
    rep.views[1].max_error_px = 4.0;
    rep.max_error_px = 4.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(!q.checks.reprojection_outlier_view_count_ok);
    MSCAL_CHECK_EQ(q.reprojection_metrics.views_over_max_error_threshold,
                   static_cast<std::size_t>(2));
  }

  {
    auto rep = make_good_reprojection_report();
    rep.max_error_px = 20.0;
    rep.views[0].max_error_px = 20.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!camera_calibration_quality_passed(q));
  }

  {
    auto rep = make_good_reprojection_report();
    rep.rmse_px = std::numeric_limits<double>::quiet_NaN();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.reprojection_rmse_ok);
  }

  {
    auto rep = make_good_reprojection_report();
    rep.max_error_px = std::numeric_limits<double>::infinity();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.reprojection_max_error_ok);
  }

  {
    auto rep = make_good_reprojection_report();
    rep.rmse_px = 8.0;
    auto q_default = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &rep);
    auto q_relaxed = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Relaxed, &rep);
    MSCAL_CHECK(q_default.status == QualityStatus::Failed);
    MSCAL_CHECK(q_relaxed.status == QualityStatus::Passed);
    MSCAL_CHECK(q_relaxed.checks.reprojection_rmse_ok);
  }

  {
    const auto rep = make_good_reprojection_report();
    auto txt = save_camera_intrinsics_quality_to_string(
        evaluate_camera_intrinsics_quality(make_valid_result(),
                                             CameraCalibrationQualityProfile::Default,
                                             &rep));
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "reprojection_metrics:"));
    MSCAL_CHECK(contains(yaml, "reprojection_rmse_px:"));
    MSCAL_CHECK(contains(yaml, "worst_view_max_error_px:"));
    MSCAL_CHECK(contains(yaml, "reprojection_report_available_ok: true"));
    MSCAL_CHECK(contains(yaml, "reprojection_max_error_ok: true"));
  }

  // Residual-aware quality (M5z).
  {
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        nullptr);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(!q.residual_metrics.populated);
    MSCAL_CHECK(!q.checks.residual_report_available_ok);
  }

  {
    const auto residual = make_good_residual_report();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.residual_metrics.populated);
    MSCAL_CHECK(q.checks.residual_report_available_ok);
    MSCAL_CHECK(q.checks.residual_max_error_ok);
    MSCAL_CHECK(q.checks.residual_corner_outlier_count_ok);
    MSCAL_CHECK(q.checks.residual_severe_corner_count_ok);
  }

  {
    const auto reproj   = make_good_reprojection_report();
    const auto residual = make_good_residual_report();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &reproj,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::Passed);
    MSCAL_CHECK(q.checks.residual_metrics_match_reprojection_ok);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
  }

  {
    auto residual = make_good_residual_report();
    residual.max_error_px = 6.0;
    residual.views[0].corners[0].residual_norm_px = 6.0;
    residual.views[0].max_error_px                = 6.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(!q.checks.residual_max_error_ok);
    MSCAL_CHECK(camera_calibration_quality_passed(q));
  }

  {
    auto residual = make_good_residual_report();
    residual.max_error_px = 16.0;
    residual.views[0].corners[0].residual_norm_px = 16.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.residual_max_error_ok);
    MSCAL_CHECK(!camera_calibration_quality_passed(q));
  }

  {
    auto residual = make_good_residual_report(1, 100, 0.5);
    residual.views[0].corners[0].residual_norm_px = 3.5;
    residual.views[0].corners[1].residual_norm_px = 3.5;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(!q.checks.residual_corner_outlier_count_ok);
  }

  {
    auto residual = make_good_residual_report(1, 100, 0.5);
    residual.views[0].corners[0].residual_norm_px = 11.0;
    residual.views[0].corners[1].residual_norm_px = 11.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.residual_severe_corner_count_ok);
  }

  {
    auto residual = make_good_residual_report(1, 100, 0.5);
    residual.views[0].corners[0].residual_norm_px = 6.0;
    residual.views[0].max_error_px                = 6.0;
    residual.max_error_px                       = 6.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(q.checks.residual_severe_corner_count_ok);
  }

  {
    auto reproj   = make_good_reprojection_report();
    auto residual = make_good_residual_report();
    residual.rmse_px = 99.0;
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, &reproj,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
    MSCAL_CHECK(!q.checks.residual_metrics_match_reprojection_ok);
  }

  {
    auto residual = make_good_residual_report();
    residual.rmse_px = std::numeric_limits<double>::quiet_NaN();
    auto q = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    MSCAL_CHECK(q.status == QualityStatus::Failed);
  }

  {
    auto residual = make_good_residual_report(1, 100, 0.5);
    residual.views[0].corners[0].residual_norm_px = 3.5;
    residual.views[0].corners[1].residual_norm_px = 3.5;
    residual.views[0].corners[2].residual_norm_px = 3.5;
    residual.views[0].corners[3].residual_norm_px = 3.5;
    residual.views[0].corners[4].residual_norm_px = 3.5;
    auto q_default = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Default, nullptr,
        &residual);
    auto q_relaxed = evaluate_camera_intrinsics_quality(
        make_valid_result(), CameraCalibrationQualityProfile::Relaxed, nullptr,
        &residual);
    MSCAL_CHECK(q_default.status == QualityStatus::PassedWithWarnings);
    MSCAL_CHECK(q_relaxed.status == QualityStatus::Passed);
    MSCAL_CHECK(q_relaxed.checks.residual_corner_outlier_count_ok);
  }

  {
    const auto reproj   = make_good_reprojection_report();
    const auto residual = make_good_residual_report();
    auto txt = save_camera_intrinsics_quality_to_string(
        evaluate_camera_intrinsics_quality(make_valid_result(),
                                           CameraCalibrationQualityProfile::Default,
                                           &reproj, &residual));
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "residual_metrics:"));
    MSCAL_CHECK(contains(yaml, "residual_rmse_px:"));
    MSCAL_CHECK(contains(yaml, "residual_report_available_ok: true"));
    MSCAL_CHECK(contains(yaml, "residual_metrics_match_reprojection_ok: true"));
    MSCAL_CHECK(contains(yaml, "residual_max_error_ok: true"));
    MSCAL_CHECK(contains(yaml, "worst_corner_residual_norm_px:"));
    MSCAL_CHECK(contains(yaml, "gate_results:"));
    MSCAL_CHECK(contains(yaml, "decision_summary:"));
  }

  {
    auto r = make_valid_result();
    r.view_count = 3;
    const auto reproj   = make_good_reprojection_report(3);
    const auto residual = make_good_residual_report(3);
    auto q = evaluate_camera_intrinsics_quality(
        r, CameraCalibrationQualityProfile::Default, &reproj, &residual);
    auto txt = save_camera_intrinsics_quality_to_string(q);
    MSCAL_CHECK(txt.ok());
    MSCAL_CHECK(contains(txt.value(), "decision: fail"));
    MSCAL_CHECK(contains(txt.value(), "minimum_view_count"));
  }

  MSCAL_TEST_REPORT("camera_intrinsics_quality");
}
