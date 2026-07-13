// Unit tests for camera calibration markdown report (M5ac).

#include "check_macros.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_calibration_report_markdown.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp"
#include "mscal/calibration/camera_intrinsics/camera_quality_diagnostics.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/reports/quality_report.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::QualityStatus;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::calibration::camera_intrinsics::CameraCalibrationQualityGateResult;
using mscal::calibration::camera_intrinsics::CameraCalibrationQualityReport;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::CameraReprojectionReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionResidualReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionViewReport;
using mscal::calibration::camera_intrinsics::save_camera_calibration_report_markdown_to_file;
using mscal::calibration::camera_intrinsics::save_camera_calibration_report_markdown_to_string;

namespace {

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

CameraIntrinsicsCalibrationResult make_result() {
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
  r.distortion_coefficients = {0.01, -0.02, 0.001, 0.0, 0.0};
  r.rms_reprojection_error  = 0.25;
  r.observation_count       = 560;
  r.view_count              = 8;
  r.success                 = true;
  return r;
}

CameraCalibrationQualityReport make_quality(QualityStatus status) {
  CameraCalibrationQualityReport q;
  q.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  q.solver_name  = "opencv_pinhole";
  q.camera_model = "pinhole";
  q.profile      = "default";
  q.status       = status;
  q.view_count   = 8;
  q.observation_count = 560;
  q.checks.result_success_ok = true;
  q.checks.intrinsics_finite_ok = true;
  q.reprojection_metrics.populated = true;
  q.reprojection_metrics.reprojection_rmse_px = 0.4;
  q.reprojection_metrics.reprojection_mean_error_px = 0.35;
  q.reprojection_metrics.reprojection_median_error_px = 0.3;
  q.reprojection_metrics.reprojection_max_error_px = 1.2;
  q.reprojection_metrics.worst_view_rmse_px = 0.55;
  q.reprojection_metrics.worst_view_max_error_px = 1.5;
  q.reprojection_metrics.views_over_max_error_threshold = 0;
  q.reprojection_metrics.views_over_rmse_threshold = 0;
  q.residual_metrics.populated = true;
  q.residual_metrics.residual_rmse_px = 0.4;
  q.residual_metrics.residual_mean_error_px = 0.35;
  q.residual_metrics.residual_median_error_px = 0.3;
  q.residual_metrics.residual_max_error_px = 1.1;
  q.residual_metrics.residual_corner_count = 560;
  q.residual_metrics.residual_corners_over_warning_threshold = 2;
  q.residual_metrics.residual_corners_over_severe_threshold = 0;
  q.residual_metrics.worst_corner_view_index = 3;
  q.residual_metrics.worst_corner_frame_path = "/frames/view_003.png";
  q.residual_metrics.worst_corner_id = 42;
  q.residual_metrics.worst_corner_row = 4;
  q.residual_metrics.worst_corner_col = 7;
  q.residual_metrics.worst_corner_residual_norm_px = 1.1;
  q.quality_summary.view_count = 8;
  q.quality_summary.correspondence_count = 560;
  q.quality_summary.rms_reprojection_error_px = 0.25;
  q.quality_summary.max_reprojection_error_px = 1.2;
  q.quality_summary.decision_summary = "All quality gates passed.";
  CameraCalibrationQualityGateResult pass_gate;
  pass_gate.name              = "minimum_view_count";
  pass_gate.decision          = "pass";
  pass_gate.value             = 8.0;
  pass_gate.failure_threshold = 5.0;
  pass_gate.reason            = "view count meets profile minimum";
  q.gate_results.push_back(pass_gate);
  return q;
}

CameraReprojectionReport make_reproj() {
  CameraReprojectionReport rep;
  rep.total_point_count = 560;
  rep.rmse_px           = 0.4;
  rep.mean_error_px     = 0.35;
  rep.median_error_px   = 0.3;
  rep.max_error_px      = 1.2;
  for (std::size_t i = 0; i < 6; ++i) {
    CameraReprojectionViewReport v;
    v.view_index  = i;
    v.frame_path  = "/frames/view_" + std::to_string(i) + ".png";
    v.point_count = 70;
    v.rmse_px     = 0.4;
    v.max_error_px = 0.5 + static_cast<double>(i) * 0.2;
    rep.views.push_back(v);
  }
  return rep;
}

}  // namespace

#define REQUIRE_CONTAINS(text, needle) \
  MSCAL_CHECK(contains((text), (needle)))

int main() {
  const auto result  = make_result();
  const auto quality = make_quality(QualityStatus::Passed);
  const auto reproj  = make_reproj();

  // 1. Valid synthetic data produces markdown string.
  auto md = save_camera_calibration_report_markdown_to_string(
      result, quality, &reproj, nullptr);
  MSCAL_CHECK(md.ok());
  const std::string text = md.value();
  MSCAL_CHECK(!text.empty());

  // 2. Report includes title.
  REQUIRE_CONTAINS(text, "# Camera Calibration Report");

  // 3. sensor_id, solver_name, camera_model.
  REQUIRE_CONTAINS(text, "cam0");
  REQUIRE_CONTAINS(text, "opencv_pinhole");
  REQUIRE_CONTAINS(text, "pinhole");

  // 4. Intrinsics.
  REQUIRE_CONTAINS(text, "## Intrinsics");
  REQUIRE_CONTAINS(text, "| fx |");
  REQUIRE_CONTAINS(text, "| fy |");

  // 5. Quality status.
  REQUIRE_CONTAINS(text, "## Quality");
  REQUIRE_CONTAINS(text, "passed");
  REQUIRE_CONTAINS(text, "## Quality Gate Decisions");
  REQUIRE_CONTAINS(text, "correspondence_count:");

  // 6. Reprojection metrics.
  REQUIRE_CONTAINS(text, "## Reprojection Metrics");
  REQUIRE_CONTAINS(text, "rmse_px:");

  // 7. Residual metrics when residual report metrics populated in quality.
  REQUIRE_CONTAINS(text, "## Residual Metrics");
  REQUIRE_CONTAINS(text, "residual_rmse_px:");
  REQUIRE_CONTAINS(text, "residual_corner_count:");
  REQUIRE_CONTAINS(text, "view_index: 3");

  // 8. Residual unavailable when neither quality nor residual report.
  auto q_no_res = make_quality(QualityStatus::Passed);
  q_no_res.residual_metrics = {};
  auto md_no_res = save_camera_calibration_report_markdown_to_string(
      result, q_no_res, &reproj, nullptr);
  MSCAL_CHECK(md_no_res.ok());
  REQUIRE_CONTAINS(md_no_res.value(), "Residual metrics unavailable.");

  // 9. Top views.
  REQUIRE_CONTAINS(text, "## Top Views");
  REQUIRE_CONTAINS(text, "max_error_px");

  // 10. File write works.
  const auto tmp = std::filesystem::temp_directory_path() /
                   "mscal_calibration_report_test.md";
  std::error_code ec;
  std::filesystem::remove(tmp, ec);
  MSCAL_CHECK(save_camera_calibration_report_markdown_to_file(
                  result, quality, &reproj, nullptr, tmp)
                  .ok());
  MSCAL_CHECK(std::filesystem::exists(tmp));
  std::ifstream in(tmp);
  std::string file_text((std::istreambuf_iterator<char>(in)),
                        std::istreambuf_iterator<char>());
  REQUIRE_CONTAINS(file_text, "Camera Calibration Report");
  std::filesystem::remove(tmp, ec);

  // 11. Missing optional fields render n/a.
  CameraIntrinsicsCalibrationResult r_nan = result;
  r_nan.fx = std::numeric_limits<double>::quiet_NaN();
  auto md_nan = save_camera_calibration_report_markdown_to_string(
      r_nan, quality, nullptr, nullptr);
  MSCAL_CHECK(md_nan.ok());
  REQUIRE_CONTAINS(md_nan.value(), "| fx | n/a |");
  REQUIRE_CONTAINS(md_nan.value(), "total_point_count: n/a");

  // 12. Failed quality status appears clearly.
  auto q_fail = make_quality(QualityStatus::Failed);
  q_fail.rejection_reasons.push_back("minimum_view_count_ok failed");
  q_fail.quality_summary.decision_summary =
      "Quality failed: view_count 3 below profile minimum 5";
  q_fail.gate_results.clear();
  CameraCalibrationQualityGateResult fail_gate;
  fail_gate.name              = "minimum_view_count";
  fail_gate.decision          = "fail";
  fail_gate.value             = 3.0;
  fail_gate.failure_threshold = 5.0;
  fail_gate.reason            = "view_count 3 below profile minimum 5";
  q_fail.gate_results.push_back(fail_gate);
  auto md_fail = save_camera_calibration_report_markdown_to_string(
      result, q_fail, &reproj, nullptr);
  MSCAL_CHECK(md_fail.ok());
  REQUIRE_CONTAINS(md_fail.value(), "failed");
  REQUIRE_CONTAINS(md_fail.value(), "**QUALITY GATE FAILED**");
  REQUIRE_CONTAINS(md_fail.value(), "minimum_view_count_ok failed");
  REQUIRE_CONTAINS(md_fail.value(), "## Quality Gate Decisions");
  REQUIRE_CONTAINS(md_fail.value(), "| minimum_view_count |");

  // 13. M7a quality-diagnostics section: unavailable without diagnostics.
  REQUIRE_CONTAINS(text, "## Quality Diagnostics");
  REQUIRE_CONTAINS(text, "Quality diagnostics unavailable.");

  // 14. Diagnostics render aggregates, worst-view table, informational label.
  const auto diagnostics =
      mscal::calibration::camera_intrinsics::compute_camera_quality_diagnostics(
          reproj);
  auto md_diag = save_camera_calibration_report_markdown_to_string(
      result, quality, &reproj, nullptr, &diagnostics);
  MSCAL_CHECK(md_diag.ok());
  REQUIRE_CONTAINS(md_diag.value(), "## Quality Diagnostics");
  REQUIRE_CONTAINS(md_diag.value(), "calibrated_view_count: 6");
  REQUIRE_CONTAINS(md_diag.value(), "total_observation_count: 560");
  REQUIRE_CONTAINS(md_diag.value(), "median_view_rmse_px:");
  REQUIRE_CONTAINS(md_diag.value(), "p95_view_rmse_px:");
  REQUIRE_CONTAINS(md_diag.value(), "max_view_rmse_px:");
  REQUIRE_CONTAINS(md_diag.value(),
                   "(informational only; no views were removed)");
  REQUIRE_CONTAINS(md_diag.value(), "median_mad_z3");
  REQUIRE_CONTAINS(md_diag.value(), "### Worst Views by Per-View RMS");
  REQUIRE_CONTAINS(md_diag.value(), "| worst_rank | view_index | frame_path |");
  REQUIRE_CONTAINS(md_diag.value(), "/frames/view_0.png");
  REQUIRE_CONTAINS(md_diag.value(), "view_quality.csv");
  REQUIRE_CONTAINS(md_diag.value(), "quality_summary.yaml");
  MSCAL_CHECK(!contains(md_diag.value(), "Quality diagnostics unavailable."));

  // 15. M7b dataset-preflight section: unavailable without preflight data.
  REQUIRE_CONTAINS(text, "## Dataset Preflight");
  REQUIRE_CONTAINS(text, "Dataset preflight diagnostics unavailable.");

  // 16. Preflight renders readiness, counts, and advisory findings.
  {
    namespace ci = mscal::calibration::camera_intrinsics;
    ci::CameraPreflightInput input;
    input.sensor_id    = "camera:cam0";
    input.image_width  = 640;
    input.image_height = 480;
    input.total_input_frame_count = 8;
    for (std::size_t i = 0; i < 6; ++i) {
      ci::CameraPreflightViewInput v;
      v.view_index = i;
      v.frame_path = "/frames/view_" + std::to_string(i) + ".png";
      v.detected   = true;
      for (int k = 0; k < 4; ++k) {
        v.image_points_px.emplace_back(
            100.0 + 40.0 * static_cast<double>(i) + 10.0 * (k % 2),
            120.0 + 10.0 * (k / 2));
      }
      input.views.push_back(std::move(v));
    }
    const auto preflight = ci::compute_camera_dataset_preflight(input);
    auto md_pre = save_camera_calibration_report_markdown_to_string(
        result, quality, &reproj, nullptr, nullptr, &preflight);
    MSCAL_CHECK(md_pre.ok());
    REQUIRE_CONTAINS(md_pre.value(), "## Dataset Preflight");
    REQUIRE_CONTAINS(md_pre.value(), "readiness:");
    REQUIRE_CONTAINS(md_pre.value(),
                     "(advisory only; does not replace the quality gate)");
    REQUIRE_CONTAINS(md_pre.value(), "total_input_frame_count: 8");
    REQUIRE_CONTAINS(md_pre.value(), "detected_view_count: 6");
    REQUIRE_CONTAINS(md_pre.value(), "advisory findings:");
    MSCAL_CHECK(
        !contains(md_pre.value(), "Dataset preflight diagnostics unavailable."));
  }

  MSCAL_TEST_REPORT("camera_calibration_report_markdown");
}
