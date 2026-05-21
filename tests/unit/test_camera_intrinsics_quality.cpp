// Unit tests for camera intrinsics quality evaluation and YAML writer (M4f/M4g).

#include "check_macros.hpp"

#include <cmath>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/reports/quality_report.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::QualityStatus;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::calibration::camera_intrinsics::CameraCalibrationQualityProfile;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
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

  MSCAL_TEST_REPORT("camera_intrinsics_quality");
}
