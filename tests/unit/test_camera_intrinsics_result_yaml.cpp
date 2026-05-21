// Unit tests for M4d camera intrinsics result.yaml writer.

#include "check_macros.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result_yaml.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::save_camera_intrinsics_result_to_file;
using mscal::calibration::camera_intrinsics::save_camera_intrinsics_result_to_string;
using mscal::calibration::camera_intrinsics::validate_camera_intrinsics_result_for_yaml;

namespace {

CameraIntrinsicsCalibrationResult make_valid_result() {
  CameraIntrinsicsCalibrationResult r;
  r.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  r.solver_name  = "fake_intrinsics_solver";
  r.camera_model = "pinhole";
  r.image_width  = 640;
  r.image_height = 480;
  r.fx           = 500.0;
  r.fy           = 501.0;
  r.cx           = 320.0;
  r.cy           = 240.0;
  r.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  r.rms_reprojection_error  = 0.25;
  r.observation_count       = 140;
  r.view_count              = 2;
  r.success                 = true;
  r.warnings.push_back("note: synthetic");
  return r;
}

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

}  // namespace

int main() {
  const auto valid = make_valid_result();

  {
    MSCAL_CHECK(validate_camera_intrinsics_result_for_yaml(valid).ok());
    auto txt = save_camera_intrinsics_result_to_string(valid);
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "schema: mscal.camera_intrinsics.v1"));
    MSCAL_CHECK(contains(yaml, "sensor_id: camera:cam0"));
    MSCAL_CHECK(contains(yaml, "solver_name: fake_intrinsics_solver"));
    MSCAL_CHECK(contains(yaml, "camera_model: pinhole"));
    MSCAL_CHECK(contains(yaml, "width: 640"));
    MSCAL_CHECK(contains(yaml, "height: 480"));
    MSCAL_CHECK(contains(yaml, "fx: 500"));
    MSCAL_CHECK(contains(yaml, "fy: 501"));
    MSCAL_CHECK(contains(yaml, "cx: 320"));
    MSCAL_CHECK(contains(yaml, "cy: 240"));
    MSCAL_CHECK(contains(yaml, "coefficients:"));
    MSCAL_CHECK(contains(yaml, "rms_reprojection_error: 0.25"));
    MSCAL_CHECK(contains(yaml, "reprojection_rmse_px: 0.25"));
    MSCAL_CHECK(contains(yaml, "observation_count: 140"));
    MSCAL_CHECK(contains(yaml, "view_count: 2"));
    MSCAL_CHECK(contains(yaml, "frames_used: 2"));
    MSCAL_CHECK(contains(yaml, "note: synthetic"));
    MSCAL_CHECK(contains(yaml, "model: pinhole_radtan"));
    MSCAL_CHECK(contains(yaml, "type: radtan"));
    MSCAL_CHECK(contains(yaml, "success: true"));
  }

  {
    const auto dir = std::filesystem::temp_directory_path();
    const auto path = dir / "mscal_test_camera_intrinsics_result.yaml";
    std::filesystem::remove(path);
    MSCAL_CHECK(save_camera_intrinsics_result_to_file(valid, path).ok());
    MSCAL_CHECK(std::filesystem::exists(path));
    std::ifstream in{path};
    std::string file_text{
        std::istreambuf_iterator<char>(in),
        std::istreambuf_iterator<char>()};
    MSCAL_CHECK(contains(file_text, "solver_name: fake_intrinsics_solver"));
    MSCAL_CHECK(contains(file_text, "schema: mscal.camera_intrinsics.v1"));
    std::filesystem::remove(path);
  }

  {
    auto r = valid;
    r.rejection_reasons = {"too few views"};
    r.success           = false;
    auto txt = save_camera_intrinsics_result_to_string(r);
    MSCAL_CHECK(txt.ok());
    MSCAL_CHECK(contains(txt.value(), "success: false"));
    MSCAL_CHECK(contains(txt.value(), "too few views"));
  }

  {
    auto r = valid;
    r.image_width = 0;
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.fx = std::numeric_limits<double>::quiet_NaN();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.distortion_coefficients[0] = std::numeric_limits<double>::infinity();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.rms_reprojection_error = std::numeric_limits<double>::quiet_NaN();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.solver_name.clear();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.camera_model.clear();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    auto r = valid;
    r.success = false;
    r.rejection_reasons.clear();
    MSCAL_CHECK(!save_camera_intrinsics_result_to_string(r).ok());
  }

  {
    const auto bad_path = std::filesystem::path{"/nonexistent_mscal_dir_xyz"} /
                          "result.yaml";
    MSCAL_CHECK(!save_camera_intrinsics_result_to_file(valid, bad_path).ok());
    MSCAL_CHECK_EQ(save_camera_intrinsics_result_to_file(valid, bad_path).code(),
                   ErrorCode::IoError);
  }

  MSCAL_TEST_REPORT("camera_intrinsics_result_yaml");
}
