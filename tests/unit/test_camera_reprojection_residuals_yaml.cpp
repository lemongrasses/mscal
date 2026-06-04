// Unit tests for M5t camera reprojection residual report YAML writer.

#include "check_macros.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals_yaml.hpp"
#include "mscal/core/error_codes.hpp"

using mscal::ErrorCode;
using mscal::calibration::camera_intrinsics::CameraCornerResidual;
using mscal::calibration::camera_intrinsics::CameraReprojectionResidualReport;
using mscal::calibration::camera_intrinsics::CameraViewResiduals;
using mscal::calibration::camera_intrinsics::
    save_camera_reprojection_residual_report_to_file;
using mscal::calibration::camera_intrinsics::
    save_camera_reprojection_residual_report_to_string;
using mscal::calibration::camera_intrinsics::
    validate_camera_reprojection_residual_report_for_yaml;

namespace {

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

CameraCornerResidual make_corner(int id, int row, int col, double ox, double oy,
                                 double px, double py) {
  CameraCornerResidual c;
  c.id          = id;
  c.row         = row;
  c.col         = col;
  c.observed_x  = ox;
  c.observed_y  = oy;
  c.projected_x = px;
  c.projected_y = py;
  c.residual_x  = px - ox;
  c.residual_y  = py - oy;
  c.residual_norm_px =
      std::sqrt(c.residual_x * c.residual_x + c.residual_y * c.residual_y);
  return c;
}

CameraReprojectionResidualReport make_valid_report() {
  CameraReprojectionResidualReport report;
  report.sensor_id    = "camera:cam0";
  report.solver_name  = "opencv_pinhole";
  report.camera_model = "pinhole";
  report.image_width  = 64;
  report.image_height = 48;
  report.view_count         = 2;
  report.observation_count  = 2;
  report.total_point_count  = 7;
  report.rmse_px            = 0.42;
  report.mean_error_px      = 0.31;
  report.median_error_px    = 0.28;
  report.max_error_px       = 1.20;

  CameraViewResiduals view0;
  view0.view_index    = 0;
  view0.frame_path    = "frame_a.png";
  view0.timestamp_ns  = 1000000000LL;
  view0.pose_ok       = true;
  view0.point_count   = 4;
  view0.rmse_px       = 0.35;
  view0.mean_error_px = 0.27;
  view0.max_error_px  = 0.60;
  view0.corners.push_back(make_corner(0, 0, 0, 10.0, 10.0, 10.2, 9.9));
  view0.corners.push_back(make_corner(1, 0, 1, 52.0, 10.0, 52.1, 10.1));
  view0.corners.push_back(make_corner(8, 1, 0, 12.0, 38.0, 12.0, 38.2));
  view0.corners.push_back(make_corner(9, 1, 1, 52.0, 38.0, 51.8, 38.1));

  CameraViewResiduals view1;
  view1.view_index    = 1;
  view1.frame_path    = "frame_b_worst.png";
  view1.timestamp_ns  = 2000000000LL;
  view1.pose_ok       = true;
  view1.point_count   = 3;
  view1.rmse_px       = 0.85;
  view1.mean_error_px = 0.72;
  view1.max_error_px  = 1.20;
  view1.corners.push_back(make_corner(0, 0, 0, 14.0, 12.0, 15.0, 12.5));
  view1.corners.push_back(make_corner(1, 0, 1, 50.0, 12.0, 49.0, 11.0));
  view1.corners.push_back(make_corner(8, 1, 0, 14.0, 36.0, 14.2, 36.3));

  report.views = {view0, view1};
  return report;
}

}  // namespace

int main() {
  const auto valid = make_valid_report();

  {
    MSCAL_CHECK(validate_camera_reprojection_residual_report_for_yaml(valid).ok());
    auto txt = save_camera_reprojection_residual_report_to_string(valid);
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "schema: mscal.camera_reprojection_residuals.v1"));
    MSCAL_CHECK(contains(yaml, "residual_convention:"));
    MSCAL_CHECK(contains(yaml, "projected_x_minus_observed_x"));
    MSCAL_CHECK(contains(yaml, "views:"));
    MSCAL_CHECK(contains(yaml, "corners:"));
    MSCAL_CHECK(contains(yaml, "observed_x:"));
    MSCAL_CHECK(contains(yaml, "projected_x:"));
    MSCAL_CHECK(contains(yaml, "residual_x:"));
    MSCAL_CHECK(contains(yaml, "residual_y:"));
    MSCAL_CHECK(contains(yaml, "residual_norm_px:"));
    MSCAL_CHECK(contains(yaml, "frame_b_worst.png"));
  }

  {
    const auto dir  = std::filesystem::temp_directory_path();
    const auto path = dir / "mscal_test_camera_reprojection_residuals.yaml";
    std::filesystem::remove(path);
    MSCAL_CHECK(save_camera_reprojection_residual_report_to_file(valid, path).ok());
    MSCAL_CHECK(std::filesystem::exists(path));
    std::ifstream in{path};
    std::string file_text{std::istreambuf_iterator<char>(in),
                          std::istreambuf_iterator<char>()};
    MSCAL_CHECK(contains(file_text, "schema: mscal.camera_reprojection_residuals.v1"));
    std::filesystem::remove(path);
  }

  {
    auto r = valid;
    r.warnings.push_back("note: synthetic fixture");
    auto txt = save_camera_reprojection_residual_report_to_string(r);
    MSCAL_CHECK(txt.ok());
    MSCAL_CHECK(contains(txt.value(), "note: synthetic fixture"));
  }

  {
    auto r = valid;
    r.warnings.clear();
    r.rejection_reasons.clear();
    auto txt = save_camera_reprojection_residual_report_to_string(r);
    MSCAL_CHECK(txt.ok());
    MSCAL_CHECK(contains(txt.value(), "warnings:"));
    MSCAL_CHECK(contains(txt.value(), "rejection_reasons:"));
  }

  {
    auto r = valid;
    r.image_width = 0;
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.rmse_px = std::numeric_limits<double>::quiet_NaN();
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.views[0].corners[0].residual_x =
        std::numeric_limits<double>::quiet_NaN();
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.views[0].corners[0].residual_norm_px = -0.1;
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.views[0].point_count = 99;
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.solver_name.clear();
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    auto r = valid;
    r.camera_model.clear();
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_string(r).ok());
  }

  {
    const auto bad_path =
        std::filesystem::path{"/nonexistent_mscal_dir_xyz"} / "residuals.yaml";
    MSCAL_CHECK(!save_camera_reprojection_residual_report_to_file(valid, bad_path).ok());
    MSCAL_CHECK_EQ(save_camera_reprojection_residual_report_to_file(valid, bad_path).code(),
                   ErrorCode::IoError);
  }

  MSCAL_TEST_REPORT("camera_reprojection_residuals_yaml");
}
