// Unit tests for M5u OpenCV per-corner residual report vs compact reprojection report.

#include "check_macros.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "mscal/backend/opencv_intrinsics/opencv_camera_intrinsics_solver.hpp"
#include "mscal/backend/opencv_intrinsics/opencv_camera_reprojection_report.hpp"
#include "mscal/backend/opencv_intrinsics/opencv_camera_reprojection_residual_report.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp"
#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals_yaml.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetObservation;
using mscal::TargetType;
using mscal::backend::opencv_intrinsics::compute_camera_reprojection_report_opencv;
using mscal::backend::opencv_intrinsics::compute_camera_reprojection_residual_report_opencv;
using mscal::backend::opencv_intrinsics::register_opencv_camera_intrinsics_solver;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsSolverRegistry;
using mscal::calibration::camera_intrinsics::save_camera_reprojection_residual_report_to_string;

namespace {

constexpr int kImageWidth  = 640;
constexpr int kImageHeight = 480;
constexpr int kBoardRows   = 7;
constexpr int kBoardCols   = 10;
constexpr double kSquareM  = 0.04;
constexpr int kNumViews    = 8;

constexpr double kGtFx = 500.0;
constexpr double kGtFy = 505.0;
constexpr double kGtCx = 320.0;
constexpr double kGtCy = 240.0;

constexpr double kMetricTol = 1e-9;

bool contains(const std::string& haystack, const std::string& needle) {
  return haystack.find(needle) != std::string::npos;
}

bool is_finite(double v) {
  return std::isfinite(v);
}

bool near(double a, double b, double tol = kMetricTol) {
  return std::abs(a - b) <= tol;
}

cv::Mat make_ground_truth_camera_matrix() {
  cv::Mat k = cv::Mat::eye(3, 3, CV_64F);
  k.at<double>(0, 0) = kGtFx;
  k.at<double>(1, 1) = kGtFy;
  k.at<double>(0, 2) = kGtCx;
  k.at<double>(1, 2) = kGtCy;
  return k;
}

std::vector<cv::Point3f> make_checkerboard_object_points() {
  std::vector<cv::Point3f> pts;
  pts.reserve(static_cast<std::size_t>(kBoardRows * kBoardCols));
  for (int r = 0; r < kBoardRows; ++r) {
    for (int c = 0; c < kBoardCols; ++c) {
      pts.emplace_back(static_cast<float>(c * kSquareM),
                       static_cast<float>(r * kSquareM),
                       0.0f);
    }
  }
  return pts;
}

TargetObservation make_observation_from_projection(
    std::size_t view_index,
    const std::string& frame_path,
    int64_t timestamp_ns,
    const std::vector<cv::Point3f>& board,
    const cv::Mat& rvec,
    const cv::Mat& tvec,
    const cv::Mat& camera_matrix,
    const cv::Mat& dist_coeffs) {
  std::vector<cv::Point2f> projected;
  cv::projectPoints(board, rvec, tvec, camera_matrix, dist_coeffs, projected);

  TargetObservation obs;
  obs.camera_id   = SensorId{SensorKind::Camera, "cam0"};
  obs.target_type = TargetType::Checkerboard;
  obs.t           = mscal::Timestamp::from_nanoseconds(timestamp_ns);
  obs.quality.notes =
      "frame_index=" + std::to_string(view_index) + "; frame_path=" + frame_path;

  obs.target_point_ids.reserve(board.size());
  obs.image_points_px.reserve(board.size());
  obs.object_points_target.reserve(board.size());

  for (std::size_t i = 0; i < board.size(); ++i) {
    const int r = static_cast<int>(i / kBoardCols);
    const int c = static_cast<int>(i % kBoardCols);
    obs.target_point_ids.push_back(r * kBoardCols + c);
    obs.image_points_px.emplace_back(projected[i].x, projected[i].y);
    obs.object_points_target.emplace_back(board[i].x, board[i].y, board[i].z);
  }
  obs.quality.accepted_point_count = static_cast<int>(obs.point_count());
  obs.quality.is_full_grid         = true;
  return obs;
}

CameraIntrinsicsCalibrationRequest make_synthetic_request() {
  const cv::Mat camera_matrix = make_ground_truth_camera_matrix();
  const cv::Mat dist_coeffs   = cv::Mat::zeros(1, 5, CV_64F);
  const auto board            = make_checkerboard_object_points();

  CameraIntrinsicsCalibrationRequest req;
  req.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  req.target_type  = "checkerboard";
  req.image_width  = kImageWidth;
  req.image_height = kImageHeight;
  req.options["checkerboard_cols"] = std::to_string(kBoardCols);

  const std::vector<cv::Vec3d> rotations = {
      {0.05, 0.10, 0.00},  {0.12, -0.08, 0.04}, {-0.06, 0.14, -0.03},
      {0.18, 0.02, 0.06},  {-0.10, -0.12, 0.05}, {0.08, 0.20, -0.02},
      {0.15, -0.15, 0.08}, {-0.04, 0.06, 0.10},
  };
  const std::vector<cv::Vec3d> translations = {
      {0.00, 0.00, 0.45}, {0.04, -0.02, 0.50}, {-0.03, 0.05, 0.55},
      {0.06, 0.03, 0.60}, {-0.05, -0.04, 0.52}, {0.02, 0.06, 0.58},
      {0.05, -0.03, 0.62}, {-0.02, 0.04, 0.48},
  };

  for (int v = 0; v < kNumViews; ++v) {
    cv::Mat rvec(3, 1, CV_64F);
    cv::Mat tvec(3, 1, CV_64F);
    for (int i = 0; i < 3; ++i) {
      rvec.at<double>(i, 0) = rotations[static_cast<std::size_t>(v)][i];
      tvec.at<double>(i, 0) = translations[static_cast<std::size_t>(v)][i];
    }
    const std::string frame =
        "/fixtures/synthetic/frame_" + std::to_string(v) + ".bmp";
    req.observations.push_back(make_observation_from_projection(
        static_cast<std::size_t>(v), frame,
        static_cast<int64_t>((v + 1) * 1000000LL), board, rvec, tvec,
        camera_matrix, dist_coeffs));
  }
  return req;
}

CameraIntrinsicsCalibrationResult solve_synthetic(
    const CameraIntrinsicsCalibrationRequest& req) {
  CameraIntrinsicsSolverRegistry registry;
  register_opencv_camera_intrinsics_solver(registry);
  auto solver = registry.resolve_solver("opencv_pinhole");
  MSCAL_CHECK(solver.ok());
  auto solved = solver.value()->solve(req);
  MSCAL_CHECK(solved.ok());
  MSCAL_CHECK(solved.value().success);
  return solved.value();
}

CameraIntrinsicsCalibrationResult make_valid_result() {
  CameraIntrinsicsCalibrationResult r;
  r.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  r.solver_name  = "opencv_pinhole";
  r.camera_model = "pinhole";
  r.image_width  = kImageWidth;
  r.image_height = kImageHeight;
  r.fx           = kGtFx;
  r.fy           = kGtFy;
  r.cx           = kGtCx;
  r.cy           = kGtCy;
  r.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
  r.rms_reprojection_error  = 0.0;
  r.observation_count =
      static_cast<std::size_t>(kBoardRows * kBoardCols * kNumViews);
  r.view_count = static_cast<std::size_t>(kNumViews);
  r.success    = true;
  return r;
}

std::size_t total_points(const CameraIntrinsicsCalibrationRequest& req) {
  std::size_t n = 0;
  for (const auto& obs : req.observations) {
    if (obs.is_consistent()) {
      n += obs.point_count();
    }
  }
  return n;
}

}  // namespace

int main() {
  const auto req    = make_synthetic_request();
  const auto result = solve_synthetic(req);

  auto compact = compute_camera_reprojection_report_opencv(req, result);
  auto residual = compute_camera_reprojection_residual_report_opencv(req, result);
  MSCAL_CHECK(compact.ok());
  MSCAL_CHECK(residual.ok());

  const auto& c = compact.value();
  const auto& r = residual.value();

  MSCAL_CHECK(r.schema == "mscal.camera_reprojection_residuals.v1");
  MSCAL_CHECK(r.views.size() == req.observations.size());
  MSCAL_CHECK(r.view_count == req.observations.size());
  MSCAL_CHECK(r.total_point_count == c.total_point_count);
  MSCAL_CHECK(r.total_point_count > 0);
  MSCAL_CHECK(near(r.rmse_px, c.rmse_px));
  MSCAL_CHECK(near(r.mean_error_px, c.mean_error_px));
  MSCAL_CHECK(near(r.median_error_px, c.median_error_px));
  MSCAL_CHECK(near(r.max_error_px, c.max_error_px));

  for (std::size_t vi = 0; vi < r.views.size(); ++vi) {
    const auto& rv = r.views[vi];
    const auto& cv = c.views[vi];
    MSCAL_CHECK(rv.pose_ok == cv.pose_ok);
    MSCAL_CHECK(rv.point_count == cv.point_count);
    MSCAL_CHECK(rv.frame_path == cv.frame_path);
    MSCAL_CHECK(rv.view_index == cv.view_index);
    if (rv.pose_ok) {
      MSCAL_CHECK(near(rv.rmse_px, cv.rmse_px));
      MSCAL_CHECK(near(rv.mean_error_px, cv.mean_error_px));
      MSCAL_CHECK(near(rv.max_error_px, cv.max_error_px));
      MSCAL_CHECK(rv.corners.size() == rv.point_count);
      for (const auto& corner : rv.corners) {
        MSCAL_CHECK(is_finite(corner.observed_x));
        MSCAL_CHECK(is_finite(corner.observed_y));
        MSCAL_CHECK(is_finite(corner.projected_x));
        MSCAL_CHECK(is_finite(corner.projected_y));
        MSCAL_CHECK(is_finite(corner.residual_x));
        MSCAL_CHECK(is_finite(corner.residual_y));
        MSCAL_CHECK(is_finite(corner.residual_norm_px));
        MSCAL_CHECK(corner.residual_norm_px >= 0.0);
        MSCAL_CHECK(near(corner.residual_x,
                         corner.projected_x - corner.observed_x));
        MSCAL_CHECK(near(corner.residual_y,
                         corner.projected_y - corner.observed_y));
        MSCAL_CHECK(
            near(corner.residual_norm_px,
                 std::hypot(corner.residual_x, corner.residual_y), 1e-6));
        if (corner.id >= 0) {
          MSCAL_CHECK(corner.row == corner.id / kBoardCols);
          MSCAL_CHECK(corner.col == corner.id % kBoardCols);
        }
      }
    } else {
      MSCAL_CHECK(rv.corners.empty());
    }
  }

  {
    auto req_bad = req;
    TargetObservation few;
    few.camera_id   = SensorId{SensorKind::Camera, "cam0"};
    few.target_type = TargetType::Checkerboard;
    few.quality.notes = "frame_index=99; frame_path=/bad.bmp";
    for (int i = 0; i < 3; ++i) {
      few.target_point_ids.push_back(i);
      few.image_points_px.emplace_back(100.0 + i, 200.0 + i);
      few.object_points_target.emplace_back(i * 0.04, 0.0, 0.0);
    }
    req_bad.observations.push_back(few);
    auto c2 = compute_camera_reprojection_report_opencv(req_bad, result);
    auto r2 = compute_camera_reprojection_residual_report_opencv(req_bad, result);
    MSCAL_CHECK(c2.ok());
    MSCAL_CHECK(r2.ok());
    const auto& bad_c = c2.value().views.back();
    const auto& bad_r = r2.value().views.back();
    MSCAL_CHECK(!bad_c.pose_ok);
    MSCAL_CHECK(!bad_r.pose_ok);
    MSCAL_CHECK(bad_r.corners.empty());
  }

  {
    auto txt = save_camera_reprojection_residual_report_to_string(r);
    MSCAL_CHECK(txt.ok());
    const std::string& yaml = txt.value();
    MSCAL_CHECK(contains(yaml, "schema: mscal.camera_reprojection_residuals.v1"));
    MSCAL_CHECK(contains(yaml, "residual_convention:"));
    MSCAL_CHECK(contains(yaml, "projected_x_minus_observed_x"));
    MSCAL_CHECK(contains(yaml, "corners:"));
  }

  {
    CameraIntrinsicsCalibrationRequest empty_req;
    empty_req.image_width  = kImageWidth;
    empty_req.image_height = kImageHeight;
    MSCAL_CHECK(!compute_camera_reprojection_residual_report_opencv(empty_req, result)
                     .ok());
  }

  (void)total_points(req);
  (void)make_valid_result();

  MSCAL_TEST_REPORT("opencv_camera_reprojection_residuals");
}
