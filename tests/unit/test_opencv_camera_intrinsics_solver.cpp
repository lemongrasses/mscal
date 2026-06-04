// Unit tests for M4b OpenCV camera intrinsics solver (opencv_pinhole).
// Synthetic checkerboard observations via cv::projectPoints — no detector.

#include "check_macros.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "mscal/backend/opencv_intrinsics/opencv_camera_intrinsics_solver.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"

using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetObservation;
using mscal::TargetType;
using mscal::Vec2;
using mscal::Vec3;
using mscal::backend::opencv_intrinsics::OpenCvCameraIntrinsicsSolver;
using mscal::backend::opencv_intrinsics::register_opencv_camera_intrinsics_solver;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsSolverRegistry;
using mscal::calibration::camera_intrinsics::validate_camera_intrinsics_request;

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
  obs.target_point_ids.reserve(board.size());
  obs.image_points_px.reserve(board.size());
  obs.object_points_target.reserve(board.size());

  for (std::size_t i = 0; i < board.size(); ++i) {
    const int r = static_cast<int>(i / kBoardCols);
    const int c = static_cast<int>(i % kBoardCols);
    const int id = r * kBoardCols + c;
    obs.target_point_ids.push_back(id);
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

  req.observations.reserve(kNumViews);
  for (int i = 0; i < kNumViews; ++i) {
    cv::Mat rvec, tvec;
    cv::Rodrigues(rotations[static_cast<std::size_t>(i)], rvec);
    tvec = cv::Mat(translations[static_cast<std::size_t>(i)]);
    req.observations.push_back(make_observation_from_projection(
        board, rvec, tvec, camera_matrix, dist_coeffs));
  }
  return req;
}

bool relative_error_ok(double recovered, double truth, double max_rel) {
  if (truth == 0.0) return std::abs(recovered - truth) < 1e-9;
  return std::abs(recovered - truth) / std::abs(truth) <= max_rel;
}

}  // namespace

int main() {
  {
    CameraIntrinsicsSolverRegistry reg;
    register_opencv_camera_intrinsics_solver(reg);
    MSCAL_CHECK(reg.has_solver("opencv_pinhole"));
    MSCAL_CHECK(reg.supported_solvers().size() == 1);

    auto by_name = reg.resolve_solver("opencv_pinhole");
    MSCAL_CHECK(by_name.ok());
    MSCAL_CHECK(by_name.value()->solver_name() ==
                std::string_view{"opencv_pinhole"});

    auto by_model = reg.resolve_for_camera_model("pinhole");
    MSCAL_CHECK(by_model.ok());
  }

  {
    OpenCvCameraIntrinsicsSolver solver;
    MSCAL_CHECK(solver.supports_camera_model("pinhole"));
    MSCAL_CHECK(!solver.supports_camera_model("fisheye"));
  }

  {
    auto req = make_synthetic_request();
    MSCAL_CHECK(validate_camera_intrinsics_request(req).ok());

    OpenCvCameraIntrinsicsSolver solver;
    auto solved = solver.solve(req);
    MSCAL_CHECK(solved.ok());
    const auto& out = solved.value();
    MSCAL_CHECK(out.success);
    MSCAL_CHECK(out.solver_name == std::string{"opencv_pinhole"});
    MSCAL_CHECK(out.camera_model == std::string{"pinhole"});
    MSCAL_CHECK_EQ(out.image_width, kImageWidth);
    MSCAL_CHECK_EQ(out.image_height, kImageHeight);
    MSCAL_CHECK_EQ(out.view_count, static_cast<std::size_t>(kNumViews));
    MSCAL_CHECK_EQ(out.observation_count,
                   static_cast<std::size_t>(kNumViews * kBoardRows * kBoardCols));

    MSCAL_CHECK(std::isfinite(out.fx));
    MSCAL_CHECK(std::isfinite(out.fy));
    MSCAL_CHECK(std::isfinite(out.cx));
    MSCAL_CHECK(std::isfinite(out.cy));
    MSCAL_CHECK(std::isfinite(out.rms_reprojection_error));
    MSCAL_CHECK(!out.distortion_coefficients.empty());
    for (double d : out.distortion_coefficients) {
      MSCAL_CHECK(std::isfinite(d));
    }

    MSCAL_CHECK(relative_error_ok(out.fx, kGtFx, 0.05));
    MSCAL_CHECK(relative_error_ok(out.fy, kGtFy, 0.05));
    MSCAL_CHECK(std::abs(out.cx - kGtCx) <= 10.0);
    MSCAL_CHECK(std::abs(out.cy - kGtCy) <= 10.0);
    MSCAL_CHECK(out.rms_reprojection_error <= 1e-2);
  }

  {
    auto req = make_synthetic_request();
    req.observations.clear();
    OpenCvCameraIntrinsicsSolver solver;
    auto solved = solver.solve(req);
    MSCAL_CHECK(!solved.ok());
    MSCAL_CHECK_EQ(solved.code(), ErrorCode::InvalidArgument);
  }

  {
    auto req = make_synthetic_request();
    req.image_width = 0;
    OpenCvCameraIntrinsicsSolver solver;
    MSCAL_CHECK(!solver.solve(req).ok());
  }

  {
    auto req = make_synthetic_request();
    req.observations[0].image_points_px.resize(3);
    req.observations[0].object_points_target.resize(3);
    req.observations[0].target_point_ids = {0, 1, 2};
    OpenCvCameraIntrinsicsSolver solver;
    auto solved = solver.solve(req);
    MSCAL_CHECK(!solved.ok());
    MSCAL_CHECK(solved.error().message().find("fewer than") != std::string::npos);
  }

  {
    auto req = make_synthetic_request();
    req.observations[0].image_points_px[0].x() =
        std::numeric_limits<double>::quiet_NaN();
    OpenCvCameraIntrinsicsSolver solver;
    MSCAL_CHECK(!solver.solve(req).ok());
  }

  {
    auto req = make_synthetic_request();
    req.options["camera_model"] = "fisheye";
    OpenCvCameraIntrinsicsSolver solver;
    auto solved = solver.solve(req);
    MSCAL_CHECK(!solved.ok());
    MSCAL_CHECK_EQ(solved.code(), ErrorCode::CameraModelUnsupported);
    MSCAL_CHECK(solved.error().message().find("fisheye") != std::string::npos);
  }

  {
    OpenCvCameraIntrinsicsSolver solver;
    auto req = make_synthetic_request();
    req.options["checkerboard_cols"] = "10";
    auto solved = solver.solve(req);
    MSCAL_CHECK(solved.ok());
    for (const auto& w : solved.value().warnings) {
      MSCAL_CHECK(w.find("checkerboard_cols") == std::string::npos);
    }
  }

  {
    OpenCvCameraIntrinsicsSolver solver;
    auto req = make_synthetic_request();
    req.options["unexpected_solver_tuning"] = "1";
    auto solved = solver.solve(req);
    MSCAL_CHECK(solved.ok());
    bool found_unknown = false;
    for (const auto& w : solved.value().warnings) {
      if (w.find("unexpected_solver_tuning") != std::string::npos) {
        found_unknown = true;
      }
    }
    MSCAL_CHECK(found_unknown);
  }

  {
    // Degenerate: identical views — OpenCV may still succeed; require no crash
    // and a defined Status or result (cv::Exception must not escape).
    auto req = make_synthetic_request();
    const TargetObservation single = req.observations.front();
    for (auto& obs : req.observations) {
      obs = single;
    }
    OpenCvCameraIntrinsicsSolver solver;
    const auto solved = solver.solve(req);
    MSCAL_CHECK(solved.ok() || solved.code() == ErrorCode::IntrinsicsBackendFailed ||
                solved.code() == ErrorCode::InvalidArgument);
  }

  MSCAL_TEST_REPORT("opencv_camera_intrinsics_solver");
}
