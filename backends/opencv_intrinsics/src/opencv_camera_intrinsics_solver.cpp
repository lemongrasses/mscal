#include "mscal/backend/opencv_intrinsics/opencv_camera_intrinsics_solver.hpp"

#include <cmath>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::backend::opencv_intrinsics {
namespace {

namespace ci = mscal::calibration::camera_intrinsics;

std::string requested_camera_model(
    const ci::CameraIntrinsicsCalibrationRequest& request) {
  const auto it = request.options.find("camera_model");
  if (it != request.options.end() && !it->second.empty()) {
    return it->second;
  }
  return "pinhole";
}

bool is_finite(double v) {
  return std::isfinite(v);
}

bool matrix_intrinsics_finite(const cv::Mat& camera_matrix) {
  if (camera_matrix.rows != 3 || camera_matrix.cols != 3) return false;
  const double fx = camera_matrix.at<double>(0, 0);
  const double fy = camera_matrix.at<double>(1, 1);
  const double cx = camera_matrix.at<double>(0, 2);
  const double cy = camera_matrix.at<double>(1, 2);
  return is_finite(fx) && is_finite(fy) && is_finite(cx) && is_finite(cy) &&
         fx > 0.0 && fy > 0.0;
}

bool is_reserved_request_option_key(const std::string& key) {
  // camera_model is consumed by the solver; checkerboard_* are target metadata
  // copied into request.options for residual row/col derivation (M5u), not OpenCV
  // calibrateCamera flags.
  return key == "camera_model" || key == "checkerboard_cols" ||
         key == "checkerboard_rows";
}

void append_ignored_option_warnings(
    const ci::CameraIntrinsicsCalibrationRequest& request,
    ci::CameraIntrinsicsCalibrationResult& out) {
  for (const auto& [key, value] : request.options) {
    if (value.empty() || is_reserved_request_option_key(key)) {
      continue;
    }
    out.warnings.push_back("unsupported option ignored: " + key);
  }
}

}  // namespace

std::string_view OpenCvCameraIntrinsicsSolver::solver_name() const {
  return "opencv_pinhole";
}

bool OpenCvCameraIntrinsicsSolver::supports_camera_model(
    std::string_view camera_model) const {
  return camera_model == "pinhole";
}

::mscal::Expected<ci::CameraIntrinsicsCalibrationResult>
OpenCvCameraIntrinsicsSolver::solve(
    const ci::CameraIntrinsicsCalibrationRequest& request) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  if (auto validated = ci::validate_camera_intrinsics_request(request);
      !validated.ok()) {
    return validated;
  }

  const std::string camera_model = requested_camera_model(request);
  if (camera_model == "fisheye") {
    return Status::fail(
        ErrorCode::CameraModelUnsupported,
        "opencv_pinhole does not support fisheye camera model in this wave");
  }
  if (camera_model != "pinhole") {
    return Status::fail(
        ErrorCode::CameraModelUnsupported,
        "opencv_pinhole supports only pinhole camera model, got '" +
            camera_model + "'");
  }

  std::vector<std::vector<cv::Point3f>> object_points;
  std::vector<std::vector<cv::Point2f>> image_points;
  object_points.reserve(request.observations.size());
  image_points.reserve(request.observations.size());

  std::size_t observation_count = 0;
  for (const auto& obs : request.observations) {
    if (obs.empty()) continue;
    if (!obs.is_consistent()) {
      return Status::fail(ErrorCode::InvalidArgument,
                          "inconsistent TargetObservation parallel vectors");
    }

    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    obj.reserve(obs.point_count());
    img.reserve(obs.point_count());
    for (std::size_t i = 0; i < obs.point_count(); ++i) {
      const auto& op = obs.object_points_target[i];
      const auto& ip = obs.image_points_px[i];
      obj.emplace_back(static_cast<float>(op.x()),
                       static_cast<float>(op.y()),
                       static_cast<float>(op.z()));
      img.emplace_back(static_cast<float>(ip.x()),
                       static_cast<float>(ip.y()));
    }
    object_points.push_back(std::move(obj));
    image_points.push_back(std::move(img));
    observation_count += obs.point_count();
  }

  if (object_points.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "no non-empty observation views for calibration");
  }

  cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat dist_coeffs;
  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;

  double rms = 0.0;
  try {
    rms = cv::calibrateCamera(
        object_points, image_points,
        cv::Size(request.image_width, request.image_height), camera_matrix,
        dist_coeffs, rvecs, tvecs);
  } catch (const cv::Exception& e) {
    return Status::fail(ErrorCode::IntrinsicsBackendFailed,
                        std::string{"OpenCV calibrateCamera failed: "} + e.what());
  }

  if (!matrix_intrinsics_finite(camera_matrix) || !std::isfinite(rms)) {
    return Status::fail(ErrorCode::IntrinsicsBackendFailed,
                        "OpenCV calibrateCamera returned non-finite intrinsics");
  }

  ci::CameraIntrinsicsCalibrationResult out;
  out.sensor_id    = request.sensor_id;
  out.solver_name  = std::string{solver_name()};
  out.camera_model = "pinhole";
  out.target_type  = request.target_type;
  out.image_width  = request.image_width;
  out.image_height = request.image_height;
  out.fx           = camera_matrix.at<double>(0, 0);
  out.fy           = camera_matrix.at<double>(1, 1);
  out.cx           = camera_matrix.at<double>(0, 2);
  out.cy           = camera_matrix.at<double>(1, 2);
  out.rms_reprojection_error = rms;
  out.view_count             = object_points.size();
  out.observation_count      = observation_count;
  out.success                = true;

  out.distortion_coefficients.resize(static_cast<std::size_t>(dist_coeffs.total()));
  if (dist_coeffs.total() > 0) {
    const cv::Mat flat = dist_coeffs.reshape(1, 1);
    for (int i = 0; i < flat.cols; ++i) {
      const double v = flat.at<double>(0, i);
      if (!is_finite(v)) {
        return Status::fail(ErrorCode::IntrinsicsBackendFailed,
                            "OpenCV calibrateCamera returned non-finite "
                            "distortion coefficients");
      }
      out.distortion_coefficients[static_cast<std::size_t>(i)] = v;
    }
  }

  append_ignored_option_warnings(request, out);
  return out;
}

void register_opencv_camera_intrinsics_solver(
    ci::CameraIntrinsicsSolverRegistry& registry) {
  registry.register_solver(ci::CameraIntrinsicsSolverRegistry::Entry{
      "opencv_pinhole",
      []() { return std::make_unique<OpenCvCameraIntrinsicsSolver>(); },
      [](std::string_view model) { return model == "pinhole"; },
      "OpenCV cv::calibrateCamera pinhole intrinsics solver"});
}

}  // namespace mscal::backend::opencv_intrinsics
