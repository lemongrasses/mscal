#include "mscal/backend/opencv_intrinsics/opencv_camera_reprojection_report.hpp"

#include "mscal/backend/opencv_intrinsics/opencv_camera_reprojection_residual_report.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal::backend::opencv_intrinsics {
namespace {

using mscal::ErrorCode;
using mscal::Expected;
using mscal::Status;
using mscal::TargetObservation;
using mscal::calibration::camera_intrinsics::CameraCornerResidual;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::CameraReprojectionReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionResidualReport;
using mscal::calibration::camera_intrinsics::CameraReprojectionViewReport;
using mscal::calibration::camera_intrinsics::CameraViewResiduals;

bool is_finite(double v) {
  return std::isfinite(v);
}

bool parse_notes_field(const std::string& notes, const std::string& key,
                       std::string* out) {
  const std::string needle = key + "=";
  const auto pos           = notes.find(needle);
  if (pos == std::string::npos) return false;
  const auto start = pos + needle.size();
  const auto end   = notes.find(';', start);
  *out             = (end == std::string::npos) ? notes.substr(start)
                                              : notes.substr(start, end - start);
  return true;
}

bool parse_view_index(const TargetObservation& obs, std::size_t fallback,
                      std::size_t* out) {
  std::string idx_str;
  if (parse_notes_field(obs.quality.notes, "frame_index", &idx_str)) {
    try {
      *out = static_cast<std::size_t>(std::stoul(idx_str));
      return true;
    } catch (...) {
    }
  }
  *out = fallback;
  return false;
}

bool parse_frame_path(const TargetObservation& obs, std::string* out) {
  return parse_notes_field(obs.quality.notes, "frame_path", out);
}

int parse_checkerboard_cols(const CameraIntrinsicsCalibrationRequest& request) {
  const auto it = request.options.find("checkerboard_cols");
  if (it == request.options.end()) return 0;
  try {
    const int cols = std::stoi(it->second);
    return cols > 0 ? cols : 0;
  } catch (...) {
    return 0;
  }
}

void fill_view_index_and_path(const TargetObservation& obs, std::size_t fallback_index,
                              std::size_t* view_index, std::string* frame_path) {
  parse_view_index(obs, fallback_index, view_index);
  parse_frame_path(obs, frame_path);
}

struct ViewPointReprojection {
  std::vector<double> errors_px;
  std::vector<CameraCornerResidual> corners;
};

ViewPointReprojection compute_view_reprojection(
    const TargetObservation& obs, const cv::Mat& camera_matrix,
    const cv::Mat& dist_coeffs, int checkerboard_cols,
    std::vector<std::string>* warnings, bool* pose_ok) {
  ViewPointReprojection out;
  *pose_ok = false;

  if (!obs.is_consistent() || obs.empty()) {
    warnings->push_back("observation has no consistent corner data");
    return out;
  }

  std::vector<cv::Point3f> object_pts;
  std::vector<cv::Point2f> image_pts;
  object_pts.reserve(obs.point_count());
  image_pts.reserve(obs.point_count());
  for (std::size_t i = 0; i < obs.point_count(); ++i) {
    const auto& op = obs.object_points_target[i];
    const auto& ip = obs.image_points_px[i];
    object_pts.emplace_back(static_cast<float>(op.x()), static_cast<float>(op.y()),
                            static_cast<float>(op.z()));
    image_pts.emplace_back(static_cast<float>(ip.x()), static_cast<float>(ip.y()));
  }

  if (object_pts.size() < 4) {
    warnings->push_back("insufficient points for solvePnP (need at least 4)");
    return out;
  }

  cv::Mat rvec, tvec;
  const bool pnp_ok =
      cv::solvePnP(object_pts, image_pts, camera_matrix, dist_coeffs, rvec, tvec,
                   false, cv::SOLVEPNP_ITERATIVE);
  if (!pnp_ok) {
    warnings->push_back("solvePnP failed for view");
    return out;
  }

  std::vector<cv::Point2f> projected;
  cv::projectPoints(object_pts, rvec, tvec, camera_matrix, dist_coeffs, projected);
  if (projected.size() != image_pts.size()) {
    warnings->push_back("projectPoints returned unexpected point count");
    return out;
  }

  out.errors_px.reserve(projected.size());
  out.corners.reserve(projected.size());
  const bool have_ids = obs.target_point_ids.size() == obs.point_count();

  for (std::size_t i = 0; i < projected.size(); ++i) {
    const double obs_x  = static_cast<double>(image_pts[i].x);
    const double obs_y  = static_cast<double>(image_pts[i].y);
    const double proj_x = static_cast<double>(projected[i].x);
    const double proj_y = static_cast<double>(projected[i].y);
    const double res_x  = proj_x - obs_x;
    const double res_y  = proj_y - obs_y;
    const double norm   = std::hypot(res_x, res_y);

    out.errors_px.push_back(norm);

    CameraCornerResidual corner;
    if (have_ids) {
      corner.id = obs.target_point_ids[i];
    }
    if (checkerboard_cols > 0 && corner.id >= 0) {
      corner.row = corner.id / checkerboard_cols;
      corner.col = corner.id % checkerboard_cols;
    }
    corner.observed_x       = obs_x;
    corner.observed_y       = obs_y;
    corner.projected_x      = proj_x;
    corner.projected_y      = proj_y;
    corner.residual_x       = res_x;
    corner.residual_y       = res_y;
    corner.residual_norm_px = norm;
    out.corners.push_back(corner);
  }

  *pose_ok = true;
  return out;
}

void fill_view_metrics(const ViewPointReprojection& data, double* rmse_px,
                       double* mean_error_px, double* max_error_px,
                       std::size_t* point_count) {
  if (data.errors_px.empty()) {
    *point_count    = 0;
    *rmse_px        = 0.0;
    *mean_error_px  = 0.0;
    *max_error_px   = 0.0;
    return;
  }
  double sum   = 0.0;
  double sumsq = 0.0;
  double max_e = 0.0;
  for (double e : data.errors_px) {
    sum += e;
    sumsq += e * e;
    max_e = std::max(max_e, e);
  }
  const double n = static_cast<double>(data.errors_px.size());
  *point_count    = data.errors_px.size();
  *mean_error_px  = sum / n;
  *rmse_px        = std::sqrt(sumsq / n);
  *max_error_px   = max_e;
}

struct AggregateStats {
  double rmse_px{0.0};
  double mean_error_px{0.0};
  double median_error_px{0.0};
  double max_error_px{0.0};
  double min_error_px{0.0};
};

AggregateStats compute_aggregate(const std::vector<double>& all_errors) {
  AggregateStats s;
  if (all_errors.empty()) {
    return s;
  }
  double sum   = 0.0;
  double sumsq = 0.0;
  double max_e = 0.0;
  double min_e = std::numeric_limits<double>::max();
  for (double e : all_errors) {
    sum += e;
    sumsq += e * e;
    max_e = std::max(max_e, e);
    min_e = std::min(min_e, e);
  }
  const double n = static_cast<double>(all_errors.size());
  s.mean_error_px = sum / n;
  s.rmse_px       = std::sqrt(sumsq / n);
  s.max_error_px  = max_e;
  s.min_error_px  = min_e;

  std::vector<double> sorted = all_errors;
  std::sort(sorted.begin(), sorted.end());
  const auto mid = sorted.size() / 2;
  if (sorted.size() % 2 == 0) {
    s.median_error_px = 0.5 * (sorted[mid - 1] + sorted[mid]);
  } else {
    s.median_error_px = sorted[mid];
  }
  return s;
}

struct IntrinsicsMats {
  cv::Mat camera_matrix;
  cv::Mat dist_coeffs;
};

Expected<IntrinsicsMats> make_intrinsics_mats(
    const CameraIntrinsicsCalibrationResult& result, const char* phase) {
  if (!is_finite(result.fx) || !is_finite(result.fy) || !is_finite(result.cx) ||
      !is_finite(result.cy)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        std::string(phase) + ": intrinsics must be finite");
  }

  for (double d : result.distortion_coefficients) {
    if (!is_finite(d)) {
      return Status::fail(ErrorCode::InvalidArgument,
                          std::string(phase) + ": distortion must be finite");
    }
  }

  IntrinsicsMats mats;
  mats.camera_matrix = cv::Mat::eye(3, 3, CV_64F);
  mats.camera_matrix.at<double>(0, 0) = result.fx;
  mats.camera_matrix.at<double>(1, 1) = result.fy;
  mats.camera_matrix.at<double>(0, 2) = result.cx;
  mats.camera_matrix.at<double>(1, 2) = result.cy;

  mats.dist_coeffs =
      cv::Mat(static_cast<int>(result.distortion_coefficients.size()), 1, CV_64F);
  for (int i = 0; i < mats.dist_coeffs.rows; ++i) {
    mats.dist_coeffs.at<double>(i, 0) =
        result.distortion_coefficients[static_cast<std::size_t>(i)];
  }
  if (mats.dist_coeffs.empty()) {
    mats.dist_coeffs = cv::Mat::zeros(1, 5, CV_64F);
  }
  return mats;
}

}  // namespace

Expected<CameraReprojectionReport> compute_camera_reprojection_report_opencv(
    const CameraIntrinsicsCalibrationRequest& request,
    const CameraIntrinsicsCalibrationResult&  result) {
  if (request.observations.empty()) {
    return Status::fail(ErrorCode::InsufficientObservations,
                        "reprojection report: no observations");
  }

  auto mats = make_intrinsics_mats(result, "reprojection report");
  if (!mats.ok()) return mats.error();

  CameraReprojectionReport report;
  report.sensor_id         = result.sensor_id.to_string();
  report.solver_name       = result.solver_name;
  report.camera_model      = result.camera_model;
  report.image_width       = result.image_width;
  report.image_height      = result.image_height;
  report.view_count        = request.observations.size();
  report.observation_count = result.observation_count;
  report.views.reserve(request.observations.size());

  const int checkerboard_cols = parse_checkerboard_cols(request);
  std::vector<double> all_errors;

  for (std::size_t i = 0; i < request.observations.size(); ++i) {
    const auto& obs = request.observations[i];
    CameraReprojectionViewReport view;
    fill_view_index_and_path(obs, i, &view.view_index, &view.frame_path);
    view.timestamp_ns = obs.t.nanoseconds();

    bool pose_ok = false;
    const auto data = compute_view_reprojection(
        obs, mats.value().camera_matrix, mats.value().dist_coeffs, checkerboard_cols,
        &view.warnings, &pose_ok);
    view.pose_ok = pose_ok;
    fill_view_metrics(data, &view.rmse_px, &view.mean_error_px, &view.max_error_px,
                      &view.point_count);

    if (view.pose_ok) {
      all_errors.insert(all_errors.end(), data.errors_px.begin(),
                        data.errors_px.end());
    }

    report.views.push_back(std::move(view));
  }

  report.total_point_count = all_errors.size();
  if (all_errors.empty()) {
    return Status::fail(ErrorCode::IntrinsicsBackendFailed,
                        "reprojection report: no valid reprojection points");
  }

  const auto agg       = compute_aggregate(all_errors);
  report.rmse_px       = agg.rmse_px;
  report.mean_error_px = agg.mean_error_px;
  report.median_error_px = agg.median_error_px;
  report.max_error_px  = agg.max_error_px;
  report.min_error_px  = agg.min_error_px;

  return report;
}

Expected<CameraReprojectionResidualReport>
compute_camera_reprojection_residual_report_opencv(
    const CameraIntrinsicsCalibrationRequest& request,
    const CameraIntrinsicsCalibrationResult&  result) {
  if (request.observations.empty()) {
    return Status::fail(ErrorCode::InsufficientObservations,
                        "reprojection residuals: no observations");
  }

  auto mats = make_intrinsics_mats(result, "reprojection residuals");
  if (!mats.ok()) return mats.error();

  CameraReprojectionResidualReport report;
  report.sensor_id         = result.sensor_id.to_string();
  report.solver_name       = result.solver_name;
  report.camera_model      = result.camera_model;
  report.image_width       = result.image_width;
  report.image_height      = result.image_height;
  report.view_count        = request.observations.size();
  report.observation_count = result.observation_count;
  report.views.reserve(request.observations.size());

  const int checkerboard_cols = parse_checkerboard_cols(request);
  std::vector<double> all_errors;

  for (std::size_t i = 0; i < request.observations.size(); ++i) {
    const auto& obs = request.observations[i];
    CameraViewResiduals view;
    fill_view_index_and_path(obs, i, &view.view_index, &view.frame_path);
    view.timestamp_ns = obs.t.nanoseconds();

    bool pose_ok = false;
    const auto data = compute_view_reprojection(
        obs, mats.value().camera_matrix, mats.value().dist_coeffs, checkerboard_cols,
        &view.warnings, &pose_ok);
    view.pose_ok  = pose_ok;
    view.corners  = data.corners;
    fill_view_metrics(data, &view.rmse_px, &view.mean_error_px, &view.max_error_px,
                      &view.point_count);

    if (view.pose_ok) {
      all_errors.insert(all_errors.end(), data.errors_px.begin(),
                        data.errors_px.end());
    }

    report.views.push_back(std::move(view));
  }

  report.total_point_count = all_errors.size();
  if (all_errors.empty()) {
    return Status::fail(ErrorCode::IntrinsicsBackendFailed,
                        "reprojection residuals: no valid reprojection points");
  }

  const auto agg          = compute_aggregate(all_errors);
  report.rmse_px          = agg.rmse_px;
  report.mean_error_px    = agg.mean_error_px;
  report.median_error_px  = agg.median_error_px;
  report.max_error_px     = agg.max_error_px;

  return report;
}

}  // namespace mscal::backend::opencv_intrinsics
