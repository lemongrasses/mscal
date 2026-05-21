// OpenCV checkerboard detector implementation (M3g).
//
// CheckerboardConfig::rows and ::cols are the **inner-corner** counts along
// image rows (vertical, OpenCV patternSize.height) and columns (horizontal,
// OpenCV patternSize.width). This matches docs/10_data_formats.md and
// cv::findChessboardCorners(patternSize) where patternSize = cv::Size(cols, rows).

#include "mscal/backend/opencv_detectors/checkerboard_detector.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <variant>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::opencv_detectors {
namespace {

using ::mscal::CheckerboardConfig;
using ::mscal::ErrorCode;
using ::mscal::Status;
using ::mscal::TargetConfig;
using ::mscal::TargetObservation;
using ::mscal::TargetType;
using ::mscal::Vec2;
using ::mscal::Vec3;
namespace td = ::mscal::backend::target_detection;
using td::TargetDetectionRequest;
using td::TargetDetectionResult;

::mscal::Expected<CheckerboardConfig> checkerboard_config_from(
    const TargetConfig& target) {
  if (!std::holds_alternative<CheckerboardConfig>(target)) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "opencv_checkerboard requires a checkerboard TargetConfig");
  }
  const auto& cfg = std::get<CheckerboardConfig>(target);
  if (auto v = cfg.validate(); !v.ok()) return v;
  return cfg;
}

std::string frame_failure_label(const std::string& path,
                                const std::string& reason) {
  return path + ": " + reason;
}

TargetObservation make_observation(const TargetDetectionRequest& request,
                                   const CheckerboardConfig&           board,
                                   const CameraFrame&                  frame,
                                   const std::vector<cv::Point2f>&     corners) {
  TargetObservation obs;
  obs.camera_id   = request.sensor_id;
  obs.t           = frame.t;
  obs.target_type = TargetType::Checkerboard;

  const int rows = board.rows;
  const int cols = board.cols;
  obs.target_point_ids.reserve(static_cast<std::size_t>(rows * cols));
  obs.image_points_px.reserve(static_cast<std::size_t>(rows * cols));
  obs.object_points_target.reserve(static_cast<std::size_t>(rows * cols));

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int idx = r * cols + c;
      const auto& pt = corners[static_cast<std::size_t>(idx)];
      obs.target_point_ids.push_back(idx);
      obs.image_points_px.emplace_back(static_cast<double>(pt.x),
                                       static_cast<double>(pt.y));
      obs.object_points_target.emplace_back(
          static_cast<double>(c) * board.square_size_m,
          static_cast<double>(r) * board.square_size_m,
          0.0);
    }
  }

  obs.quality.accepted_point_count =
      static_cast<int>(obs.image_points_px.size());
  obs.quality.rejected_point_count = 0;
  obs.quality.is_full_grid         = true;
  obs.quality.notes                = "opencv_checkerboard";
  return obs;
}

}  // namespace

std::string_view OpenCvCheckerboardDetector::detector_name() const {
  return "opencv_checkerboard";
}

bool OpenCvCheckerboardDetector::supports_target(TargetType target_type) const {
  return target_type == TargetType::Checkerboard;
}

::mscal::Expected<td::TargetDetectionResult> OpenCvCheckerboardDetector::detect(
    const TargetDetectionRequest& request) {
  if (!supports_target(target_type_of(request.target))) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "opencv_checkerboard does not support target type '" +
            std::string{target_type_name(target_type_of(request.target))} + "'");
  }

  auto board_cfg = checkerboard_config_from(request.target);
  if (!board_cfg.ok()) return board_cfg.error();

  if (request.frames.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "opencv_checkerboard: frame list is empty");
  }

  const CheckerboardConfig& board = board_cfg.value();
  // OpenCV patternSize: (inner corners per row, inner corners per column)
  // = (cols, rows) in CheckerboardConfig terminology.
  const cv::Size pattern_size(board.cols, board.rows);

  TargetDetectionResult result;
  result.sensor_id     = request.sensor_id;
  result.detector_name = std::string{detector_name()};
  result.target_type   = TargetType::Checkerboard;
  result.frame_count   = request.frames.size();

  const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;

  for (const auto& frame : request.frames) {
    ++result.processed_frame_count;

    const std::string& path = frame.image.path;
    if (path.empty()) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(
          frame_failure_label(path, "empty image path"));
      continue;
    }

    if (!std::filesystem::exists(path)) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(
          frame_failure_label(path, "image file not found"));
      continue;
    }

    cv::Mat gray = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (gray.empty()) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(
          frame_failure_label(path, "image decode failed"));
      result.warnings.push_back("decode failed: " + path);
      continue;
    }

    std::vector<cv::Point2f> corners;
    const bool found = cv::findChessboardCorners(
        gray, pattern_size, corners, flags);

    if (!found || corners.size() !=
                      static_cast<std::size_t>(board.rows * board.cols)) {
      ++result.failed_frame_count;
      result.failed_frames.push_back(
          frame_failure_label(path, "checkerboard not found"));
      continue;
    }

    cv::cornerSubPix(
        gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30,
                         0.001));

    result.observations.push_back(
        make_observation(request, board, frame, corners));
    ++result.successful_frame_count;
  }

  return result;
}

void register_opencv_checkerboard_detector(
    td::TargetDetectorRegistry& registry) {
  registry.register_detector(td::TargetDetectorRegistry::Entry{
      "opencv_checkerboard",
      []() { return std::make_unique<OpenCvCheckerboardDetector>(); },
      [](TargetType t) { return t == TargetType::Checkerboard; },
      "OpenCV findChessboardCorners checkerboard detector"});
}

}  // namespace mscal::backend::opencv_detectors
