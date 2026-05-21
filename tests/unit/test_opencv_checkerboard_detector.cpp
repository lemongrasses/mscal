// Unit tests for OpenCV checkerboard target detector (M3g).
// Synthetic checkerboard PNGs are generated at runtime via OpenCV imwrite.

#include "check_macros.hpp"

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/backend/opencv_detectors/checkerboard_detector.hpp"
#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detector_registry.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_config.hpp"
#include "mscal/targets/target_type.hpp"
#include "mscal/time/timestamp.hpp"

namespace fs = std::filesystem;

using mscal::AprilGridConfig;
using mscal::CameraFrame;
using mscal::CheckerboardConfig;
using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetConfig;
using mscal::TargetType;
using mscal::Timestamp;
using mscal::backend::opencv_detectors::OpenCvCheckerboardDetector;
using mscal::backend::opencv_detectors::register_opencv_checkerboard_detector;
using mscal::backend::target_detection::TargetDetectionRequest;
using mscal::backend::target_detection::TargetDetectorRegistry;

namespace {

constexpr int kRows = 7;
constexpr int kCols = 10;
constexpr double kSquareM = 0.04;

bool write_checkerboard_png(const fs::path& path, int rows, int cols,
                            int square_px = 48, int border_px = 64) {
  const int w = border_px * 2 + (cols + 1) * square_px;
  const int h = border_px * 2 + (rows + 1) * square_px;
  cv::Mat img(h, w, CV_8UC1, cv::Scalar(255));
  for (int r = 0; r <= rows; ++r) {
    for (int c = 0; c <= cols; ++c) {
      if ((r + c) % 2 != 0) continue;
      cv::Rect roi(border_px + c * square_px, border_px + r * square_px,
                   square_px, square_px);
      img(roi).setTo(0);
    }
  }
  return cv::imwrite(path.string(), img);
}

bool write_blank_png(const fs::path& path, int w = 640, int h = 480) {
  cv::Mat img(h, w, CV_8UC1, cv::Scalar(255));
  return cv::imwrite(path.string(), img);
}

TargetDetectionRequest make_request(
    const std::vector<fs::path>& frame_paths) {
  TargetDetectionRequest req;
  req.sensor_id = SensorId{SensorKind::Camera, "cam0"};
  req.target      = CheckerboardConfig{kRows, kCols, kSquareM};
  req.input_path  = "/data/frames";
  for (std::size_t i = 0; i < frame_paths.size(); ++i) {
    CameraFrame frame;
    frame.camera_id  = req.sensor_id;
    frame.t          = Timestamp::from_seconds(static_cast<double>(i) * 0.1);
    frame.image.path = frame_paths[i].string();
    req.frames.push_back(frame);
  }
  return req;
}

}  // namespace

int main() {
  const fs::path tmp =
      fs::temp_directory_path() / "mscal_opencv_checkerboard_test";
  std::error_code ec;
  fs::remove_all(tmp, ec);
  fs::create_directories(tmp, ec);

  const fs::path good_path  = tmp / "checkerboard.png";
  const fs::path blank_path = tmp / "blank.png";
  MSCAL_CHECK(write_checkerboard_png(good_path, kRows, kCols));
  MSCAL_CHECK(write_blank_png(blank_path));

  // 1–2. Registry registration and resolution.
  TargetDetectorRegistry reg;
  register_opencv_checkerboard_detector(reg);
  MSCAL_CHECK(reg.has_detector("opencv_checkerboard"));
  MSCAL_CHECK(std::find(reg.supported_detectors().begin(),
                        reg.supported_detectors().end(),
                        "opencv_checkerboard") !=
              reg.supported_detectors().end());

  auto by_name = reg.resolve_detector("opencv_checkerboard");
  MSCAL_CHECK(by_name.ok());
  MSCAL_CHECK(by_name.value()->detector_name() ==
              std::string_view{"opencv_checkerboard"});

  auto by_target = reg.resolve_for_target(TargetType::Checkerboard);
  MSCAL_CHECK(by_target.ok());

  // supports_target.
  OpenCvCheckerboardDetector det;
  MSCAL_CHECK(det.supports_target(TargetType::Checkerboard));
  MSCAL_CHECK(!det.supports_target(TargetType::AprilGrid));

  // 3. Successful detection on synthetic board.
  {
    auto r = det.detect(make_request({good_path}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.processed_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(out.observations.size(), static_cast<std::size_t>(1));
    const auto& obs = out.observations[0];
    MSCAL_CHECK_EQ(obs.point_count(),
                   static_cast<std::size_t>(kRows * kCols));
    MSCAL_CHECK(obs.is_consistent());
    MSCAL_CHECK(obs.quality.is_full_grid);
    MSCAL_CHECK(out.target_type == TargetType::Checkerboard);
    MSCAL_CHECK(out.sensor_id.id() == std::string{"cam0"});
  }

  // 4. Multiple frames: one good, one blank.
  {
    auto r = det.detect(make_request({good_path, blank_path}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.processed_frame_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK(!out.failed_frames.empty());
    MSCAL_CHECK(out.failed_frames[0].find("blank.png") != std::string::npos);
  }

  // 5. Missing image file.
  {
    const fs::path missing = tmp / "does_not_exist.png";
    auto r = det.detect(make_request({missing}));
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().failed_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK(r.value().failed_frames[0].find("not found") !=
                std::string::npos);
  }

  // 6. Unsupported target / invalid checkerboard config.
  {
    TargetDetectionRequest req = make_request({good_path});
    req.target = AprilGridConfig{};
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
  }
  {
    TargetDetectionRequest req = make_request({good_path});
    req.target = CheckerboardConfig{1, kCols, kSquareM};
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 7. Empty frame list.
  {
    TargetDetectionRequest req;
    req.sensor_id = SensorId{SensorKind::Camera, "cam0"};
    req.target    = CheckerboardConfig{kRows, kCols, kSquareM};
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
  }

  // 8. Default profile detects synthetic checkerboard (unchanged behavior).
  {
    TargetDetectionRequest req = make_request({good_path});
    req.options["checkerboard_profile"] = "default";
    auto r = det.detect(req);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().successful_frame_count, static_cast<std::size_t>(1));
  }

  // 9. Robust profile detects synthetic checkerboard.
  {
    TargetDetectionRequest req = make_request({good_path});
    req.options["checkerboard_profile"] = "robust";
    auto r = det.detect(req);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().successful_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK(r.value().warnings[0].find("checkerboard_profile=robust") !=
                std::string::npos);
  }

  // 10. Invalid checkerboard_profile.
  {
    TargetDetectionRequest req = make_request({good_path});
    req.options["checkerboard_profile"] = "aggressive";
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("checkerboard_profile") !=
                std::string::npos);
  }

  // 11. Blank frame still fails under robust profile.
  {
    TargetDetectionRequest req = make_request({blank_path});
    req.options["checkerboard_profile"] = "robust";
    auto r = det.detect(req);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().failed_frame_count, static_cast<std::size_t>(1));
  }

  fs::remove_all(tmp, ec);
  MSCAL_TEST_REPORT("opencv_checkerboard_detector");
}
