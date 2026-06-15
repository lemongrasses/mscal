// Unit tests for the AprilRobotics apriltag AprilGrid detector backend (M5at).
//
// Built only when MSCAL_WITH_APRILGRID=ON. Uses the committed synthetic
// fixture tests/fixtures/images/aprilgrid_synthetic/aprilgrid_3x3.png (a
// tag36h11 3x3 grid, ids 0..8 laid out row-major). A blank image is written
// at runtime via OpenCV.

#include "check_macros.hpp"

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/backend/apriltag_detector/apriltag_aprilgrid_detector.hpp"
#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detector_registry.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/geometry/vec.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_config.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"
#include "mscal/time/timestamp.hpp"

#ifndef MSCAL_TEST_FIXTURE_ROOT
#error "MSCAL_TEST_FIXTURE_ROOT must be defined"
#endif

namespace fs = std::filesystem;

using mscal::AprilGridConfig;
using mscal::CameraFrame;
using mscal::CheckerboardConfig;
using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetType;
using mscal::Timestamp;
using mscal::backend::apriltag_detector::ApriltagAprilGridDetector;
using mscal::backend::apriltag_detector::register_apriltag_aprilgrid_detector;
using mscal::backend::target_detection::TargetDetectionRequest;
using mscal::backend::target_detection::TargetDetectorRegistry;

namespace {

AprilGridConfig grid_config(int rows, int cols,
                            const std::string& family = "tag36h11") {
  AprilGridConfig cfg;
  cfg.tag_family        = family;
  cfg.tag_rows          = rows;
  cfg.tag_cols          = cols;
  cfg.tag_size_m        = 0.088;
  cfg.tag_spacing       = 0.3;
  cfg.min_detected_tags = 1;
  return cfg;
}

TargetDetectionRequest make_request(const AprilGridConfig& cfg,
                                    const std::vector<fs::path>& frame_paths) {
  TargetDetectionRequest req;
  req.sensor_id  = SensorId{SensorKind::Camera, "cam0"};
  req.target     = cfg;
  req.input_path = "/data/frames";
  for (std::size_t i = 0; i < frame_paths.size(); ++i) {
    CameraFrame frame;
    frame.camera_id  = req.sensor_id;
    frame.t          = Timestamp::from_seconds(static_cast<double>(i) * 0.1);
    frame.image.path = frame_paths[i].string();
    req.frames.push_back(frame);
  }
  return req;
}

// Returns the image point for global corner id, or {-1,-1} if absent.
mscal::Vec2 corner_for_id(const mscal::TargetObservation& obs, int id) {
  for (std::size_t i = 0; i < obs.target_point_ids.size(); ++i) {
    if (obs.target_point_ids[i] == id) return obs.image_points_px[i];
  }
  return mscal::Vec2{-1.0, -1.0};
}

}  // namespace

int main() {
  const fs::path fixture = fs::path{MSCAL_TEST_FIXTURE_ROOT} / "images" /
                           "aprilgrid_synthetic" / "aprilgrid_3x3.png";
  MSCAL_CHECK(fs::exists(fixture));

  const fs::path tmp = fs::temp_directory_path() / "mscal_apriltag_backend_test";
  std::error_code ec;
  fs::remove_all(tmp, ec);
  fs::create_directories(tmp, ec);
  const fs::path blank_path = tmp / "blank.png";
  {
    cv::Mat blank(480, 640, CV_8UC1, cv::Scalar(255));
    MSCAL_CHECK(cv::imwrite(blank_path.string(), blank));
  }

  // 1. Registry registration and naming.
  TargetDetectorRegistry reg;
  register_apriltag_aprilgrid_detector(reg);
  MSCAL_CHECK(reg.has_detector("apriltag_aprilgrid"));
  auto by_target = reg.resolve_for_target(TargetType::AprilGrid);
  MSCAL_CHECK(by_target.ok());

  ApriltagAprilGridDetector det;
  MSCAL_CHECK(det.detector_name() == std::string_view{"apriltag_aprilgrid"});
  MSCAL_CHECK(det.supports_target(TargetType::AprilGrid));
  MSCAL_CHECK(!det.supports_target(TargetType::Checkerboard));

  // 2. Full 3x3 grid detection.
  {
    auto r = det.detect(make_request(grid_config(3, 3), {fixture}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(out.observations.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(out.target_type == TargetType::AprilGrid);

    const auto& obs = out.observations[0];
    // 9 tags * 4 corners.
    MSCAL_CHECK_EQ(obs.point_count(), static_cast<std::size_t>(36));
    MSCAL_CHECK(obs.is_consistent());
    MSCAL_CHECK(obs.quality.is_full_grid);

    // 3. Global id mapping: every id is in [0, 36) and equals tag_id*4 + k.
    std::vector<int> ids = obs.target_point_ids;
    std::sort(ids.begin(), ids.end());
    for (int i = 0; i < 36; ++i) {
      MSCAL_CHECK_EQ(ids[static_cast<std::size_t>(i)], i);
    }

    // 4. Corner ordering for tag 0: ids 0..3 == TL, TR, BR, BL.
    const mscal::Vec2 tl = corner_for_id(obs, 0);
    const mscal::Vec2 tr = corner_for_id(obs, 1);
    const mscal::Vec2 br = corner_for_id(obs, 2);
    const mscal::Vec2 bl = corner_for_id(obs, 3);
    MSCAL_CHECK(tl.x() < tr.x());   // TL left of TR
    MSCAL_CHECK(tl.y() < bl.y());   // TL above BL
    MSCAL_CHECK(br.x() > bl.x());   // BR right of BL
    MSCAL_CHECK(br.y() > tr.y());   // BR below TR
    MSCAL_CHECK(std::abs(tl.y() - tr.y()) < 5.0);  // top edge ~horizontal
    MSCAL_CHECK(std::abs(tl.x() - bl.x()) < 5.0);  // left edge ~vertical
  }

  // 5. Out-of-grid tag ids rejected (grid declared 2x2 -> valid ids 0..3).
  {
    auto r = det.detect(make_request(grid_config(2, 2), {fixture}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(1));
    const auto& obs = out.observations[0];
    MSCAL_CHECK_EQ(obs.point_count(), static_cast<std::size_t>(16));  // 4 tags
    for (int id : obs.target_point_ids) {
      MSCAL_CHECK(id >= 0 && id < 16);
    }
    MSCAL_CHECK(!out.rejection_reasons.empty());
  }

  // 6. Blank image -> zero detections -> failed frame.
  {
    auto r = det.detect(make_request(grid_config(3, 3), {blank_path}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(0));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK(out.observations.empty());
  }

  // 7. Mixed: good fixture + blank.
  {
    auto r = det.detect(make_request(grid_config(3, 3), {fixture, blank_path}));
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.frame_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(1));
  }

  // 8. Unsupported family rejected.
  {
    auto r = det.detect(make_request(grid_config(3, 3, "tag25h9"), {fixture}));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetConfigInvalid);
  }

  // 9. Wrong target config type rejected.
  {
    TargetDetectionRequest req = make_request(grid_config(3, 3), {fixture});
    req.target = CheckerboardConfig{7, 10, 0.04};
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
  }

  // 10. Empty frame list rejected.
  {
    TargetDetectionRequest req;
    req.sensor_id = SensorId{SensorKind::Camera, "cam0"};
    req.target    = grid_config(3, 3);
    auto r = det.detect(req);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
  }

  // 11. Missing image file -> failed frame, no crash.
  {
    auto r = det.detect(
        make_request(grid_config(3, 3), {tmp / "nope.png"}));
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().failed_frame_count, static_cast<std::size_t>(1));
  }

  fs::remove_all(tmp, ec);
  MSCAL_TEST_REPORT("apriltag_detector_backend");
}
