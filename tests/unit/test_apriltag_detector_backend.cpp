// Unit tests for the AprilRobotics apriltag AprilGrid detector backend
// (M5at; corner-ordering fix and rotation tests added in M5av).
//
// Built only when MSCAL_WITH_APRILGRID=ON. Uses the committed synthetic
// fixtures tests/fixtures/images/aprilgrid_synthetic/aprilgrid_3x3{,_rot90,
// _rot180,_rot270}.png (a tag36h11 3x3 grid, ids 0..8 laid out row-major, plus
// k*90 deg rotated copies). A blank image is written at runtime via OpenCV.

#include "check_macros.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <string>
#include <utility>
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

// Returns the tag-local object point for global corner id, or {-1,-1,-1}.
mscal::Vec3 object_for_id(const mscal::TargetObservation& obs, int id) {
  for (std::size_t i = 0; i < obs.target_point_ids.size(); ++i) {
    if (obs.target_point_ids[i] == id) return obs.object_points_target[i];
  }
  return mscal::Vec3{-1.0, -1.0, -1.0};
}

// Forward-map an (x,y) pixel of an N-wide/tall square image under a clockwise
// k*90 rotation (matching cv::rotate on the square rot0 fixture). Used to check
// that global corner ids transform rigidly with the image (i.e. are tag-local,
// orientation-aware) instead of being re-sorted by image position.
mscal::Vec2 rotate_pixel_cw(const mscal::Vec2& p, int k, double n) {
  const double x = p.x();
  const double y = p.y();
  switch (((k % 4) + 4) % 4) {
    case 1:  return mscal::Vec2{n - 1.0 - y, x};            // 90 CW
    case 2:  return mscal::Vec2{n - 1.0 - x, n - 1.0 - y};  // 180
    case 3:  return mscal::Vec2{y, n - 1.0 - x};            // 270 CW
    default: return p;                                       // 0
  }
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

    // 4. Corner mapping for tag 0. The detector passes apriltag's tag-local
    // corner array through by identity: global corner_k = apriltag p[k]
    // (the EuRoC/Kalibr convention validated on real data in M5av). The
    // fixtures lay tags out bottom-row-first to match that board convention,
    // so tag 0 sits at the image bottom-left and apriltag's CCW corner order
    // gives, in image space:
    //   id0 (corner_k 0) = bottom-left, id1 = bottom-right,
    //   id2 (corner_k 2) = top-right,   id3 = top-left.
    const mscal::Vec2 c0 = corner_for_id(obs, 0);  // apriltag p[0]
    const mscal::Vec2 c1 = corner_for_id(obs, 1);  // apriltag p[1]
    const mscal::Vec2 c2 = corner_for_id(obs, 2);  // apriltag p[2]
    const mscal::Vec2 c3 = corner_for_id(obs, 3);  // apriltag p[3]
    MSCAL_CHECK(c0.x() < c1.x());                  // bottom edge: left of right
    MSCAL_CHECK(c3.x() < c2.x());                  // top edge: left of right
    MSCAL_CHECK(c0.y() > c3.y());                  // left edge: bottom below top
    MSCAL_CHECK(c1.y() > c2.y());                  // right edge: bottom below top
    MSCAL_CHECK(std::abs(c0.y() - c1.y()) < 5.0);  // bottom edge ~horizontal
    MSCAL_CHECK(std::abs(c0.x() - c3.x()) < 5.0);  // left edge ~vertical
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

  // 12. Rotation invariance of tag-local corner ordering (M5av).
  //
  // The rot{90,180,270} fixtures are the rot0 grid rotated by k*90 deg CW
  // (lossless cv::rotate, square 552x552 image). apriltag's corner order is
  // tag-local/orientation-aware, so after the corner-ordering fix every global
  // corner id must transform rigidly with the image: the image point for a
  // given id in the rotated view equals the rot0 image point pushed through the
  // same k*90 rotation. This would FAIL under the old min/max(x+-y) heuristic,
  // which re-picks corners by image position and therefore relabels them on
  // rotated views (off by ~one tag side, ~96 px here).
  {
    const fs::path dir = fs::path{MSCAL_TEST_FIXTURE_ROOT} / "images" /
                         "aprilgrid_synthetic";
    const fs::path rot0   = dir / "aprilgrid_3x3.png";
    const std::array<std::pair<int, fs::path>, 3> rotated = {{
        {1, dir / "aprilgrid_3x3_rot90.png"},
        {2, dir / "aprilgrid_3x3_rot180.png"},
        {3, dir / "aprilgrid_3x3_rot270.png"},
    }};
    constexpr double kImageN = 552.0;  // fixtures are 552x552
    constexpr double kTol    = 3.0;    // rotation rounding is <= ~1.5 px

    auto detect_one = [&](const fs::path& p) {
      auto r = det.detect(make_request(grid_config(3, 3), {p}));
      MSCAL_CHECK(r.ok());
      MSCAL_CHECK_EQ(r.value().successful_frame_count,
                     static_cast<std::size_t>(1));
      return r.value().observations[0];
    };

    const mscal::TargetObservation base = detect_one(rot0);
    MSCAL_CHECK_EQ(base.point_count(), static_cast<std::size_t>(36));

    for (const auto& [k, path] : rotated) {
      MSCAL_CHECK(fs::exists(path));
      const mscal::TargetObservation rot = detect_one(path);
      // Same nine tags / 36 corners detected after rotation.
      MSCAL_CHECK_EQ(rot.point_count(), static_cast<std::size_t>(36));

      double worst_img = 0.0;
      for (int id = 0; id < 36; ++id) {
        const mscal::Vec2 b   = corner_for_id(base, id);
        const mscal::Vec2 got = corner_for_id(rot, id);
        MSCAL_CHECK(b.x() >= 0.0 && got.x() >= 0.0);  // present in both
        const mscal::Vec2 exp = rotate_pixel_cw(b, k, kImageN);
        const double d =
            std::hypot(exp.x() - got.x(), exp.y() - got.y());
        worst_img = std::max(worst_img, d);

        // Object point for a given global id is tag-local and must be
        // byte-for-byte identical across rotations (independent of image pose).
        const mscal::Vec3 ob = object_for_id(base, id);
        const mscal::Vec3 og = object_for_id(rot, id);
        MSCAL_CHECK_EQ(ob.x(), og.x());
        MSCAL_CHECK_EQ(ob.y(), og.y());
        MSCAL_CHECK_EQ(ob.z(), og.z());
      }
      MSCAL_CHECK(worst_img < kTol);
    }

    // Focused single-corner assertion that pinpoints the old-heuristic bug:
    // global corner id 0 must track the SAME physical tag corner through every
    // rotation. In the rot90 view the old min/max(x+-y) heuristic re-picked it
    // by image position, placing it ~one tag side (~96 px) away.
    const mscal::TargetObservation r90 = detect_one(dir / "aprilgrid_3x3_rot90.png");
    const mscal::Vec2 c0_base = corner_for_id(base, 0);
    const mscal::Vec2 c0_r90  = corner_for_id(r90, 0);
    const mscal::Vec2 c0_exp  = rotate_pixel_cw(c0_base, 1, kImageN);
    MSCAL_CHECK(std::hypot(c0_exp.x() - c0_r90.x(),
                           c0_exp.y() - c0_r90.y()) < kTol);
    // tag 0 corner_k 0 object point is the grid origin in tag-local coords.
    MSCAL_CHECK_EQ(object_for_id(base, 0).x(), 0.0);
    MSCAL_CHECK_EQ(object_for_id(base, 0).y(), 0.0);
  }

  fs::remove_all(tmp, ec);
  MSCAL_TEST_REPORT("apriltag_detector_backend");
}
