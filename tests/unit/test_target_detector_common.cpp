// Unit tests for the M3f target detector registry abstraction.
// fake_detector exists only in this translation unit.

#include "check_macros.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "mscal/backend/target_detection/target_detection_request.hpp"
#include "mscal/backend/target_detection/target_detection_result.hpp"
#include "mscal/backend/target_detection/target_detector.hpp"
#include "mscal/backend/target_detection/target_detector_registry.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_config.hpp"
#include "mscal/targets/target_type.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::CameraFrame;
using mscal::CheckerboardConfig;
using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetConfig;
using mscal::TargetType;
using mscal::Timestamp;
using mscal::backend::target_detection::ITargetDetector;
using mscal::backend::target_detection::TargetDetectionRequest;
using mscal::backend::target_detection::TargetDetectionResult;
using mscal::backend::target_detection::TargetDetectorRegistry;

namespace {

bool contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

class FakeTargetDetector : public ITargetDetector {
 public:
  explicit FakeTargetDetector(int successful_frames)
      : successful_frames_{successful_frames} {}

  std::string_view detector_name() const override { return "fake_detector"; }

  bool supports_target(TargetType target_type) const override {
    return target_type == TargetType::Checkerboard;
  }

  ::mscal::Expected<TargetDetectionResult> detect(
      const TargetDetectionRequest& request) override {
    TargetDetectionResult result;
    result.sensor_id              = request.sensor_id;
    result.detector_name          = std::string{detector_name()};
    result.target_type            = target_type_of(request.target);
    result.frame_count            = request.frames.size();
    result.processed_frame_count  = request.frames.size();

    const int ok_count =
        std::min(successful_frames_,
                 static_cast<int>(request.frames.size()));
    result.successful_frame_count =
        static_cast<std::size_t>(std::max(0, ok_count));
    result.failed_frame_count =
        result.processed_frame_count - result.successful_frame_count;

    for (std::size_t i = 0; i < result.successful_frame_count; ++i) {
      const auto& frame = request.frames[i];
      mscal::TargetObservation obs;
      obs.camera_id   = request.sensor_id;
      obs.t           = frame.t;
      obs.target_type = result.target_type;
      result.observations.push_back(std::move(obs));
    }

    for (std::size_t i = result.successful_frame_count;
         i < request.frames.size();
         ++i) {
      result.failed_frames.push_back(request.frames[i].image.path);
    }

    if (!request.input_path.empty()) {
      result.warnings.push_back("fake_detector: input_path=" +
                                request.input_path);
    }
    return result;
  }

 private:
  int successful_frames_;
};

void register_fake_detector(TargetDetectorRegistry& registry,
                            int successful_frames = -1) {
  const int ok = successful_frames < 0
                     ? 999999
                     : successful_frames;
  registry.register_detector(TargetDetectorRegistry::Entry{
      "fake_detector",
      [ok]() { return std::make_unique<FakeTargetDetector>(ok); },
      [](TargetType t) { return t == TargetType::Checkerboard; },
      "test-only fake detector (not linked in production CLI)"});
}

TargetDetectionRequest make_request(std::size_t frame_count,
                                    const std::string& input_path = "") {
  TargetDetectionRequest req;
  req.sensor_id  = SensorId{SensorKind::Camera, "cam0"};
  req.target     = CheckerboardConfig{6, 9, 0.025};
  req.input_path = input_path;
  for (std::size_t i = 0; i < frame_count; ++i) {
    CameraFrame frame;
    frame.camera_id = req.sensor_id;
    frame.t         = Timestamp::from_seconds(static_cast<double>(i) * 0.1);
    frame.image.path = "/tmp/frame_" + std::to_string(i) + ".png";
    req.frames.push_back(frame);
  }
  req.options["detector_hint"] = "fake";
  return req;
}

}  // namespace

int main() {
  // 1. Empty registry has no supported detectors.
  {
    TargetDetectorRegistry reg;
    MSCAL_CHECK(reg.supported_detectors().empty());
    MSCAL_CHECK(!reg.has_detector("fake_detector"));
  }

  // 2. Resolving unsupported detector name returns useful error.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg);
    auto r = reg.resolve_detector("opencv_checkerboard");
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("opencv_checkerboard") !=
                std::string::npos);
    MSCAL_CHECK(r.error().message().find("fake_detector") != std::string::npos);
  }

  // 3. Registering fake detector succeeds.
  // 4. Duplicate registration replaces (project convention).
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg, 2);
    MSCAL_CHECK(reg.has_detector("fake_detector"));
    MSCAL_CHECK(contains(reg.supported_detectors(), "fake_detector"));

    register_fake_detector(reg, 1);
    auto det = reg.resolve_detector("fake_detector");
    MSCAL_CHECK(det.ok());
    auto result = det.value()->detect(make_request(3));
    MSCAL_CHECK(result.ok());
    MSCAL_CHECK_EQ(result.value().successful_frame_count,
                   static_cast<std::size_t>(1));
  }

  // 5. Explicit fake_detector resolution works.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg);
    auto det = reg.resolve_detector("fake_detector");
    MSCAL_CHECK(det.ok());
    MSCAL_CHECK(det.value()->detector_name() == std::string_view{"fake_detector"});
  }

  // 6. resolve_for_target returns fake detector when supported.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg);
    auto det = reg.resolve_for_target(TargetType::Checkerboard);
    MSCAL_CHECK(det.ok());
    MSCAL_CHECK(det.value()->supports_target(TargetType::Checkerboard));
  }

  // 7. resolve_for_target fails when no detector supports the type.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg);
    auto r = reg.resolve_for_target(TargetType::AprilGrid);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::TargetDetectorUnavailable);
    MSCAL_CHECK(r.error().message().find("aprilgrid") != std::string::npos);
  }

  // 8–10. detect() counters, sensor_id, target_config + frames in request.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg, 2);
    auto det = reg.resolve_detector("fake_detector");
    MSCAL_CHECK(det.ok());

    auto req = make_request(3, "/data/frames");
    MSCAL_CHECK(std::holds_alternative<CheckerboardConfig>(req.target));
    MSCAL_CHECK_EQ(req.frames.size(), static_cast<std::size_t>(3));
    MSCAL_CHECK(req.options.at("detector_hint") == std::string{"fake"});

    auto r = det.value()->detect(req);
    MSCAL_CHECK(r.ok());
    const auto& out = r.value();
    MSCAL_CHECK_EQ(out.frame_count, static_cast<std::size_t>(3));
    MSCAL_CHECK_EQ(out.processed_frame_count, static_cast<std::size_t>(3));
    MSCAL_CHECK_EQ(out.successful_frame_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(out.failed_frame_count, static_cast<std::size_t>(1));
    MSCAL_CHECK(out.sensor_id.id() == std::string{"cam0"});
    MSCAL_CHECK(out.target_type == TargetType::Checkerboard);
    MSCAL_CHECK(!out.warnings.empty());
    MSCAL_CHECK(out.rejection_reasons.empty());
  }

  // 11. Partial failure lists failed frame paths.
  {
    TargetDetectorRegistry reg;
    register_fake_detector(reg, 1);
    auto det = reg.resolve_detector("fake_detector");
    MSCAL_CHECK(det.ok());
    auto r = det.value()->detect(make_request(2));
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().failed_frames.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(r.value().failed_frames[0].find("frame_1.png") !=
                std::string::npos);
    MSCAL_CHECK_EQ(r.value().observations.size(), static_cast<std::size_t>(1));
  }

  // 12. No OpenCV/AprilTag production detector registered by default.
  {
    TargetDetectorRegistry reg;
    const auto names = reg.supported_detectors();
    MSCAL_CHECK(names.empty());
    MSCAL_CHECK(!reg.has_detector("opencv_checkerboard"));
    MSCAL_CHECK(!reg.has_detector("apriltag"));
    MSCAL_CHECK(!reg.has_detector("aprilgrid"));
    MSCAL_CHECK(!reg.has_detector("aruco"));
    MSCAL_CHECK(!reg.has_detector("charuco"));
  }

  MSCAL_TEST_REPORT("target_detector_common");
}
