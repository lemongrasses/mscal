// Collect (ADR-0008): live capture sessions agree with the sessions over the recording, the verdict follows the
// validator's checks, and the Collector records, judges and hands over a task. Synthetic frames and devices; no
// hardware, no ROS.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <thread>

#include "mscal/core/ids.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/engine/collect.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

namespace fs = std::filesystem;
using devices::ImageSample;
using devices::ImuSample;

const Json kBoard = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
const cv::Matx33d kK(500, 0, 320, 0, 500, 240, 0, 0, 1);

// Boards over the whole image, near and far, tilted, into the corners (as the intrinsics tests use them).
std::vector<cv::Mat> board_images(int n) {
  auto poses = testing::random_poses(n, 8 * 0.03, 5 * 0.03, 21);
  testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, kK, {640, 480});
  std::vector<cv::Mat> out;
  for (const auto& p : poses) out.push_back(testing::render_checkerboard(kK, p, 6, 9, 0.03, {640, 480}));
  return out;
}

ImageSample sample(const cv::Mat& img, std::int64_t t) {
  ImageSample s;
  s.stream = "cam0";
  s.stamp.host_ns = t;
  s.encoding = "mono8";
  s.width = img.cols, s.height = img.rows;
  s.data.assign(img.data, img.data + img.total());
  return s;
}

ImuSample imu_at(std::int64_t t0, std::int64_t t, const std::function<cv::Vec3d(double)>& rate) {
  ImuSample s;
  s.stream = "imu0";
  s.stamp.host_ns = t;
  const double x = static_cast<double>(t - t0) * 1e-9;
  const cv::Vec3d w = rate(x);
  s.gyro = {w[0], w[1], w[2]};
  s.accel = {2 * std::sin(7 * x), 0, 9.81};
  return s;
}

cv::Vec3d every_axis(double t) {
  return {0.9 * std::sin(2 * M_PI * 1.3 * t), 0.7 * std::sin(2 * M_PI * 2.1 * t + 1), 0.8 * std::sin(2 * M_PI * 2.9 * t + 2)};
}

// A scripted live source: what a driver delivers, at the pace given.
class ScriptedDevice final : public devices::Device {
 public:
  std::vector<cv::Mat> images;
  bool with_imu = false, imu_stamps_frozen = false, finite = true;
  std::string open_error;
  int repeats = 1;                // every image is sent this many times (the board held still)
  std::chrono::milliseconds pause{30};

  devices::DeviceIdentity identity() const override { return {"test", "", "scripted", "", "", "simulated"}; }
  std::vector<devices::StreamDesc> streams() const override {
    std::vector<devices::StreamDesc> s{{"cam0", "images", 20, "unknown", "mono8"}};
    if (with_imu) s.push_back({"imu0", "imu", 200, "unknown"});
    return s;
  }
  Status open() override { return open_error.empty() ? ok_status() : Status(make_error("device.test", open_error)); }
  Status start(devices::StreamSink& sink) override {
    thread_ = std::thread([this, &sink] {
      const auto t0 = now();
      std::int64_t last_imu = t0;
      for (const auto& img : images) {
        for (int r = 0; r < repeats && !stop_; ++r) {
          std::this_thread::sleep_for(pause);
          const std::int64_t t = now();
          for (; with_imu && last_imu < t; last_imu += 5'000'000) {
            auto s = imu_at(t0, last_imu, every_axis);
            s.stamp.device_ns = imu_stamps_frozen ? 315964782000000000 : last_imu;
            sink.imu(s);
          }
          sink.image(sample(img, t));
        }
      }
      done_ = true;
    });
    return ok_status();
  }
  void stop() override {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
  }
  bool wait_finished(double s) override {
    std::this_thread::sleep_for(std::chrono::duration<double>(s));
    return finite && done_;
  }
  Json settings_snapshot() const override { return {{"read_only", true}}; }
  ~ScriptedDevice() override { stop(); }

 private:
  static std::int64_t now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  std::thread thread_;
  std::atomic<bool> stop_{false}, done_{false};
};

class CollectTest : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_collect_" + new_id("t"));
    engine_ = Engine::create_workspace(base_ / "ws", "collect", model::WorkspaceKind::Project).value();
    cam_ = collect_sensor(*engine_, model::SensorRole::Camera).value();
    imu_ = collect_sensor(*engine_, model::SensorRole::Imu).value();
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }
  CollectRequest request(CollectKind k) const {
    CollectRequest r;
    r.kind = k;
    r.target = kBoard;
    r.camera_sensor = cam_, r.imu_sensor = imu_;
    r.min_free_bytes = 1 << 20;
    return r;
  }
  static CollectStatus wait(const Collector& c, double seconds = 60) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    for (;;) {
      auto s = c.status();
      if (s.state == CollectState::Ready || s.state == CollectState::Failed || std::chrono::steady_clock::now() > end) return s;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  fs::path base_;
  std::unique_ptr<Engine> engine_;
  std::string cam_, imu_;
};

TEST_F(CollectTest, TheSameSensorsAreUsedAgain) {
  EXPECT_EQ(collect_sensor(*engine_, model::SensorRole::Camera).value(), cam_);
  EXPECT_EQ(engine_->store().workspace().sensors.size(), 2u);
}

// The live view and the judgement of the recording must not disagree on the same data.
TEST_F(CollectTest, LiveSessionsMeasureWhatTheRecordingShows) {
  const auto images = board_images(40);
  const std::int64_t t0 = 1'000'000'000;
  const fs::path dir = base_ / "rec";
  ScriptedDevice desc;
  desc.with_imu = true;
  devices::RecordOptions ro;
  ro.out_dir = dir, ro.wait_when_full = true, ro.min_free_bytes = 1 << 20;
  auto rec = devices::Recorder::create(desc, ro);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  auto live = CameraImuCaptureSession::live(*engine_, cam_, kBoard);
  ASSERT_TRUE(live.ok()) << live.error().to_string();
  live.value()->set_frame_interval(0.1);
  std::int64_t k = 0;
  for (std::size_t i = 0; i < images.size(); ++i) {
    const std::int64_t t = t0 + static_cast<std::int64_t>(i + 1) * 100'000'000;
    for (; t0 + k * 5'000'000 <= t; ++k) {
      const auto s = imu_at(t0, t0 + k * 5'000'000, every_axis);
      live.value()->push_imu(s);
      rec.value()->imu(s);
    }
    ASSERT_TRUE(live.value()->push_frame(sample(images[i], t)).ok());
    (void)live.value()->camera().offer(i);
    rec.value()->image(sample(images[i], t));
  }
  for (int n = 0; n < 40; ++n, ++k) {
    const auto s = imu_at(t0, t0 + k * 5'000'000, every_axis);
    live.value()->push_imu(s);
    rec.value()->imu(s);
  }
  ASSERT_TRUE(rec.value()->finish().ok());
  DatasetImport imp;
  imp.path = dir, imp.reader = "euroc_asl", imp.bindings = {{"cam0", cam_}, {"imu0", imu_}};
  auto d = engine_->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  auto replay = CameraImuCaptureSession::open(*engine_, d.value().id, "cam0", "imu0", kBoard);
  ASSERT_TRUE(replay.ok()) << replay.error().to_string();
  for (std::size_t i = 0; i < replay.value()->frame_count(); ++i) {
    ASSERT_TRUE(replay.value()->frame(i).ok());
    (void)replay.value()->camera().offer(i);
  }
  const auto a = live.value()->status(), b = replay.value()->status();
  EXPECT_EQ(a.frames_detected, b.frames_detected);
  EXPECT_GT(a.frames_detected, 20u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(a.rate_rms[i], b.rate_rms[i], 1e-4);
    EXPECT_NEAR(a.excitation[i], b.excitation[i], 1e-4);
  }
  EXPECT_NEAR(a.accel_dynamic_rms, b.accel_dynamic_rms, 1e-2);
  auto& ca = live.value()->camera();
  auto& cb = replay.value()->camera();
  EXPECT_EQ(ca.accepted(), cb.accepted());
  EXPECT_DOUBLE_EQ(ca.coverage().x, cb.coverage().x);
  EXPECT_DOUBLE_EQ(ca.radial_reach().supported_px, cb.radial_reach().supported_px);
  const auto ta = ca.trial_job()(), tb = cb.trial_job()();
  ASSERT_TRUE(ta.solved);
  EXPECT_NEAR(ta.tilt_deg, tb.tilt_deg, 1e-9);
  EXPECT_LT(ta.rms_px, 0.5);
  // The reach is measured about the trial fit's principal point when there is one, as the validator does.
  EXPECT_NEAR(ta.cx, 320, 2);
  EXPECT_DOUBLE_EQ(ca.radial_reach(&ta).centre_x, ta.cx);
  TrialFit moved = ta;
  moved.cx = 300;
  EXPECT_GT(ca.radial_reach(&moved).valid_image_px, ca.radial_reach().valid_image_px + 5);
  EXPECT_DOUBLE_EQ(ca.radial_reach().centre_x, 320);
  // A session over a dataset takes no pushed frames, and frames of one size only.
  EXPECT_FALSE(cb.push(sample(images[0], 1)).ok());
  EXPECT_FALSE(ca.push(sample(cv::Mat::zeros(100, 100, CV_8UC1), 1)).ok());
}

TEST(CollectVerdictTest, IntrinsicsNeedWhatTheValidatorChecks) {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  RadialReach r;
  r.state = RadialReach::State::Reached, r.area_px = 400, r.cell_px = 60, r.supported_px = 410, r.covered = 0.8;
  r.quarter_px = {400, 410, 150, 405};
  TrialFit t{24, true, 8.0, 0.3};
  EXPECT_TRUE(judge_intrinsics(c, r, t).enough);
  // Real case (rig recording of 2026-12-11, AprilGrid): every position bar full, the board hardly tilted.
  t.tilt_deg = 3.1;
  auto v = judge_intrinsics(c, r, t);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("Tilt"), std::string::npos) << v.next;
  t.tilt_deg = 8;
  // The position bars alone do not decide, but say how to do better (EuRoC cam_april: 52 %, passes).
  c.y = 0.5, c.y_min = 0.2, c.y_max = 0.5;
  v = judge_intrinsics(c, r, t);
  EXPECT_TRUE(v.enough);
  ASSERT_EQ(v.notes.size(), 1u);
  EXPECT_NE(v.notes[0].find("bottom"), std::string::npos) << v.notes[0];
  c.y = 1;
  r.state = RadialReach::State::Short;
  v = judge_intrinsics(c, r, t);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("bottom right corner"), std::string::npos) << v.next;
  r.state = RadialReach::State::Reached;
  t.rms_px = 1.4;
  v = judge_intrinsics(c, r, t);
  EXPECT_FALSE(v.enough);
  EXPECT_FALSE(v.notes.empty());
  t.rms_px = 0.3, c.accepted = 14;
  EXPECT_FALSE(judge_intrinsics(c, r, t).enough);
  EXPECT_FALSE(judge_intrinsics({}, {}, {}).enough);
}

TEST_F(CollectTest, LimitsAreTheValidatorsDefaults) {
  const auto l = limits_of(*engine_);
  const auto algo = engine_->registry().algorithm("camera_intrinsics.opencv");
  EXPECT_EQ(l.tilt_deg, algorithms::find_check(algo->info(), "pose_diversity")->default_threshold.get<double>());
  EXPECT_EQ(l.rms_px, algorithms::find_check(algo->info(), "rms_px")->default_threshold.get<double>());
  EXPECT_EQ(l.covered, algorithms::find_check(algo->info(), "coverage_fraction")->default_threshold.get<double>());
}

// This test only reads whether the gates are open; it neither opens them nor a topic.
TEST(CollectSourceTest, TheLiveSourceIsBehindTheGates) {
  const LiveGate g = live_gate();
  if (g.open()) GTEST_SKIP() << "the owner enabled hardware on this machine";
  const auto d = live_source({}, CollectKind::CameraImu);
  ASSERT_FALSE(d.ok());
  EXPECT_EQ(d.error().code, g.in_build ? "device.gate.hardware" : "device.gate.build");
  EXPECT_FALSE(replay_source("/nonexistent", CollectKind::CameraImu).ok());
}

TEST(CollectVerdictTest, CameraImuNamesTheWeakAxis) {
  CameraImuCaptureStatus s;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.rate_rms = {0.5, 0.05, 0.5}, s.excitation = {0.05, 0.4, 0.5};
  s.overlap_s = 70, s.enough = false, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  auto v = judge_camera_imu(s, 70);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("y axis"), std::string::npos) << v.next;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5}, s.enough = true;
  EXPECT_TRUE(judge_camera_imu(s, 70).enough);
  EXPECT_FALSE(judge_camera_imu(s, 30).enough);  // too short
  s.frames_in_area = 30;
  EXPECT_FALSE(judge_camera_imu(s, 70).enough);  // board mostly out of view
}

TEST_F(CollectTest, IntrinsicsFromCollectingToAPassedValidation) {
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(45);
  dev->repeats = 4;
  auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics));
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  EXPECT_FALSE(c.value()->task().ok());  // not before the recording has been judged
  const auto s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  CollectPreview p;
  EXPECT_TRUE(c.value()->preview(p, 0));
  EXPECT_EQ(p.gray.size(), static_cast<std::size_t>(p.width) * static_cast<std::size_t>(p.height));
  EXPECT_FALSE(c.value()->preview(p, p.serial));
  // Only the frames that were taken are on the disk, and the task uses exactly those.
  auto spec = c.value()->task();
  ASSERT_TRUE(spec.ok());
  EXPECT_EQ(spec.value().settings["frames"].size(), s.taken);
  EXPECT_LT(s.taken, s.camera_frames / 2);
  ASSERT_TRUE(s.verdict.enough) << s.verdict.next;
  auto task = engine_->create_task(spec.value());
  ASSERT_TRUE(task.ok()) << task.error().to_string();
  auto run = engine_->start_run(task.value().id).value()->wait();
  ASSERT_TRUE(run.ok());
  ASSERT_EQ(run.value().status, model::RunStatus::Succeeded) << run.value().message;
  auto val = engine_->validate(run.value().id, model::ValidationMode::Acceptance);
  ASSERT_TRUE(val.ok());
  EXPECT_EQ(val.value().outcome, model::Outcome::Passed);
}

TEST_F(CollectTest, FrozenImuTimestampsAreReported) {
  for (bool frozen : {true, false}) {
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(20);
    dev->with_imu = true, dev->imu_stamps_frozen = frozen;
    auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraImu));
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    const auto s = wait(*c.value());
    ASSERT_EQ(s.state, CollectState::Ready) << s.error;
    std::string all;
    for (const auto& w : s.warnings) all += w + "\n";
    EXPECT_EQ(all.find("timestamps stand still") != std::string::npos, frozen) << all;
    EXPECT_FALSE(s.verdict.enough);  // far shorter than 60 s
  }
}

TEST_F(CollectTest, FailuresSayWhatIsWrong) {
  auto dev = std::make_unique<ScriptedDevice>();
  dev->open_error = "the camera driver is not running";
  auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  auto s = wait(*c);
  EXPECT_EQ(s.state, CollectState::Failed);
  EXPECT_EQ(s.error, "the camera driver is not running");
  // No board in the pictures: nothing is kept, and that is said.
  dev = std::make_unique<ScriptedDevice>();
  dev->images.assign(10, cv::Mat(480, 640, CV_8UC1, cv::Scalar(90)));
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  s = wait(*c);
  EXPECT_EQ(s.state, CollectState::Failed);
  EXPECT_NE(s.error.find("board"), std::string::npos) << s.error;
  // A camera that delivers nothing, stopped by the user.
  dev = std::make_unique<ScriptedDevice>();
  dev->finite = false;
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(c->status().state, CollectState::Recording);
  c->stop();
  s = wait(*c);
  EXPECT_EQ(s.state, CollectState::Failed);
  EXPECT_NE(s.error.find("No pictures"), std::string::npos) << s.error;
  // Camera-IMU from a source without an IMU.
  dev = std::make_unique<ScriptedDevice>();
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraImu)).value();
  EXPECT_NE(wait(*c).error.find("no IMU"), std::string::npos);
  // Closing while it records neither hangs nor imports.
  const auto before = engine_->store().datasets().size();
  dev = std::make_unique<ScriptedDevice>();
  dev->finite = false, dev->images = board_images(5), dev->repeats = 100;
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  c.reset();
  EXPECT_EQ(engine_->store().datasets().size(), before);
}

}  // namespace
}  // namespace mscal::engine
