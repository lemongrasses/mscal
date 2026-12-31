// Collect (ADR-0008): live capture sessions agree with the sessions over the recording, the verdict follows the
// validator's checks, and the Collector records, judges and hands over a task. Synthetic frames and devices; no
// hardware, no ROS.

#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <thread>

#include <opencv2/imgcodecs.hpp>

#include "collect_scene.hpp"
#include "lidar_imu_scene.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/recording.hpp"
#include "tree_path.hpp"

namespace mscal::engine {
namespace {

namespace fs = std::filesystem;

using namespace mscal::testing;  // NOLINT: the scene of these tests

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
  // Searched on several threads, as after a recording; a frame read again one by one is the same.
  std::vector<std::size_t> all(replay.value()->frame_count());
  for (std::size_t i = 0; i < all.size(); ++i) all[i] = i;
  std::size_t most = 0;
  ASSERT_TRUE(replay.value()->camera().preload(all, [&](std::size_t n) { return most = std::max(most, n), true; }).ok());
  EXPECT_GE(most + 4, all.size());  // a few are read when the session opens
  auto serial = CaptureSession::open(*engine_, d.value().id, "cam0", kBoard);
  ASSERT_TRUE(serial.ok());
  for (std::size_t i : {std::size_t{0}, all.size() / 2}) {
    EXPECT_EQ(serial.value()->frame(i).value().corners, replay.value()->camera().frame(i).value().corners);
  }
  for (const char* threads : {"4", "6", "8"}) {  // the same corners, however many search
    SCOPED_TRACE(threads);
    ::setenv("MSCAL_CHECK_THREADS", threads, 1);
    auto other = CaptureSession::open(*engine_, d.value().id, "cam0", kBoard);
    const bool done = other.ok() && other.value()->preload(all).ok();
    ::unsetenv("MSCAL_CHECK_THREADS");
    ASSERT_TRUE(done);
    for (std::size_t i : all) EXPECT_EQ(other.value()->frame(i).value().corners, replay.value()->camera().frame(i).value().corners);
  }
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
  EXPECT_EQ(a.imu_pairs, b.imu_pairs);
  EXPECT_GT(a.imu_pairs, 20u);
  EXPECT_EQ(a.imu_stretches, b.imu_stretches);
  EXPECT_EQ(a.imu_pairs_with_gap + b.imu_pairs_with_gap + a.imu_stretches_with_gap + b.imu_stretches_with_gap, 0u);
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
  // The lit area too, in the camera's own step: with the IMU nothing asks for it and it is not measured.
  ASSERT_TRUE(serial.value()->preload(all).ok());
  TrialFit moved = ta;
  moved.cx = 300;
  EXPECT_GT(serial.value()->radial_reach(&moved).valid_image_px, serial.value()->radial_reach().valid_image_px + 5);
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

// ENOUGH while collecting has to outlast what still moves: seen on a rig recording of 2026-12-11, where the principal
// point of the trial fits took the reach needed from 946 to 952 px, and other pictures after Stop reached 17 px less far.
TEST(CollectVerdictTest, EnoughIsSteadyWhileCollecting) {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  RadialReach r;
  r.width = 1920, r.height = 1200, r.centre_x = 955, r.centre_y = 578, r.covered = 0.8, r.cell_px = 200, r.support_visits = 2;
  const TrialFit t{24, true, 8.0, 0.3};
  const auto at = [&](double supported, double spare, double needed) {
    r.supported_px = supported, r.spare_px = spare, r.area_px = needed + r.cell_px;
    r.state = supported >= needed ? RadialReach::State::Tolerated : RadialReach::State::Short;
    return r;
  };
  const auto live = [&](const RadialReach& now, bool said, bool settled = true) { return judge_intrinsics_live(c, now, now, t, {}, settled, said); };
  // As it was: the limits alone are just met, by two pictures.
  EXPECT_TRUE(judge_intrinsics(c, at(947, 940, 946), t).enough);
  auto v = live(at(947, 940, 946), false);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("corner of the picture"), std::string::npos) << v.next;
  EXPECT_LT(v.map.reached_px, v.map.needed_px);  // the circles say the same as the words
  // Two pictures far out are not enough, whatever the third falls short by; three with a margin are.
  EXPECT_FALSE(live(at(1100, 940, 946), false).enough);
  EXPECT_FALSE(live(at(1100, 950, 946), false).enough);
  v = live(at(975, 962, 946), false);
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.next, "Press Compute.");
  EXPECT_GE(v.map.reached_px, v.map.needed_px);
  // Said, it stays while the needed reach moves and one of the pictures is lost; not when the data no longer meets it.
  EXPECT_TRUE(live(at(975, 962, 965), true).enough);
  EXPECT_FALSE(live(at(975, 962, 965), false).enough);
  EXPECT_FALSE(live(at(960, 955, 965), true).enough);
  // The other limits have a margin too.
  at(1100, 1000, 946);
  for (const auto& [tilt, rms, pictures] : {std::tuple{5.5, 0.3, 30}, {8.0, 0.98, 30}, {8.0, 0.3, 17}}) {
    c.accepted = static_cast<std::size_t>(pictures);
    const TrialFit near{24, true, tilt, rms};
    EXPECT_TRUE(judge_intrinsics(c, r, near).enough);
    v = judge_intrinsics_live(c, r, r, near, {}, true, false);
    EXPECT_FALSE(v.enough) << tilt << " " << rms << " " << pictures;
    EXPECT_NE(v.next, "Press Compute.");
    EXPECT_TRUE(judge_intrinsics_live(c, r, r, near, {}, true, true).enough);
  }
  c.accepted = 30;
  // The newest pictures are not in the trial fit yet, or how the board is printed is not decided: a moment more.
  RadialReach before = r;
  before.spare_px = 900;
  v = judge_intrinsics_live(c, r, before, t, {}, true, false);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("hold on"), std::string::npos) << v.next;
  EXPECT_FALSE(live(r, false, false).enough);
}

// The map is drawn with the numbers the bars are judged by (docs/direction.md, rule 5).
TEST(CollectVerdictTest, TheMapShowsTheRuleThatDecides) {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  RadialReach r;
  r.width = 640, r.height = 480, r.centre_x = 322, r.centre_y = 238;
  r.state = RadialReach::State::Tolerated, r.area_px = 400, r.cell_px = 80, r.supported_px = 325, r.covered = 0.8;
  r.quarter_px = {400, 410, 150, 405};
  const TrialFit t{24, true, 8.0, 0.3};
  const auto reach = [](const CollectVerdict& v) { return *std::find_if(v.bars.begin(), v.bars.end(), [](const auto& b) { return b.id == "reach"; }); };
  auto v = judge_intrinsics(c, r, t);
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.map.needed_px, 320);  // not 400: the check passes one cell earlier
  EXPECT_TRUE(reach(v).ok && v.map.reached_px >= v.map.needed_px);
  EXPECT_FALSE(v.map.go_to.has_value());
  r.state = RadialReach::State::Short, r.supported_px = 319;
  v = judge_intrinsics(c, r, t);
  EXPECT_FALSE(reach(v).ok || v.map.reached_px >= v.map.needed_px);
  // The arrow points where the sentence does: the bottom right, on the circle to reach.
  EXPECT_NE(v.next.find("bottom right corner"), std::string::npos) << v.next;
  ASSERT_TRUE(v.map.go_to.has_value());
  const auto [x, y] = *v.map.go_to;
  EXPECT_GT(x, r.centre_x);
  EXPECT_GT(y, r.centre_y);
  EXPECT_NEAR(std::hypot(x - r.centre_x, y - r.centre_y), v.map.needed_px, 1e-6);
  // A sentence about something else has no place.
  EXPECT_FALSE(judge_intrinsics(c, r, {24, true, 3.0, 0.3}).map.go_to.has_value());
  // The area decides too, and has its bar.
  r.state = RadialReach::State::Reached, r.covered = 0.39;
  v = judge_intrinsics(c, r, t);
  EXPECT_FALSE(v.enough);
  EXPECT_TRUE(std::any_of(v.bars.begin(), v.bars.end(), [](const auto& b) { return b.id == "area" && b.required && !b.ok; }));
  EXPECT_EQ(judge_intrinsics({}, {}, {}).map.width, 0);
}

TEST_F(CollectTest, LimitsAreTheValidatorsDefaults) {
  const auto l = limits_of(*engine_);
  const auto algo = engine_->registry().algorithm("camera_intrinsics.opencv");
  EXPECT_EQ(l.tilt_deg, algorithms::find_check(algo->info(), "pose_diversity")->default_threshold.get<double>());
  EXPECT_EQ(l.rms_px, algorithms::find_check(algo->info(), "rms_px")->default_threshold.get<double>());
  EXPECT_EQ(l.covered, algorithms::find_check(algo->info(), "coverage_fraction")->default_threshold.get<double>());
}

// board_images(45) of which the three that reach furthest are bent: their corners do not fit a flat board, and a fit drops them.
static std::vector<cv::Mat> three_furthest_bent() {
  auto images = board_images(45);
  const auto far = [](const CaptureFrame& f) {
    double r = 0;
    for (const auto& c : f.corners) r = std::max(r, std::hypot(c[0] - 320.0, c[1] - 240.0));
    return r;
  };
  auto probe = CaptureSession::live(kBoard).value();
  std::vector<std::pair<double, std::size_t>> reach;
  for (std::size_t i = 0; i < images.size(); ++i) reach.emplace_back(far(probe->push(sample(images[i], static_cast<std::int64_t>(i + 1) * 100'000'000)).value()), i);
  std::sort(reach.rbegin(), reach.rend());
  for (int k = 0; k < 3; ++k) {
    cv::Mat& img = images[reach[static_cast<std::size_t>(k)].second];
    cv::Mat mx(img.size(), CV_32F), my(img.size(), CV_32F), bent;
    for (int y = 0; y < img.rows; ++y) {
      for (int x = 0; x < img.cols; ++x) mx.at<float>(y, x) = static_cast<float>(x), my.at<float>(y, x) = static_cast<float>(y + 5 * std::sin(x / 25.0));
    }
    cv::remap(img, bent, mx, my, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    img = bent;
  }
  return images;
}

// The reach after Stop is the one the validation finds: a picture the run drops as an outlier reaches nothing. EuRoC
// cam_april, 2026-12-22: the recording was judged with it, and the result failed at 444 of 453 px.
TEST_F(CollectTest, APictureTheRunDropsSupportsNothing) {
  const auto images = three_furthest_bent();
  // Written as a recording and judged: the same check as after Stop, without the live view and its trial fits.
  // Every picture is there three times, 50 ms apart (the board held still).
  ScriptedDevice desc;
  devices::RecordOptions ro;
  ro.out_dir = base_ / "rec", ro.wait_when_full = true, ro.min_free_bytes = 1 << 20;
  auto rec = devices::Recorder::create(desc, ro);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  std::int64_t t = 1'000'000'000;
  for (const auto& img : images) {
    for (int k = 0; k < 3; ++k) rec.value()->image(sample(img, t += 50'000'000));
  }
  ASSERT_TRUE(rec.value()->finish().ok());
  auto req = request(CollectKind::CameraIntrinsics);
  req.out_dir = ro.out_dir;
  auto c = Collector::judge(*engine_, req).value();
  const auto s = wait(*c, 300);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  auto task = engine_->create_task(c->task().value());
  ASSERT_TRUE(task.ok());
  auto run = engine_->start_run(task.value().id).value()->wait();
  ASSERT_TRUE(run.ok());
  ASSERT_FALSE(run.value().selection["rejected_frames"].empty()) << "nothing was dropped: the test shows nothing";
  const auto val = engine_->validate(run.value().id, model::ValidationMode::Acceptance).value();
  const auto& area = val.data["area_of_use"];
  EXPECT_NEAR(s.verdict.map.reached_px, area["supported_radius_px"].get<double>(), 0.5);
  EXPECT_NEAR(s.verdict.map.centre_x, area["principal_point"][0].get<double>(), 0.5);
  for (const auto& check : val.checks) {
    if (check.id != "radial_coverage") continue;
    const auto bar = std::find_if(s.verdict.bars.begin(), s.verdict.bars.end(), [](const auto& b) { return b.id == "reach"; });
    EXPECT_EQ(bar->ok, check.status == model::CheckStatus::Passed);
  }
}

// While collecting too: the page may ask for more than the check after Stop, never less. So a picture the fit drops does not count
// towards the live reach either. One fit, no recording.
TEST_F(CollectTest, APictureTheFitDropsSupportsNothingWhileCollecting) {
  auto live = CaptureSession::live(kBoard).value();
  std::int64_t t = 0;
  for (const auto& img : three_furthest_bent()) {  // 3 s apart: each is a hold of its own
    const auto f = live->push(sample(img, t += 3'000'000'000));
    ASSERT_TRUE(f.ok()) << f.error().to_string();
    if (f.value().detected) ASSERT_TRUE(live->accept(f.value().index).ok());
  }
  const TrialFit fit = live->trial_job()();
  ASSERT_TRUE(fit.solved);
  ASSERT_GE(fit.dropped.size(), 2u) << "fewer than two were dropped: the test shows nothing";
  const auto reach = live->radial_reach(&fit);
  std::vector<double> far;  // of each picture in the fit
  for (const std::size_t i : fit.used) {
    double r = 0;
    const auto f = live->frame(i);
    ASSERT_TRUE(f.ok()) << f.error().to_string();
    for (const auto& c : f.value().corners) r = std::max(r, std::hypot(c[0] - fit.cx, c[1] - fit.cy));
    far.push_back(r);
  }
  std::sort(far.rbegin(), far.rend());
  EXPECT_NEAR(reach.supported_px, far.at(1), 1e-6);  // two of them reach it
  TrialFit all = fit;  // the same, had it dropped none
  all.used.insert(all.used.end(), fit.dropped.begin(), fit.dropped.end());
  all.dropped.clear();
  EXPECT_LT(reach.supported_px, live->radial_reach(&all).supported_px);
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

TEST(CollectVerdictTest, ASkippedCheckGivesItsOwnReason) {
  model::CheckResult c;
  c.id = "imu_support", c.status = model::CheckStatus::Failed, c.reason = "40 of 60 pairs left out";
  EXPECT_NE(collect_advice(CollectKind::CameraImu, c).find("cable"), std::string::npos);
  c.status = model::CheckStatus::Skipped, c.reason = "run the task again";
  EXPECT_EQ(collect_advice(CollectKind::CameraImu, c), "run the task again");
}

// What a validated result says on the page: the numbers against their limits in plain words, the exact words apart.
// The first advice has a name for what is missing, so that it can be drawn; from the check that failed, not from its words.
TEST(CollectResultTest, WhatIsMissingHasAName) {
  using S = model::CheckStatus;
  model::Validation v;
  v.outcome = model::Outcome::Failed;
  const auto add = [&](const char* id, S st) {
    model::CheckResult c;
    c.id = id, c.status = st, c.value = 1.0, c.threshold = 2.0, c.comparator = ">=", c.reason = st == S::Passed ? "" : "why";
    v.checks.push_back(c);
  };
  const auto missing = [&](CollectKind k) { return static_cast<int>(collect_result(k, {}, v).missing); };
  const auto alone = [&](CollectKind k, const char* id, S st = S::Failed) { return v.checks.clear(), add(id, st), missing(k); };
  const auto is = [](Missing m) { return static_cast<int>(m); };
  const auto camera = CollectKind::CameraIntrinsics, imu = CollectKind::CameraImu, lidar = CollectKind::LidarImu;
  EXPECT_EQ(alone(camera, "pose_diversity"), is(Missing::Tilt));
  EXPECT_EQ(alone(camera, "radial_coverage"), is(Missing::Corners));
  EXPECT_EQ(alone(camera, "distortion_monotonic"), is(Missing::Corners));
  EXPECT_EQ(alone(camera, "coverage_fraction"), is(Missing::Area));
  EXPECT_EQ(alone(camera, "rms_px"), is(Missing::BoardThatFits));
  EXPECT_EQ(alone(camera, "holdout_rms_px"), is(Missing::FlatBoard));
  EXPECT_EQ(alone(camera, "max_view_rms_px"), is(Missing::FlatBoard));
  for (const auto k : {imu, lidar}) {
    EXPECT_EQ(alone(k, "rotational_excitation"), is(Missing::Turning));
    EXPECT_EQ(alone(k, "segment_translation_diff"), is(Missing::Pushing));
    EXPECT_EQ(alone(k, "imu_support"), is(Missing::ImuWithoutGaps));
  }
  EXPECT_EQ(alone(imu, "trajectory_scale"), is(Missing::Pushing));
  EXPECT_EQ(alone(lidar, "trajectory_scale"), is(Missing::Nothing));  // KI-4: pushing does not mend it
  // Work on a driver, or on the setup: in words only.
  for (const char* id : {"residual_rms", "gravity_magnitude", "segment_timeshift_diff", "timeshift_margin", "inlier_fraction", "min_views"}) {
    EXPECT_EQ(alone(imu, id), is(Missing::Nothing)) << id;
  }
  // The same motion nearly enough: the board was cut. Far too low, or timed by arrival because a clock failed: another matter.
  const auto alike = [&](CollectKind k, double value, const model::Run& run = {}) {
    v.checks.clear(), add("correlation_peak", S::Failed), v.checks[0].value = value, v.checks[0].threshold = 0.9;
    return static_cast<int>(collect_result(k, run, v).missing);
  };
  EXPECT_EQ(alike(imu, 0.87), is(Missing::WholeBoard));
  EXPECT_EQ(alike(imu, 0.5), is(Missing::WholeBoard));
  EXPECT_EQ(alike(imu, 0.49), is(Missing::Nothing));
  EXPECT_EQ(alike(lidar, 0.87), is(Missing::Nothing));  // no board there
  // The second advice has its own name, in the order the advice stands in; none where there is only one, or where two checks ask for the same.
  const auto also = [&](std::vector<const char*> ids) {
    v.checks.clear();
    for (const char* id : ids) add(id, S::Failed);
    return static_cast<int>(collect_result(imu, {}, v).also);
  };
  EXPECT_EQ(also({"rotational_excitation"}), is(Missing::Nothing));
  EXPECT_EQ(also({"rotational_excitation", "trajectory_scale"}), is(Missing::Pushing));
  EXPECT_EQ(also({"trajectory_scale", "rotational_excitation"}), is(Missing::Turning));
  EXPECT_EQ(also({"trajectory_scale", "segment_translation_diff"}), is(Missing::Nothing));
  EXPECT_EQ(also({"trajectory_scale", "segment_translation_diff", "imu_support"}), is(Missing::ImuWithoutGaps));
  model::Run by_arrival;
  by_arrival.diagnostics["stream_times"] = Json::array({{{"sensor", "IMU"}, {"timed_by", "arrival"}, {"reason", "its ROS stamp stands still"}}});
  EXPECT_EQ(alike(imu, 0.87, by_arrival), is(Missing::Nothing));
  EXPECT_EQ(alone(imu, "imu_support", S::Skipped), is(Missing::Nothing));  // nothing was measured
  // Of several it is the first, whose words come first; a later one never speaks for it.
  v.checks.clear(), add("rms_px", S::Passed), add("pose_diversity", S::Failed), add("coverage_fraction", S::Failed);
  EXPECT_EQ(missing(camera), is(Missing::Tilt));
  v.checks.clear(), add("min_views", S::Failed), add("pose_diversity", S::Failed);
  EXPECT_EQ(missing(camera), is(Missing::Nothing));
  v.outcome = model::Outcome::Passed;
  EXPECT_EQ(alone(camera, "pose_diversity", S::Passed), is(Missing::Nothing));
}

TEST(CollectResultTest, AFailedCheckIsSaidInPlainWords) {
  const auto check = [](const char* id, model::CheckStatus st, Json value, Json limit, const char* cmp, const char* unit) {
    model::CheckResult c;
    c.id = id, c.title = std::string("title of ") + id, c.status = st, c.value = value, c.threshold = limit, c.comparator = cmp, c.unit = unit;
    if (st == model::CheckStatus::Failed) c.reason = "value violates";
    return c;
  };
  const auto find = [](const CollectResult& r, const std::string& id) -> const CollectBar* {
    const auto it = std::find_if(r.bars.begin(), r.bars.end(), [&](const auto& b) { return b.id == id; });
    return it == r.bars.end() ? nullptr : &*it;
  };
  using S = model::CheckStatus;
  model::Run run;
  model::Validation v;
  v.outcome = model::Outcome::Failed;
  v.checks = {check("rotational_excitation", S::Failed, 0.082596, 0.2, ">=", "rad/s"), check("residual_rms", S::Passed, 0.01, 0.05, "<=", "rad/s"),
              check("segment_rotation_diff", S::Passed, 0.1, 1.0, "<=", "deg"), check("segment_translation_diff", S::Failed, 0.04, 0.02, "<=", "m"),
              check("correlation_peak", S::Skipped, Json(), 0.9, ">=", ""), check("gravity_magnitude", S::Failed, 0.1001, 0.1, "<=", "m/s^2")};
  v.checks.push_back(check("translation_std", S::Failed, 1, 0.005, "<=", "m"));
  v.checks.back().check_class = model::CheckClass::Advisory;
  auto r = collect_result(CollectKind::CameraImu, run, v);
  EXPECT_FALSE(r.passed);
  const auto* turning = find(r, "rotational_excitation");
  ASSERT_NE(turning, nullptr);
  EXPECT_EQ(turning->label + ": " + turning->text, "Turning speed: 0.08, needs 0.20 rad/s");
  EXPECT_FALSE(turning->ok);
  EXPECT_NEAR(turning->progress, 0.413, 1e-3);
  // An error is full at one and a half times its limit, which is marked.
  const auto* residual = find(r, "residual_rms");
  ASSERT_NE(residual, nullptr);
  EXPECT_TRUE(residual->ok);
  EXPECT_LT(residual->progress, residual->limit_at);
  const auto* halves = find(r, "segment_translation_diff");
  ASSERT_NE(halves, nullptr);
  EXPECT_EQ(halves->text, "40, at most 20 mm");
  EXPECT_GT(halves->progress, halves->limit_at);
  EXPECT_EQ(find(r, "gravity_magnitude")->text, "just over 0.10, at most 0.10 m/s²");  // not as if it were met
  EXPECT_EQ(find(r, "correlation_peak")->text, "not measured");
  EXPECT_EQ(find(r, "segment_rotation_diff"), nullptr);  // passed, and not one of the few that are always shown
  EXPECT_EQ(find(r, "translation_std"), nullptr);        // advisory
  EXPECT_FALSE(r.bars.front().ok);                       // what did not pass comes first
  EXPECT_TRUE(r.bars.back().ok);
  EXPECT_EQ(r.advice.front(), "Turn the rig more, about every axis.");
  EXPECT_EQ(r.details.front(), "title of rotational_excitation: value violates");
  EXPECT_EQ(r.map.width, 0);
  EXPECT_EQ(turning->same_as, "");  // no bar of the recording measures it

  // The two agree too little: a clock that failed is named as after Stop, else the advice is on how to turn. The words of `stream_times` are
  // those of runs over the rig's recordings of 2026-12-22, made before this was read from them: 1 with the IMU's, 2 with the camera's clock.
  const auto said = [&](const char* camera, const char* imu, double correlation) {
    run.diagnostics = Json::object();
    for (const auto& [sensor, reason] : {std::pair("camera", camera), std::pair("IMU", imu)}) {
      Json j = {{"sensor", sensor}, {"timed_by", *reason ? "arrival" : "ros_header"}};
      if (*reason) j["reason"] = reason;
      run.diagnostics["stream_times"].push_back(j);
    }
    v.checks = {check("correlation_peak", S::Failed, correlation, 0.9, ">=", "")};
    const auto shown = collect_result(CollectKind::CameraImu, run, v).advice;
    return shown.size() == 1 ? shown[0] : std::string("not one advice");
  };
  const std::string little = ", which is less exact, and the board's motion and the IMU's agree too little. Collect again.";
  const std::string today = collect_advice(CollectKind::CameraImu, check("correlation_peak", S::Failed, 0.8, 0.9, ">=", ""));
  EXPECT_NE(today.find("Keep the whole board in the picture all the time: turn less far, or step back."), std::string::npos) << today;
  EXPECT_EQ(said("", "its ROS stamp stands still", 0.8), "The IMU was timed by arrival (its ROS stamp stands still)" + little);
  EXPECT_EQ(said("its ROS stamp jumps", "", 0.8), "The camera was timed by arrival (its ROS stamp jumps)" + little);
  EXPECT_EQ(said("", "", 0.8), today);
  EXPECT_EQ(said("it has no times of its own", "as the setting asks", 0.8), today);
  EXPECT_EQ(said("its clock does what no table knows", "", 0.8), today);
  const std::string far = collect_advice(CollectKind::CameraImu, check("correlation_peak", S::Failed, 0.3, 0.9, ">=", ""));
  EXPECT_EQ(far, today + " Far too low: check that both are on the same rig.");
  EXPECT_EQ(today.find("Far too low"), std::string::npos);
  EXPECT_EQ(said("its ROS stamp jumps", "", 0.3), far);  // that low is another motion
  EXPECT_EQ(said("", "", 0.49), far);
  EXPECT_EQ(said("", "", 0.5), today);
  run.diagnostics = Json::object();  // a run from before the streams' clocks were recorded
  EXPECT_EQ(collect_result(CollectKind::CameraImu, run, v).advice, std::vector<std::string>{today});

  // Each thing to do once, the one that says more; "record longer" only of a recording that is shorter than asked for.
  const auto to_do = [&](std::vector<const char*> failed, double seconds) {
    v.checks.clear();
    for (const char* id : failed) v.checks.push_back(check(id, S::Failed, 1.0, 0.1, "<=", ""));
    return collect_result(CollectKind::CameraImu, run, v, judge_camera_imu({}, seconds).too_short).advice;
  };
  using Said = std::vector<std::string>;
  const std::string push = "Move the rig more along every axis as well as turning it", turn = "The two halves of the recording disagree: check the IMU's timestamps";
  for (const auto& both : {std::vector<const char*>{"trajectory_scale", "segment_translation_diff"}, {"segment_translation_diff", "trajectory_scale"}}) {
    EXPECT_EQ(to_do(both, 306), Said{push + "."});
    EXPECT_EQ(to_do(both, 60), Said{push + "."});
    EXPECT_EQ(to_do(both, 59.9), Said{push + ", and record longer."});
  }
  EXPECT_EQ(to_do({"trajectory_scale"}, 40), Said{push + "."});
  EXPECT_EQ(to_do({"segment_rotation_diff"}, 306), Said{turn + "."});
  EXPECT_EQ(to_do({"segment_rotation_diff"}, 40), Said{turn + " and record longer."});
  EXPECT_EQ(to_do({"trajectory_scale", "segment_rotation_diff", "segment_translation_diff"}, 40), (Said{push + ", and record longer.", turn + " and record longer."}));
  EXPECT_EQ(collect_result(CollectKind::CameraImu, run, v).advice.size(), 2u);

  // Camera: the circles of the area of use, and the corners counted as while collecting.
  run.result = {{"width", 640}, {"height", 480}};
  v.data = {{"area_of_use", {{"radius_px", 400.0}, {"supported_radius_px", 250.0}, {"principal_point", {321.0, 239.0}}}}};
  v.checks = {check("radial_coverage", S::Failed, 330.0, 400.0, ">=", "px")};
  r = collect_result(CollectKind::CameraIntrinsics, run, v);
  EXPECT_EQ(r.bars.front().text, "250, needs 320 px");
  EXPECT_EQ(r.bars.front().same_as, "reach");  // the recording's "Corners" is the same and shown once
  EXPECT_EQ(r.map.reached_px, 250);
  EXPECT_EQ(r.map.needed_px, 320);
  EXPECT_EQ(r.map.area_px, 400);
  EXPECT_EQ(r.map.centre_x, 321);
  v.outcome = model::Outcome::Passed, v.checks = {check("radial_coverage", S::Passed, 410.0, 400.0, ">=", "px")};
  v.data["area_of_use"]["supported_radius_px"] = 330.0;
  v.checks.push_back(check("min_views", S::Passed, 25.0, 10.0, ">=", "views"));
  r = collect_result(CollectKind::CameraIntrinsics, run, v);
  EXPECT_TRUE(r.passed && r.advice.empty() && r.details.empty());
  EXPECT_TRUE(r.bars.empty());  // the number of pictures is the recording's bar; this one only when it fails
  EXPECT_EQ(r.map.needed_px, 0);
  EXPECT_LT(r.map.reached_px, r.map.area_px);  // the part that is less sure is still shown
  // A record without any of it (validated by something older) has no map and does no harm.
  v.data = Json();
  EXPECT_EQ(collect_result(CollectKind::CameraIntrinsics, run, v).map.width, 0);
}

// A sample at even distances does not see a rig that swings in step with it (found by e2e_convert_rosbag2: 0.5 Hz, a look every second).
TEST(NeighbouringPairs, ASwingAtAnyPaceIsSeen) {
  for (const std::size_t n : {0u, 1u, 2u, 3u, 7u, 250u}) {
    std::vector<std::size_t> all(n);
    for (std::size_t i = 0; i < n; ++i) all[i] = i;
    EXPECT_EQ(neighbouring_pairs(n, 1), all);
  }
  struct Case {
    std::size_t frames, every;
    double hz;
  };
  for (const auto& c : {Case{250, 5, 10}, Case{2400, 10, 20}, Case{6000, 25, 20}}) {
    const auto at = neighbouring_pairs(c.frames, c.every);
    EXPECT_NEAR(static_cast<double>(at.size()), static_cast<double>(c.frames) / static_cast<double>(c.every), 2);
    EXPECT_TRUE(std::is_sorted(at.begin(), at.end()));
    EXPECT_TRUE(std::adjacent_find(at.begin(), at.end()) == at.end());
    EXPECT_LT(at.back(), c.frames);
    double lowest = 1e9, highest = 0;
    for (int f = 10; f <= 250; ++f) {
      for (int phase = 0; phase < 8; ++phase) {
        const auto squared = [&](std::size_t i) {
          const double w = std::sin(2 * M_PI * f / 100.0 * (static_cast<double>(i) + 0.5) / c.hz + phase * M_PI / 8);
          return w * w;
        };
        double part = 0, whole = 0;
        for (std::size_t i = 0; i < at.size(); i += 2) part += squared(at[i]);
        for (std::size_t i = 0; i + 1 < c.frames; ++i) whole += squared(i);
        const double share = std::sqrt(part / (static_cast<double>(at.size()) / 2) / (whole / static_cast<double>(c.frames - 1)));
        lowest = std::min(lowest, share), highest = std::max(highest, share);
      }
    }
    std::printf("  %zu frames, one in %zu: a swing at 0.1 to 2.5 Hz comes out at %.2f to %.2f of what it is\n", c.frames, c.every, lowest, highest);
    EXPECT_GT(lowest, 0.7);
    EXPECT_LT(highest, 1.3);
  }
}

TEST(CollectVerdictTest, CameraImuNamesTheWeakAxis) {
  CameraImuCaptureStatus s;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.rate_rms = {0.5, 0.05, 0.5}, s.excitation = {0.05, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1;
  s.overlap_s = 70, s.enough = false, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  auto v = judge_camera_imu(s, 70);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("y axis"), std::string::npos) << v.next;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5}, s.enough = true;
  EXPECT_TRUE(judge_camera_imu(s, 70).enough);
  EXPECT_EQ(judge_camera_imu(s, 70).next, "Press Compute.");
  s.intrinsics_adopted = false;  // no poses to count the turning by: never enough
  EXPECT_FALSE(judge_camera_imu(s, 70).enough);
  EXPECT_NE(judge_camera_imu(s, 70).next.find("calibrate the camera first"), std::string::npos);
  s.intrinsics_adopted = true;
  // Standing still lowers the mean, so it is said; fast turns that lose the board are not answered with "more", "faster" or "more slowly".
  EXPECT_TRUE(judge_camera_imu(s, 70).notes.empty());
  s.resting = true, s.pairs_looked_at = 80;
  ASSERT_EQ(judge_camera_imu(s, 70).notes.size(), 1u);
  EXPECT_NE(judge_camera_imu(s, 70).notes[0].find("until you press Stop"), std::string::npos);
  s.rate_rms[1] = 0.05, s.fast_turns_lost = true;
  EXPECT_NE(judge_camera_imu(s, 70).next.find("less far about the IMU's y axis, but keep it quick"), std::string::npos);
  for (const char* never : {"faster", "slow", "longer"}) EXPECT_EQ(judge_camera_imu(s, 70).next.find(never), std::string::npos) << never;
  // A sideways tilt hardly moves the picture: there it is more that is missing.
  s.turn[1] = RigTurn::SidewaysTilt;
  EXPECT_EQ(judge_camera_imu(s, 70).next, "Turn the rig back and forth more about the IMU's y axis: tilt it sideways.");
  s.turn[1] = RigTurn::Unknown;
  s.rate_rms[1] = 0.5, s.fast_turns_lost = s.resting = false;
  EXPECT_FALSE(judge_camera_imu(s, 30).enough);  // too short
  s.frames_in_area = 30;
  EXPECT_FALSE(judge_camera_imu(s, 70).enough);  // board mostly out of view
}

// "Too near" is a sign beside the picture. The verdict does not know of it: no number, bar, note or word of it changes.
TEST(CollectVerdictTest, TooNearChangesNothingInIt) {
  CameraImuCaptureStatus s;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1, s.overlap_s = 70, s.enough = true, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  s.as_the_run = true, s.pairs_looked_at = 80, s.collecting = true, s.correlation = 0.95;
  auto short_of_turning = s, not_seen = s;
  short_of_turning.excitation[0] = 0.05, short_of_turning.rate_rms[1] = 0.05, short_of_turning.enough = false;
  not_seen.frames_detected = not_seen.frames_in_area = 10;
  for (const auto& status : {s, short_of_turning, not_seen}) {
    for (const double seconds : {5.0, 30.0, 70.0}) {
      auto near = status;
      near.too_near = true, near.room_deg = 5.5, near.away_m = 1.8;
      const auto a = judge_camera_imu(status, seconds), b = judge_camera_imu(near, seconds);
      EXPECT_EQ(a.enough, b.enough);
      EXPECT_EQ(a.too_short, b.too_short);
      EXPECT_EQ(static_cast<int>(a.ask.ask), static_cast<int>(b.ask.ask));
      EXPECT_EQ(static_cast<int>(a.short_of), static_cast<int>(b.short_of));
      EXPECT_EQ(a.next, b.next);
      EXPECT_EQ(a.notes, b.notes);
      ASSERT_EQ(a.bars.size(), b.bars.size());
      for (std::size_t i = 0; i < a.bars.size(); ++i) {
        EXPECT_EQ(a.bars[i].text, b.bars[i].text);
        EXPECT_EQ(a.bars[i].progress, b.bars[i].progress);
        EXPECT_EQ(a.bars[i].ok, b.bars[i].ok);
      }
      ASSERT_EQ(a.turns.has_value(), b.turns.has_value());
      if (a.turns) EXPECT_TRUE(a.turns->next == b.turns->next && a.turns->share == b.turns->share && a.turns->ok == b.turns->ok);
    }
  }
}

// While collecting, the board often cut by the picture's edge: that is said before more turning is asked for. It changes no number, no bar and
// no ENOUGH, and once everything is there it is not said any more.
TEST(CollectVerdictTest, ABoardOftenCutChangesTheAdviceAndNothingElse) {
  CameraImuCaptureStatus s;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1, s.overlap_s = 70, s.enough = true, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  s.as_the_run = true, s.pairs_looked_at = 80, s.collecting = true, s.correlation = 0.95;
  const auto compare = [](const CameraImuCaptureStatus& status, double seconds, Ask without, Ask with) {
    auto cut = status;
    cut.board = {50, 20, true};
    const auto a = judge_camera_imu(status, seconds), b = judge_camera_imu(cut, seconds);
    EXPECT_EQ(static_cast<int>(a.ask.ask), static_cast<int>(without)) << a.next;
    EXPECT_EQ(static_cast<int>(b.ask.ask), static_cast<int>(with)) << b.next;
    EXPECT_EQ(b.next, sentence({with}));
    EXPECT_EQ(a.enough, b.enough);
    EXPECT_EQ(a.too_short, b.too_short);
    EXPECT_EQ(a.notes, b.notes);
    EXPECT_EQ(static_cast<int>(a.short_of), static_cast<int>(b.short_of));
    ASSERT_EQ(a.bars.size(), b.bars.size());
    for (std::size_t i = 0; i < a.bars.size(); ++i) {
      EXPECT_EQ(a.bars[i].id, b.bars[i].id);
      EXPECT_EQ(a.bars[i].text, b.bars[i].text);
      EXPECT_EQ(a.bars[i].progress, b.bars[i].progress);
      EXPECT_EQ(a.bars[i].ok, b.bars[i].ok);
    }
    ASSERT_TRUE(a.turns && b.turns);
    EXPECT_EQ(a.turns->share, b.turns->share);
    EXPECT_EQ(a.turns->ok, b.turns->ok);
    if (with == Ask::KeepBoardInMiddle) {  // no axis beside it: one thing at a time
      EXPECT_EQ(b.turns->next, -1);
      EXPECT_FALSE(b.turns->one_at_a_time);
    }
  };
  compare(s, 70, Ask::PressCompute, Ask::PressCompute);
  compare(s, 30, Ask::KeepTurning, Ask::KeepBoardInMiddle);
  auto less = s;
  less.excitation[0] = 0.05, less.enough = false;
  compare(less, 70, Ask::OneAxisAtATime, Ask::KeepBoardInMiddle);
  auto broken = s;  // what no way of holding the rig mends comes first
  broken.imu_support = 0.2;
  compare(broken, 70, Ask::ImuBreaksOff, Ask::ImuBreaksOff);
  // Turned too little about one axis, with a name for the turn or lost in fast turns.
  less = s, less.rate_rms[1] = 0.05, less.excitation[0] = 0.05, less.enough = false;
  for (const bool lost : {false, true}) {
    less.fast_turns_lost = lost;
    auto cut = less;
    cut.board = {50, 20, true};
    EXPECT_EQ(judge_camera_imu(less, 70).turns->next, 1);
    EXPECT_EQ(static_cast<int>(judge_camera_imu(cut, 70).ask.ask), static_cast<int>(Ask::KeepBoardInMiddle));
    EXPECT_EQ(judge_camera_imu(cut, 70).turns->next, -1);
  }
  // Cut now and then is not often: `often` alone counts.
  less.board = {50, 12, false};
  EXPECT_EQ(static_cast<int>(judge_camera_imu(less, 70).ask.ask), static_cast<int>(Ask::TurnLessFar));
}

// KI-19: turning alone is not enough when the pictures do not follow the IMU. While collecting only what cannot belong together is refused.
TEST(CollectVerdictTest, CameraAndImuMustShowTheSameMotion) {
  CameraImuCaptureStatus s;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1, s.overlap_s = 70, s.enough = true, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  s.as_the_run = true, s.pairs_looked_at = 80, s.collecting = true;
  const auto at = [&](double correlation, bool collecting) {
    s.correlation = correlation, s.collecting = collecting, s.enough = !s.motions_differ();
    return judge_camera_imu(s, 70);
  };
  const auto has_bar = [](const CollectVerdict& v) { return std::any_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.id == "correlation"; }); };
  for (const bool collecting : {true, false}) {
    const auto v = at(0.3, collecting);
    EXPECT_FALSE(v.enough);
    EXPECT_TRUE(has_bar(v));
    EXPECT_NE(v.next.find("the right IMU are chosen in Settings"), std::string::npos) << v.next;
  }
  // While collecting, by arrival times: enough, with a note only when it is low.
  EXPECT_TRUE(at(0.7, true).enough);
  EXPECT_FALSE(has_bar(at(0.7, true)));
  ASSERT_EQ(at(0.7, true).notes.size(), 1u);
  EXPECT_NE(at(0.7, true).notes[0].find("so far (0.70; the result needs 0.90)"), std::string::npos) << at(0.7, true).notes[0];
  EXPECT_TRUE(at(0.85, true).enough);
  EXPECT_TRUE(at(0.85, true).notes.empty());
  // After Stop: the run's limit.
  for (const double c : {0.7, 0.85}) {
    const auto v = at(c, false);
    EXPECT_FALSE(v.enough);
    EXPECT_TRUE(has_bar(v));
    EXPECT_NE(v.next.find("Keep the whole board in the picture all the time: turn less far, or step back."), std::string::npos) << v.next;
    EXPECT_EQ(v.next.find("Settings"), std::string::npos);
  }
  EXPECT_TRUE(at(0.92, false).enough);
  // A clock that failed: it is named, and while collecting all below the check's limit is said, because the check times that stream by arrival too.
  s.camera_clock.timed_by = "arrival", s.camera_clock.failed = true, s.camera_clock.reason = "its clock jumps";
  for (const auto& [c, number] : {std::pair(0.7, "0.70"), std::pair(0.85, "0.85")}) {
    const auto v = at(c, true);
    EXPECT_TRUE(v.enough);
    EXPECT_EQ(v.next, "Press Compute.");
    EXPECT_EQ(v.notes, std::vector<std::string>{std::string("The camera is timed by arrival now (its clock jumps), and the board's motion and the IMU's agree only partly so far (") +
                                                number + "; the result needs 0.90). The check after Stop decides."});
    EXPECT_NE(at(c, false).next.find("The camera was timed by arrival (its clock jumps)"), std::string::npos) << at(c, false).next;
    EXPECT_FALSE(at(c, false).enough);
  }
  EXPECT_TRUE(at(0.92, true).notes.empty());
  EXPECT_TRUE(at(0.92, false).enough);
  // Refused for something else: today's advice.
  s.frames_in_area = 30;
  EXPECT_EQ(at(0.85, false).next, "Keep the board in the middle of the picture while you turn the rig.");
  s.frames_in_area = 90;
  // By arrival because it has no stamps is no failed clock: as without.
  s.camera_clock.failed = false, s.camera_clock.reason = "it has no times of its own";
  EXPECT_TRUE(at(0.85, true).notes.empty());
  EXPECT_NE(at(0.85, false).next.find("turn less far, or step back"), std::string::npos);
  s.camera_clock = {};
  // With little turning the number says nothing: the turning is asked for.
  s.excitation[0] = 0.05, s.rate_rms[1] = 0.05;
  EXPECT_FALSE(has_bar(at(0.1, true)));
  EXPECT_NE(at(0.1, true).next.find("y axis"), std::string::npos);
}

// After Stop the rest of the pictures is looked at only when it can change the answer.
TEST(CollectVerdictTest, TheOtherPicturesAreLookedAtOnlyWhenTheyCanDecide) {
  CameraImuCaptureStatus s;
  s.required_rad_s = 0.2, s.excitation = {0.15, 0.4, 0.5};
  EXPECT_FALSE(s.others_can_decide());  // no intrinsics: never enough, however much it turned
  s.as_the_run = true;
  EXPECT_TRUE(s.others_can_decide());
  s.intrinsics_stale = true;
  EXPECT_FALSE(s.others_can_decide());
  s.intrinsics_stale = false, s.excitation[0] = 0.07;
  EXPECT_FALSE(s.others_can_decide());  // far too little
}

// Screen 3 (docs/direction.md): the drawing of the turns is the bars that decide, and asks for the axis the words ask for.
TEST(CollectVerdictTest, TheTurnsAreTheBarsThatDecide) {
  CameraImuCaptureStatus s;
  s.rate_rms = {0.5, 0.05, 0.5}, s.excitation = {0.05, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1;
  s.overlap_s = 70, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1;
  EXPECT_FALSE(judge_camera_imu(s, 10).turns.has_value());  // nothing seen yet: nothing to draw
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  auto v = judge_camera_imu(s, 70);
  ASSERT_TRUE(v.turns.has_value());
  for (std::size_t a = 0; a < 3; ++a) {
    EXPECT_DOUBLE_EQ(v.turns->share[a], v.bars[a].progress) << a;
    EXPECT_EQ(v.turns->ok[a], v.bars[a].ok) << a;
  }
  EXPECT_DOUBLE_EQ(v.turns->apart, v.bars[3].progress);
  EXPECT_FALSE(v.turns->apart_ok);
  EXPECT_EQ(v.turns->next, 1);  // y, as the words say
  EXPECT_NE(v.next.find("y axis"), std::string::npos) << v.next;
  EXPECT_FALSE(v.turns->one_at_a_time);
  EXPECT_NE(v.next.find("y axis."), std::string::npos) << v.next;  // how the IMU lies is not known: no more is said
  s.turn = {RigTurn::SidewaysTilt, RigTurn::Nod, RigTurn::LeftRight};
  v = judge_camera_imu(s, 70);
  EXPECT_NE(v.next.find("y axis: nod it up and down."), std::string::npos) << v.next;
  EXPECT_EQ(v.turns->turn, s.turn);
  // Every axis fast enough, but always together: one at a time, and no single axis asked for.
  s.rate_rms = {0.5, 0.5, 0.5};
  v = judge_camera_imu(s, 70);
  ASSERT_TRUE(v.turns.has_value());
  EXPECT_EQ(v.turns->next, -1);
  EXPECT_TRUE(v.turns->one_at_a_time);
  EXPECT_NE(v.next.find("one axis at a time"), std::string::npos) << v.next;
  s.excitation = {0.4, 0.4, 0.5}, s.enough = true;
  v = judge_camera_imu(s, 70);
  ASSERT_TRUE(v.turns.has_value());
  EXPECT_EQ(v.turns->next, -1);
  EXPECT_FALSE(v.turns->one_at_a_time);
  EXPECT_TRUE(v.turns->apart_ok && v.turns->ok[0] && v.turns->ok[1] && v.turns->ok[2]);
  EXPECT_FALSE(judge_intrinsics({}, {}, {}).turns.has_value());  // the camera step has no turns
}

// LiDAR + IMU (candidate only): the same bars and turning guide as camera + IMU, from the run's own indicators.
TEST(CollectVerdictTest, LidarImuNamesTheWeakAxisAndSaysCandidate) {
  LidarImuCaptureStatus s;
  EXPECT_FALSE(judge_lidar_imu(s).turns.has_value());  // no scan yet
  s.scans = 80, s.scan_index = 79, s.pairs = 60, s.overlap_s = 8;
  s.rate_rms = {0.5, 0.05, 0.5}, s.excitation = {0.05, 0.4, 0.5}, s.angular_acceleration = {0.5, 0.6, 0.7};
  auto v = judge_lidar_imu(s);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("y axis"), std::string::npos) << v.next;
  ASSERT_TRUE(v.turns.has_value());
  EXPECT_EQ(v.turns->next, 1);
  for (std::size_t a = 0; a < 3; ++a) EXPECT_DOUBLE_EQ(v.turns->share[a], v.bars[a].progress);
  EXPECT_TRUE(std::any_of(v.notes.begin(), v.notes.end(), [](const std::string& n) { return n.find("candidate") != std::string::npos; }));
  // Fast enough, but the speed never changes: said, and not enough.
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.45, 0.5}, s.angular_acceleration = {0.05, 0.6, 0.7};
  v = judge_lidar_imu(s);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("how fast"), std::string::npos) << v.next;
  EXPECT_EQ(v.turns->next, -1);
  // Everything met: enough only as the status says (its own check of pairs, support and clocks).
  s.angular_acceleration = {0.5, 0.6, 0.7};
  EXPECT_FALSE(judge_lidar_imu(s).enough);
  s.enough = true;
  v = judge_lidar_imu(s);
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.next, "Press Compute.");
  s.pairs = 30, s.enough = false;
  v = judge_lidar_imu(s);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("enough scans"), std::string::npos) << v.next;
}

// A short synthetic LiDAR + IMU recording (not real data).
fs::path lidar_imu_recording(const fs::path& dir, double seconds) {
  mscal::testing::LidarImuScene scene;
  scene.duration_s = seconds, scene.beams = 8, scene.columns = 256;
  scene.write(dir, 7);
  return dir;
}

// What the page shows while collecting is what the recording's own review says at its end.
TEST(LidarImuLive, MeasuresWhatTheRecordingShows) {
  const fs::path base = fs::temp_directory_path() / ("mscal_li_live_" + new_id("t"));
  const fs::path seq = lidar_imu_recording(base / "seq", 8);
  auto engine = Engine::create_workspace(base / "ws", "li", model::WorkspaceKind::Project).value();
  const auto lidar = collect_sensor(*engine, model::SensorRole::Lidar).value(), imu = collect_sensor(*engine, model::SensorRole::Imu).value();
  DatasetImport di;
  di.path = seq, di.reader = "euroc_asl", di.bindings = {{"lidar0", lidar}, {"imu0", imu}};
  const auto d = engine->import_dataset(di);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  const auto whole = LidarImuCaptureSession::open(*engine, d.value().id, "lidar0", "imu0").value();
  const auto st = whole->status(whole->scan_count() - 1);
  auto reader = data::open_reader("euroc_asl", seq).value();
  auto live = LidarImuCaptureSession::live(*engine).value();
  const auto cols = reader->read_imu("imu0", {-1, 0, 1, 2}).value();
  for (std::size_t i = 0; i < cols.count; ++i) {
    live->push_gyro(cols.origin_ns + static_cast<std::int64_t>(std::llround(cols.columns[0][i] * 1e9)), {cols.columns[1][i], cols.columns[2][i], cols.columns[3][i]});
  }
  const auto frames = reader->cloud_frames("lidar0").value();  // kept: a loop over a part of a temporary would dangle
  for (const auto& f : frames) live->push_scan(f.timestamp_ns);
  const auto ls = live->status();
  EXPECT_EQ(ls.scans, st.scans);
  EXPECT_EQ(ls.pairs, st.pairs);
  for (std::size_t a = 0; a < 3; ++a) {
    EXPECT_NEAR(ls.rate_rms[a], st.rate_rms[a], 1e-6) << a;
    EXPECT_NEAR(ls.excitation[a], st.excitation[a], 1e-6) << a;
    EXPECT_NEAR(ls.angular_acceleration[a], st.angular_acceleration[a], 1e-6) << a;
  }
  EXPECT_EQ(ls.enough, st.enough);
  engine.reset();
  fs::remove_all(base);
}

// From a replayed recording to the task, as the page does it: recorded again, judged from its files.
TEST(LidarImuLive, FromAReplayToATask) {
  const fs::path base = fs::temp_directory_path() / ("mscal_li_collect_" + new_id("t"));
  const fs::path seq = lidar_imu_recording(base / "seq", 8);
  auto engine = Engine::create_workspace(base / "ws", "li", model::WorkspaceKind::Project).value();
  CollectRequest r;
  r.kind = CollectKind::LidarImu;
  r.lidar_sensor = collect_sensor(*engine, model::SensorRole::Lidar).value();
  r.imu_sensor = collect_sensor(*engine, model::SensorRole::Imu).value();
  r.min_free_bytes = 1 << 20;
  EXPECT_FALSE(live_source({}, CollectKind::LidarImu).ok());  // no LiDAR from ROS yet: said, not tried
  EXPECT_FALSE(replay_source(base / "nothing", CollectKind::LidarImu).ok());
  devices::ReplayOptions ro;
  ro.speed = 0, ro.streams = {"lidar0", "imu0"};
  auto dev = devices::make_replay_device(seq, "auto", ro);
  ASSERT_TRUE(dev.ok()) << dev.error().to_string();
  auto c = Collector::start(*engine, std::move(dev).value(), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  CollectStatus s;
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  do {
    s = c.value()->status();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  } while (s.state != CollectState::Ready && s.state != CollectState::Failed && std::chrono::steady_clock::now() < end);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_GT(s.lidar_scans, 50u);
  EXPECT_GT(s.imu_samples, 1000u);
  CollectPreview p;
  EXPECT_TRUE(c.value()->preview(p, 0));  // the newest scan, from above
  EXPECT_EQ(p.width, 480);
  // Judged from the files, by the recording's own review.
  const auto whole = LidarImuCaptureSession::open(*engine, s.dataset_id, "lidar0", "imu0").value();
  const auto again = judge_lidar_imu(whole->status(whole->scan_count() - 1));
  EXPECT_EQ(s.verdict.enough, again.enough);
  ASSERT_EQ(s.verdict.bars.size(), again.bars.size());
  for (std::size_t i = 0; i < again.bars.size(); ++i) EXPECT_EQ(s.verdict.bars[i].text, again.bars[i].text) << again.bars[i].id;
  const auto t = c.value()->task();
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  EXPECT_EQ(t.value().kind, "lidar_imu");
  EXPECT_EQ(t.value().sensors, (std::vector<std::string>{r.lidar_sensor, r.imu_sensor}));
  EXPECT_NE(s.folder.filename().string().find("_lidar_imu"), std::string::npos);
  c.value().reset();
  engine.reset();
  fs::remove_all(base);
}

// KI-28: LiDAR + IMU is matched by arrival (KI-21 left it so). A replay with the recorded stamps gives the same verdict as one without.
TEST(LidarImuLive, TheRecordedStampsDoNotChangeTheVerdictOfAReplay) {
  const fs::path base = fs::temp_directory_path() / ("mscal_li_stamps_" + new_id("t"));
  const fs::path seq = lidar_imu_recording(base / "seq", 8);
  devices::ReplayOptions rig;  // each sensor with its own clock and delay
  rig.speed = 0, rig.streams = {"lidar0", "imu0"};
  rig.clocks["lidar0"] = {50, 20, 0, 0.012, 0.002};
  rig.clocks["imu0"] = {900, -30, 0, 0.001, 0.0002};
  RecordRequest rec;
  rec.options.out_dir = base / "rec", rec.options.wait_when_full = true, rec.options.min_free_bytes = 1 << 20;
  ASSERT_TRUE(record(*devices::make_replay_device(seq, "auto", rig).value(), rec).ok());
  auto engine = Engine::create_workspace(base / "ws", "li", model::WorkspaceKind::Project).value();
  CollectRequest r;
  r.kind = CollectKind::LidarImu;
  r.lidar_sensor = collect_sensor(*engine, model::SensorRole::Lidar).value();
  r.imu_sensor = collect_sensor(*engine, model::SensorRole::Imu).value();
  r.min_free_bytes = 1 << 20;
  std::vector<CollectStatus> got;
  for (const bool stamps : {false, true}) {
    devices::ReplayOptions ro;
    ro.speed = 1, ro.streams = {"lidar0", "imu0"}, ro.recorded_stamps = stamps;
    auto c = Collector::start(*engine, devices::make_replay_device(base / "rec", "auto", ro).value(), r);
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    CollectStatus s;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(120);
    do {
      s = c.value()->status();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (s.state != CollectState::Ready && s.state != CollectState::Failed && std::chrono::steady_clock::now() < end);
    ASSERT_EQ(s.state, CollectState::Ready) << s.error;
    std::printf("  %s:", stamps ? "recorded stamps" : "without");
    for (const auto& b : s.verdict.bars) std::printf(" %s %.4f (%s)", b.id.c_str(), b.progress, b.text.c_str());
    std::printf("; %zu scans, %zu IMU samples, %s\n", s.lidar_scans, s.imu_samples, s.verdict.next.c_str());
    got.push_back(s);
  }
  EXPECT_EQ(got[0].lidar_scans, got[1].lidar_scans);
  EXPECT_EQ(got[0].imu_samples, got[1].imu_samples);
  EXPECT_EQ(got[0].verdict.enough, got[1].verdict.enough);
  EXPECT_EQ(got[0].verdict.next, got[1].verdict.next);
  EXPECT_EQ(got[0].warnings, got[1].warnings);
  ASSERT_EQ(got[0].verdict.bars.size(), got[1].verdict.bars.size());
  // Without them each sample is timed when it is handed on, which the computer does a little late; with them exactly as recorded.
  for (std::size_t i = 0; i < got[0].verdict.bars.size(); ++i) EXPECT_NEAR(got[0].verdict.bars[i].progress, got[1].verdict.bars[i].progress, 0.02) << got[0].verdict.bars[i].id;
  engine.reset();
  fs::remove_all(base);
}

TEST(LidarImuLive, AnImuClockThatStandsStillIsSaidOfTheLidar) {
  const fs::path base = fs::temp_directory_path() / ("mscal_li_still_" + new_id("t"));
  const fs::path seq = lidar_imu_recording(base / "seq", 3);
  RecordRequest rec;
  rec.options.out_dir = base / "rec", rec.options.wait_when_full = true, rec.options.min_free_bytes = 1 << 20;
  devices::ReplayOptions ro;
  ro.speed = 0, ro.streams = {"lidar0", "imu0"};
  ro.clocks["lidar0"] = {0, 0, 0, 0.012, 0.002}, ro.clocks["imu0"] = {0, 0, 0, 0.001, 0.0002};
  ASSERT_TRUE(record(*devices::make_replay_device(seq, "auto", ro).value(), rec).ok());
  const fs::path stamps = base / "rec" / "mav0" / "imu0" / "device_stamps.csv";
  std::istringstream in(read_file(stamps).value());
  std::ostringstream still;
  for (std::string l; std::getline(in, l);) {
    const auto a = l.find(','), b = a == std::string::npos ? a : l.find(',', a + 1);
    still << (l.empty() || l[0] == '#' || b == std::string::npos ? l : l.substr(0, a + 1) + "315964782000000000" + l.substr(b)) << "\n";
  }
  std::ofstream(stamps) << still.str();
  auto engine = Engine::create_workspace(base / "ws", "li", model::WorkspaceKind::Project).value();
  CollectRequest r;
  r.kind = CollectKind::LidarImu;
  r.lidar_sensor = collect_sensor(*engine, model::SensorRole::Lidar).value();
  r.imu_sensor = collect_sensor(*engine, model::SensorRole::Imu).value();
  r.min_free_bytes = 1 << 20;
  ro = {}, ro.speed = 0, ro.streams = {"lidar0", "imu0"}, ro.recorded_stamps = true;
  auto c = Collector::start(*engine, devices::make_replay_device(base / "rec", "auto", ro).value(), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  CollectStatus s;
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  do {
    s = c.value()->status();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  } while (s.state != CollectState::Ready && s.state != CollectState::Failed && std::chrono::steady_clock::now() < end);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  std::string all;
  for (const auto& w : s.warnings) all += w + "\n";
  EXPECT_NE(all.find("timestamps stand still, so the time its data arrived is used. The time offset between LiDAR and IMU will be inexact."), std::string::npos) << all;
  EXPECT_EQ(all.find("camera"), std::string::npos) << all;
  c.value().reset();
  engine.reset();
  fs::remove_all(base);
}

TEST_F(CollectTest, IntrinsicsFromCollectingToAPassedValidation) {
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(45);
  dev->repeats = 4;
  dev->images_twice = 3;
  auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics));
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  EXPECT_FALSE(c.value()->task().ok());  // not before the recording has been judged
  const auto s = wait(*c.value(), 300);  // emulated ARM64 needs about a minute
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  CollectPreview p;
  EXPECT_TRUE(c.value()->preview(p, 0));
  EXPECT_EQ(p.gray.size(), static_cast<std::size_t>(p.width) * static_cast<std::size_t>(p.height));
  EXPECT_FALSE(c.value()->preview(p, p.serial));
  // Every picture is on the disk. The task uses the chosen ones, and says which and why not the others.
  auto spec = c.value()->task();
  ASSERT_TRUE(spec.ok());
  const Json settings = spec.value().settings;
  EXPECT_EQ(s.camera_frames, 183u);
  ASSERT_EQ(s.warnings.size(), 1u);  // what the recorder had to drop is said, also where it does no harm
  EXPECT_NE(s.warnings[0].find("3 of 183 pictures could not be written"), std::string::npos) << s.warnings[0];
  std::size_t files = 0;
  for (const auto& e : fs::directory_iterator(s.folder / "mav0" / "cam0" / "data")) files += e.is_regular_file() ? 1 : 0;
  EXPECT_EQ(files, 180u);
  EXPECT_EQ(settings["frames"].size(), s.taken);
  EXPECT_LT(s.taken, s.camera_frames / 2);
  EXPECT_EQ(settings["selection"]["frames"].size(), 180u);
  std::size_t used = 0;
  for (const auto& f : settings["selection"]["frames"]) used += f["status"] == "used" ? 1 : 0;
  EXPECT_EQ(used, s.taken);
  EXPECT_EQ(settings["selection"]["rule"]["max_board_speed"], 0.15);
  // It is the recording that decides: chosen again from the files alone, it is the same.
  auto again = CaptureSession::open(*engine_, s.dataset_id, "cam0", kBoard);
  ASSERT_TRUE(again.ok());
  ASSERT_TRUE(again.value()->choose({}).ok());
  EXPECT_EQ(again.value()->task_settings()["selection"], settings["selection"]);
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

// Nothing to calculate with is said as what it is, the recording stays, and no task can be made of it.
TEST_F(CollectTest, WithoutOneUsablePictureThereIsNoTask) {
  for (bool board : {true, false}) {
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board ? board_images(12) : std::vector<cv::Mat>(12, cv::Mat(480, 640, CV_8UC1, cv::Scalar(90)));
    auto r = request(CollectKind::CameraIntrinsics);
    r.max_board_speed = 1e-9;  // rendered boards never stand that still from one pose to the next
    auto c = Collector::start(*engine_, std::move(dev), r);
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    const auto s = wait(*c.value());
    ASSERT_EQ(s.state, CollectState::Failed);
    EXPECT_NE(s.error.find(board ? "never held still" : "not found in any picture"), std::string::npos) << s.error;
    EXPECT_TRUE(s.kept);
    EXPECT_TRUE(fs::exists(s.folder / "mav0" / "cam0" / "data.csv"));
    EXPECT_FALSE(c.value()->task().ok());
  }
}

// Another count was typed than the board has (KI-51): that is said, while collecting and after Stop, instead of "show the board".
TEST_F(CollectTest, ABoardOfAnotherCountIsSaid) {
  const std::string words = "The board in the pictures has 6 × 9 inner corners (7 × 10 squares), not 7 × 9: correct the board in Settings.";
  for (const auto kind : {CollectKind::CameraIntrinsics, CollectKind::CameraImu}) {
    SCOPED_TRACE(to_string(kind));
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(12), dev->with_imu = kind == CollectKind::CameraImu;
    std::atomic<bool> said{false};
    dev->go_on = [&] { return !said; };  // until it is said, however slow the computer is
    dev->more = dev->images;
    auto r = request(kind);
    r.target["rows"] = 7;
    r.max_duration_s = 60;
    auto c = Collector::start(*engine_, std::move(dev), r);
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    CollectStatus s;
    do {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      s = c.value()->status();
      if (s.state == CollectState::Recording && s.verdict.ask.ask == Ask::OtherBoard) {
        EXPECT_EQ(s.verdict.next, words);
        EXPECT_FALSE(s.verdict.enough);
        for (const auto& w : s.warnings) EXPECT_EQ(w.find("not recognised"), std::string::npos) << w;  // said once, and better
        said = true;
      }
    } while (s.state != CollectState::Ready && s.state != CollectState::Failed);
    EXPECT_TRUE(said);
    if (kind == CollectKind::CameraIntrinsics) {
      EXPECT_EQ(s.state, CollectState::Failed);
      EXPECT_EQ(s.error, words);
      EXPECT_TRUE(s.kept);
    } else {
      ASSERT_EQ(s.state, CollectState::Ready) << s.error;
      EXPECT_FALSE(s.verdict.enough);
      EXPECT_EQ(s.verdict.next, words);
    }
  }
}

// With too small a count set, a piece of the board does where the rest is out of the picture. Pictures are taken then, but it is never enough.
TEST_F(CollectTest, APieceOfTheBoardDoesNotHideAWrongCount) {
  auto images = board_images(12);
  auto probe = CaptureSession::live(kBoard).value();
  std::size_t pieces = 0;
  for (std::size_t i = 0; i < images.size() && pieces < 8; ++i) {
    const auto f = probe->push(sample(images[i], static_cast<std::int64_t>(i + 1) * 100'000'000)).value();
    ASSERT_TRUE(f.detected) << i;
    // Moved to the right until one of the outermost columns is out of the picture and the next one is not.
    const auto x = [&](std::size_t r, std::size_t c) { return static_cast<double>(f.corners[r * 9 + c][0]); };
    const bool last = x(0, 8) > x(0, 0);
    double out = 1e9, in = 0;
    for (std::size_t r = 0; r < 6; ++r) out = std::min(out, x(r, last ? 8 : 0)), in = std::max(in, x(r, last ? 7 : 1));
    const double by = images[i].cols + 2 - out;
    if (by < 0 || in + by > images[i].cols - 8) continue;
    cv::Mat moved;
    cv::warpAffine(images[i], moved, cv::Matx23d(1, 0, by, 0, 1, 0), images[i].size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    images[i] = moved, ++pieces;
  }
  ASSERT_GE(pieces, 3u);
  ASSERT_GE(images.size() - pieces, targets::SeenBoards::kLeast);
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = images, dev->repeats = 4;
  auto r = request(CollectKind::CameraIntrinsics);
  r.target["cols"] = 8;
  auto c = Collector::start(*engine_, std::move(dev), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  const auto s = wait(*c.value(), 300);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_GT(s.taken, 0u);
  EXPECT_FALSE(s.verdict.enough);
  EXPECT_EQ(s.verdict.next, "The board in the pictures has 6 × 9 inner corners (7 × 10 squares), not 6 × 8: correct the board in Settings.");
}

// Closing the program while it collects loses nothing: the recording is found, judged as it would have been, and then
// no longer offered.
// Recovering changes the user's files: it is said, once, with what was removed.
TEST_F(CollectTest, RepairingACutOffRecordingIsSaid) {
  ScriptedDevice dev;
  dev.images = board_images(20), dev.repeats = 3;
  RecordRequest rec;
  rec.options.out_dir = base_ / "cut";
  rec.options.min_free_bytes = 1 << 20;
  ASSERT_TRUE(record(dev, rec).ok());
  Json man = Json::parse(read_file(rec.options.out_dir / "capture.json").value());  // as a killed program leaves it
  man["state"] = "recording";
  std::ofstream(rec.options.out_dir / "capture.json") << man.dump(2);
  std::ofstream(rec.options.out_dir / "mav0" / "cam0" / "data.csv", std::ios::app) << "17000";
  auto r = request(CollectKind::CameraIntrinsics);
  r.out_dir = rec.options.out_dir;
  const auto said = [&] {
    auto c = Collector::judge(*engine_, r);
    EXPECT_TRUE(c.ok());
    const auto s = wait(*c.value());
    EXPECT_EQ(s.state, CollectState::Ready) << s.error;
    std::string all;
    for (const auto& w : s.warnings) all += w + "\n";
    return all;
  };
  const std::string first = said(), again = said();
  EXPECT_NE(first.find("repaired: 1 incomplete entry was removed."), std::string::npos) << first;
  EXPECT_NE(again.find("was cut off"), std::string::npos) << again;
  EXPECT_EQ(again.find("repaired"), std::string::npos) << again;
}

TEST_F(CollectTest, ACollectionThatWasClosedIsFoundAndJudged) {
  EXPECT_TRUE(unfinished_collections(*engine_).empty());
  const auto begin = [&](CollectKind kind, int poses) {
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(poses), dev->repeats = 3, dev->finite = false;
    dev->with_imu = kind == CollectKind::CameraImu, dev->imu_stamps_frozen = true;
    auto c = Collector::start(*engine_, std::move(dev), request(kind)).value();
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (c->status().camera_frames < static_cast<std::size_t>(3 * poses) && std::chrono::steady_clock::now() < end) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_TRUE(unfinished_collections(*engine_).empty());  // not while it is being recorded
    return c->status().folder;  // and closed here
  };
  const fs::path camera = begin(CollectKind::CameraIntrinsics, 30);
  auto found = unfinished_collections(*engine_);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].folder.filename(), camera.filename());
  EXPECT_EQ(found[0].kind, CollectKind::CameraIntrinsics);
  EXPECT_FALSE(found[0].cut_off);
  EXPECT_EQ(found[0].when.size(), 16u) << found[0].when;
  auto r = request(CollectKind::CameraIntrinsics);
  r.out_dir = camera;
  auto c = Collector::judge(*engine_, r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  auto s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_GT(s.taken, 5u);
  ASSERT_FALSE(s.warnings.empty());
  EXPECT_NE(s.warnings[0].find("closed before"), std::string::npos) << s.warnings[0];
  EXPECT_EQ(c.value()->task().value().settings["frames"].size(), s.taken);
  EXPECT_TRUE(unfinished_collections(*engine_).empty());
  // Judged again, it is the same dataset.
  c = Collector::judge(*engine_, r);
  ASSERT_EQ(wait(*c.value()).state, CollectState::Ready);
  EXPECT_EQ(engine_->store().datasets().size(), 1u);

  // Camera-IMU: what was seen of the clock while it recorded is found in the files.
  r = request(CollectKind::CameraImu);
  r.out_dir = begin(CollectKind::CameraImu, 8);
  found = unfinished_collections(*engine_);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].kind, CollectKind::CameraImu);
  c = Collector::judge(*engine_, r);
  s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  std::string all;
  for (const auto& w : s.warnings) all += w + "\n";
  EXPECT_NE(all.find("timestamps stand still"), std::string::npos) << all;

  // Left alone, or not usable: not offered again, and still there.
  const fs::path left = begin(CollectKind::CameraIntrinsics, 5);
  ASSERT_EQ(unfinished_collections(*engine_).size(), 1u);
  ASSERT_TRUE(leave_collection(*engine_, left).ok());
  EXPECT_TRUE(unfinished_collections(*engine_).empty());
  EXPECT_TRUE(fs::exists(left / "capture.json"));
  r.out_dir = base_;
  c = Collector::judge(*engine_, r);
  ASSERT_TRUE(c.ok());
  s = wait(*c.value());
  EXPECT_EQ(s.state, CollectState::Failed);
  EXPECT_NE(s.error.find("not a recording"), std::string::npos) << s.error;
  EXPECT_FALSE(Collector::judge(*engine_, request(CollectKind::CameraIntrinsics)).ok());  // which?
}

TEST(CollectVerdictTest, NotesOfAResultDecideNothing) {
  model::Run run;
  model::Validation v;
  model::CheckResult c;
  c.id = "lever_arm_support", c.check_class = model::CheckClass::Advisory, c.status = model::CheckStatus::Failed;
  c.reason = "the lever arm used 4 of 10 windows";
  v.checks = {c};
  const auto notes = collect_result_notes(CollectKind::CameraImu, run, v);
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_NE(notes[0].find("4 of 10"), std::string::npos) << notes[0];
  EXPECT_TRUE(collect_result_notes(CollectKind::CameraIntrinsics, run, v).empty());
  for (const auto st : {model::CheckStatus::Passed, model::CheckStatus::Skipped}) {  // enough, or not recorded
    v.checks[0].status = st;
    EXPECT_TRUE(collect_result_notes(CollectKind::CameraImu, run, v).empty());
  }
}

TEST(CollectVerdictTest, ThePageSaysThatLidarAndGyroDisagree) {
  model::Run run;
  model::Validation v;
  v.outcome = model::Outcome::Passed;
  model::CheckResult c;
  c.id = "gyro_turning_share", c.check_class = model::CheckClass::Advisory, c.status = model::CheckStatus::Failed, c.enabled = true;
  c.reason = "the LiDAR's turning and the gyro's differ by 4.1 % (the LiDAR's path shows 1.041 of it): one of the two is wrong";
  auto second = c;
  second.id = "gyro_drift", second.reason = "another";
  v.checks = {c, second};
  const auto r = collect_result(CollectKind::LidarImu, run, v);
  EXPECT_TRUE(r.passed);
  EXPECT_TRUE(r.advice.empty());
  EXPECT_EQ(r.notes, std::vector<std::string>{"About the LiDAR's path: " + c.reason + "."});
  EXPECT_TRUE(collect_result_notes(CollectKind::CameraImu, run, v).empty());
  v.checks[0].status = v.checks[1].status = model::CheckStatus::Skipped;  // an older run: nothing is known
  EXPECT_TRUE(collect_result_notes(CollectKind::LidarImu, run, v).empty());
}

// Far enough out, but a corner was visited once, or never: the page asks for it again, tilted another way. Advice only (KI-15).
TEST(CollectVerdictTest, ACornerIsAskedForASecondTime) {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 12;  // of 15
  RadialReach r;
  r.width = 640, r.height = 480, r.centre_x = 322, r.centre_y = 238;
  r.state = RadialReach::State::Tolerated, r.area_px = 400, r.cell_px = 80, r.supported_px = 325, r.covered = 0.8;
  r.quarter_px = {330, 340, 350, 345};
  const TrialFit t{10, true, 8.0, 0.3};
  const auto next = [&](std::array<std::size_t, 4> visits, std::array<std::int64_t, 4> last = {}) {
    r.visits = visits, r.last_visit_ns = last;
    r.support_visits = visits[0] + visits[1] + visits[2] + visits[3];
    return judge_intrinsics(c, r, t);
  };
  auto v = next({2, 2, 1, 3});
  EXPECT_FALSE(v.enough);
  EXPECT_EQ(v.next, "Bring the board into the bottom right corner once more, tilted another way.");
  EXPECT_EQ(v.corner, 2);
  ASSERT_TRUE(v.map.go_to.has_value());  // the arrow says the same
  EXPECT_GT((*v.map.go_to)[0], r.centre_x);
  EXPECT_GT((*v.map.go_to)[1], r.centre_y);
  EXPECT_NE(next({2, 0, 1, 3}).next.find("top right corner too"), std::string::npos) << v.next;
  // Not the corner the board is in: that would be the same visit.
  EXPECT_EQ(next({1, 1, 1, 1}, {900, 300, 400, 500}).corner, 1);
  EXPECT_EQ(next({2, 2, 2, 2}).next.rfind("Keep going", 0), 0u);
  EXPECT_EQ(next({0, 0, 0, 0}).next.rfind("Keep going", 0), 0u);  // not counted
  // A picture there that is refused as like an earlier one says so, once it is as far out as is needed.
  v = next({2, 2, 1, 3});
  CaptureFrame f;
  f.detected = true, f.corners = {{322 + 200, 238 + 250.5F}};  // 320.6 px: more than the 320 needed, less than the 325 reached
  ASSERT_TRUE(ask_for_another_pose(v, f));
  EXPECT_EQ(v.next.rfind("Tilt the board differently here", 0), 0u) << v.next;
  // The other things come first, unless all of the reach is one visit.
  c.x = 0.5, c.x_min = 0.3, c.x_max = 0.8;
  EXPECT_NE(next({1, 1, 1, 1}).next.find("far left"), std::string::npos);
  EXPECT_NE(next({0, 0, 1, 0}).next.find("top left corner too"), std::string::npos);
  c.x = 1;
  // It never takes ENOUGH back.
  c.accepted = 30;
  v = next({0, 0, 1, 0});
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.next, "Press Compute.");
  EXPECT_FALSE(v.map.go_to.has_value());
  ASSERT_EQ(v.notes.size(), 1u);
  EXPECT_EQ(v.notes[0], "For an even better result: Bring the board right into the top left corner too.");
  EXPECT_TRUE(next({2, 2, 2, 2}).notes.empty());
  // Not while the corners are not reached: then the furthest from it is asked for, as before.
  r.state = RadialReach::State::Short, r.supported_px = 300;
  EXPECT_EQ(next({0, 0, 0, 1}).next, "Bring the board right into the top left corner of the picture.");
}

// While collecting, the corners have to be reached in two visits: three pictures of one visit see one mounting of the board, one
// light, one bend of it. After Stop the check alone decides (validator 1.3 knows pictures, not visits).
TEST(CollectVerdictTest, OneVisitIsNotEnoughWhileCollecting) {
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  RadialReach r;
  r.width = 640, r.height = 480, r.centre_x = 322, r.centre_y = 238;
  r.state = RadialReach::State::Reached, r.area_px = 400, r.cell_px = 80, r.supported_px = 405, r.spare_px = 402, r.covered = 0.8;
  r.quarter_px = {150, 140, 405, 145}, r.visits = {0, 0, 1, 0}, r.support_visits = 1;
  const TrialFit t{24, true, 8.0, 0.3};
  const auto reach = [](const CollectVerdict& v) { return *std::find_if(v.bars.begin(), v.bars.end(), [](const auto& b) { return b.id == "reach"; }); };
  auto v = judge_intrinsics_live(c, r, r, t, {}, true, false);
  EXPECT_FALSE(v.enough);
  EXPECT_EQ(v.next, "Bring the board right into the top left corner too.");
  EXPECT_TRUE(v.map.go_to.has_value());
  EXPECT_FALSE(reach(v).ok);
  EXPECT_LT(reach(v).progress, 1);
  EXPECT_NE(reach(v).text.find(", 1 of 2 visits"), std::string::npos) << reach(v).text;
  EXPECT_TRUE(judge_intrinsics(c, r, t).enough);
  EXPECT_TRUE(judge_intrinsics_live(c, r, r, t, {}, true, true).enough);  // said once, it stays
  // Every corner had its two visits, but the pictures of all but one are held out: it still says what to do.
  r.visits = {2, 2, 2, 2}, r.last_visit_ns = {400, 300, 900, 500};
  v = judge_intrinsics_live(c, r, r, t, {}, true, false);
  EXPECT_FALSE(v.enough);
  EXPECT_EQ(v.next, "Bring the board into the top right corner once more, tilted another way.");
  // The second visit, once the trial fit has it too.
  RadialReach now = r;
  now.support_visits = 2;
  EXPECT_NE(judge_intrinsics_live(c, now, r, t, {}, true, false).next.find("hold on"), std::string::npos);
  v = judge_intrinsics_live(c, now, now, t, {}, true, false);
  EXPECT_TRUE(v.enough);
  EXPECT_TRUE(reach(v).ok);
  EXPECT_EQ(reach(v).text.find("visits"), std::string::npos) << reach(v).text;
}

// The pictures the reach is made of, by visits: those with a visit to a corner in common are one. By the pictures' own times.
TEST(CollectVerdictTest, TheVisitsTheReachIsMadeOf) {
  const auto at = [](std::size_t direction, double tilt, double from_the_edge) {  // 0 bottom right, 1 top left
    std::vector<mscal::testing::Pose> p(2);
    for (auto& x : p) x.rvec = {0.45, tilt, 0.1}, x.tvec = {-0.12, -0.07, 0.6};
    mscal::testing::push_to_edges(p, 8 * 0.03, 5 * 0.03, mscal::testing::kK, {640, 480}, 1, 0.045, from_the_edge);
    return mscal::testing::render_checkerboard(mscal::testing::kK, p[direction], 6, 9, 0.03, {640, 480});
  };
  const cv::Mat first = at(0, -0.35, 1), second = at(0, 0.35, 1), third = at(0, 0, 1), opposite = at(1, 0, 1), middle = at(0, -0.35, 150);
  const auto session = [&](const std::vector<std::pair<const cv::Mat*, double>>& pictures) {
    auto s = CaptureSession::live(kBoard).value();
    s->set_declared_area(360);  // so 280 px are far enough out
    for (const auto& [m, seconds] : pictures) {
      const auto f = s->push(sample(*m, static_cast<std::int64_t>(1e9 * seconds))).value();
      EXPECT_TRUE(f.detected && s->accept(f.index).ok());
    }
    return s->radial_reach();
  };
  // Of the first five pictures the third is held out: a picture in the middle.
  EXPECT_EQ(session({{&middle, 1}, {&first, 2}}).support_visits, 1u);
  auto r = session({{&first, 1}, {&second, 1.5}, {&middle, 1.7}, {&third, 1.9}});  // three poses, one visit
  EXPECT_EQ(r.support_visits, 1u);
  EXPECT_GE(r.spare_px, 280);  // far enough out for ENOUGH but for that
  EXPECT_EQ(session({{&first, 1}, {&second, 1.5}, {&middle, 1.7}, {&third, 5}}).support_visits, 2u);     // back later
  EXPECT_EQ(session({{&first, 1}, {&second, 1.5}, {&middle, 1.7}, {&opposite, 2}}).support_visits, 2u);  // another corner
  EXPECT_EQ(session({{&first, 1}, {&middle, 4}, {&opposite, 7}}).support_visits, 1u);  // the second one is held out ...
  EXPECT_EQ(session({{&first, 1}, {&middle, 4}, {&opposite, 7}}).visits, (std::array<std::size_t, 4>{1, 0, 1, 0}));  // ... and still a visit
  // What the page says of them, everything else being good: three poses in one visit are not ENOUGH, coming back makes them so.
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  const TrialFit good{24, true, 8.0, 0.3};
  const auto live = [&](RadialReach x) { return x.covered = 0.8, judge_intrinsics_live(c, x, x, good, {}, true, false).enough; };
  const auto after_stop = [&](RadialReach x) { return x.covered = 0.8, judge_intrinsics(c, x, good).enough; };
  EXPECT_FALSE(live(r));
  EXPECT_TRUE(after_stop(r));
  EXPECT_TRUE(live(session({{&first, 1}, {&second, 1.5}, {&middle, 1.7}, {&third, 5}})));
  // One long hold: half a minute in the corner, a picture every second. For the check a look 3 s later is another one.
  std::vector<std::pair<const cv::Mat*, double>> long_hold;
  for (int i = 0; i < 30; ++i) long_hold.emplace_back(&first, 1 + i);
  r = session(long_hold);
  EXPECT_EQ(r.support_visits, 1u);
  EXPECT_GE(r.spare_px, 280);
  EXPECT_FALSE(live(r));
  EXPECT_TRUE(after_stop(r));
  // The same hold twice: the check does not count it either.
  r = session({{&first, 1}, {&first, 1.5}, {&middle, 1.7}});
  EXPECT_LT(r.supported_px, 280);
}

// A visit is a stretch of time in which the board is seen far out in a corner, however many pictures are taken in it.
TEST(CollectVerdictTest, VisitsToACornerAreCounted) {
  const auto in_the_corner = [](double tilt, double from_the_edge) {
    std::vector<mscal::testing::Pose> p(1);
    p[0].rvec = {0.45, tilt, 0.1}, p[0].tvec = {-0.12, -0.07, 0.6};
    mscal::testing::push_to_edges(p, 8 * 0.03, 5 * 0.03, mscal::testing::kK, {640, 480}, 1, 0.045, from_the_edge);  // bottom right
    return mscal::testing::render_checkerboard(mscal::testing::kK, p[0], 6, 9, 0.03, {640, 480});
  };
  const cv::Mat first = in_the_corner(-0.35, 1), other = in_the_corner(0.35, 1), middle = in_the_corner(-0.35, 150);
  auto s = CaptureSession::live(kBoard).value();
  s->set_declared_area(360);  // so 280 px are far enough out
  double t = 0;
  const auto push = [&](const cv::Mat& m, double after_s, bool take) {
    t += after_s;
    const auto f = s->push(sample(m, static_cast<std::int64_t>(1e9 * t))).value();
    EXPECT_TRUE(f.detected);
    if (take) EXPECT_TRUE(s->accept(f.index).ok());
    return s->radial_reach();
  };
  using Visits = std::array<std::size_t, 4>;
  EXPECT_EQ(push(middle, 1, true).visits, (Visits{0, 0, 0, 0}));
  auto r = push(first, 1, true);
  EXPECT_EQ(r.visits, (Visits{0, 0, 1, 0}));
  push(middle, 0.1, true);
  EXPECT_EQ(push(other, 0.1, true).visits, (Visits{0, 0, 1, 0}));  // gone for a moment, tilted: one visit
  for (int i = 0; i < 30; ++i) push(first, 0.5, false);             // stays there, nothing taken
  EXPECT_EQ(push(other, 0.5, true).visits, (Visits{0, 0, 1, 0}));
  for (int i = 0; i < 6; ++i) push(middle, 0.5, false);
  EXPECT_EQ(push(first, 0.5, false).visits, (Visits{0, 0, 1, 0}));  // there again, but no picture taken
  r = push(other, 0.5, true);
  EXPECT_EQ(r.visits, (Visits{0, 0, 2, 0}));
  EXPECT_EQ(r.last_visit_ns[2], static_cast<std::int64_t>(1e9 * t));
}

// A picture held still in the corner asked for, but like one taken before, is not taken: asking for the corner again would lead
// nowhere. The page says what to change. Seen 2026-12-22 on a slow computer: 303 px there, 307 reached elsewhere, 325 needed.
TEST(CollectVerdictTest, ARefusedPictureInACornerSaysWhatToChange) {
  CollectVerdict v;
  v.corner = 0;
  v.map.go_to = {{30, 30}};
  v.next = "Bring the board right into the top left corner of the picture.";
  v.map.width = 640, v.map.height = 480, v.map.centre_x = 320, v.map.centre_y = 240, v.map.reached_px = 307, v.map.needed_px = 325;
  const std::string corner = v.next;
  const auto refused = [](double px) {  // towards the top left
    CaptureFrame f;
    f.detected = true;
    f.corners = {{330, 250}, {static_cast<float>(320 - 0.8 * px), static_cast<float>(240 - 0.6 * px)}};
    return f;
  };
  EXPECT_FALSE(ask_for_another_pose(v, refused(240)));  // more than a grid cell (80 px) short
  EXPECT_EQ(v.next, corner);
  for (const std::optional<int> asked : {std::optional<int>(3), std::optional<int>()}) {  // another corner, or something else
    for (const double px : {303.0, 361.0}) {
      CollectVerdict other = v;
      other.corner = asked;
      EXPECT_FALSE(ask_for_another_pose(other, refused(px)));
      EXPECT_EQ(other.next, corner);
      EXPECT_TRUE(other.map.go_to.has_value());
    }
  }
  // Short of it, whether it is the furthest so far or not: how much further. The arrow stays.
  for (const auto& [px, percent] : {std::pair{303.0, "4 %"}, {315.0, "2 %"}, {324.9, "1 %"}}) {
    CollectVerdict nearly = v;
    ASSERT_TRUE(ask_for_another_pose(nearly, refused(px)));
    EXPECT_EQ(nearly.next.rfind(std::string("Further into the top left corner, by about ") + percent, 0), 0u) << nearly.next;
    EXPECT_NE(nearly.next.find("tilt"), std::string::npos);
    EXPECT_TRUE(nearly.map.go_to.has_value());
  }
  ASSERT_TRUE(ask_for_another_pose(v, refused(326)));
  EXPECT_EQ(v.next.rfind("Tilt the board differently here", 0), 0u) << v.next;
  EXPECT_FALSE(v.map.go_to.has_value());  // it is there
}

// The live view saw pictures that never reached the disk: the recording decides, and the page says that it changed.
TEST_F(CollectTest, TheRecordingDecidesAgainstTheLiveView) {
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images_with_margin();
  dev->repeats = 2;
  dev->stamps_stop_after = 10;
  // The camera goes on until the live view has said ENOUGH, however long its fit takes here; if it never does, this fails.
  // It is in step with the live view: at its own pace it sent boards past a slow one, and those never came again.
  std::atomic<bool> live{false};
  std::atomic<std::size_t> sent{0}, looked_at{0};
  dev->count = &sent;
  dev->looked_at = &looked_at;
  const auto hang = std::chrono::steady_clock::now() + std::chrono::seconds(300);
  dev->go_on = [&live, hang] { return !live && std::chrono::steady_clock::now() < hang; };
  auto r = request(CollectKind::CameraIntrinsics);
  r.max_board_speed = 0;  // movement cannot be judged with the time standing still
  auto c = Collector::start(*engine_, std::move(dev), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  CollectStatus s;
  do {
    s = c.value()->status();
    looked_at = s.analysed;
    if (s.state == CollectState::Recording || s.state == CollectState::Checking) live = s.verdict.enough;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  } while (s.state != CollectState::Ready && s.state != CollectState::Failed);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_TRUE(live);
  EXPECT_FALSE(s.verdict.enough);
  ASSERT_FALSE(s.verdict.notes.empty());
  EXPECT_NE(s.verdict.notes.front().find("looked like enough"), std::string::npos) << s.verdict.notes.front();
  ASSERT_FALSE(s.warnings.empty());
  ASSERT_GE(sent, 90u);
  const std::string lost = std::to_string(sent - 10) + " of " + std::to_string(sent) + " pictures could not be written";
  EXPECT_EQ(s.warnings.front().rfind(lost, 0), 0u) << s.warnings.front();
}

TEST_F(CollectTest, TheDiskFillingUpIsSaidBeforeItStopsTheRecording) {
  const auto began = std::chrono::steady_clock::now();
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(1);
  dev->repeats = 10000;
  auto r = request(CollectKind::CameraIntrinsics);
  r.min_free_bytes = 1000;
  r.free_space = [began](const fs::path&) -> std::uint64_t {  // 100 bytes a second, 7 s until the limit
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    return t > 17 ? 0 : 1700 - static_cast<std::uint64_t>(100 * t);
  };
  auto c = Collector::start(*engine_, std::move(dev), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  bool warned = false;
  CollectStatus s;
  do {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    s = c.value()->status();
    for (const auto& w : s.warnings) warned = warned || (s.state == CollectState::Recording && w.find("almost full") != std::string::npos);
  } while (s.state == CollectState::Connecting || s.state == CollectState::Recording);
  EXPECT_TRUE(warned);
  s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;  // what is there is still judged
  EXPECT_FALSE(s.verdict.enough);
  ASSERT_FALSE(s.warnings.empty());
  EXPECT_NE(s.warnings.front().find("stopped early"), std::string::npos) << s.warnings.front();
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

// One picture with the board far away makes the live view guess "not separated"; the recording as a whole says otherwise, and
// the calibration must follow the recording (a wrong guess moved EuRoC's principal point by 9 px).
TEST_F(CollectTest, TheBoardIsDecidedFromTheRecordingNotFromOnePicture) {
  const cv::Mat tags = cv::imread(mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/images/aprilgrid_synthetic/aprilgrid_3x3.png", cv::IMREAD_GRAYSCALE);
  ASSERT_FALSE(tags.empty());
  const auto view = [](const cv::Mat& board, float x, float y, float size, float skew) {
    const std::vector<cv::Point2f> from = {{0, 0}, {551, 0}, {551, 551}, {0, 551}};
    const std::vector<cv::Point2f> to = {{x, y}, {x + size, y + skew}, {x + size, y + size - skew}, {x, y + size}};
    cv::Mat out;
    cv::warpPerspective(board, out, cv::getPerspectiveTransform(from, to), {1000, 800}, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
    return out;
  };
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images.push_back(view(tags, 100, 100, 130, 0));  // tags of 23 px
  for (int i = 0; i < 12; ++i) {
    dev->images.push_back(view(tags, static_cast<float>(40 * (i % 4) * 2), static_cast<float>(30 * (i % 3) * 2), static_cast<float>(552 + 20 * (i % 5)),
                               static_cast<float>(10 * (i % 4))));
  }
  dev->repeats = 4;
  auto r = request(CollectKind::CameraIntrinsics);
  r.target = {{"type", "aprilgrid"}, {"tag_rows", 3}, {"tag_cols", 3}, {"tag_size_m", 0.096}, {"tag_spacing", 0.625}};
  // The premise: that picture alone is not to be separated.
  auto alone = CaptureSession::live(r.target);
  ASSERT_TRUE(alone.ok());
  ASSERT_TRUE(alone.value()->push(sample(dev->images.front(), 1)).ok());
  ASSERT_EQ(alone.value()->resolved_target()["separate_corners"], 0);
  auto c = Collector::start(*engine_, std::move(dev), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  const auto s = wait(*c.value(), 300);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  const auto normal = CaptureSession::open(*engine_, s.dataset_id, "cam0", r.target);  // as every other way to a task
  ASSERT_TRUE(normal.ok());
  EXPECT_EQ(normal.value()->resolved_target()["separate_corners"], 1);
  EXPECT_EQ(c.value()->task().value().settings["target"], normal.value()->resolved_target());
  EXPECT_EQ(normal.value()->resolved_target()["print_decided"], Json::array({"tag_border_bits", "separate_corners"}));
}

// How the board is printed is guessed from one picture, then decided over the collection; what was taken with a wrong guess
// is searched again. EuRoC cam_april: the guess took 101 pictures where the recording gave 31, and ENOUGH was said of them.
TEST_F(CollectTest, TheLiveViewDoesNotKeepAWrongGuessOfTheBoard) {
  const cv::Mat tags = cv::imread(mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/images/aprilgrid_synthetic/aprilgrid_3x3.png", cv::IMREAD_GRAYSCALE);
  ASSERT_FALSE(tags.empty());
  cv::Mat far(tags.size(), CV_8UC1, cv::Scalar(255)), small;  // tags of 20 px: found only when they are not separated
  cv::resize(tags, small, {112, 112}, 0, 0, cv::INTER_AREA);
  small.copyTo(far(cv::Rect(200, 200, 112, 112)));
  const Json board = {{"type", "aprilgrid"}, {"tag_rows", 3}, {"tag_cols", 3}, {"tag_size_m", 0.096}, {"tag_spacing", 0.625}};
  for (const std::size_t room : {8, 1}) {  // pictures that may be kept for it
    SCOPED_TRACE(room);
    CaptureOptions options;
    options.kept_bytes = room * tags.total();
    auto s = CaptureSession::live(board, options).value();
    EXPECT_FALSE(s->board_settled());
    ASSERT_TRUE(s->push(sample(far, 1)).ok());
    ASSERT_EQ(s->resolved_target()["separate_corners"], 0);
    ASSERT_TRUE(s->accept(0).ok());
    ASSERT_TRUE(s->push(sample(tags, 100'000'000)).ok());
    ASSERT_TRUE(s->accept(1).ok());  // the same board, found with either guess
    ASSERT_TRUE(s->push(sample(tags, 200'000'000)).ok());
    ASSERT_TRUE(s->accept(2).ok());
    std::int64_t t = 200'000'000;
    for (int i = 0; i < 2000 && !s->board_settled(); ++i) {
      ASSERT_TRUE(s->push(sample(tags, t += 200'000'000)).ok());
      if (i > 2) std::this_thread::sleep_for(std::chrono::milliseconds(10));  // the decision runs beside the search
    }
    ASSERT_TRUE(s->board_settled());
    EXPECT_EQ(s->resolved_target()["separate_corners"], 1);
    // Searched again: the first does not show the board that way. With room for one only the newest was kept.
    EXPECT_EQ(s->accepted(), (room == 1 ? std::vector<std::size_t>{2} : std::vector<std::size_t>{1, 2}));
    if (room > 1) EXPECT_FALSE(s->frame(0).value().detected);
  }
  // A board that is stated in full, or that has no such question, is settled from the start.
  EXPECT_TRUE(CaptureSession::live(kBoard).value()->board_settled());
}

// Anything missing from a recording that otherwise looks complete must be said.
TEST_F(CollectTest, MissingDataIsSaid) {
  const auto said = [](const CollectStatus& s) {
    std::string all;
    for (const auto& w : s.warnings) all += w + "\n";
    return all;
  };
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(40), dev->with_imu = true;
  dev->ends_with = "the listener on /cam ended by itself: killed";
  dev->lost_images = 10;
  dev->imu_gap_s = 0.6;
  dev->imu_bad = 3;
  auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraImu));
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  auto s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_NE(said(s).find("stopped early: the listener on /cam ended by itself: killed"), std::string::npos) << said(s);
  EXPECT_NE(said(s).find("10 of 50 pictures were lost"), std::string::npos) << said(s);
  EXPECT_NE(said(s).find("IMU data is missing"), std::string::npos) << said(s);
  EXPECT_GT(s.verdict.bars.at(0).progress, 0.1);  // the bad samples did not spoil the measure
  auto m = Json::parse(read_file(s.folder / "capture.json").value());
  EXPECT_EQ(m["state"], "stopped");
  EXPECT_EQ(m["stop_reason"], "the listener on /cam ended by itself: killed");
  EXPECT_EQ(m["streams"][0]["lost_transport"], 10);
  EXPECT_TRUE(m["streams"][1]["lost_transport"].is_null());  // the source did not say: not known, not 0
  // The same source without any of it.
  dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(20), dev->with_imu = true;
  // Nor when every sample is there but they arrive in bursts, as on the rig: late is not missing.
  dev->imu_bursts = true;
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraImu));
  s = wait(*c.value());
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  for (const char* w : {"early", "lost", "gap", "missing", "number", "before the rest"}) EXPECT_EQ(said(s).find(w), std::string::npos) << said(s);
  EXPECT_EQ(Json::parse(read_file(s.folder / "capture.json").value())["state"], "complete");
}

// Pictures that never arrive are told by the camera's own stamps, also where the middleware counts no loss (KI-54): while they are being lost,
// no longer when it is over, and in the end how many it were. As on the rig: one of twelve.
TEST_F(CollectTest, PicturesThatNeverArriveAreSaid) {
  const auto with = [](const CollectStatus& s, const std::string& what) {
    return std::count_if(s.warnings.begin(), s.warnings.end(), [&](const std::string& w) { return w.find(what) != std::string::npos; });
  };
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(8), dev->more = dev->images, dev->pause = std::chrono::milliseconds(4);
  std::atomic<bool> over{false}, go{true};
  std::atomic<std::size_t> lost{0}, made{0};
  dev->loses = [&](std::size_t k) {
    ++made;
    const bool gone = k >= 100 && k % 12 == 7 && !over;
    lost += gone ? 1 : 0;
    return gone;
  };
  dev->go_on = [&] { return go.load(); };
  auto r = request(CollectKind::CameraIntrinsics);
  r.max_duration_s = 120;
  r.max_board_speed = 0;  // the pictures jump from pose to pose
  auto c = Collector::start(*engine_, std::move(dev), r);
  ASSERT_TRUE(c.ok()) << c.error().to_string();
  const auto until = [&](const std::function<bool(const CollectStatus&)>& is) {
    for (;;) {
      const auto s = c.value()->status();
      if (is(s) || s.state == CollectState::Ready || s.state == CollectState::Failed) return s;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  };
  auto s = until([](const CollectStatus& now) { return now.losing.missing > 0; });
  ASSERT_EQ(s.state, CollectState::Recording) << s.error;
  EXPECT_GE(s.losing.missing, 3u);
  EXPECT_GE(static_cast<double>(s.losing.missing), 0.03 * static_cast<double>(s.losing.of));
  EXPECT_GE(s.losing.of, 100u);
  EXPECT_EQ(with(s, "Pictures are being lost between the camera and mscal: " + std::to_string(s.losing.missing) + " of the last " + std::to_string(s.losing.of) + "."), 1);
  EXPECT_EQ(with(s, "were lost"), 0);  // said once
  over = true;
  s = until([](const CollectStatus& now) { return now.losing.missing == 0; });
  ASSERT_EQ(s.state, CollectState::Recording) << s.error;
  EXPECT_EQ(with(s, "being lost"), 0);
  EXPECT_EQ(with(s, "were lost between the camera and mscal"), 1);
  go = false;
  s = wait(*c.value(), 300);
  ASSERT_EQ(s.state, CollectState::Ready) << s.error;
  EXPECT_GT(lost, 0u);
  EXPECT_EQ(s.camera_lost, lost);
  EXPECT_EQ(s.camera_frames, made - lost);
  const std::string said = std::to_string(lost) + " of " + std::to_string(made) + " pictures were lost between the camera and mscal";
  EXPECT_EQ(with(s, said), 1);
  auto m = Json::parse(read_file(s.folder / "capture.json").value());
  EXPECT_EQ(m["streams"][0]["missing_by_stamps"], lost.load());
  EXPECT_TRUE(m["streams"][0]["lost_transport"].is_null());
  EXPECT_EQ(m["dropped_total"], 0);
  // Judged again from its files, and as a recording made before they were counted.
  for (const bool older : {false, true}) {
    SCOPED_TRACE(older ? "made before" : "as it is");
    if (older) {
      m["schema"] = "mscal.capture/4";
      for (auto& stream : m["streams"]) stream.erase("missing_by_stamps");
      std::ofstream(s.folder / "capture.json") << m.dump();
    }
    auto again = request(CollectKind::CameraIntrinsics);
    again.out_dir = s.folder, again.max_board_speed = 0;
    const auto b = wait(*Collector::judge(*engine_, again).value(), 300);
    ASSERT_EQ(b.state, CollectState::Ready) << b.error;
    EXPECT_EQ(b.camera_lost, lost);
    EXPECT_EQ(with(b, said), 1);
  }
}

// Late is not lost: the device's own stamps tell. Without them (they stand still) the receive times are all there is.
TEST_F(CollectTest, ALateSampleIsNotAMissingOne) {
  struct Case {
    const char* what;
    bool frozen;
    double gap_s;
    bool missing;
  };
  for (const Case& k : {Case{"late, its own clock runs", false, 0, false}, {"late, its own clock stands still", true, 0, true},
                        {"late, and 0.45 s are really lost", false, 0.45, true}}) {
    SCOPED_TRACE(k.what);
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(45), dev->repeats = 2, dev->with_imu = true;
    dev->imu_late = true, dev->imu_stamps_frozen = k.frozen, dev->imu_gap_s = k.gap_s;
    auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraImu));
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    const auto s = wait(*c.value());
    ASSERT_EQ(s.state, CollectState::Ready) << s.error;
    std::string all;
    for (const auto& w : s.warnings) all += w + "\n";
    EXPECT_EQ(all.find("IMU data is missing") != std::string::npos, k.missing) << all;
    EXPECT_EQ(all.find("timestamps stand still") != std::string::npos, k.frozen) << all;
    EXPECT_EQ(all.find("The time offset between camera and IMU will be inexact.") != std::string::npos, k.frozen) << all;
    if (k.gap_s > 0) {
      const auto at = all.find("about ");
      ASSERT_NE(at, std::string::npos) << all;
      EXPECT_NEAR(std::atof(all.c_str() + at + 6), k.gap_s * 200, 2) << all;
      EXPECT_NE(all.find("1 IMU gaps over 50 ms, the longest 0.4"), std::string::npos) << all;  // not the late stretches as well
    }
  }
}

// KI-21: samples that come late are timed by their own stamps while collecting too, as the check after Stop and the run time them.
TEST_F(CollectTest, LiveTimesTheStreamsAsTheRecordingIsTimed) {
  const auto images = board_images(30);
  constexpr std::int64_t kMs = 1'000'000, kStart = 1'000'000'000, kDevice = 77'000'000'000;
  const fs::path dir = base_ / "late";
  ScriptedDevice desc;
  desc.with_imu = true;
  devices::RecordOptions ro;
  ro.out_dir = dir, ro.wait_when_full = true, ro.min_free_bytes = 1 << 20;
  auto rec = devices::Recorder::create(desc, ro);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  auto live = CameraImuCaptureSession::live(*engine_, cam_, kBoard).value(), by_arrival = CameraImuCaptureSession::live(*engine_, cam_, kBoard).value();
  live->set_frame_interval(0.1), by_arrival->set_frame_interval(0.1);
  // Every 1.5 s the computer is held up: what was made then comes up to 80 ms late, in order.
  const auto late = [&](std::int64_t made) {
    const std::int64_t phase = made % (1500 * kMs);
    return phase > 200 * kMs ? std::max<std::int64_t>(0, 80 * kMs - (phase - 200 * kMs) * 8 / 100) : 0;
  };
  std::int64_t k = 0;
  const auto imu_until = [&](std::int64_t made) {
    for (; k * 5 * kMs <= made; ++k) {
      const std::int64_t m = k * 5 * kMs;
      auto s = imu_at(0, m, every_axis);  // it moves as it was made
      s.stamp.host_ns = kStart + m + late(m);
      s.stamp.device_ns = kDevice + m;
      live->push_imu(s), rec.value()->imu(s);
      s.stamp.device_ns.reset();
      by_arrival->push_imu(s);
    }
  };
  for (std::int64_t i = 1; i <= 150; ++i) {
    const std::int64_t m = i * 100 * kMs;
    imu_until(m);
    auto s = sample(images[static_cast<std::size_t>(i) % images.size()], kStart + m + late(m) / 2);
    s.stamp.device_ns = 3 * kDevice + m;
    ASSERT_TRUE(live->push_frame(s).ok());
    rec.value()->image(s);
    s.stamp.device_ns.reset();
    ASSERT_TRUE(by_arrival->push_frame(s).ok());
    if (i == 50) {
      EXPECT_FALSE(live->status().camera_clock.by_stamps());  // 5 s: too little to tell
      EXPECT_EQ(live->status().camera_clock.reason, "too little has come to tell");
    }
  }
  imu_until(15'500 * kMs);
  ASSERT_TRUE(rec.value()->finish().ok());
  DatasetImport imp;
  imp.path = dir, imp.reader = "euroc_asl", imp.bindings = {{"cam0", cam_}, {"imu0", imu_}};
  auto d = engine_->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  auto replay = CameraImuCaptureSession::open(*engine_, d.value().id, "cam0", "imu0", kBoard).value();
  for (std::size_t i = 0; i < replay->frame_count(); ++i) ASSERT_TRUE(replay->frame(i).ok());
  const auto a = live->status(), b = replay->status(), c = by_arrival->status();
  EXPECT_EQ(a.camera_clock.timed_by, "own");
  EXPECT_EQ(a.imu_clock.timed_by, "own");
  EXPECT_EQ(b.camera_clock.timed_by, "own");
  EXPECT_EQ(b.imu_clock.timed_by, "own");
  // The same line. The recorder writes the computer's date and time, so only the offset between the two streams can be compared.
  EXPECT_EQ(a.camera_clock.host_ns - a.imu_clock.host_ns, b.camera_clock.host_ns - b.imu_clock.host_ns);
  EXPECT_EQ(a.imu_clock.drift_ppm, b.imu_clock.drift_ppm);
  EXPECT_EQ(a.frames_detected, b.frames_detected);
  for (std::size_t i = 0; i < 3; ++i) EXPECT_NEAR(a.rate_rms[i], b.rate_rms[i], 1e-3) << i;
  EXPECT_EQ(a.imu_pairs, b.imu_pairs);
  EXPECT_EQ(a.imu_stretches, b.imu_stretches);
  EXPECT_EQ(a.imu_pairs_with_gap + b.imu_pairs_with_gap + a.imu_stretches_with_gap + b.imu_stretches_with_gap, 0u);  // nothing was lost
  EXPECT_FALSE(c.imu_clock.by_stamps());
  EXPECT_EQ(c.imu_clock.reason, "it has no times of its own");
  EXPECT_GT(c.imu_stretches_with_gap, 0u);  // by arrival it looks as if
}

// A clock that is set while collecting: for some seconds it is only suspected, then the stream goes by arrival, and stays so. A step over
// 0.5 s and 1 % of the time so far (0.7 s after 20 s) loses the computer's pace: then at once.
TEST_F(CollectTest, AClockThatJumpsWhileCollectingIsSuspectedAndThenLeft) {
  constexpr std::int64_t kMs = 1'000'000, kStart = 1'000'000'000;
  for (const auto& [of_camera, step_ms] : {std::pair(true, 300), std::pair(false, 300), std::pair(true, 650), std::pair(true, 750), std::pair(false, 750)}) {
    SCOPED_TRACE(std::to_string(step_ms) + (of_camera ? " ms, camera" : " ms, IMU"));
    const bool at_once = step_ms > 700;
    auto live = CameraImuCaptureSession::live(*engine_, cam_, kBoard).value();
    live->set_ros_stamps();
    double suspected_at = -1, left_at = -1;
    for (std::int64_t ms = 0; ms <= 60'000; ms += 5) {
      const std::int64_t jump = ms >= 20'000 ? step_ms * kMs : 0, wobble = (ms / 5 * 7919 % 13) * kMs / 10;
      auto s = imu_at(0, ms * kMs, every_axis);
      s.stamp = {kStart + ms * kMs + wobble, ms * kMs + (of_camera ? 0 : jump)};
      live->push_imu(s);
      if (ms % 50 == 0) live->frame_arrived({kStart + ms * kMs + 2 * wobble, ms * kMs + (of_camera ? jump : 0)});  // no picture needs to be looked at
      if (ms % 1000 != 0 || ms == 0) continue;
      const auto now = live->status();
      const double at = static_cast<double>(ms) * 1e-3;
      const auto& clock = of_camera ? now.camera_clock : now.imu_clock;
      const bool unsure = of_camera ? now.camera_unsure : now.imu_unsure;
      EXPECT_FALSE(of_camera ? now.imu_unsure : now.camera_unsure) << at;
      if (at >= 11) EXPECT_EQ((of_camera ? now.imu_clock : now.camera_clock).timed_by, "ros_header") << at;  // the other goes on
      if (unsure && suspected_at < 0) suspected_at = at;
      if (at >= 11 && !clock.by_stamps() && left_at < 0) left_at = at;
      if (left_at >= 0) EXPECT_FALSE(clock.by_stamps()) << at;  // for good
      if (left_at >= 0) EXPECT_FALSE(unsure) << at;
      if (left_at == at) EXPECT_EQ(clock.reason, at_once ? "its ROS stamp does not keep the computer's pace" : "its ROS stamp jumps");
    }
    std::printf("  set by %d ms at 20 s: suspected at %.0f s, by arrival from %.0f s\n", step_ms, suspected_at, left_at);
    if (at_once) {
      EXPECT_EQ(suspected_at, -1);
      EXPECT_EQ(left_at, 20);
      continue;
    }
    EXPECT_GE(suspected_at, 20);
    EXPECT_LE(suspected_at, 32);
    EXPECT_GE(left_at, suspected_at + 9);
    EXPECT_LE(left_at, suspected_at + 12);
  }
}

// ENOUGH does not come for the first time while a clock is only suspected, and is not taken back when it still holds by arrival.
TEST(CollectVerdictTest, EnoughWhileAClockIsUnsure) {
  CameraImuCaptureStatus s;
  s.rate_rms = {0.5, 0.5, 0.5}, s.excitation = {0.4, 0.4, 0.5};
  s.imu_pairs = 90, s.imu_support = 1, s.overlap_s = 70, s.intrinsics_adopted = true, s.accel_dynamic_rms = 1, s.enough = true;
  s.frames_seen = 100, s.frames_detected = s.frames_in_area = 90;
  s.camera_clock.timed_by = s.imu_clock.timed_by = "own";
  EXPECT_TRUE(judge_camera_imu(s, 70).enough);
  auto unsure = s;
  unsure.camera_unsure = true;
  EXPECT_FALSE(judge_camera_imu(unsure, 70).enough);
  EXPECT_FALSE(judge_camera_imu(unsure, 30).enough);  // nor does what the session said before the time was full count
  EXPECT_EQ(judge_camera_imu(unsure, 30).next, "Good. Keep turning about every axis until the time is full.");
  auto left = s;
  left.camera_clock.timed_by = "arrival";
  // ENOUGH stays while the clock is suspected, and what to do changes: before, and after the clock is believed or left, it is "Press Compute.".
  for (const CameraImuCaptureStatus* after : {&s, &left}) {
    ClockWatch w;
    bool said = false;
    using Step = std::pair<const CameraImuCaptureStatus*, Ask>;
    for (const auto& [status, ask] : {Step(&s, Ask::PressCompute), Step(&unsure, Ask::CameraClockCheckedStill), Step(after, Ask::PressCompute)}) {
      auto now = judge_camera_imu(*status, 70, said);
      w.watch(*status, said, now);
      EXPECT_TRUE(now.enough);
      EXPECT_EQ(static_cast<int>(now.ask.ask), static_cast<int>(ask)) << now.next;
      EXPECT_EQ(now.notes, std::vector<std::string>{});
      said = now.enough;
    }
  }
  ClockWatch watch;
  auto v = judge_camera_imu(s, 70);
  watch.watch(s, false, v);
  v = judge_camera_imu(left, 70, true);
  watch.watch(left, true, v);
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.next, "Press Compute.");
  // What takes it back later is something else, and is said as what it is.
  auto turned_less = left;
  turned_less.rate_rms[1] = turned_less.excitation[0] = 0.1, turned_less.enough = false;
  v = judge_camera_imu(turned_less, 70, true);
  watch.watch(turned_less, true, v);
  EXPECT_FALSE(v.enough);
  EXPECT_EQ(v.next.find("clock"), std::string::npos) << v.next;
  // Taken back by the clock: that is said until ENOUGH is there again.
  ClockWatch other;
  v = judge_camera_imu(s, 70);
  other.watch(s, false, v);
  v = judge_camera_imu(turned_less, 70, true);
  other.watch(turned_less, true, v);
  EXPECT_EQ(static_cast<int>(v.ask.ask), static_cast<int>(Ask::CameraClockFailed));
  v = judge_camera_imu(turned_less, 71);
  other.watch(turned_less, false, v);
  EXPECT_EQ(static_cast<int>(v.ask.ask), static_cast<int>(Ask::CameraClockFailed));
  v = judge_camera_imu(left, 72);
  other.watch(left, false, v);
  EXPECT_TRUE(v.enough);
  EXPECT_EQ(v.next, "Press Compute.");
  v = judge_camera_imu(turned_less, 73, true);
  other.watch(turned_less, true, v);
  EXPECT_EQ(v.next.find("clock"), std::string::npos) << v.next;
}

TEST_F(CollectTest, TheLiveMeasureSkipsSamplesThatAreNotNumbers) {
  auto live = CameraImuCaptureSession::live(*engine_, cam_, kBoard);
  ASSERT_TRUE(live.ok());
  live.value()->set_frame_interval(0.1);
  const auto images = board_images(20);
  std::int64_t k = 0;
  for (std::size_t i = 0; i < images.size(); ++i) {
    const std::int64_t t = static_cast<std::int64_t>(i + 1) * 100'000'000;
    for (; k * 5'000'000 <= t + 60'000'000; ++k) {
      auto s = imu_at(0, k * 5'000'000, every_axis);
      if (k % 50 == 7) s.gyro[0] = std::nan("");
      if (k % 50 == 9) s.accel[2] = std::numeric_limits<double>::infinity();
      live.value()->push_imu(s);
    }
    ASSERT_TRUE(live.value()->push_frame(sample(images[i], t)).ok());
  }
  const auto s = live.value()->status();
  for (double r : s.rate_rms) EXPECT_GT(r, 0.3);
  EXPECT_TRUE(std::isfinite(s.accel_dynamic_rms));
}

// What the run would leave out may not look like motion here, and ENOUGH may not be said of it.
TEST_F(CollectTest, MotionAcrossImuGapsDoesNotCount) {
  const auto images = board_images(45);
  const auto measure = [&](const std::function<bool(std::int64_t)>& there) {
    auto live = CameraImuCaptureSession::live(*engine_, cam_, kBoard).value();
    live->set_frame_interval(0.1);
    std::int64_t k = 0;
    for (std::size_t i = 0; i < images.size(); ++i) {
      const std::int64_t t = static_cast<std::int64_t>(i + 1) * 100;  // ms
      for (; k <= t + 60; k += 5) {
        if (there(k)) live->push_imu(imu_at(0, k * 1'000'000, every_axis));
      }
      EXPECT_TRUE(live->push_frame(sample(images[i], t * 1'000'000)).ok());
    }
    return live->status();
  };
  const auto whole = measure([](std::int64_t) { return true; });
  EXPECT_EQ(whole.imu_support, 1.0);
  EXPECT_TRUE(whole.enough);
  const auto single = measure([](std::int64_t ms) { return ms < 980 || ms >= 1035; });  // one 60 ms hole inside the interval around 1000 ms
  EXPECT_EQ(single.imu_pairs_with_gap, 1u);
  EXPECT_EQ(single.imu_pairs, whole.imu_pairs);
  EXPECT_TRUE(single.enough);
  const auto broken = measure([](std::int64_t ms) { return ms % 100 < 40; });  // a hole in every frame interval
  EXPECT_EQ(broken.imu_pairs_with_gap, broken.imu_pairs);
  EXPECT_EQ(broken.rate_rms, (std::array<double, 3>{}));
  EXPECT_FALSE(broken.enough);
  // Most frame intervals whole, but never a second without a gap: the lever-arm fit would have nothing to work with.
  const auto often = measure([](std::int64_t ms) { return ms % 600 < 270 || ms % 600 >= 330; });
  EXPECT_GE(often.imu_support, 0.5);
  EXPECT_EQ(often.imu_stretches_with_gap, often.imu_stretches);
  EXPECT_FALSE(often.enough);
  EXPECT_NE(judge_camera_imu(often, 70).next.find("breaking off"), std::string::npos);
  const auto v = judge_camera_imu(broken, 70);
  EXPECT_FALSE(v.enough);
  EXPECT_NE(v.next.find("breaking off"), std::string::npos) << v.next;
}

TEST_F(CollectTest, SeveralCamerasAreNotChosenBetweenSilently) {
  ASSERT_TRUE(engine_->add_sensor("second", model::SensorRole::Camera).ok());
  const auto c = collect_sensor(*engine_, model::SensorRole::Camera);
  ASSERT_FALSE(c.ok());
  EXPECT_NE(c.error().message.find("2 cameras (camera, second)"), std::string::npos) << c.error().message;
  EXPECT_TRUE(collect_sensor(*engine_, model::SensorRole::Imu).ok());
}

// A recording that is not used must not look complete on the disk, and the user is told where it is.
TEST_F(CollectTest, ARecordingThatIsNotUsedSaysSo) {
  const auto manifest = [](const fs::path& dir) { return Json::parse(read_file(dir / "capture.json").value()); };
  auto dev = std::make_unique<ScriptedDevice>();
  dev->images = board_images(6), dev->repeats = 4;
  dev->images.push_back(cv::Mat(100, 100, CV_8UC1, cv::Scalar(90)));
  auto c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  const auto s = wait(*c);
  EXPECT_EQ(s.state, CollectState::Failed);
  EXPECT_NE(s.error.find("size changed"), std::string::npos) << s.error;
  EXPECT_TRUE(s.kept);
  EXPECT_EQ(manifest(s.folder)["state"], "stopped");
  EXPECT_NE(manifest(s.folder)["stop_reason"].get<std::string>().find("size changed"), std::string::npos);
  dev = std::make_unique<ScriptedDevice>();
  dev->finite = false, dev->images = board_images(5), dev->repeats = 100;
  c = Collector::start(*engine_, std::move(dev), request(CollectKind::CameraIntrinsics)).value();
  fs::path folder;
  for (int i = 0; i < 500 && (folder = c->status().folder).empty(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  c.reset();
  EXPECT_EQ(manifest(folder)["state"], "stopped");
  EXPECT_EQ(manifest(folder)["stop_reason"], "closed before the recording was checked");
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
