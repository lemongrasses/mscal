// The trial calibration while collecting may be solved a fast way (KI-16). What it is told by has to stay the same, what decides stays
// with the full one. Synthetic. On real recordings: docs/evidence/benchmark_plan.md, amendment 9g.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include <opencv2/imgproc.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "collect_scene.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {
namespace {

using namespace mscal::testing;  // NOLINT: the scene of these tests
using How = TrialFit::How;

// Boards of which the 6th and the 15th are bent, so a fit leaves them out.
std::vector<cv::Mat> boards_with_two_bent(int n) {
  auto images = board_images(n);
  for (const std::size_t i : {5u, 14u}) {
    cv::Mat& img = images.at(i);
    cv::Mat mx(img.size(), CV_32F), my(img.size(), CV_32F), bent;
    for (int y = 0; y < img.rows; ++y) {
      for (int x = 0; x < img.cols; ++x) mx.at<float>(y, x) = static_cast<float>(x), my.at<float>(y, x) = static_cast<float>(y + 5 * std::sin(x / 25.0));
    }
    cv::remap(img, bent, mx, my, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    img = bent;
  }
  return images;
}

std::unique_ptr<CaptureSession> session_with(const std::vector<cv::Mat>& images) {
  auto live = CaptureSession::live(kBoard).value();
  std::int64_t t = 0;
  for (const auto& img : images) {
    const auto f = live->push(sample(img, t += 3'000'000'000));
    if (f.ok() && f.value().detected) (void)live->accept(f.value().index);
  }
  return live;
}

void expect_same_bars(const CollectVerdict& full, const CollectVerdict& fast) {
  EXPECT_EQ(full.enough, fast.enough);
  ASSERT_EQ(full.bars.size(), fast.bars.size());
  for (std::size_t i = 0; i < full.bars.size(); ++i) {
    EXPECT_EQ(full.bars[i].id, fast.bars[i].id);
    EXPECT_EQ(full.bars[i].ok, fast.bars[i].ok) << full.bars[i].id << ": " << full.bars[i].text << " / " << fast.bars[i].text;
  }
}

TEST(TrialFitTest, FastAndFullLeaveOutTheSamePicturesAndSayTheSame) {
  auto live = CaptureSession::live(kBoard).value();
  std::int64_t t = 0;
  std::size_t compared = 0, left_out = 0;
  for (const auto& img : boards_with_two_bent(24)) {
    const auto f = live->push(sample(img, t += 3'000'000'000));
    ASSERT_TRUE(f.ok()) << f.error().to_string();
    if (!f.value().detected) continue;
    ASSERT_TRUE(live->accept(f.value().index).ok());
    const TrialFit full = live->trial_job()();
    const TrialFit fast = live->trial_job(std::numeric_limits<double>::infinity())();  // whatever its error: no second solve hides a difference
    SCOPED_TRACE(std::to_string(live->accepted().size()) + " pictures");
    ASSERT_EQ(full.solved, fast.solved);
    if (!full.solved) continue;
    ASSERT_EQ(full.how, How::Full);
    ASSERT_EQ(fast.how, How::Fast);
    ++compared, left_out += full.dropped.size();
    EXPECT_EQ(full.used, fast.used);
    EXPECT_EQ(full.dropped, fast.dropped);
    EXPECT_NEAR(full.rms_px, fast.rms_px, 1e-4);
    EXPECT_NEAR(full.tilt_deg, fast.tilt_deg, 1e-2);
    EXPECT_NEAR(full.cx, fast.cx, 1e-2);
    EXPECT_NEAR(full.cy, fast.cy, 1e-2);
    const auto cover = live->coverage();
    for (const bool fitted : {false, true}) {
      const auto a = live->radial_reach(&full, fitted), b = live->radial_reach(&fast, fitted);
      expect_same_bars(judge_intrinsics(cover, a, full), judge_intrinsics(cover, b, fast));
      expect_same_bars(judge_intrinsics(cover, a, full, {}, kLiveMargin), judge_intrinsics(cover, b, fast, {}, kLiveMargin));
    }
  }
  EXPECT_GE(compared, 10u);
  EXPECT_GT(left_out, 0u) << "nothing was left out: the test shows less than it says";
}

TEST(TrialFitTest, AboveTheLimitItIsSolvedAgainInFull) {
  const auto live = session_with(board_images(14));
  const TrialFit full = live->trial_job()();
  ASSERT_TRUE(full.solved);
  EXPECT_EQ(live->trial_job(2 * full.rms_px)().how, How::Fast);
  const TrialFit again = live->trial_job(full.rms_px / 2)();
  EXPECT_EQ(again.how, How::FullAfterError);
  EXPECT_EQ(again.rms_px, full.rms_px);  // the full one itself, not one like it
  EXPECT_EQ(again.tilt_deg, full.tilt_deg);
  EXPECT_EQ(again.cx, full.cx);
  EXPECT_EQ(again.used, full.used);
}

// Made-up results: no scene is known in which the fast fit is not solved.
TEST(TrialFitTest, WhenAFastFitCounts) {
  const double limit = IntrinsicsLimits{}.rms_px * kLiveMargin.rms;
  TrialFit t;
  EXPECT_EQ(judge_fast_fit(t, limit), How::FullAfterNotSolved);  // its error of 0 does not make it a good one
  t.solved = true;
  t.rms_px = limit - 1e-6;
  EXPECT_EQ(judge_fast_fit(t, limit), How::Fast);
  t.rms_px = limit + 1e-6;
  EXPECT_EQ(judge_fast_fit(t, limit), How::FullAfterError);
  t.rms_px = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(judge_fast_fit(t, limit), How::FullAfterError);
}

TEST(TrialFitTest, TooFewPicturesAreNotSolvedAtAll) {
  const auto live = session_with(board_images(4));
  EXPECT_EQ(live->trial_job()().how, How::None);
  EXPECT_EQ(live->trial_job(1.0)().how, How::None);
}

// Nothing that asks for no way gets the fast one: a result keeps its uncertainties.
TEST(TrialFitTest, WhoAsksForNothingGetsTheFullSolve) {
  namespace ci = algorithms::camera_intrinsics;
  const auto detector = targets::make_detector(targets::from_json(kBoard).value(), false).value();
  std::vector<ci::View> views;
  for (const auto& img : board_images(12)) {
    const auto d = detector->detect(img);
    if (!d.found()) continue;
    ci::View v;
    v.ids = d.ids;
    for (std::size_t k = 0; k < d.ids.size(); ++k) {
      const auto o = targets::object_point(targets::from_json(kBoard).value(), d.ids[k]);
      v.image_points.emplace_back(static_cast<float>(d.image_points[k][0]), static_cast<float>(d.image_points[k][1]));
      v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
    }
    views.push_back(std::move(v));
  }
  ASSERT_GE(views.size(), 8u);
  auto a = views, b = views;
  const auto full = ci::solve("pinhole-radtan", {640, 480}, a);
  const auto fast = ci::solve("pinhole-radtan", {640, 480}, b, false, ci::Effort::Fast);
  ASSERT_TRUE(full.ok && fast.ok);
  EXPECT_TRUE(full.std_devs.contains("fx"));
  EXPECT_TRUE(fast.std_devs.is_null() || fast.std_devs.empty());
  EXPECT_NEAR(full.camera.fx, fast.camera.fx, 1e-3);
}

// By name, so that nobody turns the fast way on there without seeing this: the check after Stop decides, and it solves in full.
// The source is in step with the live view. At its own pace it sent pictures past a slow one, which then saw each board only once, held none
// of them still and took fewer than the 10 a fit needs: no fit in 300 s (emulated ARM64 under load; the same with the view slowed on purpose).
TEST(TrialFitTest, TheCheckAfterStopKeepsTheFullFit) {
  const fs::path base = fs::temp_directory_path() / ("mscal_trial_" + new_id("t"));
  {
    auto engine = Engine::create_workspace(base / "ws", "trial", model::WorkspaceKind::Project).value();
    CollectRequest r;
    r.kind = CollectKind::CameraIntrinsics;
    r.target = kBoard;
    r.camera_sensor = collect_sensor(*engine, model::SensorRole::Camera).value();
    r.min_free_bytes = 1 << 20;
    std::atomic<bool> seen{false};  // a trial fit while collecting; the camera goes on until there is one, 300 s at most: only against hanging
    const auto hang = std::chrono::steady_clock::now() + std::chrono::seconds(300);
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(20);
    dev->repeats = 2;
    std::atomic<std::size_t> looked_at{0};
    dev->looked_at = &looked_at;
    dev->go_on = [&seen, hang] { return !seen && std::chrono::steady_clock::now() < hang; };
    auto c = Collector::start(*engine, std::move(dev), r);
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    How live = How::None;
    std::size_t taken = 0;  // while collecting
    CollectStatus s;
    do {
      s = c.value()->status();
      looked_at = s.analysed;
      if (s.state == CollectState::Recording) taken = s.taken;
      if (s.state == CollectState::Recording && s.trial != How::None) live = s.trial, seen = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (s.state != CollectState::Ready && s.state != CollectState::Failed);
    ASSERT_EQ(s.state, CollectState::Ready) << s.error;
    EXPECT_GE(taken, 10u) << "too few pictures for a fit: the live view did not see the boards held still";
    EXPECT_EQ(live, How::Fast);
    EXPECT_EQ(s.trial, How::Full);
  }
  fs::remove_all(base);
}

}  // namespace
}  // namespace mscal::engine
