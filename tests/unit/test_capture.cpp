// Capture session (ADR-0006) on rendered checkerboard frames: board parameters, the ROS acceptance
// rule, coverage, and a camera_intrinsics task over exactly the accepted frames (synthetic).

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <random>
#include <set>
#include <thread>

#include <opencv2/imgcodecs.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/targets/target.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

namespace fs = std::filesystem;

class CaptureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_capture_" + new_id("t"));
    const fs::path images = base_ / "images";
    fs::create_directories(images);
    // 60 frames: the board swept over the image, near and far, tilted (rendered, 640 x 480).
    const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
    auto poses = testing::random_poses(60, 8 * 0.03, 5 * 0.03, 21);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      poses[i].tvec += cv::Vec3d(0.3 * (static_cast<double>(i % 5) - 2.0) / 2.0, 0.18 * (static_cast<double>((i / 5) % 3) - 1.0),
                                 0.25 * static_cast<double>((i / 15) % 3));
      char name[32];
      std::snprintf(name, sizeof(name), "%04zu.png", i);
      cv::imwrite((images / name).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
    }
    engine_ = Engine::create_workspace(base_ / "ws", "capture", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(engine_->add_sensor("cam0", model::SensorRole::Camera).ok());
    DatasetImport di;
    di.path = images;
    di.reader = "image_folder";
    di.bindings["images"] = "cam0";
    auto d = engine_->import_dataset(di);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    dataset_ = d.value().id;
  }
  void TearDown() override {
    engine_.reset();
    if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(base_);
  }
  const model::Json target_ = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  fs::path base_;
  std::unique_ptr<Engine> engine_;
  std::string dataset_;
};

TEST(CaptureThreads, TwoCoresAreLeftToTheDriversAndThePage) {
  const std::vector<std::pair<unsigned, unsigned>> cores_threads{{0, 1}, {1, 1}, {2, 1}, {3, 1}, {4, 2}, {8, 6}, {10, 8}, {32, 8}};
  for (const auto& [cores, threads] : cores_threads) EXPECT_EQ(search_threads(cores), threads) << cores;
}

// Searched on several threads: an exception there would end the program.
TEST_F(CaptureTest, APictureThatThrowsIsAnErrorNotTheEndOfTheProgram) {
  auto s = CaptureSession::open(*engine_, dataset_, "", target_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  testing::write_damaged_png(base_ / "images" / "0030.png");
  const auto done = s.value()->preload({28, 29, 30, 31, 32});
  ASSERT_FALSE(done.ok());
  EXPECT_EQ(done.error().code, "capture.io");
  EXPECT_NE(done.error().message.find("0030.png"), std::string::npos);
}

TEST_F(CaptureTest, AcceptanceCoverageAndTask) {
  auto s = CaptureSession::open(*engine_, dataset_, "", target_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  auto& session = *s.value();
  EXPECT_EQ(session.frame_count(), 60u);
  EXPECT_EQ(session.width(), 640);
  double last = 0;
  std::size_t detected = 0;
  for (std::size_t i = 0; i < session.frame_count(); ++i) {
    auto f = session.frame(i);
    ASSERT_TRUE(f.ok()) << f.error().to_string();
    if (f.value().detected) {
      ++detected;
      const auto& p = f.value().params;
      for (double v : {p.x, p.y, p.size, p.skew}) {
        EXPECT_GE(v, 0.0);
        EXPECT_LE(v, 1.0);
      }
    }
    ASSERT_TRUE(session.offer(i).ok());
    const auto c = session.coverage();
    const double sum = c.x + c.y + c.size + c.skew;
    EXPECT_GE(sum, last - 1e-12);  // accepting frames never shrinks coverage
    last = sum;
  }
  const auto c = session.coverage();
  std::printf("detected %zu of 60, accepted %zu; coverage x %.2f y %.2f size %.2f skew %.2f\n", detected, c.accepted, c.x, c.y,
              c.size, c.skew);
  EXPECT_GE(detected, 45u);  // observed 50 of 60 (some boards are pushed partly out of view)
  EXPECT_EQ(session.board_lately().pictures, 0u);  // of a live view only: nobody holds the camera any more
  EXPECT_GE(c.accepted, 10u);
  EXPECT_LT(c.accepted, detected);  // the ROS rule skips frames too similar to accepted ones
  EXPECT_GT(c.x, 0.3);
  EXPECT_GT(c.y, 0.2);
  // An accepted frame offered again is not accepted twice; a rejected one leaves the set.
  const auto acc = session.accepted();
  EXPECT_FALSE(session.offer(acc.front()).value());
  session.reject(acc.front());
  EXPECT_EQ(session.accepted().size(), acc.size() - 1);
  ASSERT_TRUE(session.accept(acc.front()).ok());

  // The task: exactly the accepted frames, as relative paths; the run uses them.
  const auto settings = session.task_settings({{"camera_model", "pinhole-radtan"}});
  ASSERT_EQ(settings["frames"].size(), session.accepted().size());
  EXPECT_EQ(settings["frames"][0].get<std::string>().find('/'), std::string::npos);  // "0000.png" style, relative
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"cam0"};
  spec.dataset_ids = {dataset_};
  spec.settings = settings;
  auto t = engine_->create_task(spec);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  const auto run = engine_->start_run(t.value().id).value()->wait().value();
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  EXPECT_EQ(run.diagnostics["frames_selected"].get<std::size_t>(), session.accepted().size());
  std::printf("calibrated from %zu accepted frames: fx %.2f (true 500), rms %s px\n", session.accepted().size(),
              run.result["intrinsics"]["fx"].get<double>(), run.diagnostics.value("rms_px", model::Json()).dump().c_str());
  EXPECT_NEAR(run.result["intrinsics"]["fx"].get<double>(), 500.0, 5.0);
}

// Radial reach (KI-7 indicator) against validator 1.2 on the same frames: the window's supported radius is the
// validator's up to the distance between the image centre and the solved principal point (rendered with the
// principal point at the centre), and its state predicts radial_coverage (synthetic).
TEST_F(CaptureTest, RadialReachAgreesWithTheValidator) {
  auto s = CaptureSession::open(*engine_, dataset_, "", target_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  auto& session = *s.value();
  EXPECT_EQ(session.radial_reach().state, RadialReach::State::NoData);
  // Detected frames by how far their corners reach from the centre.
  std::vector<std::pair<double, std::size_t>> by_reach;
  for (std::size_t i = 0; i < session.frame_count(); ++i) {
    const auto f = session.frame(i).value();
    if (!f.detected) continue;
    double r = 0;
    for (const auto& c : f.corners) r = std::max(r, std::hypot(c[0] - 320.0, c[1] - 240.0));
    by_reach.emplace_back(r, i);
  }
  std::sort(by_reach.begin(), by_reach.end());
  ASSERT_GE(by_reach.size(), 24u);

  auto validate = [&](const char* name, const model::Json& thresholds) {
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.name = name;
    spec.sensors = {"cam0"};
    spec.dataset_ids = {dataset_};
    spec.settings = session.task_settings({{"camera_model", "pinhole-radtan"}});
    spec.thresholds = thresholds;
    auto t = engine_->create_task(spec);
    EXPECT_TRUE(t.ok()) << t.error().to_string();
    const auto run = engine_->start_run(t.value().id).value()->wait().value();
    EXPECT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
    return engine_->validate(run.id, model::ValidationMode::Acceptance).value();
  };
  // Radii from the image centre and from the solved principal point differ by at most their distance.
  auto tol = [&](const model::Validation& v) {
    const auto& pp = v.data["area_of_use"]["principal_point"];
    return std::hypot(pp[0].get<double>() - 320.0, pp[1].get<double>() - 240.0) + 1.0;
  };
  auto radial = [](const model::Validation& v) {
    for (const auto& c : v.checks) {
      if (c.id == "radial_coverage") return c;
    }
    return model::CheckResult{};
  };

  // 1. Only the 12 most central frames: the data stops well inside the lit image.
  for (std::size_t k = 0; k < 12; ++k) ASSERT_TRUE(session.accept(by_reach[k].second).ok());
  auto r = session.radial_reach();
  std::printf("central: supported %.0f px (+ cell %.0f) of area %.0f px (lit %.0f, corner %.0f): %s, ratio %.2f\n",
              r.supported_px, r.cell_px, r.area_px, r.valid_image_px, r.corner_px, to_string(r.state), r.extrapolation_ratio);
  EXPECT_EQ(r.state, RadialReach::State::Short);
  EXPECT_FALSE(r.declared);
  EXPECT_NEAR(r.area_px, r.corner_px, r.cell_px);  // rendered frames are lit to the corners
  auto v = validate("central", model::Json::object());
  EXPECT_EQ(radial(v).status, model::CheckStatus::Failed) << radial(v).reason;
  EXPECT_NEAR(v.data["area_of_use"]["supported_radius_px"].get<double>(), r.supported_px, tol(v));
  EXPECT_NEAR(v.data["area_of_use"]["radius_px"].get<double>(), r.area_px, tol(v));

  // 2. A declared area just beyond the data: tolerated (passes, band extrapolated); the task declares it.
  session.set_declared_area(r.supported_px + 0.5 * r.cell_px);
  r = session.radial_reach();
  EXPECT_EQ(r.state, RadialReach::State::Tolerated);
  EXPECT_TRUE(r.declared);
  EXPECT_NEAR(r.extrapolated_px, 0.5 * r.cell_px, 1e-9);
  const auto thr = session.task_thresholds();
  ASSERT_TRUE(thr.contains("radial_coverage"));
  v = validate("central, declared", thr);
  EXPECT_EQ(radial(v).status, model::CheckStatus::Passed) << radial(v).reason;
  // ... and one inside the data: reached, nothing extrapolated.
  session.set_declared_area(r.supported_px - 5);
  EXPECT_EQ(session.radial_reach().state, RadialReach::State::Reached);
  EXPECT_EQ(session.radial_reach().extrapolated_px, 0.0);

  // 3. Every detected frame, no declared area: state and validator agree.
  session.set_declared_area(0);
  EXPECT_TRUE(session.task_thresholds().empty());
  for (const auto& [reach, i] : by_reach) ASSERT_TRUE(session.accept(i).ok());
  r = session.radial_reach();
  std::printf("all: supported %.0f px (+ cell %.0f) of area %.0f px: %s\n", r.supported_px, r.cell_px, r.area_px,
              to_string(r.state));
  v = validate("all", model::Json::object());
  EXPECT_NEAR(v.data["area_of_use"]["supported_radius_px"].get<double>(), r.supported_px, tol(v));
  EXPECT_EQ(radial(v).status == model::CheckStatus::Passed, r.state != RadialReach::State::Short) << radial(v).reason;
}

// The page measures the reach by the validator's own function (1.3, KI-15), and what it calls enough while collecting passes
// radial_coverage: random selections of a recording, with pictures of one hold among them. No solving: the image centre is the
// principal point, and the rest is given as good.
TEST_F(CaptureTest, ThePageAsksForNoLessThanTheCheck) {
  namespace ci = algorithms::camera_intrinsics;
  EXPECT_EQ(ci::kAlikePose, CaptureOptions{}.min_novelty);
  auto opened = CaptureSession::open(*engine_, dataset_, "", target_);
  ASSERT_TRUE(opened.ok());
  auto& s = *opened.value();
  const auto target = targets::from_json(s.resolved_target()).value();
  const cv::Size size(640, 480);
  std::map<std::size_t, ci::View> views;
  for (std::size_t i = 0; i < s.frame_count(); ++i) {
    const auto f = s.frame(i).value();
    if (!f.detected) continue;
    ci::View& v = views[i];
    v.frame_index = static_cast<int>(i), v.timestamp_ns = f.timestamp_ns;
    ASSERT_EQ(f.corners.size(), 54u);  // the whole board: its corners in order
    for (int k = 0; k < 54; ++k) {
      const auto o = targets::object_point(target, k);
      v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2]));
      v.image_points.emplace_back(f.corners[static_cast<std::size_t>(k)][0], f.corners[static_cast<std::size_t>(k)][1]);
    }
  }
  CaptureCoverage c;
  c.x = c.y = c.size = c.skew = 1, c.accepted = 30;
  const TrialFit good{24, true, 8.0, 0.3};
  std::mt19937 rng(7);
  int enough = 0, short_of = 0;
  for (int n = 0; n < 300; ++n) {
    for (const std::size_t i : s.accepted()) s.reject(i);
    std::vector<ci::View> used;
    std::size_t k = 0;
    for (const auto& [i, v] : views) {
      if (rng() % 3 == 0) continue;
      ASSERT_TRUE(s.accept(i).ok());
      if (k++ % 5 != 2) used.push_back(v);  // the others are held out
    }
    s.set_declared_area(static_cast<double>(250 + rng() % 200));
    auto r = s.radial_reach();
    const auto check = ci::reach_of(320, 240, used, size);
    ASSERT_DOUBLE_EQ(r.supported_px, check.two_holds_px);
    ASSERT_DOUBLE_EQ(r.spare_px, check.three_holds_px);
    ASSERT_LE(r.spare_px, r.supported_px);
    if (!used.empty()) {  // a picture added, as in "Review pictures", never lowers the reach
      auto less = used;
      less.erase(less.begin() + static_cast<std::ptrdiff_t>(rng() % less.size()));
      ASSERT_LE(ci::reach_of(320, 240, less, size).two_holds_px, check.two_holds_px);
    }
    r.covered = 0.8;
    const bool passes = check.two_holds_px + r.cell_px >= r.area_px;
    if (judge_intrinsics_live(c, r, r, good, {}, true, false).enough) {
      ++enough;
      EXPECT_TRUE(passes);
    }
    EXPECT_EQ(judge_intrinsics(c, r, good).enough, passes);  // after Stop the check's own limits
    short_of += passes ? 0 : 1;
  }
  std::printf("300 selections: %d enough while collecting, %d short of the check\n", enough, short_of);
  EXPECT_GT(enough, 20);
  EXPECT_GT(short_of, 20);
}

// Real data (when MSCAL_DATASETS is set): EuRoC cam_april (AprilGrid 6x6, 752 x 480). Every 5th frame
// is offered (a user scrubbing the replay), then calibrated with estimate_k3 as in the intrinsics
// evidence (full recording, k3 estimated: fx 461.28, fy 460.02).
TEST_F(CaptureTest, EurocCamApril) {
  const char* root = std::getenv("MSCAL_DATASETS");
  const fs::path cam = fs::path(root ? root : "") / "euroc" / "calibration_datasets" / "cam_april";
  if (!root || !fs::exists(cam / "april_6x6.yaml")) GTEST_SKIP() << "EuRoC cam_april not found (MSCAL_DATASETS)";
  ASSERT_TRUE(engine_->add_sensor("euroc_cam0", model::SensorRole::Camera).ok());
  DatasetImport di;
  di.path = cam;
  di.reader = "euroc_asl";
  di.bindings["cam0"] = "euroc_cam0";
  auto d = engine_->import_dataset(di);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  auto t = targets::load_kalibr_yaml(cam / "april_6x6.yaml");
  ASSERT_TRUE(t.ok());
  auto s = CaptureSession::open(*engine_, d.value().id, "cam0", targets::to_json(t.value()));
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  auto& session = *s.value();
  std::size_t detected = 0, offered = 0;
  for (std::size_t i = 0; i < session.frame_count(); i += 5, ++offered) {
    ASSERT_TRUE(session.offer(i).ok());
    detected += session.frame(i).value().detected ? 1 : 0;
  }
  const auto c = session.coverage();
  std::printf("EuRoC cam_april: %zu frames, offered %zu, detected %zu, accepted %zu; coverage x %.2f y %.2f size %.2f "
              "skew %.2f%s\n", session.frame_count(), offered, detected, c.accepted, c.x, c.y, c.size, c.skew,
              c.good_enough ? " (good)" : "");
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {engine_->store().workspace().sensors.back().id};
  spec.dataset_ids = {d.value().id};
  spec.settings = session.task_settings({{"camera_model", "pinhole-radtan"}, {"estimate_k3", true}});
  auto task = engine_->create_task(spec);
  ASSERT_TRUE(task.ok()) << task.error().to_string();
  const auto run = engine_->start_run(task.value().id).value()->wait().value();
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  const auto& k = run.result["intrinsics"];
  auto v = engine_->validate(run.id, model::ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok());
  std::printf("calibrated from %zu accepted frames: fx %.2f fy %.2f cx %.2f cy %.2f, rms %s px; validation %s\n",
              c.accepted, k["fx"].get<double>(), k["fy"].get<double>(), k["cx"].get<double>(), k["cy"].get<double>(),
              run.diagnostics.value("rms_px", model::Json()).dump().c_str(), model::to_string(v.value().outcome).c_str());
  std::string failing;
  for (const auto& ch : v.value().checks) {
    if (ch.status != model::CheckStatus::Passed) std::printf("  %s %s: %s\n", model::to_string(ch.status).c_str(), ch.id.c_str(), ch.reason.c_str());
    if (ch.status == model::CheckStatus::Failed && ch.check_class != model::CheckClass::Advisory) failing += ch.id + " ";
  }
  // Regression guards (reference: mscal's own full-recording result, not ground truth).
  EXPECT_NEAR(k["fx"].get<double>(), 461.28, 461.28 * 0.01);
  EXPECT_NEAR(k["fy"].get<double>(), 460.02, 460.02 * 0.01);
  // Validator 1.2 (requirement change, benchmark_plan.md addendum 2): with k3 the distortion folds before the
  // lit image corners; that is the only Required failure. The capture window's frames reach the outer band
  // (radial_coverage passes), and with the default model (no k3) the same frames pass.
  EXPECT_EQ(failing, "distortion_monotonic ");
  spec.settings = session.task_settings({{"camera_model", "pinhole-radtan"}});
  auto task2 = engine_->create_task(spec);
  ASSERT_TRUE(task2.ok()) << task2.error().to_string();
  const auto run2 = engine_->start_run(task2.value().id).value()->wait().value();
  ASSERT_EQ(run2.status, model::RunStatus::Succeeded) << run2.message;
  auto v2 = engine_->validate(run2.id, model::ValidationMode::Acceptance);
  ASSERT_TRUE(v2.ok());
  std::string why;
  for (const auto& ch : v2.value().checks) {
    if (ch.status != model::CheckStatus::Passed && ch.check_class != model::CheckClass::Advisory) why += ch.id + ": " + ch.reason + "; ";
  }
  EXPECT_EQ(v2.value().outcome, model::Outcome::Passed) << why;
  // The window's radial reach (estimate from the image centre, 376 x 240; radii from EuRoC's principal point differ by at most
  // its distance from the centre) against the validator's figures, and its state against radial_coverage.
  const auto r = session.radial_reach();
  const auto& a = v2.value().data["area_of_use"];
  std::printf("radial reach: window %.0f px of %.0f px (%s); validator %.0f px of %.0f px\n", r.supported_px, r.area_px,
              to_string(r.state), a["supported_radius_px"].get<double>(), a["radius_px"].get<double>());
  const double off = std::hypot(a["principal_point"][0].get<double>() - 376.0, a["principal_point"][1].get<double>() - 240.0) + 1.0;
  EXPECT_NEAR(r.supported_px, a["supported_radius_px"].get<double>(), off);
  EXPECT_NEAR(r.area_px, a["radius_px"].get<double>(), off);
  EXPECT_NE(r.state, RadialReach::State::Short);  // radial_coverage passed
}

// A recording with its board swept and held: every pose for 8 frames, each time after 4 in between.
class SelectionTest : public CaptureTest {
 protected:
  void SetUp() override {
    CaptureTest::SetUp();
    const fs::path root = base_ / "sweep" / "mav0" / "cam0";
    fs::create_directories(root / "data");
    std::ofstream csv(root / "data.csv");
    csv << "#timestamp [ns],filename\n";
    const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
    auto poses = testing::random_poses(24, 8 * 0.03, 5 * 0.03, 21);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      poses[i].tvec += cv::Vec3d(0.15 * (static_cast<double>(i % 5) - 2.0), 0.1 * (static_cast<double>((i / 5) % 3) - 1.0), 0.2 * static_cast<double>(i % 2));
    }
    std::int64_t t = 1'000'000'000;
    const auto add = [&](const cv::Mat& image) {
      const std::string name = std::to_string(t) + ".png";
      cv::imwrite((root / "data" / name).string(), image);
      csv << t << "," << name << "\n";
      t += 50'000'000;
    };
    for (std::size_t i = 0; i < poses.size(); ++i) {
      for (int k = 1; i > 0 && k <= 4; ++k) {
        auto p = poses[i];
        p.rvec = poses[i - 1].rvec + (poses[i].rvec - poses[i - 1].rvec) * (0.2 * k);
        p.tvec = poses[i - 1].tvec + (poses[i].tvec - poses[i - 1].tvec) * (0.2 * k);
        add(testing::render_checkerboard(K, p, 6, 9, 0.03, {640, 480}));
      }
      const cv::Mat held = testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480});
      for (int k = 0; k < 8; ++k) add(held);
    }
    csv.close();
    DatasetImport di;
    di.path = base_ / "sweep", di.reader = "euroc_asl", di.bindings["cam0"] = "cam0";
    auto d = engine_->import_dataset(di);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    sweep_ = d.value().id;
  }
  static std::map<std::string, std::string> tree(const fs::path& p) {  // every file below p, as it is
    std::map<std::string, std::string> out;
    for (const auto& e : fs::recursive_directory_iterator(p)) {
      if (!e.is_regular_file()) continue;
      std::ifstream f(e.path(), std::ios::binary);
      out[fs::relative(e.path(), p).string()] = {std::istreambuf_iterator<char>(f), {}};
    }
    return out;
  }
  static std::set<std::string> used(const model::Json& settings) {
    std::set<std::string> out;
    for (const auto& [path, f] : settings["selection"]["frames"].items()) {
      if (f["status"] == "used") out.insert(path);
    }
    return out;
  }
  static std::set<std::string> frames(const model::Json& settings) {
    const auto v = settings["frames"].get<std::vector<std::string>>();
    return {v.begin(), v.end()};
  }
  model::Task task(const model::Json& settings) {
    TaskSpec spec;
    spec.kind = "camera_intrinsics", spec.sensors = {"cam0"}, spec.dataset_ids = {sweep_}, spec.settings = settings;
    return engine_->create_task(spec).value();
  }
  std::string sweep_;
};

TEST_F(SelectionTest, TheChoiceDependsOnTheRecordingOnly) {
  model::Json first;
  ChooseRule rule;
  rule.max_considered = 100;
  for (int round = 0; round < 3; ++round) {
    auto s = CaptureSession::open(*engine_, sweep_, "", target_).value();
    if (round == 1) {  // searched in another order, one by one, and more than is asked for; and chosen from before
      for (std::size_t i = s->frame_count(); i-- > 0;) ASSERT_TRUE(s->frame(i).ok());
      for (std::size_t i = 0; i < s->frame_count(); i += 7) (void)s->accept(i);
    }
    std::vector<std::thread> busy;  // and while the computer has other work
    std::atomic<bool> stop{false};
    for (unsigned k = 0; round == 2 && k < 2 * std::thread::hardware_concurrency(); ++k) busy.emplace_back([&] { while (!stop) {} });
    std::size_t done = 0, total = 0;
    const auto st = s->choose(rule, [&](std::size_t d, std::size_t t) { return done = d, total = t, true; });
    stop = true;
    for (auto& b : busy) b.join();
    ASSERT_TRUE(st.ok()) << st.error().to_string();
    if (round != 1) EXPECT_GT(total, 90u);
    const auto settings = s->task_settings();
    EXPECT_EQ(frames(settings), used(settings));
    if (round == 0) first = settings;
    else EXPECT_EQ(settings, first);
  }
  EXPECT_GE(first["frames"].size(), 12u);
  EXPECT_EQ(first["selection"]["chosen_by"], "program");
  EXPECT_EQ(first["selection"]["rule"]["stride"], 3);  // 284 frames, at most 100 of them
  EXPECT_LE(first["selection"]["frames"].size(), 100u);
  std::map<std::string, int> why;
  for (const auto& f : first["selection"]["frames"]) ++why[f.value("reason", "")];
  EXPECT_GT(why["duplicate"], 20);
  EXPECT_GT(why["moving"], 5);
  // However long the recording, two pictures a second are looked at: a board is held for a moment only.
  auto sparse = CaptureSession::open(*engine_, sweep_, "", target_).value();
  ASSERT_TRUE(sparse->choose({10, 0.5, 0.15}).ok());
  EXPECT_EQ(sparse->task_settings()["selection"]["rule"]["stride"], 10);  // not 29
  // Nothing was taken while the board moved (frames 8 to 11 of every 12) or as it came to rest (0). The very first
  // frame has none before it and is judged by the next.
  auto s = CaptureSession::open(*engine_, sweep_, "", target_).value();
  ASSERT_TRUE(s->choose(rule).ok());
  for (std::size_t i : s->accepted()) EXPECT_TRUE(i == 0 || (i % 12 >= 1 && i % 12 <= 7)) << i;
  EXPECT_EQ(s->accepted().front(), 0u);
}

// The search goes on after its first round, with the neighbours of what was taken: the share done may not stand at 100 %.
TEST_F(SelectionTest, TheShareDoneGoesOnThroughEveryRound) {
  auto s = CaptureSession::open(*engine_, sweep_, "", target_).value();
  ChooseRule rule;
  rule.max_considered = 100;
  ChooseProgress progress;
  std::map<std::size_t, double> end;  // the share at the end of each round, by its total
  double last = 0;
  ASSERT_TRUE(s->choose(rule, [&](std::size_t done, std::size_t total) {
                 const double now = progress.at(done, total);
                 EXPECT_GE(now, last);
                 EXPECT_LT(now, 1);
                 return end[total] = last = now, true;
               }).ok());
  ASSERT_GE(end.size(), 2u) << "one round only: the test shows nothing";
  double before = 0;
  for (const auto& [total, share] : end) {
    EXPECT_GT(share, before + 1e-3) << total;
    before = share;
  }
  EXPECT_NEAR(end.begin()->second, 0.8, 1e-9);
}

TEST_F(SelectionTest, ASelectionIsReopenedAndChangedWithoutTouchingWhatItCameFrom) {
  auto s = CaptureSession::open(*engine_, sweep_, "", target_).value();
  ASSERT_TRUE(s->choose({}).ok());
  auto old = task(s->task_settings({{"outlier_factor", 4.0}}));
  old = engine_->apply_acceptance(old.id, {}, {"max_view_rms_px"}).value();  // off by default
  EXPECT_EQ(old.settings["selection"]["frames"], s->task_settings()["selection"]["frames"]);  // kept by the task as it is
  const auto run = engine_->start_run(old.id).value()->wait().value();
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  EXPECT_EQ(run.settings["selection"], old.settings["selection"]);  // and by the sealed run
  const auto hash = engine_->store().dataset(sweep_).value().fingerprint.manifest_sha256;
  const auto before = tree(engine_->store().root()), recording = tree(base_ / "sweep");

  auto r = CaptureSession::open_task(*engine_, old.id);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  auto& review = *r.value();
  EXPECT_EQ(review.based_on(), old.id);
  EXPECT_EQ(review.accepted().size(), s->accepted().size());
  for (std::size_t i = 0; i < review.frame_count(); ++i) {
    const auto a = s->frame(i).value(), b = review.frame(i).value();
    EXPECT_EQ(a.status, b.status) << i;
    EXPECT_EQ(a.reason, b.reason) << i;
    EXPECT_EQ(a.accepted, b.accepted) << i;
  }
  auto same = review.task_settings();
  EXPECT_EQ(same["frames"], old.settings["frames"]);
  EXPECT_EQ(same["selection"]["chosen_by"], "program");
  EXPECT_EQ(same["selection"]["based_on"], old.id);
  EXPECT_EQ(same["selection"]["rule"], old.settings["selection"]["rule"]);
  EXPECT_EQ(same["outlier_factor"], 4.0);

  // What the run did with the pictures is told beside what was chosen.
  auto use = review.run_use();
  EXPECT_EQ(use["solved"], run.selection["calibration_frames"].size());
  EXPECT_EQ(use["held_out"], run.selection["holdout_frames"].size());
  EXPECT_EQ(use["solved"] + use["held_out"] + use["dropped"], review.accepted().size());
  EXPECT_EQ(review.frame(run.selection["holdout_frames"][0].get<std::size_t>()).value().in_run, "held_out");
  EXPECT_TRUE(s->run_use().empty());
  EXPECT_FALSE(s->changed_task(*engine_).ok());

  const auto out = review.accepted().front();
  review.reject(out);
  EXPECT_FALSE(review.offer(out).value());  // not taken back by the rule
  EXPECT_EQ(chosen_by_hand(old.settings), "");
  EXPECT_EQ(review.frame(out).value().reason, "by_hand");
  const auto spec = review.changed_task(*engine_);
  ASSERT_TRUE(spec.ok()) << spec.error().to_string();
  const auto changed = engine_->create_task(spec.value()).value();
  EXPECT_EQ(chosen_by_hand(changed.settings), "1 left out, 0 added");
  EXPECT_EQ(changed.acceptance.enabled_optional_checks, old.acceptance.enabled_optional_checks);
  EXPECT_EQ(changed.sensors, old.sensors);
  EXPECT_EQ(changed.acceptance.thresholds, old.acceptance.thresholds);
  EXPECT_NE(changed.id, old.id);
  EXPECT_EQ(changed.settings["frames"].size() + 1, old.settings["frames"].size());
  EXPECT_EQ(frames(changed.settings), used(changed.settings));
  EXPECT_EQ(changed.settings["selection"]["chosen_by"], "user");
  auto after = tree(engine_->store().root());
  for (const auto& [path, content] : before) {
    if (path.find(old.id) != std::string::npos || path.find(run.id) != std::string::npos || path.find(sweep_) != std::string::npos) {
      EXPECT_EQ(after[path], content) << path;
    }
  }
  EXPECT_EQ(tree(base_ / "sweep"), recording);
  EXPECT_EQ(engine_->store().dataset(sweep_).value().fingerprint.manifest_sha256, hash);

  // Still by hand when it is opened once more and nothing is changed.
  auto again = CaptureSession::open_task(*engine_, changed.id);
  ASSERT_TRUE(again.ok()) << again.error().to_string();
  EXPECT_EQ(again.value()->frame(out).value().reason, "by_hand");
  EXPECT_EQ(again.value()->task_settings()["selection"]["chosen_by"], "user");
}

// Single pictures, seconds apart: nothing shows whether the board moved, which is no reason to refuse them all.
TEST_F(SelectionTest, PicturesFarApartAreNotCalledMoving) {
  const fs::path from = base_ / "sweep" / "mav0" / "cam0", to = base_ / "single" / "mav0" / "cam0";
  fs::create_directories(to / "data");
  std::ifstream in(from / "data.csv");
  std::ofstream csv(to / "data.csv");
  std::string line;
  std::getline(in, line);
  csv << line << "\n";
  for (std::size_t i = 0; std::getline(in, line); ++i) {
    if (i % 12 != 4) continue;  // one picture of each pose, 2 s after the other
    const std::string name = line.substr(line.find(',') + 1);
    fs::copy_file(from / "data" / name, to / "data" / name);
    csv << 1'000'000'000 + static_cast<std::int64_t>(i / 12) * 2'000'000'000 << "," << name << "\n";
  }
  csv.close();
  DatasetImport di;
  di.path = base_ / "single", di.reader = "euroc_asl", di.bindings["cam0"] = "cam0";
  auto d = engine_->import_dataset(di);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  auto s = CaptureSession::open(*engine_, d.value().id, "", target_).value();
  ASSERT_EQ(s->frame_count(), 24u);
  ASSERT_TRUE(s->choose({}).ok());
  EXPECT_GE(s->accepted().size(), 12u);
  for (std::size_t i = 0; i < s->frame_count(); ++i) EXPECT_NE(s->frame(i).value().reason, "moving") << i;
}

TEST_F(SelectionTest, FramesDecideAgainstAnOldList) {
  auto s = CaptureSession::open(*engine_, sweep_, "", target_).value();
  ASSERT_TRUE(s->choose({}).ok());
  auto settings = s->task_settings();
  const std::string gone = settings["frames"][0];
  settings["frames"].erase(0);
  auto r = CaptureSession::open_task(*engine_, task(settings).id);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  auto now = r.value()->task_settings();
  EXPECT_EQ(now["frames"], settings["frames"]);
  EXPECT_EQ(frames(now), used(now));
  EXPECT_EQ(now["selection"]["frames"][gone]["reason"], "by_hand");
  // It is opened with the numbers of its own rule, and a frame that no longer shows the board is counted, not just gone.
  auto strict = settings;
  strict["selection"]["rule"]["min_novelty"] = 0.31;
  r = CaptureSession::open_task(*engine_, task(strict).id);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->lost_on_opening(), 0u);
  EXPECT_EQ(r.value()->task_settings()["selection"]["rule"]["min_novelty"], 0.31);
  strict["selection"]["rule"]["min_corners"] = 55;  // the board has 54
  r = CaptureSession::open_task(*engine_, task(strict).id);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->lost_on_opening(), settings["frames"].size());
  EXPECT_TRUE(r.value()->accepted().empty());
  // A task from before there was a list: its frames are used, nothing is known of the others.
  settings.erase("selection");
  r = CaptureSession::open_task(*engine_, task(settings).id);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  now = r.value()->task_settings();
  EXPECT_EQ(now["frames"], settings["frames"]);
  EXPECT_EQ(now["selection"]["frames"].size(), settings["frames"].size());
  EXPECT_EQ(now["selection"]["rule"]["id"], "not_recorded");
  settings["frames"][0] = "mav0/cam0/data/1.png";
  EXPECT_FALSE(CaptureSession::open_task(*engine_, task(settings).id).ok());
  settings.erase("frames");  // the run picks them: there is no selection to show, which is not "none used"
  EXPECT_FALSE(CaptureSession::open_task(*engine_, task(settings).id).ok());
}

TEST_F(CaptureTest, MissingFrameIsAnError) {
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"cam0"};
  spec.dataset_ids = {dataset_};
  spec.settings = {{"target", target_}, {"frames", {"0000.png", "nope.png"}}};
  auto t = engine_->create_task(spec);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  const auto run = engine_->start_run(t.value().id).value()->wait().value();
  EXPECT_EQ(run.status, model::RunStatus::Failed);
  EXPECT_NE(run.message.find("1 of the task's 2 selected frames"), std::string::npos) << run.message;
}

TEST_F(CaptureTest, CheckerboardSetIsRefused) {
  EXPECT_FALSE(CaptureSession::open(*engine_, dataset_, "", {{"type", "checkerboard_set"}, {"square_size_m", 0.03}}).ok());
}

}  // namespace
}  // namespace mscal::engine
