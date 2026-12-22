// Result viewer evidence (engine::result_evidence) on synthetic runs: each kind brings its own plots and
// hints, the sealed run directory is not touched, and runs without an artifact still open.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <random>

#include <opencv2/imgcodecs.hpp>

#include "lidar_imu_scene.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "pose_scene.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

using model::RunStatus;
using model::ValidationMode;
using Level = QualityHint::Level;

// Name, size and time of every file under a directory.
std::map<std::string, std::pair<std::uintmax_t, fs::file_time_type>> snapshot(const fs::path& dir) {
  std::map<std::string, std::pair<std::uintmax_t, fs::file_time_type>> out;
  for (const auto& e : fs::recursive_directory_iterator(dir)) {
    if (e.is_regular_file()) out[e.path().string()] = {e.file_size(), e.last_write_time()};
  }
  return out;
}

const Plot* plot(const ResultEvidence& ev, const std::string& title_part) {
  for (const auto& p : ev.plots) {
    if (p.title.find(title_part) != std::string::npos) return &p;
  }
  return nullptr;
}

bool hint(const ResultEvidence& ev, Level level, const std::string& part) {
  return std::any_of(ev.hints.begin(), ev.hints.end(),
                     [&](const QualityHint& h) { return h.level == level && h.text.find(part) != std::string::npos; });
}

class EvidenceTest : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_evidence_" + new_id("t"));
    engine_ = Engine::create_workspace(base_ / "ws", "evidence", model::WorkspaceKind::Project).value();
  }
  void TearDown() override {
    engine_.reset();
    if (std::getenv("MSCAL_KEEP_TEST_DIR")) std::printf("kept %s\n", base_.c_str());
    else fs::remove_all(base_);
  }
  std::string import(const fs::path& path, const std::string& reader, const std::map<std::string, std::string>& bind) {
    DatasetImport imp;
    imp.path = path;
    imp.reader = reader;
    imp.bindings = bind;
    auto d = engine_->import_dataset(imp);
    EXPECT_TRUE(d.ok()) << (d.ok() ? "" : d.error().to_string());
    return d.ok() ? d.value().id : "";
  }
  model::Run run(const TaskSpec& spec) {
    auto t = engine_->create_task(spec);
    EXPECT_TRUE(t.ok()) << (t.ok() ? "" : t.error().to_string());
    return engine_->start_run(t.value().id).value()->wait().value();
  }

  fs::path base_;
  std::unique_ptr<Engine> engine_;
};

// A rotation-only result holds no position (null): it opens and says so. It ended the program before.
TEST_F(EvidenceTest, ARotationOnlyResultOpens) {
  auto r = testing::pose_run("camera_imu_rotation");
  r.id = new_id("run");
  r.diagnostics = {{"segments", {{"rotation_diff_deg", 0.1}, {"timeshift_diff_ms", 0.2}}}};
  ASSERT_TRUE(engine_->store().begin_run(r).ok());
  const auto sealed = engine_->store().seal_run(r);
  ASSERT_TRUE(sealed.ok()) << sealed.error().to_string();
  const auto ev = result_evidence(*engine_, r.id);
  ASSERT_TRUE(ev.ok()) << ev.error().to_string();
  const auto& rows = ev.value().summary;
  const auto t = std::find_if(rows.begin(), rows.end(), [](const auto& x) { return x.first == "Translation"; });
  ASSERT_NE(t, rows.end());
  EXPECT_EQ(t->second, "not estimated");
  for (const auto& table : ev.value().tables) {
    for (const auto& row : table.rows) EXPECT_NE(row.front(), "translation");
  }
  ASSERT_TRUE(ev.value().pose.has_value());
  EXPECT_FALSE(ev.value().pose->has_position);
}

TEST_F(EvidenceTest, CameraIntrinsicsResidualsViewsAndHints) {
  const fs::path images = base_ / "board";
  fs::create_directories(images);
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  auto poses = testing::random_poses(30, 8 * 0.03, 5 * 0.03, 21);
  testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char name[32];
    std::snprintf(name, sizeof(name), "%04zu.png", i);
    cv::imwrite((images / name).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  ASSERT_TRUE(engine_->add_sensor("cam0", model::SensorRole::Camera).ok());
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"cam0"};
  spec.dataset_ids = {import(images, "image_folder", {{"images", "cam0"}})};
  spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  spec.settings["max_detect_frames"] = 0;
  const auto r = run(spec);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  ASSERT_TRUE(engine_->validate(r.id, ValidationMode::Acceptance).ok());

  const auto before = snapshot(engine_->store().run_dir(r.id));
  auto ev_r = result_evidence(*engine_, r.id);
  ASSERT_TRUE(ev_r.ok()) << ev_r.error().to_string();
  const auto& ev = ev_r.value();
  EXPECT_EQ(snapshot(engine_->store().run_dir(r.id)), before);  // nothing written into the sealed run

  EXPECT_EQ(ev.validation_outcome, "passed");
  EXPECT_TRUE(ev.caution.empty());
  ASSERT_FALSE(ev.summary.empty());
  EXPECT_EQ(ev.summary[1].first, "fx, fy");
  const auto* res = plot(ev, "Reprojection residuals");
  const auto* per_view = plot(ev, "Error per view");
  const auto* where = plot(ev, "Where the corners are");
  const auto* radial = plot(ev, "distance from the image centre");
  ASSERT_TRUE(res && per_view && where && radial);
  EXPECT_TRUE(res->equal_aspect);
  EXPECT_TRUE(where->has_frame && where->y_down);
  EXPECT_DOUBLE_EQ(where->frame[2], 640);
  // One residual per calibration corner; one view overlay per calibration and held-out view, worst first.
  const auto calib = static_cast<std::size_t>(r.diagnostics["views_calibration"].get<int>());
  const auto holdout = static_cast<std::size_t>(r.diagnostics["views_holdout"].get<int>());
  ASSERT_EQ(ev.views.size(), calib + holdout);
  std::size_t corners = 0;
  for (const auto& v : ev.views) corners += v.holdout ? 0 : v.detected.size();
  EXPECT_EQ(res->series[0].x.size(), corners);
  EXPECT_TRUE(std::is_sorted(ev.views.begin(), ev.views.end(),
                             [](const ViewOverlay& a, const ViewOverlay& b) { return a.rms_px > b.rms_px; }));
  EXPECT_TRUE(fs::exists(ev.views.front().image_path));
  EXPECT_EQ(ev.views.front().detected.size(), ev.views.front().reprojected.size());
  // Rendered, distortion-free images: a small error is reported as good (synthetic evidence).
  EXPECT_LT(ev.views.back().rms_px, 0.5);
  EXPECT_TRUE(hint(ev, Level::Good, "Reprojection RMS")) << ev.hints.size();
  EXPECT_EQ(ev.hints.back().level, Level::Good);  // problems first, good news last
}

TEST_F(EvidenceTest, ImuNoiseAllanCurvesAndShortRecordingHint) {
  // 15 min of a static IMU at 200 Hz: white noise only (the acceptance check needs 2 h).
  const fs::path m = base_ / "imu" / "mav0" / "imu0";
  fs::create_directories(m);
  std::ofstream csv(m / "data.csv");
  csv << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
         "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
  std::mt19937 rng(3);
  std::normal_distribution<double> g(0, 0.01), a(0, 0.05);
  for (int i = 0; i < 200 * 900; ++i) {
    csv << 1000000000LL + i * 5000000LL << "," << g(rng) << "," << g(rng) << "," << g(rng) << "," << a(rng) << "," << a(rng)
        << "," << 9.81 + a(rng) << "\n";
  }
  csv.close();
  ASSERT_TRUE(engine_->add_sensor("imu0", model::SensorRole::Imu).ok());
  TaskSpec spec;
  spec.kind = "imu_noise";
  spec.sensors = {"imu0"};
  spec.dataset_ids = {import(base_ / "imu", "euroc_asl", {{"imu0", "imu0"}})};
  const auto r = run(spec);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  ASSERT_TRUE(engine_->validate(r.id, ValidationMode::Acceptance).ok());
  const auto ev = result_evidence(*engine_, r.id).value();
  ASSERT_EQ(ev.tables.size(), 1u);
  EXPECT_EQ(ev.tables[0].rows.size(), 6u);
  const auto* gyro = plot(ev, "Gyroscope Allan");
  ASSERT_NE(gyro, nullptr);
  EXPECT_TRUE(gyro->log_x && gyro->log_y);
  EXPECT_TRUE(std::any_of(gyro->series.begin(), gyro->series.end(), [](const PlotSeries& s) { return s.dashed; }));
  EXPECT_NE(plot(ev, "Accelerometer Allan"), nullptr);
  // The failed duration check, with measured value, limit and the advice for IMU noise; not repeated as a hint.
  ASSERT_FALSE(ev.failed_checks.empty());
  const auto dur = std::find_if(ev.failed_checks.begin(), ev.failed_checks.end(),
                                [](const FailedCheck& f) { return f.title == "Recording duration"; });
  ASSERT_NE(dur, ev.failed_checks.end());
  EXPECT_EQ(dur->value, "900 s");
  EXPECT_EQ(dur->limit, ">= 7.2e+03 s");
  EXPECT_NE(dur->advice.find("record 2 h or more"), std::string::npos);
  EXPECT_EQ(dur->check_class, "required");
  EXPECT_FALSE(hint(ev, Level::Problem, "min; the Allan"));
  EXPECT_EQ(ev.state, "Validation failed");
}

TEST_F(EvidenceTest, LidarImuTrajectoryCorrelationAndCaution) {
  testing::LidarImuScene scene;
  scene.duration_s = 8;
  scene.write(base_ / "seq", 5);
  ASSERT_TRUE(engine_->add_sensor("lidar", model::SensorRole::Lidar).ok());
  ASSERT_TRUE(engine_->add_sensor("imu", model::SensorRole::Imu).ok());
  TaskSpec spec;
  spec.kind = "lidar_imu";
  spec.sensors = {"lidar", "imu"};
  spec.dataset_ids = {import(base_ / "seq", "euroc_asl", {{"lidar0", "lidar"}, {"imu0", "imu"}})};
  const auto r = run(spec);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  const auto ev = result_evidence(*engine_, r.id).value();
  EXPECT_NE(ev.caution.find("not formally accepted"), std::string::npos);
  EXPECT_NE(plot(ev, "LiDAR trajectory"), nullptr);
  EXPECT_NE(plot(ev, "Rate correlation"), nullptr);
  const auto* rate = plot(ev, "Rotation rate per axis");
  ASSERT_NE(rate, nullptr);
  EXPECT_EQ(rate->series[0].y.size(), 3u);
  EXPECT_TRUE(hint(ev, Level::Info, "Not validated yet"));
}

// A skipped check shows why it was skipped, not the advice for one that was measured and failed: "record more"
// would be wrong where the answer is to run the task again (KI-11).
TEST_F(EvidenceTest, ASkippedCheckShowsItsReason) {
  testing::LidarImuScene scene;
  scene.duration_s = 8;
  scene.write(base_ / "seq", 5);
  ASSERT_TRUE(engine_->add_sensor("lidar", model::SensorRole::Lidar).ok());
  ASSERT_TRUE(engine_->add_sensor("imu", model::SensorRole::Imu).ok());
  TaskSpec spec;
  spec.kind = "lidar_imu";
  spec.sensors = {"lidar", "imu"};
  spec.dataset_ids = {import(base_ / "seq", "euroc_asl", {{"lidar0", "lidar"}, {"imu0", "imu"}})};
  auto r = run(spec);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  ASSERT_TRUE(r.diagnostics.contains("imu_support"));
  // The same run as a version before the check would have recorded it.
  r.id = new_id("run");
  r.algorithm_version = "1.2.0";
  r.diagnostics.erase("imu_support");
  r.artifacts.clear();
  ASSERT_TRUE(engine_->store().begin_run(r).ok());
  const auto sealed = engine_->store().seal_run(r);
  ASSERT_TRUE(sealed.ok()) << sealed.error().to_string();
  const auto v = engine_->validate(r.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  const auto ev = result_evidence(*engine_, r.id).value();
  const auto f = std::find_if(ev.failed_checks.begin(), ev.failed_checks.end(),
                              [](const FailedCheck& c) { return c.title.find("without a gap") != std::string::npos; });
  ASSERT_NE(f, ev.failed_checks.end());
  EXPECT_EQ(f->status, "skipped");
  EXPECT_NE(f->advice.find("run the task again"), std::string::npos) << f->advice;
}

TEST_F(EvidenceTest, RunWithoutArtifactsStillOpens) {
  auto& st = engine_->store();
  model::Run r;
  r.id = new_id("run");
  r.kind = "camera_imu";
  r.sensors = {"snr_x", "snr_y"};
  r.status = RunStatus::Succeeded;
  r.result = {{"timeshift_cam_imu_s", 0.001}};
  ASSERT_TRUE(st.begin_run(r).ok());
  ASSERT_TRUE(st.seal_run(r).ok());
  auto ev = result_evidence(*engine_, r.id);
  ASSERT_TRUE(ev.ok()) << ev.error().to_string();
  EXPECT_TRUE(ev.value().plots.empty());
  ASSERT_FALSE(ev.value().missing.empty());
  EXPECT_NE(ev.value().missing[0].find("timeshift_correlation.csv"), std::string::npos);
  EXPECT_FALSE(result_evidence(*engine_, "run_unknown").ok());
}

// A check that can decide a result must not fail without a word on what to do. The simple page makes the two calibrations
// of the second list.
TEST_F(EvidenceTest, EveryDecidingCheckHasAdvice) {
  std::size_t checked = 0;
  for (const auto& algo : engine_->registry().algorithms()) {
    const auto info = algo->info();
    for (const auto& c : info.checks) {
      if (c.check_class == model::CheckClass::Advisory) continue;
      if (c.id == "intrinsics_area_of_use") continue;  // its reason says what to do
      const auto a = check_advice(info.kind, c.id);
      EXPECT_FALSE(a.full.empty()) << info.id << " " << c.id;
      if (info.kind == "camera_intrinsics" || info.kind == "camera_imu") EXPECT_FALSE(a.brief.empty()) << info.id << " " << c.id;
      ++checked;
    }
  }
  EXPECT_GT(checked, 30u);
  EXPECT_TRUE(check_advice("camera_intrinsics", "no_such_check").full.empty());
}

}  // namespace
}  // namespace mscal::engine
