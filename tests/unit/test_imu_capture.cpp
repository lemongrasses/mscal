// IMU noise capture session (engine::ImuCaptureSession): segments at rest, the duration check threshold
// from the task, task settings over the longest still segment, a run over it. Synthetic IMU (still,
// moving, still); TUM-VI static recording with MSCAL_DATASETS.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/imu_capture.hpp"

namespace mscal::engine {
namespace {

class ImuCapture : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_imu_capture_" + new_id("t"));
    // 100 Hz: 300 s still, 20 s rotating and shaking, 700 s still.
    const fs::path m = root_ / "imu" / "mav0" / "imu0";
    fs::create_directories(m);
    std::ofstream f(m / "data.csv");
    f << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
         "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
    std::mt19937 rng(5);
    std::normal_distribution<double> gn(0, 0.002), an(0, 0.01);
    for (int k = 0; k < 102000; ++k) {
      const double t = k * 0.01;
      const bool moving = t >= 300 && t < 320;
      const double w = moving ? 1.2 * std::sin(2 * M_PI * 0.7 * t) : 0.0;
      const double a = moving ? 2.0 * std::sin(2 * M_PI * 1.3 * t) : 0.0;
      f << 1000000000LL + static_cast<long long>(k) * 10000000LL << "," << w + gn(rng) << "," << gn(rng) << "," << 0.5 * w + gn(rng)
        << "," << a + an(rng) << "," << an(rng) << "," << 9.81 + an(rng) << "\n";
    }
    f.close();
    engine_ = Engine::create_workspace(root_ / "ws", "imu capture", model::WorkspaceKind::Project).value();
    imu_ = engine_->add_sensor("imu0", model::SensorRole::Imu).value().id;
    DatasetImport imp;
    imp.path = root_ / "imu";
    imp.reader = "euroc_asl";
    imp.bindings["imu0"] = imu_;
    dataset_ = engine_->import_dataset(imp).value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(root_);
  }
  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::string imu_, dataset_;
};

TEST_F(ImuCapture, FindsTheLongestSegmentAtRestAndUsesTheTaskThreshold) {
  auto s = ImuCaptureSession::open(*engine_, dataset_, "");
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  auto& session = *s.value();
  EXPECT_EQ(session.stream(), "imu0");
  EXPECT_NEAR(session.length_s(), 1019.99, 0.05);
  auto st = session.status();
  EXPECT_NEAR(st.rate_hz, 100.0, 0.1);
  EXPECT_NEAR(st.gravity_m_s2, 9.81, 0.01);
  EXPECT_NEAR(st.longest_still_s, 699, 2.0);
  EXPECT_NEAR(st.longest_start_s, 320, 1.5);
  EXPECT_NEAR(st.still_s, 1000, 3.0);  // the 20 s of motion are excluded
  EXPECT_DOUBLE_EQ(st.required_s, 7200);  // the default duration check
  EXPECT_FALSE(st.enough);
  EXPECT_NE(st.hints[0].find("keep the IMU still and record longer"), std::string::npos) << st.hints[0];
  // Replay: halfway through, only the first still segment is known.
  const auto half = session.status(310);
  EXPECT_NEAR(half.longest_still_s, 300, 1.5);
  EXPECT_LT(half.still_s, 301);

  // A task whose acceptance settings ask for 600 s: the 700 s segment is enough; calibrate over it.
  TaskSpec spec;
  spec.kind = "imu_noise";
  spec.sensors = {imu_};
  spec.dataset_ids = {dataset_};
  spec.thresholds = {{"duration_s", 600.0}};
  auto task = engine_->create_task(spec).value();
  auto s2 = ImuCaptureSession::open(*engine_, dataset_, "", &task);
  ASSERT_TRUE(s2.ok());
  st = s2.value()->status();
  EXPECT_DOUBLE_EQ(st.required_s, 600);
  EXPECT_TRUE(st.enough);
  const auto settings = s2.value()->task_settings();
  EXPECT_EQ(settings["stream"], "imu0");
  EXPECT_NEAR(settings["start_s"].get<double>(), 320, 1.5);
  EXPECT_NEAR(settings["end_s"].get<double>(), 1019, 1.5);
  ASSERT_TRUE(engine_->update_task_settings(task.id, settings).ok());
  const auto run = engine_->start_run(task.id).value()->wait().value();
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  EXPECT_NEAR(run.result["data"]["duration_s"].get<double>(), 699, 2.0);  // only the segment at rest was analysed
}

// KI-11: a segment with missing samples is not one to calibrate over, a pause longer than a read (600 s) does not
// end the recording, and the review says what was lost.
TEST_F(ImuCapture, MissingSamplesBreakTheSegmentAtRest) {
  const fs::path m = root_ / "lossy" / "mav0" / "imu0";
  fs::create_directories(m);
  {  // 50 Hz at rest: 0-400 s with a bad row at 100 s and 3 s missing from 250 s, nothing until 1700 s, then 200 s
    std::ofstream f(m / "data.csv");
    f << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
    std::mt19937 rng(8);
    std::normal_distribution<double> gn(0, 0.002), an(0, 0.01);
    for (int k = 0; k < 95000; ++k) {
      const double t = k * 0.02;
      if ((t >= 250 && t < 253) || (t >= 400 && t < 1700)) continue;
      f << 1000000000LL + static_cast<long long>(k) * 20000000LL << ",";
      if (k == 5000) f << "nan"; else f << gn(rng);
      f << "," << gn(rng) << "," << gn(rng) << "," << an(rng) << "," << an(rng) << "," << 9.81 + an(rng) << "\n";
    }
  }
  DatasetImport imp;
  imp.path = root_ / "lossy";
  imp.reader = "euroc_asl";
  imp.bindings["imu0"] = imu_;
  const auto d = engine_->import_dataset(imp).value();
  auto s = ImuCaptureSession::open(*engine_, d.id, "");
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  EXPECT_NEAR(s.value()->length_s(), 1899.98, 0.05);
  const auto st = s.value()->status();
  EXPECT_NEAR(st.longest_still_s, 200, 2);
  EXPECT_NEAR(st.longest_start_s, 1700, 2);
  EXPECT_GT(st.lossy_s, 0);
  std::string all;
  for (const auto& h : st.hints) all += h + "\n";
  EXPECT_NE(all.find("1 IMU rows hold no usable sample"), std::string::npos) << all;
  EXPECT_NE(all.find("2 IMU gaps over 50 ms, the longest 1300"), std::string::npos) << all;
  EXPECT_EQ(all.find("Motion or vibration"), std::string::npos) << all;
  const auto early = s.value()->status(240);
  EXPECT_NEAR(early.longest_still_s, 139, 2);  // after the bad row
  EXPECT_NEAR(early.longest_start_s, 101, 1.5);
}

// At rest for 300 s with the computer held up for 0.2 s every 10 s: whole by the IMU's own clock, broken by the receive
// times alone. Where samples are really lost, the segment ends with either.
TEST_F(ImuCapture, LateSamplesDoNotBreakTheSegmentAtRest) {
  for (const auto& [own_clock, lost] : {std::pair{true, false}, {false, false}, {true, true}}) {
    SCOPED_TRACE(std::string(own_clock ? "own clock" : "receive times") + (lost ? ", lost" : ""));
    const std::string name = std::string("late") + (own_clock ? "1" : "0") + (lost ? "1" : "0");
    const fs::path m = root_ / name / "mav0" / "imu0";
    fs::create_directories(m);
    {
      std::ofstream f(m / "data.csv"), d(m / "device_stamps.csv");
      f << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
      d << "#written [ns],device [ns],host steady [ns]\n";
      std::mt19937 rng(8);
      std::normal_distribution<double> gn(0, 0.002), an(0, 0.01);
      for (int k = 0; k < 15000; ++k) {
        const long long own = 1000000000LL + k * 20000000LL;
        if (lost && k >= 5000 && k < 5100) continue;  // 2 s from 100 s
        const int phase = k % 500;                    // held up for 0.2 s, then caught up over the next second
        const long long late = phase >= 100 ? std::max(0LL, 200000000LL - (phase - 100) * 4000000LL) : 0;
        f << own + late << "," << gn(rng) << "," << gn(rng) << "," << gn(rng) << "," << an(rng) << "," << an(rng) << "," << 9.81 + an(rng) << "\n";
        d << own + late << "," << own - 777000000LL << "," << own + late << "\n";
      }
    }
    if (!own_clock) fs::remove(m / "device_stamps.csv");
    DatasetImport imp;
    imp.path = root_ / name;
    imp.reader = "euroc_asl";
    imp.bindings["imu0"] = imu_;
    const auto s = ImuCaptureSession::open(*engine_, engine_->import_dataset(imp).value().id, "");
    ASSERT_TRUE(s.ok()) << s.error().to_string();
    const auto st = s.value()->status();
    if (own_clock) EXPECT_NEAR(st.longest_still_s, lost ? 198 : 300, 3);
    else EXPECT_LT(st.longest_still_s, 30);
  }
}

TEST(ImuCaptureDataset, TumViStaticRecordingIsLongEnough) {
  const char* root = std::getenv("MSCAL_DATASETS");
  const fs::path npy = fs::path(root ? root : "") / "tum_vi" / "raw" / "imu_static" / "dataset-calib-imu-static2.npy";
  if (!root || !fs::exists(npy)) GTEST_SKIP() << "TUM-VI imu-static2";
  const fs::path ws = fs::temp_directory_path() / ("mscal_imu_capture_tum_" + new_id("t"));
  auto e = Engine::create_workspace(ws, "tum", model::WorkspaceKind::Project).value();
  const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
  DatasetImport imp;
  imp.path = npy;
  imp.reader = "tum_vi_npy";
  imp.bindings["imu"] = imu;
  const auto d = e->import_dataset(imp).value();
  auto s = ImuCaptureSession::open(*e, d.id, "");
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  const auto st = s.value()->status();
  std::printf("TUM-VI imu-static2: %.0f s, at rest %.0f s, longest %.0f s (%.0f-%.0f), %.1f Hz, |a| %.3f\n", st.length_s, st.still_s,
              st.longest_still_s, st.longest_start_s, st.longest_end_s, st.rate_hz, st.gravity_m_s2);
  EXPECT_TRUE(st.enough);  // dataset run: the recording made for Allan variance
  EXPECT_GT(st.length_s, 7200);
  // The raw TUM-VI accelerometer reads about 10.6 m/s^2 at rest (uncalibrated scale): reported, not hidden.
  EXPECT_NEAR(st.gravity_m_s2, 9.81, 1.0);
  e.reset();
  fs::remove_all(ws);
}

}  // namespace
}  // namespace mscal::engine
