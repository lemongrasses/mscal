// IMU noise, validator 1.1: white noise and random walk are assessed separately (synthetic evidence).
// A static recording of pure white noise has no +1/2 region: random walk must not be reported as
// reliable, while white noise is; the export and the result viewer say so.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>

#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"

namespace mscal {
namespace {

namespace fs = std::filesystem;
using model::Json;

TEST(ImuNoiseQuality, WhiteNoiseOnlyGivesNoReliableRandomWalk) {
  const fs::path root = fs::temp_directory_path() / ("mscal_imuq_" + new_id("t"));
  fs::create_directories(root / "rec" / "mav0" / "imu0");
  {  // 1 h at 100 Hz, white noise only (gyro 1e-3 rad/s, accel 1e-2 m/s^2 per sample), gravity on z
    std::ofstream f(root / "rec" / "mav0" / "imu0" / "data.csv");
    f << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
    std::mt19937 rng(3);
    std::normal_distribution<double> g(0, 1e-3), a(0, 1e-2);
    for (long long i = 0; i < 360000; ++i) {
      f << 1'000'000'000LL + i * 10'000'000LL << "," << g(rng) << "," << g(rng) << "," << g(rng) << "," << a(rng) << "," << a(rng)
        << "," << 9.80665 + a(rng) << "\n";
    }
  }
  auto e = engine::Engine::create_workspace(root / "ws", "imu quality", model::WorkspaceKind::Project).value();
  const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value();
  engine::DatasetImport di;
  di.path = root / "rec";
  di.reader = "euroc_asl";
  di.bindings = {{"imu0", "imu0"}};
  const auto d = e->import_dataset(di).value();
  engine::TaskSpec spec;
  spec.kind = "imu_noise";
  spec.sensors = {imu.id};
  spec.dataset_ids = {d.id};
  spec.thresholds = {{"duration_s", 3000.0}};  // the task's acceptance setting (a short test recording)
  const auto t = e->create_task(spec).value();
  const auto run = e->start_run(t.id).value()->wait().value();
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  ASSERT_TRUE(run.diagnostics.contains("random_walk"));
  const auto v = e->validate(run.id, model::ValidationMode::Acceptance).value();
  std::string failed;
  for (const auto& c : v.checks) {
    if (c.status != model::CheckStatus::Passed) failed += c.id + "(" + model::to_string(c.status) + " " + c.reason + ") ";
  }
  EXPECT_EQ(v.outcome, model::Outcome::Passed) << failed;  // the outcome reflects white noise
  const Json& q = v.data["quality"];
  EXPECT_TRUE(q["white_noise"]["reliable"].get<bool>()) << q.dump();
  EXPECT_FALSE(q["random_walk"]["reliable"].get<bool>()) << q.dump();
  EXPECT_EQ(q["random_walk"]["assessment"], "not established");
  ASSERT_FALSE(q["random_walk"]["reasons"].empty());
  // The Kalibr export and the result viewer carry the separate assessment.
  ASSERT_TRUE(e->adopt(v.id, "tester").ok());
  engine::ExportOptions opts;
  opts.out_dir = root / "export";
  std::string slot;
  for (const auto& s : e->active_slots(false)) slot = s.slot_key;
  ASSERT_TRUE(e->export_slot(slot, opts).ok());
  const std::string yaml = read_file(opts.out_dir / "imu.yaml").value();
  EXPECT_NE(yaml.find("# random_walk: NOT ESTABLISHED"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("# noise_density (white noise): reliable"), std::string::npos) << yaml;
  const Json doc = Json::parse(read_file(opts.out_dir / "calibration.json").value());
  EXPECT_FALSE(doc["validation"]["quality"]["random_walk"]["reliable"].get<bool>());
  const auto ev = engine::result_evidence(*e, run.id).value();
  bool shown = false;
  for (const auto& [label, value] : ev.summary) shown = shown || (label == "Random walk (K)" && value.find("NOT ESTABLISHED") == 0);
  EXPECT_TRUE(shown);
  e.reset();
  fs::remove_all(root);
}

// KI-11: with every other row unusable all intervals are equal, at half the rate: no jitter, no gap, and white
// noise read sqrt(2) too high passed every check.
TEST(ImuNoiseQuality, EveryOtherRowMissingIsNotAccepted) {
  const fs::path root = fs::temp_directory_path() / ("mscal_imuq2_" + new_id("t"));
  auto e = engine::Engine::create_workspace(root / "ws", "imu loss", model::WorkspaceKind::Project).value();
  const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value();
  double n[2] = {};
  for (const bool damaged : {false, true}) {
    const fs::path rec = root / (damaged ? "damaged" : "complete");
    fs::create_directories(rec / "mav0" / "imu0");
    {
      std::ofstream f(rec / "mav0" / "imu0" / "data.csv");
      f << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
      std::mt19937 rng(3);
      std::normal_distribution<double> g(0, 1e-3), a(0, 1e-2);
      for (long long i = 0; i < 360000; ++i) {
        f << 1'000'000'000LL + i * 10'000'000LL << ",";
        if (damaged && i % 2) f << "nan"; else f << g(rng);
        f << "," << g(rng) << "," << g(rng) << "," << a(rng) << "," << a(rng) << "," << 9.80665 + a(rng) << "\n";
      }
    }
    engine::DatasetImport di;
    di.path = rec;
    di.reader = "euroc_asl";
    di.bindings = {{"imu0", "imu0"}};
    engine::TaskSpec spec;
    spec.kind = "imu_noise";
    spec.sensors = {imu.id};
    spec.dataset_ids = {e->import_dataset(di).value().id};
    spec.thresholds = {{"duration_s", 3000.0}};
    const auto run = e->start_run(e->create_task(spec).value().id).value()->wait().value();
    ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
    n[damaged] = run.result["gyro"]["axes"]["z"]["N"].get<double>();
    const auto v = e->validate(run.id, model::ValidationMode::Acceptance).value();
    EXPECT_EQ(v.outcome, damaged ? model::Outcome::Failed : model::Outcome::Passed);
    for (const auto& c : v.checks) {
      if (c.id != "rate_jitter") continue;
      EXPECT_EQ(c.status, damaged ? model::CheckStatus::Failed : model::CheckStatus::Passed);
      if (damaged) {
        EXPECT_NE(c.reason.find("180000 IMU samples are missing"), std::string::npos) << c.reason;
        EXPECT_NE(c.reason.find("41 % too high"), std::string::npos) << c.reason;
      }
    }
    EXPECT_EQ(v.data["quality"]["white_noise"]["reliable"].get<bool>(), !damaged);
  }
  EXPECT_NEAR(n[1] / n[0], std::sqrt(2.0), 0.03) << "what the check is for";
  e.reset();
  fs::remove_all(root);
}

}  // namespace
}  // namespace mscal
