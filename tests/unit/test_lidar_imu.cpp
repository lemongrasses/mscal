// LiDAR-IMU on a synthetic recording with a known answer (synthetic evidence): odometry against the
// true LiDAR motion, then the full algorithm through the engine (import, run, validate), and a
// recording rotated about one axis only, which must not pass.

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>

#include "camera_imu/rotation_offset.hpp"
#include "lidar_imu/gyro_check.hpp"
#include "lidar_imu/lidar_imu.hpp"
#include "lidar_imu/lidar_odometry.hpp"
#include "lidar_imu_scene.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/lidar_imu_capture.hpp"

namespace mscal {
namespace {

namespace fs = std::filesystem;
using algorithms::lidar_imu::OdometryMap;
using algorithms::lidar_imu::OdometryParams;
using algorithms::lidar_imu::refine_odometry;
using algorithms::lidar_imu::run_odometry;
using algorithms::lidar_imu::Scan;

double angle_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
  return std::acos(std::clamp((cv::trace(a.t() * b) - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / CV_PI;
}

cv::Matx33d mat(const model::Json& j) {
  cv::Matx33d R;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) R(r, c) = j[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)].get<double>();
  }
  return R;
}

class LidarImu : public ::testing::Test {
 protected:
  void SetUp() override { base_ = fs::temp_directory_path() / ("mscal_li_" + new_id("t")); }
  void TearDown() override {
    if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(base_);
  }
  fs::path base_;
};

// Odometry against the true LiDAR motion, without and with de-skew; `rotation_speed` scales the
// angular rates (1: peaks ~45 deg/s; 3: ~140 deg/s with ~6.6 rad/s^2).
void odometry_case(const fs::path& dir, double rotation_speed) {
  testing::LidarImuScene scene;
  scene.duration_s = 6;
  scene.rotation_speed = rotation_speed;
  scene.write(dir, 3);
  auto r = data::open_reader("auto", dir);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  const auto frames = r.value()->cloud_frames("lidar0").value();
  std::vector<double> t;
  for (const auto& f : frames) t.push_back(static_cast<double>(f.timestamp_ns - frames.front().timestamp_ns) * 1e-9);
  const auto load = [&](std::size_t k) {
    Scan s;
    auto c = data::read_cloud(frames[k].path).value();
    for (const auto& p : c.points) s.points.emplace_back(p[0], p[1], p[2]);
    s.time_s = c.time_s;
    return s;
  };
  // Both ways, without and with de-skew; and the map of the surroundings with a reach that is much shorter than the path, in metres and in scans, so that scans leave it.
  struct Way {
    const char* name;
    OdometryMap map;
    bool deskew;
    double reach_m;
    std::size_t reach_scans = 1500;
  };
  for (const auto& [name, map, deskew, reach, reach_scans] : {Way{"last scans, no de-skew", OdometryMap::LastScans, false, 100}, Way{"last scans", OdometryMap::LastScans, true, 100},
                                                 Way{"surroundings, no de-skew", OdometryMap::Surroundings, false, 100},
                                                 Way{"surroundings", OdometryMap::Surroundings, true, 100}, Way{"surroundings, 1 m", OdometryMap::Surroundings, true, 1},
                                                 Way{"surroundings, 15 scans", OdometryMap::Surroundings, true, 100, 15}}) {
    SCOPED_TRACE(name);
    OdometryParams p;
    p.map = map, p.deskew = deskew, p.map_reach_m = reach, p.map_reach_scans = reach_scans;
    if (const char* v = std::getenv("MSCAL_LI_VOXEL")) p.source_voxel_m = std::atof(v);
    if (const char* v = std::getenv("MSCAL_LI_CELL")) p.cell_m = std::atof(v);
    if (const char* v = std::getenv("MSCAL_LI_PASSES")) p.passes = std::atoi(v);
    if (const char* v = std::getenv("MSCAL_LI_MAP")) p.map_scans = std::atoi(v);
    auto poses = run_odometry(t, load, p);
    if (deskew && map == OdometryMap::LastScans && std::getenv("MSCAL_LI_ORACLE")) {  // diagnostic: refinement from the true trajectory
      std::vector<algorithms::lidar_imu::ScanPose> truth(frames.size());
      for (std::size_t k = 0; k < frames.size(); ++k) {
        cv::Matx33d R;
        cv::Vec3d pw;
        scene.pose(0.2 + k / scene.lidar_rate + scene.shift_s, &R, &pw);
        truth[k].t = t[k];
        truth[k].R_wl = R * scene.R_il;
        truth[k].p_wl = R * scene.t_il + pw;
      }
      poses = refine_odometry(t, load, p, truth, std::atoi(std::getenv("MSCAL_LI_ORACLE")));
    }
    ASSERT_EQ(poses.size(), frames.size());
    std::vector<double> rot_err, pos_err;
    double len = 0, len_true = 0;
    std::size_t failed = 0;
    for (std::size_t k = 1; k < poses.size(); ++k) {
      failed += poses[k].pair_ok ? 0 : 1;
      cv::Matx33d Ra, Rb;
      cv::Vec3d pa, pb;
      // The first scan is stamped at scene time 0.2 on the LiDAR clock; true time adds the shift. A pose says its own time.
      scene.pose(0.2 + poses[k - 1].t + scene.shift_s, &Ra, &pa);
      scene.pose(0.2 + poses[k].t + scene.shift_s, &Rb, &pb);
      EXPECT_LT(cv::norm(poses[k].R_wl.t() * poses[k].R_wl - cv::Matx33d::eye()), 1e-6);
      const cv::Matx33d Rla = Ra * scene.R_il, Rlb = Rb * scene.R_il;
      const cv::Vec3d la = Ra * scene.t_il + pa, lb = Rb * scene.t_il + pb;
      const cv::Matx33d rel_true = Rla.t() * Rlb;
      const cv::Vec3d trans_true = Rla.t() * (lb - la);
      const cv::Matx33d rel = poses[k - 1].R_wl.t() * poses[k].R_wl;
      const cv::Vec3d trans = poses[k - 1].R_wl.t() * (poses[k].p_wl - poses[k - 1].p_wl);
      rot_err.push_back(angle_deg(rel, rel_true));
      pos_err.push_back(cv::norm(trans - trans_true));
      len += cv::norm(trans), len_true += cv::norm(trans_true);
      if (deskew && (rot_err.back() > 0.2 || pos_err.back() > 0.01)) {
        std::printf("  pair %zu: rot %.3f deg, trans %.1f mm, rms %.4f, matched %.2f\n", k, rot_err.back(), pos_err.back() * 1e3,
                    poses[k].rms_m, poses[k].matched);
      }
    }
    std::sort(rot_err.begin(), rot_err.end());
    std::sort(pos_err.begin(), pos_err.end());
    std::printf("%s: %zu pairs, %zu failed; relative rotation error median %.4f max %.4f deg, translation median %.2f max %.2f mm,"
                " path length ratio %.4f\n",
                name, poses.size() - 1, failed, rot_err[rot_err.size() / 2], rot_err.back(), pos_err[pos_err.size() / 2] * 1e3,
                pos_err.back() * 1e3, len / len_true);
    EXPECT_EQ(failed, 0u);
    // Regression guards (16 beams x 512 columns, 1 cm range noise).
    if (deskew && rotation_speed >= 3) {
      // Observed 2026-10-23: 0.24 deg / 6.8 mm median, 1.27 deg / 24.8 mm max, path 1.018 (before
      // four de-skew iterations per scan in the forward pass: 4.4 deg / 123 mm max, path 1.145).
      EXPECT_LT(rot_err.back(), 2.5);
      EXPECT_LT(pos_err.back(), 0.06);
      EXPECT_NEAR(len / len_true, 1.0, 0.05);
    } else if (deskew) {
      // Observed 2026-10-22/23: 0.04 deg / 2.0 mm median, 0.29 deg / 6.8 mm max; without de-skew
      // 0.34 deg / 6.1 mm median.
      EXPECT_LT(rot_err[rot_err.size() / 2], 0.12);
      EXPECT_LT(rot_err.back(), 0.5);
      EXPECT_LT(pos_err[pos_err.size() / 2], 0.005);
      EXPECT_NEAR(len / len_true, 1.0, 0.02);
    }
  }
}

TEST_F(LidarImu, OdometryFollowsTheTrueMotion) {
  const char* v = std::getenv("MSCAL_LI_ROTSPEED");
  odometry_case(base_ / "seq", v ? std::atof(v) : 1.0);
}

TEST_F(LidarImu, OdometryUnderFastRotation) { odometry_case(base_ / "seq_fast", 3.0); }

// Diagnostic: the time shift from rates of the true LiDAR poses vs from odometry poses (same gyro).
TEST_F(LidarImu, TimeShiftFromTrueAndOdometryPoses) {
  testing::LidarImuScene scene;
  scene.duration_s = 16;
  scene.write(base_ / "seq", 7);
  auto r = data::open_reader("auto", base_ / "seq");
  ASSERT_TRUE(r.ok());
  const auto frames = r.value()->cloud_frames("lidar0").value();
  auto g = r.value()->read_imu("imu0", {-1, 0, 1, 2}).value();
  std::vector<double> gt;
  std::vector<cv::Vec3d> gw;
  for (std::size_t i = 0; i < g.count; ++i) gt.push_back(g.columns[0][i]), gw.push_back({g.columns[1][i], g.columns[2][i], g.columns[3][i]});
  const algorithms::camera_imu::GyroSeries gyro(gt, gw);
  std::vector<double> t;
  std::vector<cv::Matx33d> R_true;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    t.push_back(static_cast<double>(frames[k].timestamp_ns - g.origin_ns) * 1e-9);
    cv::Matx33d R;
    cv::Vec3d p;
    scene.pose(0.2 + k / scene.lidar_rate + scene.shift_s, &R, &p);
    R_true.push_back((R * scene.R_il).t());
  }
  const auto load = [&](std::size_t k) {
    Scan s;
    auto c = data::read_cloud(frames[k].path).value();
    for (const auto& p : c.points) s.points.emplace_back(p[0], p[1], p[2]);
    s.time_s = c.time_s;
    return s;
  };
  const auto poses = run_odometry(t, load, OdometryParams{});
  std::vector<double> t_odo;
  std::vector<cv::Matx33d> R_odo;
  for (const auto& p : poses) t_odo.push_back(p.t), R_odo.push_back(p.R_wl.t());
  for (const auto& [name, ts, Rs] : {std::make_tuple("true poses", t, R_true), std::make_tuple("odometry", t_odo, R_odo)}) {
    const auto rates = algorithms::camera_imu::camera_rates(ts, Rs, 1e9);
    const auto sh = algorithms::camera_imu::estimate_shift(rates, gyro, 0.1);
    const auto rot = algorithms::camera_imu::estimate_rotation(rates, gyro, sh.shift_s);
    std::printf("%-10s shift %.3f ms (true %.1f), peak %.5f, rotation error %.4f deg, residual %.4f rad/s\n", name, sh.shift_s * 1e3,
                scene.shift_s * 1e3, sh.peak, angle_deg(rot.R_cam_imu, scene.R_il.t()), rot.residual_rms);
    const auto ref = algorithms::camera_imu::refine_shift(rates, gyro, sh.shift_s, rot);
    std::printf("%-10s refined shift %.3f ms, rotation error %.4f deg, residual %.4f rad/s\n", name, ref.shift_s * 1e3,
                angle_deg(ref.rotation.R_cam_imu, scene.R_il.t()), ref.rotation.residual_rms);
    if (std::string(name) == "true poses") {  // the estimator itself: exact poses give the true shift
      EXPECT_NEAR(ref.shift_s, scene.shift_s, 0.0002);
      EXPECT_LT(angle_deg(ref.rotation.R_cam_imu, scene.R_il.t()), 0.03);
    }
  }
}

// The odometry reads every scan once in each of its passes: the share done counts them all. The algorithm is run directly,
// because the engine does not pass a share outside 0..1 on. (Named after the odometry tests: not in the quick tier either.)
// The rotations of the path stay rotations over all the passes that the setting allows (KI-55). Without the correction in refine_pass,
// rounding grows by about twice the number of scans in every pass. A room of six walls, 10 scans a second without times within them.
TEST_F(LidarImu, RotationsStayRotationsOverManyPasses) {
  constexpr std::size_t kScans = 150;
  std::vector<double> t;
  for (std::size_t k = 0; k < kScans; ++k) t.push_back(0.1 * static_cast<double>(k));
  const auto turn = [&](std::size_t k) { return algorithms::lidar_imu::exp_so3(cv::Vec3d(0.2 * std::sin(0.9 * t[k]), 0.15 * std::sin(1.3 * t[k]), 0.4 * std::sin(0.7 * t[k]))); };
  const auto load = [&](std::size_t k) {
    cv::RNG rng(1000 + k);
    Scan s;
    for (int i = 0; i < 3000; ++i) {
      cv::Vec3d p(rng.uniform(-3.0, 3.0), rng.uniform(-2.5, 2.5), rng.uniform(-1.5, 1.5));
      const int axis = i % 3;
      p[axis] = (i % 2 ? 1 : -1) * (axis == 0 ? 3.0 : axis == 1 ? 2.5 : 1.5);
      s.points.push_back(turn(k).t() * p);
    }
    return s;
  };
  for (const auto map : {OdometryMap::LastScans, OdometryMap::Surroundings}) {
    OdometryParams p;
    p.map = map;
    p.passes = 5;  // the most that odometry_passes allows
    p.source_voxel_m = 0.5;
    const auto poses = run_odometry(t, load, p);
    ASSERT_EQ(poses.size(), kScans);
    double off = 0;
    for (const auto& q : poses) off = std::max(off, cv::norm(q.R_wl.t() * q.R_wl - cv::Matx33d::eye()));
    std::printf("%s, %zu scans: |R'R - 1| at most %.2g; last pose %.3f deg off\n", map == OdometryMap::LastScans ? "last scans, 5 passes" : "surroundings", kScans, off,
                angle_deg(poses.front().R_wl.t() * poses.back().R_wl, turn(0).t() * turn(kScans - 1)));
    EXPECT_LT(off, 1e-12);
  }
}

TEST_F(LidarImu, OdometryProgressCountsEveryPass) {
  testing::LidarImuScene scene;
  scene.duration_s = 4;  // 35 scans, too few for a result: how far it is said to be is known by then
  scene.write(base_ / "seq", 3);
  model::Run run;
  run.sensors = {"ouster", "imu"};
  algorithms::ResolvedDataset ds;
  ds.path = base_ / "seq";
  ds.record.reader = "euroc_asl";
  ds.record.streams.resize(2);
  ds.record.streams[0].stream = "lidar0", ds.record.streams[0].sensor_id = "ouster", ds.record.streams[0].kind = "lidar";
  ds.record.streams[1].stream = "imu0", ds.record.streams[1].sensor_id = "imu", ds.record.streams[1].kind = "imu";
  const auto algorithm = algorithms::Registry::builtin().algorithm("lidar_imu.odometry_alignment");
  ASSERT_TRUE(algorithm);
  for (const auto& settings : {model::Json::object(), model::Json{{"odometry_map", "surroundings"}}, model::Json{{"odometry_map", "last_scans"}, {"odometry_passes", 1}},
                               model::Json{{"odometry_map", "last_scans"}, {"deskew", false}}}) {
    SCOPED_TRACE(settings.dump());
    run.settings = settings;
    std::vector<double> share;
    const algorithms::CancelToken cancel;
    const algorithms::RunContext ctx{run, {ds}, base_ / "run",
                                     [&](const algorithms::Progress& p) {
                                       if (p.fraction != -1) share.push_back(p.fraction);  // -1: not known, said in words
                                     },
                                     cancel};
    const auto out = algorithm->run(ctx);
    ASSERT_FALSE(share.empty()) << out.message;
    EXPECT_GT(share.front(), 0);
    EXPECT_LT(share.front(), 0.1);
    EXPECT_TRUE(std::is_sorted(share.begin(), share.end()));
    EXPECT_EQ(share.back(), 1.0);
  }
}

class LidarImuE2E : public LidarImu {
 protected:
  model::Run run(const testing::LidarImuScene& scene, const std::string& name, const model::Json& settings = model::Json::object(),
                 const std::function<void(const fs::path&)>& change = {}) {
    scene.write(base_ / name, 7);
    if (change) change(base_ / name);
    if (!engine_) {
      engine_ = engine::Engine::create_workspace(base_ / "ws", "lidar-imu", model::WorkspaceKind::Project).value();
      EXPECT_TRUE(engine_->add_sensor("ouster", model::SensorRole::Lidar).ok());
      EXPECT_TRUE(engine_->add_sensor("imu", model::SensorRole::Imu).ok());
    }
    engine::DatasetImport di;
    di.path = base_ / name;
    di.reader = "euroc_asl";
    di.bindings["lidar0"] = "ouster";
    di.bindings["imu0"] = "imu";
    auto d = engine_->import_dataset(di);
    EXPECT_TRUE(d.ok()) << (d.ok() ? "" : d.error().to_string());
    engine::TaskSpec spec;
    spec.kind = "lidar_imu";
    spec.sensors = {"ouster", "imu"};
    spec.dataset_ids = {d.value().id};
    for (auto it = settings.begin(); it != settings.end(); ++it) spec.settings[it.key()] = it.value();
    auto t = engine_->create_task(spec);
    EXPECT_TRUE(t.ok()) << (t.ok() ? "" : t.error().to_string());
    return engine_->start_run(t.value().id).value()->wait().value();
  }
  // The recording review over the run's recording and settings, at the last scan (whole recording).
  engine::LidarImuCaptureStatus review(const model::Run& r) {
    auto s = engine::LidarImuCaptureSession::open(*engine_, r.datasets.at(0).dataset_id, "lidar0", "imu0", r.settings);
    EXPECT_TRUE(s.ok()) << (s.ok() ? "" : s.error().to_string());
    return s.value()->status(s.value()->scan_count() - 1);
  }
  std::unique_ptr<engine::Engine> engine_;
};

// 32 beams x 1024 columns, 30 s: a calibration-length recording (a 16-beam, 16 s one leaves the
// lever arm to about 4 cm and fails validation, as it should).
TEST_F(LidarImuE2E, RecoversKnownExtrinsicAndTimeOffset) {
  testing::LidarImuScene scene;
  scene.beams = 32, scene.columns = 1024, scene.duration_s = 30;
  if (const char* d = std::getenv("MSCAL_LI_DURATION")) scene.duration_s = std::atof(d);
  if (const char* b = std::getenv("MSCAL_LI_BEAMS")) scene.beams = std::atoi(b);
  if (const char* c = std::getenv("MSCAL_LI_COLUMNS")) scene.columns = std::atoi(c);
  model::Json settings = model::Json::object();
  if (const char* w = std::getenv("MSCAL_LI_WINDOW")) settings["window_s"] = std::atof(w);
  if (const char* n = std::getenv("MSCAL_LI_PASSES")) settings["odometry_passes"] = std::atoi(n);
  if (const char* m = std::getenv("MSCAL_LI_MAP")) settings["map_scans"] = std::atoi(m);
  const auto r = run(scene, "seq", settings);
  ASSERT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
  const cv::Matx33d R = mat(r.result["T_lidar_imu"]["rotation"]);
  const auto& tj = r.result["T_lidar_imu"]["translation"];
  const cv::Vec3d t(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>());
  const cv::Matx33d R_true = scene.R_il.t();
  const cv::Vec3d t_true = -(scene.R_il.t() * scene.t_il);
  const double shift = r.result["timeshift_lidar_imu_s"].get<double>();
  const auto& d = r.diagnostics;
  std::printf("rotation error %.4f deg, translation error %.2f mm (%+.1f %+.1f %+.1f), time shift %.3f ms (true %.1f)\n"
              "  odometry %s\n  excitation %s, angular acceleration %s, accel %s, segments %s\n",
              angle_deg(R, R_true), cv::norm(t - t_true) * 1e3, (t - t_true)[0] * 1e3, (t - t_true)[1] * 1e3,
              (t - t_true)[2] * 1e3, shift * 1e3, scene.shift_s * 1e3, d["odometry"].dump().c_str(),
              d["excitation_rad_s"].dump().c_str(), d["angular_acceleration_excitation_rad_s2"].dump().c_str(),
              d["accel"].dump().c_str(), d["segments"].dump().c_str());
  auto v = engine_->validate(r.id, model::ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  for (const auto& c : v.value().checks) {
    if (c.status != model::CheckStatus::Passed) std::printf("  check %s %s %s\n", c.id.c_str(), model::to_string(c.status).c_str(), c.reason.c_str());
  }
  std::printf("  outcome %s\n", model::to_string(v.value().outcome).c_str());
  // Regression guards (not acceptance tolerances). Observed 2026-10-23 (x86, local map of 10 scans):
  // 0.006 deg, 1.3 mm, shift 14.7 ms (true 15.0), validation passed (scan-to-scan: 0.033 deg, 10 mm).
  EXPECT_LT(angle_deg(R, R_true), 0.05);
  EXPECT_LT(cv::norm(t - t_true), 0.01);
  EXPECT_NEAR(shift, scene.shift_s, 0.0015);
  EXPECT_EQ(v.value().outcome, model::Outcome::Passed);
  int against_gyro = 0;
  for (const auto& c : v.value().checks) {
    if (c.id.rfind("gyro_", 0) != 0) continue;
    ++against_gyro;
    EXPECT_EQ(c.status, model::CheckStatus::Passed) << c.id << " " << c.reason;
    EXPECT_EQ(c.check_class, model::CheckClass::Advisory) << c.id;
  }
  EXPECT_EQ(against_gyro, 3);
  // The recording review measures what the excitation checks measure: the angular acceleration from the
  // same samples as the run; the rotation before odometry (all scan pairs, gyro bias not removed).
  // Regression guards, not acceptance tolerances.
  const auto st = review(r);
  std::printf("  review: excitation %.3f (run %.3f) rad/s, angular acceleration %.3f (run %.3f) rad/s^2, %zu pairs\n",
              st.excitation[0], d["excitation_rad_s"][0].get<double>(), st.angular_acceleration[0],
              d["angular_acceleration_excitation_rad_s2"][0].get<double>(), st.pairs);
  EXPECT_NEAR(st.angular_acceleration[0], d["angular_acceleration_excitation_rad_s2"][0].get<double>(),
              1e-6 * d["angular_acceleration_excitation_rad_s2"][0].get<double>());
  EXPECT_NEAR(st.excitation[0], d["excitation_rad_s"][0].get<double>(), 0.05 * d["excitation_rad_s"][0].get<double>());
  EXPECT_TRUE(st.enough);
  // Adopted and exported formally, with the extrinsic YAML.
  ASSERT_TRUE(engine_->adopt(v.value().id, "tester").ok());
  std::string slot;
  for (const auto& sl : engine_->active_slots(true)) {
    if (sl.active.run_id == r.id) slot = sl.slot_key;
  }
  ASSERT_FALSE(slot.empty());
  engine::ExportOptions opts;
  opts.out_dir = base_ / "export";
  auto ex = engine_->export_slot(slot, opts);
  ASSERT_TRUE(ex.ok()) << ex.error().to_string();
  EXPECT_TRUE(fs::exists(opts.out_dir / "lidar_imu.yaml"));
}

// KI-52: with the quick circling of step 2 the old way drew the swings too wide, and the distance to the IMU came out centimetres wrong, passed or
// not. The same recording both ways. Regression guards, not acceptance tolerances.
TEST_F(LidarImuE2E, QuickCirclingIsNotDrawnTooWide) {
  testing::LidarImuScene scene;
  scene.quick_circling = true;
  scene.beams = 32, scene.columns = 1024, scene.duration_s = 34;
  const auto off_mm = [&](const std::string& name, const model::Json& settings, model::Outcome* outcome) {
    const auto r = run(scene, name, settings);
    EXPECT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
    const auto& tj = r.result["T_imu_lidar"]["translation"];
    const double mm = 1e3 * cv::norm(cv::Vec3d(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>()) - scene.t_il);
    *outcome = engine_->validate(r.id, model::ValidationMode::Acceptance).value().outcome;
    std::printf("%s: place off %.1f mm, rotation %.3f deg, time shift %.2f ms (true %.1f), scale %.4f, gravity %.3f, halves %s: %s\n", name.c_str(), mm,
                angle_deg(mat(r.result["T_imu_lidar"]["rotation"]), scene.R_il), 1e3 * r.result["timeshift_lidar_imu_s"].get<double>(), 1e3 * scene.shift_s,
                r.diagnostics["accel"].value("trajectory_scale", 0.0), r.diagnostics["accel"]["gravity_norm_m_s2"].get<double>(), r.diagnostics["segments"].dump().c_str(),
                model::to_string(*outcome).c_str());
    return mm;
  };
  model::Outcome now{}, before{};
  EXPECT_LT(off_mm("surroundings", model::Json{{"odometry_map", "surroundings"}}, &now), 10);
  EXPECT_EQ(now, model::Outcome::Passed);
  EXPECT_GT(off_mm("last_scans", model::Json::object(), &before), 25);  // the scene does show the fault; whoever cures the old way as well changes this line
}

// The recording begins in the middle of a sweep: of its first scan only the last `keep_s` are there, with the stamp of their own first point.
void begin_within_a_sweep(const fs::path& recording, double sweep_s, double keep_s) {
  const fs::path lidar = recording / "mav0" / "lidar0";
  std::ifstream in(lidar / "data.csv");
  std::string head, row, rest;
  std::getline(in, head), std::getline(in, row);
  for (std::string line; std::getline(in, line);) rest += line + "\n";
  in.close();
  const auto comma = row.find(',');
  std::vector<std::array<float, 5>> all, kept;
  std::ifstream old(lidar / "data" / row.substr(comma + 1), std::ios::binary);
  for (std::array<float, 5> q; old.read(reinterpret_cast<char*>(q.data()), sizeof(q));) all.push_back(q);
  const double from = sweep_s - keep_s;
  for (auto q : all) {
    if (q[4] < from) continue;
    q[4] -= static_cast<float>(from);
    kept.push_back(q);
  }
  ASSERT_FALSE(kept.empty());
  const auto stamp = std::to_string(std::stoll(row.substr(0, comma)) + std::llround(from * 1e9));
  std::ofstream(lidar / "data" / (stamp + ".xyzit"), std::ios::binary).write(reinterpret_cast<const char*>(kept.data()), static_cast<std::streamsize>(kept.size() * sizeof(kept[0])));
  std::ofstream(lidar / "data.csv") << head << "\n" << stamp << "," << stamp << ".xyzit\n" << rest;
}

// KI-67: the middle of the sweep was taken from the first scan alone, so a short first scan put every pose away from the middle of its sweep.
// The limits are those of RecoversKnownExtrinsicAndTimeOffset. Regression guards, not acceptance tolerances.
TEST_F(LidarImuE2E, ARecordingThatBeginsWithinASweepKeepsItsTime) {
  testing::LidarImuScene scene;
  scene.beams = 32, scene.columns = 1024, scene.duration_s = 30;
  const double sweep = 1.0 / scene.lidar_rate;
  const auto r = run(scene, "within", model::Json{{"odometry_map", "surroundings"}}, [&](const fs::path& p) { begin_within_a_sweep(p, sweep, 0.02); });
  ASSERT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
  // The time of every pose, from the stamp of its scan: half a sweep.
  const auto column = [](const fs::path& f) {
    std::ifstream in(f);
    std::vector<std::string> first;
    for (std::string line; std::getline(in, line);) {
      if (!line.empty() && (std::isdigit(static_cast<unsigned char>(line[0])) != 0 || line[0] == '-')) first.push_back(line.substr(0, line.find(',')));
    }
    return first;
  };
  fs::path path;
  for (const auto& e : fs::recursive_directory_iterator(base_ / "ws")) {
    if (e.path().filename() == "lidar_trajectory.csv") path = e.path();
  }
  ASSERT_FALSE(path.empty());
  const auto stamps = column(base_ / "within" / "mav0" / "lidar0" / "data.csv"), imu = column(base_ / "within" / "mav0" / "imu0" / "data.csv"), poses = column(path);
  ASSERT_EQ(stamps.size(), poses.size());
  ASSERT_FALSE(imu.empty());
  double worst = 0;
  for (std::size_t k = 0; k < poses.size(); ++k) {
    worst = std::max(worst, std::abs(std::stod(poses[k]) - 1e-9 * static_cast<double>(std::stoll(stamps[k]) - std::stoll(imu[0])) - 0.5 * sweep));
  }
  const auto& tj = r.result["T_imu_lidar"]["translation"];
  const double mm = 1e3 * cv::norm(cv::Vec3d(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>()) - scene.t_il);
  const double deg = angle_deg(mat(r.result["T_imu_lidar"]["rotation"]), scene.R_il), shift = r.result["timeshift_lidar_imu_s"].get<double>();
  std::printf("poses at most %.2f ms from the middle of their sweeps; place off %.1f mm, rotation %.3f deg, time shift %.2f ms (true %.1f)\n", 1e3 * worst, mm, deg, 1e3 * shift,
              1e3 * scene.shift_s);
  EXPECT_LT(worst, 0.0005);
  EXPECT_LT(mm, 10);
  EXPECT_LT(deg, 0.05);
  EXPECT_NEAR(shift, scene.shift_s, 0.0015);
}

// Puts scans that fit nowhere in place of some of a recording's: `points` points on a cube around the LiDAR, 4 to 5 m wide and standing askew,
// another one for each scan. With few points no plane cell gets enough of them, with many the cube's own sides are planes.
void put_in_foreign_scans(const fs::path& recording, const std::vector<std::size_t>& which, int points) {
  std::vector<fs::path> files;
  for (const auto& e : fs::directory_iterator(recording / "mav0" / "lidar0" / "data")) files.push_back(e.path());
  std::sort(files.begin(), files.end());
  for (const std::size_t k : which) {
    cv::RNG rng(500 + k);
    const cv::Matx33d R = algorithms::lidar_imu::exp_so3(cv::Vec3d(rng.uniform(0.3, 0.6), rng.uniform(-0.6, -0.3), rng.uniform(0.3, 0.6)));
    const double half = rng.uniform(2.0, 2.5);
    std::vector<std::array<float, 5>> rec;
    for (int i = 0; i < points; ++i) {
      cv::Vec3d q(rng.uniform(-half, half), rng.uniform(-half, half), rng.uniform(-half, half));
      q[i % 3] = (i / 3) % 2 ? half : -half;
      q = R * q;
      rec.push_back({static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]), 0.f, static_cast<float>(0.1 * i / points)});
    }
    std::ofstream(files.at(k), std::ios::binary).write(reinterpret_cast<const char*>(rec.data()), static_cast<std::streamsize>(rec.size() * sizeof(rec[0])));
  }
}

// Scans that fit nowhere have to be counted as failed, and no turning rate may be taken from a pose that was not measured.
//
// Written against the first form of the way `surroundings`, which got four of the five wrong. Counted as failed / steps left out there: 3/3, 1/1, 3/3,
// 0/0, 0/0. Two reasons: the map held the scan itself, so that a scan with many points found its own sides; and a failed scan's pose was still
// used for the step after it, and the first scan was not looked at. Now: 3/3, 3/6, 3/6, 2/2, 2/2.
TEST_F(LidarImuE2E, ScansThatFitNowhereAreCountedAndLeftOut) {
  testing::LidarImuScene scene;
  scene.duration_s = 12;
  struct Case {
    const char* name;
    const char* map;
    std::vector<std::size_t> foreign;
    int points;
    std::size_t steps;  // without a rate, at least
  };
  for (const auto& c : {Case{"last_scans_many", "last_scans", {30, 55, 80}, 12000, 3}, Case{"surroundings_many", "surroundings", {30, 55, 80}, 12000, 6},
                        Case{"surroundings_few", "surroundings", {30, 55, 80}, 200, 6}, Case{"surroundings_first_many", "surroundings", {0}, 12000, 1},
                        Case{"surroundings_first_few", "surroundings", {0}, 200, 1}}) {
    SCOPED_TRACE(c.name);
    const auto r = run(scene, c.name, model::Json{{"odometry_map", c.map}}, [&](const fs::path& d) { put_in_foreign_scans(d, c.foreign, c.points); });
    ASSERT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
    const auto scans = r.diagnostics["scans"].get<std::size_t>(), failed = r.diagnostics["odometry"]["failed_pairs"].get<std::size_t>();
    const std::size_t left_out = scans - 1 - r.diagnostics["rate_pairs"].get<std::size_t>();
    std::printf("%s: %zu of %zu scans fit nowhere; %zu counted as failed, %zu steps without a rate\n", c.name, c.foreign.size(), scans, failed, left_out);
    // One neighbour of each may fail as well: it has lost what it is matched with.
    EXPECT_GE(failed, c.foreign.size());
    EXPECT_LE(failed, 2 * c.foreign.size());
    EXPECT_GE(left_out, c.steps);
    EXPECT_LE(left_out, 3 * c.foreign.size());
  }
}

// A scan that fits nowhere must not bend the path of the good ones beside it, which are de-skewed along it. The same recording with and without three such scans.
// Seen 2026-12-25 with the failed poses still on the path: 6.2 mm and 0.13 deg; without them: 0.7 mm and 0.02 deg.
TEST_F(LidarImuE2E, AScanThatFitsNowhereDoesNotBendThePathBesideIt) {
  testing::LidarImuScene scene;
  scene.duration_s = 12;
  const std::vector<std::size_t> foreign{30, 55, 80};
  std::array<std::vector<algorithms::lidar_imu::ScanPose>, 2> path;
  for (const bool bad : {false, true}) {
    const auto dir = base_ / (bad ? "with" : "without");
    scene.write(dir, 7);
    if (bad) put_in_foreign_scans(dir, foreign, 12000);
    auto r = data::open_reader("auto", dir);
    ASSERT_TRUE(r.ok()) << r.error().to_string();
    const auto frames = r.value()->cloud_frames("lidar0").value();
    std::vector<double> t;
    for (const auto& f : frames) t.push_back(static_cast<double>(f.timestamp_ns - frames.front().timestamp_ns) * 1e-9);
    algorithms::lidar_imu::OdometryParams p;
    p.map = algorithms::lidar_imu::OdometryMap::Surroundings;
    path[bad ? 1 : 0] = algorithms::lidar_imu::run_odometry(t, [&](std::size_t k) {
      algorithms::lidar_imu::Scan s;
      auto c = data::read_cloud(frames[k].path).value();
      for (const auto& q : c.points) s.points.emplace_back(q[0], q[1], q[2]);
      s.time_s = c.time_s;
      return s;
    }, p);
  }
  double mm = 0, deg = 0;
  for (const std::size_t k : foreign) {
    EXPECT_FALSE(path[1][k].pair_ok);
    for (const int d : {-2, -1, 1, 2}) {
      const auto &a = path[0][k + static_cast<std::size_t>(d)], &b = path[1][k + static_cast<std::size_t>(d)];
      EXPECT_TRUE(b.pair_ok);
      mm = std::max(mm, 1e3 * cv::norm(a.p_wl - b.p_wl)), deg = std::max(deg, angle_deg(a.R_wl, b.R_wl));
    }
  }
  std::printf("the two scans on each side of a bad one: at most %.2f mm and %.3f deg away from where they are without it\n", mm, deg);
  EXPECT_LT(mm, 5);
  EXPECT_LT(deg, 0.1);
}

// From one scan on the LiDAR sees the room turned and shifted, as if it had slipped in its mount: every later scan fits its neighbours, but none
// before it. The step across is wrong for good, and only the pass that has not seen the later scans yet can tell.
// Leaving the scan out of its own map is not enough for this one (0 counted): the growing pass has to have its failure kept. Seen 2026-12-25: 55 of 115
// scans failed and 55 steps left out, which is every scan from the slip on; a failed scan is in no map, so the path does not take up again.
TEST_F(LidarImuE2E, ASlipIsCountedAndLeftOut) {
  testing::LidarImuScene scene;
  scene.duration_s = 12;
  const auto slip = [](const fs::path& recording) {
    std::vector<fs::path> files;
    for (const auto& e : fs::directory_iterator(recording / "mav0" / "lidar0" / "data")) files.push_back(e.path());
    std::sort(files.begin(), files.end());
    const cv::Matx33d R = algorithms::lidar_imu::exp_so3(cv::Vec3d(0.3, -0.3, 0.6));
    const cv::Vec3d by(0.5, 0.4, -0.3);
    for (std::size_t k = 60; k < files.size(); ++k) {
      std::vector<std::array<float, 5>> rec(fs::file_size(files[k]) / sizeof(std::array<float, 5>));
      const auto bytes = static_cast<std::streamsize>(rec.size() * sizeof(rec[0]));
      std::ifstream(files[k], std::ios::binary).read(reinterpret_cast<char*>(rec.data()), bytes);
      for (auto& p : rec) {
        const cv::Vec3d q = R * cv::Vec3d(p[0], p[1], p[2]) + by;
        for (int a = 0; a < 3; ++a) p[static_cast<std::size_t>(a)] = static_cast<float>(q[a]);
      }
      std::ofstream(files[k], std::ios::binary).write(reinterpret_cast<const char*>(rec.data()), bytes);
    }
  };
  const auto r = run(scene, "slip", model::Json{{"odometry_map", "surroundings"}}, slip);
  ASSERT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
  const auto scans = r.diagnostics["scans"].get<std::size_t>(), failed = r.diagnostics["odometry"]["failed_pairs"].get<std::size_t>();
  const std::size_t left_out = scans - 1 - r.diagnostics["rate_pairs"].get<std::size_t>();
  std::printf("slip: %zu of %zu scans counted as failed, %zu steps without a rate\n", failed, scans, left_out);
  EXPECT_GE(failed, 1u);
  EXPECT_GE(left_out, 2u);
}

// The LiDAR's turning against the gyro's on paths made by hand: a right one, one that turns 5 % too much, one that jumps, one that drifts while it turns the
// other way too, and one that stands still.
TEST(AgainstGyro, SaysWhatIsWrongWithAPath) {
  using algorithms::lidar_imu::exp_so3;
  using algorithms::lidar_imu::ScanPose;
  const cv::Matx33d R_il = exp_so3(cv::Vec3d(3.0, 0.1, -0.2));
  const cv::Vec3d bias(0.004, -0.003, 0.002);
  const double shift = 0.02;
  const auto yaw = [](double t) { return 1.2 * std::sin(0.5 * t) + 0.3 * std::sin(1.7 * t); };
  const auto roll = [](double t) { return 0.2 * std::sin(0.9 * t); };
  const auto R_wi = [&](double t) { return exp_so3(cv::Vec3d(0, 0, yaw(t))) * exp_so3(cv::Vec3d(roll(t), 0, 0)); };
  std::vector<double> t;
  std::vector<cv::Vec3d> w;
  for (int i = 0; i <= 200 * 42; ++i) {
    const double x = i / 200.0, h = 1e-3;
    t.push_back(x);
    w.push_back(algorithms::lidar_imu::log_so3(R_wi(x - h).t() * R_wi(x + h)) * (1 / (2 * h)) + bias);
  }
  const algorithms::camera_imu::GyroSeries gyro(t, w);
  const auto check = [&](const std::function<cv::Matx33d(double)>& path, int without = -1) {
    std::vector<ScanPose> poses;
    for (int k = 0; k < 400; ++k) {
      if (k >= without && k < without + 5 && without >= 0) continue;
      ScanPose p;
      p.t = 0.5 + 0.1 * k;
      p.R_wl = path(p.t + shift) * R_il;
      poses.push_back(p);
    }
    return algorithms::lidar_imu::against_gyro(poses, gyro, R_il, bias, shift);
  };
  const auto right = check(R_wi);
  EXPECT_EQ(right.steps, 399u);
  EXPECT_EQ(right.without_gyro, 0u);
  EXPECT_NEAR(right.share, 1, 1e-3);
  EXPECT_LT(right.largest_step_deg, 0.02);
  EXPECT_LT(right.drift_deg, 0.02);
  EXPECT_GT(right.turning_deg, 500);
  const auto wide = check([&](double x) { return exp_so3(cv::Vec3d(0, 0, 1.05 * yaw(x))) * exp_so3(cv::Vec3d(roll(x), 0, 0)); });
  EXPECT_NEAR(wide.share, 1.05, 0.005);
  EXPECT_GT(wide.drift_deg, 1);
  // The jump lies where scans are missing: the step across them is looked at all the same.
  const auto jump = check([&](double x) { return exp_so3(cv::Vec3d(0, 0, x > 20.7 ? 0.1 : 0)) * R_wi(x); }, 200);
  EXPECT_EQ(jump.steps, 394u);
  EXPECT_NEAR(jump.largest_step_deg, 5.73, 0.05);
  EXPECT_NEAR(jump.largest_step_t, 21.0, 0.01);
  const auto drift = check([&](double x) { return exp_so3(cv::Vec3d(0, 0, 0.01 * std::max(0.0, x - 20))) * R_wi(x); });
  EXPECT_LT(drift.largest_step_deg, 0.1);
  EXPECT_NEAR(drift.share, 1, 0.01);
  EXPECT_GT(drift.drift_deg, 1);  // 5.7 deg in 10 s, less 1 % of the turning in them
  const auto still = check([&](double) { return cv::Matx33d::eye(); });
  EXPECT_NEAR(still.share, 0, 1e-9);
}

// The rows of it decide nothing, say in words what disagrees and by how much, and a run made before them says that it is not known.
TEST(AgainstGyro, TheRowsSayItAndDecideNothing) {
  algorithms::Registry reg;
  algorithms::lidar_imu::register_builtin(reg);
  const auto validator = reg.validator(algorithms::lidar_imu::kValidatorId);
  ASSERT_TRUE(validator);
  model::Run run;
  run.algorithm_id = algorithms::lidar_imu::kAlgorithmId;
  run.algorithm_version = "1.4.0";
  run.status = model::RunStatus::Succeeded;
  run.result = {{"timeshift_lidar_imu_s", 0.0}};
  run.diagnostics = {{"excitation_rad_s", {0.5, 0.6, 0.7}}, {"angular_acceleration_excitation_rad_s2", {0.5, 0.6, 0.7}}, {"correlation_peak", 0.99}, {"residual_rms_rad_s", 0.01},
                     {"max_shift_s", 0.1}, {"odometry", {{"failed_fraction", 0.0}}},
                     {"segments", {{"rotation_diff_deg", 0.1}, {"timeshift_diff_ms", 0.1}, {"translation_diff_m", 0.001}}},
                     {"accel", {{"residual_rms_m_s", 0.01}, {"gravity_norm_m_s2", 9.81}, {"translation_std_m", 0.001}, {"trajectory_scale", 1.0}}}};
  const model::Task task;
  const algorithms::CancelToken never;
  const auto rows = [&](model::Outcome* outcome) {
    const auto out = validator->validate(algorithms::ValidationContext{run, fs::path(), task, model::ValidationMode::Acceptance, {}, {}, never});
    *outcome = model::compute_outcome(out.checks);
    std::map<std::string, model::CheckResult> r;
    for (const auto& c : out.checks) if (c.id.rfind("gyro_", 0) == 0) r[c.id] = c;
    EXPECT_EQ(r.size(), 3u);
    return r;
  };
  model::Outcome without{}, with{};
  for (const auto& [id, c] : rows(&without)) {
    EXPECT_EQ(c.status, model::CheckStatus::Skipped) << id;
    EXPECT_NE(c.reason.find("predates"), std::string::npos) << c.reason;
  }
  run.algorithm_version = algorithms::lidar_imu::kAlgorithmVersion;
  run.diagnostics["against_gyro"] = {{"steps", 900}, {"turning_deg", 1200.0}, {"share", 1.041}, {"largest_step_deg", 8.9}, {"largest_step_t_s", 25.2}, {"drift_deg", 1.6}, {"drift_window_s", 10.0}};
  auto r = rows(&with);
  EXPECT_EQ(with, without);
  for (const auto& [id, c] : r) {
    EXPECT_EQ(c.status, model::CheckStatus::Failed) << id;
    EXPECT_EQ(c.check_class, model::CheckClass::Advisory) << id;
    EXPECT_NE(c.reason.find("one of the two is wrong"), std::string::npos) << c.reason;
  }
  EXPECT_NE(r["gyro_turning_share"].reason.find("differ by 4.1 %"), std::string::npos) << r["gyro_turning_share"].reason;
  EXPECT_NE(r["gyro_largest_step"].reason.find("at 25.2 s"), std::string::npos) << r["gyro_largest_step"].reason;
  run.diagnostics["against_gyro"]["turning_deg"] = 5.0;  // stood still: no share
  r = rows(&with);
  EXPECT_EQ(r["gyro_turning_share"].status, model::CheckStatus::Skipped);
}

TEST_F(LidarImuE2E, SingleAxisRotationDoesNotPass) {
  testing::LidarImuScene scene;
  scene.single_axis = true;
  const auto r = run(scene, "seq_z");
  // The recording review says so before the run: the weakest direction does not meet the check.
  const auto st = review(r);
  EXPECT_LT(st.excitation[0], st.required_rad_s);
  EXPECT_FALSE(st.enough);
  bool named = false;
  for (const auto& h : st.hints) named = named || h.find("rotate more about x") != std::string::npos;
  EXPECT_TRUE(named);
  if (r.status != model::RunStatus::Succeeded) {
    std::printf("single axis: run %s (%s)\n", model::to_string(r.status).c_str(), r.message.c_str());
    return;  // a failed run is not a pass either
  }
  auto v = engine_->validate(r.id, model::ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok());
  std::printf("single axis: excitation %s, outcome %s\n", r.diagnostics["excitation_rad_s"].dump().c_str(),
              model::to_string(v.value().outcome).c_str());
  EXPECT_NE(v.value().outcome, model::Outcome::Passed);
}

// KI-11: scan pairs with an IMU gap within take no part in the run or in the review, and both say so.
TEST_F(LidarImuE2E, ImuGapsAreLeftOutAndCounted) {
  testing::LidarImuScene scene;
  scene.imu_gap_s = 0.5;
  const auto r = run(scene, "seq_gaps");
  ASSERT_EQ(r.status, model::RunStatus::Succeeded) << r.message;
  EXPECT_NE(r.message.find("IMU gaps over 50 ms"), std::string::npos) << r.message;
  const auto& s = r.diagnostics["imu_support"];
  const double share = s["pairs_with_gap"].get<double>() / s["pairs"].get<double>();
  std::printf("IMU gaps: %s; rotation error %.3f deg\n", s.dump().c_str(), angle_deg(mat(r.result["T_lidar_imu"]["rotation"]), scene.R_il.t()));
  EXPECT_NEAR(share, 0.3, 0.05);  // 0.5 s of every 2 s, and the pairs the gap's ends fall into
  EXPECT_LT(angle_deg(mat(r.result["T_lidar_imu"]["rotation"]), scene.R_il.t()), 0.2);  // regression guard
  const auto v = engine_->validate(r.id, model::ValidationMode::Acceptance).value();
  for (const auto& c : v.checks) {
    if (c.id != "imu_support") continue;
    EXPECT_EQ(c.status, model::CheckStatus::Passed);  // more than half is left
    EXPECT_NE(c.reason.find("scan pairs left out"), std::string::npos) << c.reason;
  }
  const auto st = review(r);
  EXPECT_NEAR(static_cast<double>(st.gap_pairs) / static_cast<double>(st.pairs + st.gap_pairs), share, 0.03);
  EXPECT_NEAR(st.angular_acceleration[0], r.diagnostics["angular_acceleration_excitation_rad_s2"][0].get<double>(), 1e-6);
  std::string all;
  for (const auto& h : st.hints) all += h + "\n";
  EXPECT_NE(all.find("IMU gaps over 50 ms"), std::string::npos) << all;
  EXPECT_NE(all.find("the run leaves those out."), std::string::npos) << all;
}

// Less than half of the motion lost is not enough by itself: what is left has to carry the result. Each of these keeps
// most pairs (imu_support passes) and is named by another check.
TEST_F(LidarImuE2E, GapsThatLeaveMostPairsAreStillJudgedByWhatIsLeft) {
  testing::LidarImuScene scene;
  const auto judge = [&](const model::Run& r) {
    std::map<std::string, model::CheckResult> by_id;
    const auto v = engine_->validate(r.id, model::ValidationMode::Acceptance).value();
    for (const auto& c : v.checks) by_id[c.id] = c;
    EXPECT_EQ(by_id["imu_support"].status, model::CheckStatus::Passed) << by_id["imu_support"].reason;
    by_id["outcome"].reason = model::to_string(v.outcome);
    return by_id;
  };

  // Gaps in the second half only, too close together for the lever arm: that half has no estimate to compare.
  scene.imu_gap_s = 0.1, scene.imu_gap_period_s = 0.6, scene.imu_gaps_from_s = 8;
  const auto half = run(scene, "seq_half");
  ASSERT_EQ(half.status, model::RunStatus::Succeeded) << half.message;
  auto c = judge(half);
  EXPECT_EQ(c["segment_translation_diff"].status, model::CheckStatus::Failed);
  EXPECT_EQ(half.diagnostics["segments"]["translation_diff_m"], 1e9);
  EXPECT_NE(c["outcome"].reason, model::to_string(model::Outcome::Passed));

  // Short gaps all along: nearly all pairs stay, few windows of the lever arm do, and the advisory says so.
  scene.imu_gap_s = 0.06, scene.imu_gap_period_s = 1.4, scene.imu_gaps_from_s = 0;
  const auto often = run(scene, "seq_often");
  ASSERT_EQ(often.status, model::RunStatus::Succeeded) << often.message;
  c = judge(often);
  EXPECT_GT(c["imu_support"].value.get<double>(), 0.8);
  EXPECT_LT(c["lever_arm_support"].value.get<double>(), 0.4);
  EXPECT_EQ(c["lever_arm_support"].check_class, model::CheckClass::Advisory);
  EXPECT_EQ(c["lever_arm_support"].status, model::CheckStatus::Failed);
  EXPECT_NE(c["lever_arm_support"].reason.find("windows of about 1 s"), std::string::npos) << c["lever_arm_support"].reason;

  // No window of 1 s left at all: no result, and the message says why.
  scene.imu_gap_period_s = 1.02;
  const auto none = run(scene, "seq_none");
  EXPECT_EQ(none.status, model::RunStatus::Failed);
  EXPECT_NE(none.message.find("accelerometer fit failed"), std::string::npos) << none.message;
  EXPECT_NE(none.message.find("more have an IMU gap within"), std::string::npos) << none.message;
}

}  // namespace
}  // namespace mscal
