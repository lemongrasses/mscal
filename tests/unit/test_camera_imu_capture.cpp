// Camera-IMU capture session (engine::CameraImuCaptureSession): rotation excitation while the target is
// in view, per axis and in the weakest direction (the rotational_excitation check), translation hint,
// clock overlap. Synthetic recordings (rendered target frames, synthetic IMU); EuRoC with MSCAL_DATASETS.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/engine.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

using model::Json;

const Json kBoard = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};

// 30 frames at 10 Hz with the board in view, and 200 Hz IMU over the same span; `rate(t)` is the gyro.
std::string write_recording(Engine& e, const fs::path& dir, const std::function<cv::Vec3d(double)>& rate, double accel_amp) {
  const fs::path m = dir / "mav0";
  fs::create_directories(m / "cam0" / "data");
  fs::create_directories(m / "imu0");
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  const auto poses = mscal::testing::random_poses(30, 8 * 0.03, 5 * 0.03, 4);
  std::ofstream cams(m / "cam0" / "data.csv");
  cams << "#timestamp [ns],filename\n";
  const long long t0 = 1'000'000'000;
  for (int i = 0; i < 30; ++i) {
    const long long t = t0 + i * 100'000'000LL;
    cv::imwrite((m / "cam0" / "data" / (std::to_string(t) + ".png")).string(),
                mscal::testing::render_checkerboard(K, poses[static_cast<std::size_t>(i)], 6, 9, 0.03, {640, 480}));
    cams << t << "," << t << ".png\n";
  }
  std::ofstream imu(m / "imu0" / "data.csv");
  imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],"
         "a_RS_S_z [m s^-2]\n";
  for (int k = 0; k <= 600; ++k) {
    const double t = k * 0.005;
    const cv::Vec3d w = rate(t);
    imu << t0 + k * 5'000'000LL << "," << w[0] << "," << w[1] << "," << w[2] << "," << accel_amp * std::sin(7 * t) << ",0,9.81\n";
  }
  cams.close();
  imu.close();
  static int n = 0;
  ++n;
  const auto cam = e.add_sensor("cam" + std::to_string(n), model::SensorRole::Camera).value().id;
  const auto im = e.add_sensor("imu" + std::to_string(n), model::SensorRole::Imu).value().id;
  DatasetImport imp;
  imp.path = dir;
  imp.reader = "euroc_asl";
  imp.bindings = {{"cam0", cam}, {"imu0", im}};
  return e.import_dataset(imp).value().id;
}

TEST(CameraImuCapture, WeakAxesAreNamedAndAllAxesAreEnough) {
  const fs::path root = fs::temp_directory_path() / ("mscal_ci_capture_" + new_id("t"));
  auto e = Engine::create_workspace(root / "ws", "ci capture", model::WorkspaceKind::Project).value();
  // Rotation about z only, almost no translation.
  const auto d1 = write_recording(*e, root / "zonly", [](double t) { return cv::Vec3d(0.01, 0.0, 0.8 * std::sin(3 * t)); }, 0.05);
  auto s = CameraImuCaptureSession::open(*e, d1, "cam0", "imu0", kBoard);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  EXPECT_EQ(s.value()->status().frames_seen, 0u);
  for (std::size_t i = 0; i < s.value()->frame_count(); ++i) ASSERT_TRUE(s.value()->frame(i).ok());
  auto st = s.value()->status();
  EXPECT_EQ(st.frames_seen, 30u);
  EXPECT_GE(st.frames_detected, 25u);
  EXPECT_GT(st.overlap_s, 2.8);
  EXPECT_GT(st.rate_rms[2], 0.5);
  EXPECT_LT(st.excitation[0], 0.05);
  EXPECT_DOUBLE_EQ(st.required_rad_s, 0.2);
  EXPECT_FALSE(st.enough);
  std::string hints;
  for (const auto& h : st.hints) hints += h + "\n";
  EXPECT_NE(hints.find("rotate more about x"), std::string::npos) << hints;
  EXPECT_NE(hints.find("rotate more about y"), std::string::npos) << hints;
  EXPECT_EQ(hints.find("rotate more about z"), std::string::npos) << hints;
  EXPECT_NE(hints.find("Little translation"), std::string::npos) << hints;
  // Each hint has the name of what it asks for beside it.
  ASSERT_EQ(st.asks.size(), st.hints.size());
  for (std::size_t i = 0; i < st.hints.size(); ++i) {
    const auto says = [&](const char* words) { return st.hints[i].find(words) != std::string::npos; };
    EXPECT_EQ(st.asks[i].ask == Ask::TurnMore, says("rotate more about")) << st.hints[i];
    // Without a picture only what is known to have none; a new hint has to be entered here or named.
    EXPECT_EQ(st.asks[i].ask == Ask::Other, says("No intrinsics adopted")) << st.hints[i];
    EXPECT_EQ(st.asks[i].ask == Ask::MoveAlongAxes, says("Little translation")) << st.hints[i];
    if (st.asks[i].ask == Ask::TurnMore) EXPECT_EQ(st.asks[i].axis, says("about x") ? 0 : 1) << st.hints[i];
  }
  // Rotation about every axis, with translation: enough.
  const auto d2 = write_recording(*e, root / "all", [](double t) {
    // several cycles in 3 s at different frequencies: independent axes
    return cv::Vec3d(0.9 * std::sin(2 * M_PI * 1.3 * t), 0.7 * std::sin(2 * M_PI * 2.1 * t + 1), 0.8 * std::sin(2 * M_PI * 2.9 * t + 2));
  }, 2.0);
  auto s2 = CameraImuCaptureSession::open(*e, d2, "cam0", "imu0", kBoard);
  ASSERT_TRUE(s2.ok());
  for (std::size_t i = 0; i < s2.value()->frame_count(); ++i) ASSERT_TRUE(s2.value()->frame(i).ok());
  st = s2.value()->status();
  EXPECT_GT(st.excitation[0], 0.2);
  EXPECT_TRUE(st.enough);
  EXPECT_EQ(s2.value()->task_settings()["target"]["type"], "checkerboard");
  e.reset();
  fs::remove_all(root);
}

TEST(CameraImuCaptureDataset, EurocImuAprilIsEnough) {
  const char* root = std::getenv("MSCAL_DATASETS");
  const fs::path e_dir = fs::path(root ? root : "") / "euroc" / "calibration_datasets";
  if (!root || !fs::exists(e_dir / "imu_april" / "april_6x6.yaml")) GTEST_SKIP() << "EuRoC imu_april";
  const fs::path ws = fs::temp_directory_path() / ("mscal_ci_capture_euroc_" + new_id("t"));
  auto e = Engine::create_workspace(ws, "euroc", model::WorkspaceKind::Project).value();
  const auto cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id;
  const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
  DatasetImport imp;
  imp.path = e_dir / "imu_april";
  imp.reader = "euroc_asl";
  imp.bindings = {{"cam0", cam}, {"imu0", imu}};
  const auto d = e->import_dataset(imp).value();
  auto target = engine::target_settings_from_kalibr_yaml(e_dir / "imu_april" / "april_6x6.yaml").value();
  auto s = CameraImuCaptureSession::open(*e, d.id, "cam0", "imu0", target);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  for (std::size_t i = 0; i < s.value()->frame_count(); i += 3) ASSERT_TRUE(s.value()->frame(i).ok());
  const auto st = s.value()->status();
  std::printf("EuRoC imu_april: %zu/%zu frames with the target, rate rms %.2f %.2f %.2f rad/s, weakest %.2f, translation %.2f m/s^2, "
              "overlap %.1f s\n", st.frames_detected, st.frames_seen, st.rate_rms[0], st.rate_rms[1], st.rate_rms[2], st.excitation[0],
              st.accel_dynamic_rms, st.overlap_s);
  EXPECT_TRUE(st.enough);  // dataset run: the recording made for camera-IMU calibration (its validation passes)
  e.reset();
  fs::remove_all(ws);
}

}  // namespace
}  // namespace mscal::engine
