// Camera-IMU within the validated area of use of its intrinsics (benchmark_plan.md addendum 3), end to end
// through the engine on a synthetic recording with a known answer: a camera moving in front of a static
// checkerboard (rendered frames, 20 Hz), and an IMU on the same rigid body (gyro and accelerometer from the
// same trajectory, 200 Hz) with known T_cam_imu. Cases: Active intrinsics validated within r <= 250 px
// (corners beyond it left out, known answer kept, formal outcome possible); a task that narrows the area
// so far that too few views remain (the run fails and names the area); external intrinsics without and
// with a declared area (never formally validated: Inconclusive).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/engine.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

namespace fs = std::filesystem;
using model::Json;

constexpr int kRows = 6, kCols = 9;
constexpr double kSquare = 0.03;
const cv::Matx33d kK(500, 0, 320, 0, 500, 240, 0, 0, 1);
const cv::Vec3d kRciVec(0.3, -0.2, 1.5);           // T_cam_imu rotation (Rodrigues)
const cv::Vec3d kTci(0.05, -0.03, 0.02);           // T_cam_imu translation [m]
const cv::Vec3d kGravityW(0.0, 9.81, 0.0);         // world (board) frame

cv::Matx33d rod(const cv::Vec3d& r) {
  cv::Matx33d R;
  cv::Rodrigues(r, R);
  return R;
}

// Camera pose in the board frame: centre in front of the board, rotating about every axis.
void camera_pose(double t, cv::Matx33d& R_wc, cv::Vec3d& p_wc) {
  const double tau = 2 * M_PI;
  const cv::Vec3d centre(4 * kSquare, 2.5 * kSquare, 0);
  p_wc = centre + cv::Vec3d(0.06 * std::sin(tau * 0.21 * t), 0.05 * std::sin(tau * 0.17 * t + 1), -0.45 + 0.06 * std::sin(tau * 0.13 * t + 2));
  R_wc = rod({0.18 * std::sin(tau * 0.5 * t), 0.18 * std::sin(tau * 0.37 * t + 1), 0.3 * std::sin(tau * 0.29 * t + 2)});
}

struct ImuTruth {
  cv::Vec3d gyro, accel;
};
ImuTruth imu_at(double t) {
  const cv::Matx33d R_ci = rod(kRciVec);
  constexpr double h = 1e-3;
  cv::Matx33d Ra, Rb, R;
  cv::Vec3d pa, pb, p;
  camera_pose(t - h, Ra, pa);
  camera_pose(t + h, Rb, pb);
  camera_pose(t, R, p);
  cv::Vec3d w_c;
  cv::Rodrigues(Ra.t() * Rb, w_c);
  w_c *= 1.0 / (2 * h);
  // IMU origin in the world: p_wc + R_wc t_ci; specific force in IMU axes.
  const cv::Vec3d pi_a = pa + Ra * kTci, pi_b = pb + Rb * kTci, pi = p + R * kTci;
  const cv::Vec3d acc_w = (pi_a + pi_b - 2.0 * pi) * (1.0 / (h * h));
  return {R_ci.t() * w_c, (R * R_ci).t() * (acc_w - kGravityW)};
}

class CameraImuAreaTest : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_ci_area_" + new_id("t"));
    engine_ = Engine::create_workspace(root_ / "ws", "camera-imu area", model::WorkspaceKind::Project).value();
    cam_ = engine_->add_sensor("cam0", model::SensorRole::Camera).value().id;
    imu_ = engine_->add_sensor("imu0", model::SensorRole::Imu).value().id;
    // Rig recording: 12 s, camera 20 Hz, IMU 200 Hz from 0.5 s before to 0.5 s after.
    const fs::path m = root_ / "rig" / "mav0";
    fs::create_directories(m / "cam0" / "data");
    fs::create_directories(m / "imu0");
    const long long t0 = 2'000'000'000LL;
    std::ofstream cams(m / "cam0" / "data.csv");
    cams << "#timestamp [ns],filename\n";
    for (int i = 0; i < 240; ++i) {
      const double t = i * 0.05;
      cv::Matx33d R_wc;
      cv::Vec3d p_wc;
      camera_pose(t, R_wc, p_wc);
      cv::Vec3d rvec;
      cv::Rodrigues(R_wc.t(), rvec);
      const long long ns = t0 + static_cast<long long>(i) * 50'000'000LL;
      cv::imwrite((m / "cam0" / "data" / (std::to_string(ns) + ".png")).string(),
                  testing::render_checkerboard(kK, {rvec, -(R_wc.t() * p_wc)}, kRows, kCols, kSquare, {640, 480}));
      cams << ns << "," << ns << ".png\n";
    }
    std::ofstream imu(m / "imu0" / "data.csv");
    imu << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
    for (int k = -100; k <= 2500; ++k) {
      const double t = k * 0.005;
      const auto s = imu_at(t);
      imu << t0 + static_cast<long long>(k) * 5'000'000LL << "," << s.gyro[0] << "," << s.gyro[1] << "," << s.gyro[2] << ","
          << s.accel[0] << "," << s.accel[1] << "," << s.accel[2] << "\n";
    }
    cams.close();
    imu.close();
    DatasetImport rig;
    rig.path = root_ / "rig";
    rig.reader = "euroc_asl";
    rig.bindings = {{"cam0", cam_}, {"imu0", imu_}};
    auto d = engine_->import_dataset(rig);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    rig_ = d.value().id;
  }
  void TearDown() override {
    engine_.reset();
    if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root_);
  }

  // Intrinsics calibrated, validated within a declared r <= `area` px, and adopted.
  void adopt_intrinsics(double area) {
    const fs::path images = root_ / "intrinsics";
    fs::create_directories(images);
    auto poses = testing::random_poses(60, 8 * 0.03, 5 * 0.03, 21);
    testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, kK, {640, 480});
    for (std::size_t i = 0; i < poses.size(); ++i) {
      char name[32];
      std::snprintf(name, sizeof(name), "%04zu.png", i);
      cv::imwrite((images / name).string(), testing::render_checkerboard(kK, poses[i], 6, 9, 0.03, {640, 480}));
    }
    DatasetImport di;
    di.path = images;
    di.reader = "image_folder";
    di.bindings["images"] = cam_;
    const auto d = engine_->import_dataset(di).value();
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {cam_};
    spec.dataset_ids = {d.id};
    spec.settings = {{"target", {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}}}};
    spec.thresholds = {{"radial_coverage", area}};
    const auto task = engine_->create_task(spec).value();
    const auto run = engine_->start_run(task.id).value()->wait().value();
    ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
    const auto v = engine_->validate(run.id, model::ValidationMode::Acceptance).value();
    ASSERT_EQ(v.outcome, model::Outcome::Passed);
    ASSERT_EQ(v.data["area_of_use"]["radius_px"].get<double>(), area);
    ASSERT_TRUE(engine_->adopt(v.id, "t").ok());
  }

  std::string external_intrinsics() {
    std::ofstream(root_ / "camchain.yaml") << "cam0:\n  camera_model: pinhole\n  intrinsics: [500.0, 500.0, 320.0, 240.0]\n"
                                              "  distortion_model: radtan\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n"
                                              "  resolution: [640, 480]\n";
    ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {cam_};
    pi.file = root_ / "camchain.yaml";
    pi.source_type = "datasheet";
    return engine_->import_parameters(pi).value().id;
  }

  model::Run run_camera_imu(const Json& extra, const std::string& external = "") {
    TaskSpec spec;
    spec.kind = "camera_imu";
    spec.sensors = {cam_, imu_};
    spec.dataset_ids = {rig_};
    spec.settings = {{"target", {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}}}};
    for (const auto& [k, v] : extra.items()) spec.settings[k] = v;
    if (!external.empty()) spec.input_sources["intrinsics"] = external;
    const auto task = engine_->create_task(spec);
    EXPECT_TRUE(task.ok()) << task.error().to_string();
    return engine_->start_run(task.value().id).value()->wait().value();
  }

  static const model::CheckResult& check(const model::Validation& v, const std::string& id) {
    for (const auto& c : v.checks) {
      if (c.id == id) return c;
    }
    static const model::CheckResult none;
    return none;
  }

  static void expect_known_answer(const model::Run& run) {
    const auto& T = run.result["T_cam_imu"];
    cv::Matx33d R;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) R(i, j) = T["rotation"][i][j].get<double>();
    }
    const cv::Vec3d t(T["translation"][0].get<double>(), T["translation"][1].get<double>(), T["translation"][2].get<double>());
    const double angle = rotation_deg(rod(kRciVec), R), dt_mm = cv::norm(t - kTci) * 1e3;
    const double shift_ms = run.result["timeshift_cam_imu_s"].get<double>() * 1e3;
    std::printf("  known answer: rotation %.3f deg, translation %.1f mm, time shift %.2f ms\n", angle, dt_mm, shift_ms);
    // Known-answer tolerances of the linear method on synthetic data (docs/evidence/camera_imu.md).
    EXPECT_LT(angle, 0.5);
    EXPECT_LT(dt_mm, 20.0);
    EXPECT_LT(std::abs(shift_ms), 2.0);
  }
  static double rotation_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
    cv::Vec3d r;
    cv::Rodrigues(a.t() * b, r);
    return cv::norm(r) * 180.0 / M_PI;
  }
  static void print_area(const model::Run& run) {
    const auto& a = run.diagnostics["intrinsics_area_of_use"];
    std::printf("  area %s r <= %.0f px: corners %d detected, %d used (max r %.0f px), %d beyond; views %d detected, %d excluded, "
                "%d posed (%d without the area)\n",
                a["source"].get<std::string>().c_str(), a["radius_px"].get<double>(), a["corners_detected"].get<int>(),
                a["corners_used"].get<int>(), a["max_corner_radius_used_px"].get<double>(), a["corners_excluded"].get<int>(),
                a["views_detected"].get<int>(), a["views_excluded"].get<int>(), a["views_posed"].get<int>(),
                a["views_posed_without_area"].get<int>());
  }

  // The review session (GUI "Review recording…", `mscal review camera-imu`) over every frame of the rig recording.
  CameraImuCaptureStatus review(const CameraImuReviewOptions& opt = {}, const model::Task* task = nullptr) {
    auto s = CameraImuCaptureSession::open(*engine_, rig_, "cam0", "imu0",
                                           {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}},
                                           task, opt);
    EXPECT_TRUE(s.ok()) << s.error().to_string();
    for (std::size_t i = 0; i < s.value()->frame_count(); ++i) EXPECT_TRUE(s.value()->frame(i).ok());
    return s.value()->status();
  }

  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::string cam_, imu_, rig_;
};

TEST_F(CameraImuAreaTest, ValidatedAreaExcludesCornersBeyondItAndKeepsTheAnswer) {
  adopt_intrinsics(250);
  const auto run = run_camera_imu(Json::object());
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  ASSERT_EQ(run.inputs.size(), 1u);
  EXPECT_EQ(run.inputs[0].area_of_use["radius_px"].get<double>(), 250.0);
  print_area(run);
  const auto& a = run.diagnostics["intrinsics_area_of_use"];
  EXPECT_EQ(a["source"], "validated");
  EXPECT_GT(a["corners_excluded"].get<int>(), 0);         // the recording reaches beyond 250 px
  EXPECT_LE(a["max_corner_radius_used_px"].get<double>(), 250.0);
  expect_known_answer(run);
  const auto v = engine_->validate(run.id, model::ValidationMode::Acceptance).value();
  std::string why;
  for (const auto& c : v.checks) {
    if (c.status != model::CheckStatus::Passed) why += c.id + " (" + model::to_string(c.status) + "): " + c.reason + "\n";
  }
  EXPECT_EQ(check(v, "intrinsics_area_of_use").status, model::CheckStatus::Passed) << check(v, "intrinsics_area_of_use").reason;
  EXPECT_EQ(v.outcome, model::Outcome::Passed) << why;
  EXPECT_EQ(v.data["intrinsics_area_of_use"]["radius_px"].get<double>(), 250.0);

  // The review counts what the run uses: the same corners beyond the area, the frames it poses.
  const auto st = review();
  std::printf("  review: area %s r <= %.0f px; %zu of %zu frames usable; corners %zu inside, %zu beyond\n", st.area_source.c_str(),
              st.area_radius_px, st.frames_in_area, st.frames_detected, st.corners_in_area, st.corners_beyond);
  EXPECT_EQ(st.area_source, "validated");
  EXPECT_EQ(st.area_radius_px, 250.0);
  EXPECT_EQ(st.corners_beyond, a["corners_excluded"].get<std::size_t>());
  EXPECT_EQ(st.frames_detected, a["views_detected"].get<std::size_t>());
  EXPECT_EQ(st.frames_in_area, a["views_detected"].get<std::size_t>() - a["views_excluded"].get<std::size_t>());
  EXPECT_TRUE(st.enough);
  // And the turning is the run's own number, which the check judges: not another measure of the same thing.
  EXPECT_TRUE(st.as_the_run);
  EXPECT_EQ(st.pairs_looked_at, run.diagnostics["pairs"].get<std::size_t>());
  EXPECT_EQ(st.pairs_kept, run.diagnostics["inliers"].get<std::size_t>());
  EXPECT_NEAR(st.correlation, run.diagnostics["correlation_peak"].get<double>(), 1e-6);
  for (std::size_t i = 0; i < 3; ++i) EXPECT_NEAR(st.excitation[i], run.diagnostics["excitation_rad_s"][i].get<double>(), 1e-6) << i;
  {  // Jumping through the recording leaves no neighbours to count between: it is said, not shown as a rig that did not turn.
    auto s = CameraImuCaptureSession::open(*engine_, rig_, "cam0", "imu0", {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}}).value();
    for (std::size_t i = 0; i < s->frame_count(); i += 3) ASSERT_TRUE(s->frame(i).ok());
    const auto jumped = s->status();
    EXPECT_FALSE(jumped.enough);
    EXPECT_TRUE(std::any_of(jumped.hints.begin(), jumped.hints.end(), [](const std::string& h) { return h.find("instead of jumping") != std::string::npos; }));
  }
  // While collecting, with every other pair of neighbours looked at, it is said with caution: less than the run's, and
  // a stretch in which the board's pictures do not follow the turning is left out. (Only a stretch: the run's rule compares
  // each pair with the usual one, so if none follows, none is left out, and the run fails its correlation_peak instead.)
  const auto live = [&](bool all_follow) {
    auto s = CameraImuCaptureSession::live(*engine_, cam_, {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}}).value();
    s->set_frame_interval(0.05);
    const auto reader = data::open_reader("euroc_asl", root_ / "rig").value();
    const auto frames = reader->image_frames("cam0").value();
    const auto imu = reader->read_imu("imu0", {-1, 0, 1, 2, 3, 4, 5}).value();
    const std::size_t stuck = frames.size() / 2 / 4 * 4;  // 2 s of the same picture
    std::size_t k = 0;
    const auto samples_until = [&](std::int64_t t) {
      for (; k < imu.count; ++k) {
        devices::ImuSample x;
        x.stream = "imu0";
        x.stamp.host_ns = imu.origin_ns + std::llround(imu.columns[0][k] * 1e9);
        if (x.stamp.host_ns > t) break;
        for (std::size_t a = 0; a < 3; ++a) x.gyro[a] = imu.columns[1 + a][k], x.accel[a] = imu.columns[4 + a][k];
        s->push_imu(x);
      }
    };
    for (std::size_t i = 0; i < frames.size(); ++i) {
      samples_until(frames[i].timestamp_ns);
      s->set_frames_arrived(i + 1);
      if (i % 4 >= 2) continue;
      const cv::Mat g = data::read_gray(frames[!all_follow && i >= stuck && i < stuck + 40 ? stuck : i].path);
      devices::ImageSample x;
      x.stream = "cam0", x.stamp.host_ns = frames[i].timestamp_ns, x.encoding = "mono8", x.width = g.cols, x.height = g.rows;
      x.data.assign(g.data, g.data + g.total());
      EXPECT_TRUE(s->push_frame(x).ok());
    }
    samples_until(std::numeric_limits<std::int64_t>::max());
    return s->status();
  };
  const auto part = live(true);
  std::printf("  turning: run %.3f, review %.3f, live %.3f rad/s from %zu pairs\n", run.diagnostics["excitation_rad_s"][0].get<double>(), st.excitation[0],
              part.excitation[0], part.pairs_looked_at);
  EXPECT_GE(part.pairs_looked_at, 40u);
  EXPECT_LT(part.excitation[0], st.excitation[0]);
  EXPECT_GT(part.excitation[0], 0.5 * st.excitation[0]);
  // Which turn each IMU axis is on the rig, from the same pictures: the nearest of the camera's axes (x nod, y left and right, z tilt).
  const cv::Matx33d R_ci = rod(kRciVec);
  std::printf("  rotation known to %.2f deg\n", part.turn_error_deg);
  EXPECT_GE(part.turn_error_deg, 0);
  for (int a = 0; a < 3; ++a) {
    RigTurn expected = RigTurn::Unknown;
    for (int c = 0; c < 3; ++c) if (std::abs(R_ci(c, a)) > std::cos(25 * M_PI / 180)) expected = std::array{RigTurn::Nod, RigTurn::LeftRight, RigTurn::SidewaysTilt}[static_cast<std::size_t>(c)];
    EXPECT_EQ(part.turn[static_cast<std::size_t>(a)], part.pairs_looked_at >= CameraImuCaptureStatus::kMinPairs ? expected : RigTurn::Unknown) << a;
  }
  // The names go when what comes later makes the rotation unsure: here the pictures no longer belong to the IMU's motion.
  {
    const auto reader = data::open_reader("euroc_asl", root_ / "rig").value();
    const auto frames = reader->image_frames("cam0").value();
    const auto imu = reader->read_imu("imu0", {-1, 0, 1, 2, 3, 4, 5}).value();
    auto opened = CameraImuCaptureSession::live(*engine_, cam_, {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}});
    ASSERT_TRUE(opened.ok()) << opened.error().message;
    auto& s = *opened.value();
    s.set_frame_interval(static_cast<double>(frames[1].timestamp_ns - frames[0].timestamp_ns) * 1e-9);
    const std::int64_t length = frames.back().timestamp_ns - frames.front().timestamp_ns + frames[1].timestamp_ns - frames[0].timestamp_ns;
    bool named = false, gone = false;
    double sure = -1, unsure = -1;
    for (int round = 0; round < 4 && !gone; ++round) {  // the recording again and again, from the second time on with the pictures of another moment
      std::size_t k = 0;
      for (std::size_t i = 0; i < frames.size() && !gone; ++i) {
        const std::int64_t t = frames[i].timestamp_ns + round * length;
        for (; k < imu.count && imu.origin_ns + std::llround(imu.columns[0][k] * 1e9) + round * length <= t; ++k) {
          devices::ImuSample x;
          x.stream = "imu0", x.stamp.host_ns = imu.origin_ns + std::llround(imu.columns[0][k] * 1e9) + round * length;
          for (std::size_t a = 0; a < 3; ++a) x.gyro[a] = imu.columns[1 + a][k], x.accel[a] = imu.columns[4 + a][k];
          s.push_imu(x);
        }
        s.set_frames_arrived(static_cast<std::size_t>(round) * frames.size() + i + 1);
        const cv::Mat g = data::read_gray(frames[round == 0 ? i : (i + frames.size() / 3) % frames.size()].path);
        devices::ImageSample x;
        x.stream = "cam0", x.stamp.host_ns = t, x.encoding = "mono8", x.width = g.cols, x.height = g.rows;
        x.data.assign(g.data, g.data + g.total());
        ASSERT_TRUE(s.push_frame(x).ok());
        if ((i + 1) % 20 != 0) continue;
        const auto now = s.status();  // once a second, as the page asks
        const bool any = now.turn != std::array<RigTurn, 3>{};
        if (round == 0) named = any, sure = now.turn_error_deg;
        else if (!any && !gone) gone = true, unsure = now.turn_error_deg;
      }
    }
    std::printf("  names: rotation known to %.2f deg; after pictures that do not belong %.2f deg\n", sure, unsure);
    EXPECT_TRUE(named);
    EXPECT_LE(sure, 5);
    EXPECT_TRUE(gone);
    EXPECT_GT(unsure, 10);
  }
  // Pictures of another moment all the way (KI-19): it turned enough, but not as the pictures show, and that is not ENOUGH.
  {
    const auto reader = data::open_reader("euroc_asl", root_ / "rig").value();
    const auto frames = reader->image_frames("cam0").value();
    const auto imu = reader->read_imu("imu0", {-1, 0, 1, 2, 3, 4, 5}).value();
    for (const std::size_t shifted : {std::size_t{0}, frames.size() / 3}) {
      auto s = CameraImuCaptureSession::live(*engine_, cam_, {{"type", "checkerboard"}, {"rows", kRows}, {"cols", kCols}, {"square_size_m", kSquare}}).value();
      s->set_frame_interval(0.05);
      for (std::size_t k = 0; k < imu.count; ++k) {
        devices::ImuSample x;
        x.stream = "imu0", x.stamp.host_ns = imu.origin_ns + std::llround(imu.columns[0][k] * 1e9);
        for (std::size_t i = 0; i < 3; ++i) x.gyro[i] = imu.columns[1 + i][k], x.accel[i] = imu.columns[4 + i][k];
        s->push_imu(x);
      }
      for (std::size_t i = 0; i < frames.size(); ++i) {
        const cv::Mat g = data::read_gray(frames[(i + shifted) % frames.size()].path);
        devices::ImageSample x;
        x.stream = "cam0", x.stamp.host_ns = frames[i].timestamp_ns, x.encoding = "mono8", x.width = g.cols, x.height = g.rows;
        x.data.assign(g.data, g.data + g.total());
        ASSERT_TRUE(s->push_frame(x).ok());
      }
      s->set_frames_arrived(frames.size());
      const auto got = s->status();
      std::printf("  pictures %zu later: correlation %.3f, turning %.3f rad/s, %s\n", shifted, got.correlation, got.excitation[0], got.enough ? "enough" : "not enough");
      EXPECT_TRUE(got.turned_enough());
      EXPECT_EQ(got.motions_differ(), shifted > 0);
      EXPECT_EQ(got.enough, shifted == 0);
    }
  }
  const auto broken = live(false);
  std::printf("  a stretch not followed: %zu of %zu pairs kept; all followed: %zu of %zu\n", broken.pairs_kept, broken.pairs_looked_at, part.pairs_kept, part.pairs_looked_at);
  EXPECT_LE(part.pairs_looked_at - part.pairs_kept, 3u);
  EXPECT_GE(broken.pairs_looked_at - broken.pairs_kept, 7u);  // most of the 10 pairs in it
  // Narrowed to 40 px, the review says the frames are lost and that the recording is not enough.
  const auto narrow_review = review({{}, 40.0});
  EXPECT_EQ(narrow_review.area_source, "validated, narrowed by the task");
  EXPECT_LT(narrow_review.frames_in_area, 20u);
  EXPECT_FALSE(narrow_review.enough);
  bool lost_hint = false;
  for (const auto& h : narrow_review.hints) lost_hint |= h.find("will not be used") != std::string::npos;
  EXPECT_TRUE(lost_hint);

  // The task narrows the area to 40 px: too few views keep 12 corners; the run fails and names the area.
  const auto narrow = run_camera_imu({{"intrinsics_area_px", 40.0}});
  EXPECT_EQ(narrow.status, model::RunStatus::Failed);
  EXPECT_NE(narrow.message.find("area of use"), std::string::npos) << narrow.message;
  EXPECT_EQ(narrow.diagnostics["intrinsics_area_of_use"]["source"], "validated, narrowed by the task");
}

// The rig recording as mscal records it: data.csv on arrival, which a busy computer makes late, and each device's own
// stamps beside it. Timed by those, the known answer comes back; the page, the export and the validation say and keep it.
TEST_F(CameraImuAreaTest, EachStreamIsTimedByItsOwnClockWhereThatRuns) {
  const std::string ext = external_intrinsics();
  const fs::path rec = root_ / "recorded", from = root_ / "rig" / "mav0";
  std::mt19937 rng(3);
  std::exponential_distribution<double> tail(1 / 12.0);
  // `held`: the least a sample needs to arrive [ms]; `drift`: of its clock.
  double usual_ms = 0;  // how late the samples of the last stream came on average
  const auto recorded = [&](const char* stream, double held, double drift, bool frozen) {
    double sum = 0, n = 0;
    fs::create_directories(rec / "mav0" / stream);
    std::ifstream in(from / stream / "data.csv");
    std::ofstream out(rec / "mav0" / stream / "data.csv"), own(rec / "mav0" / stream / "device_stamps.csv");
    std::string line;
    long long last = 0;
    while (std::getline(in, line)) {
      if (line[0] == '#') {
        out << line << "\n";
        continue;
      }
      const auto comma = line.find(',');
      const long long made = std::stoll(line.substr(0, comma));
      const bool busy = made / 1'000'000'000LL % 3 == 0;
      const long long t = std::max(last + 50'000, made + static_cast<long long>(1e6 * (held + (busy ? tail(rng) : 0.0))));
      last = t;
      sum += static_cast<double>(t - made) * 1e-6, n += 1;
      out << t << line.substr(comma) << "\n";
      own << t << "," << (frozen ? 5 : 900'000'000'000LL + static_cast<long long>(static_cast<double>(made) * (1 + drift))) << "," << t << "\n";
    }
    usual_ms = sum / n;
  };
  recorded("cam0", 30, 40e-6, false);
  fs::copy(from / "cam0" / "data", rec / "mav0" / "cam0" / "data");
  std::ofstream(rec / "capture.json") << R"({"schema":"mscal.capture/4","state":"complete","time_base":{"data_csv":"host_receive"}})";
  const auto import = [&] {
    DatasetImport d;
    d.path = rec, d.reader = "euroc_asl", d.bindings = {{"cam0", cam_}, {"imu0", imu_}};
    auto r = engine_->import_dataset(d);
    EXPECT_TRUE(r.ok()) << r.error().to_string();
    rig_ = r.value().id;
  };
  const auto answer = [&](const model::Run& run) {
    const auto& T = run.result["T_cam_imu"];
    cv::Matx33d R;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) R(i, j) = T["rotation"][i][j].get<double>();
    }
    const cv::Vec3d t(T["translation"][0].get<double>(), T["translation"][1].get<double>(), T["translation"][2].get<double>());
    const std::array<double, 4> a{rotation_deg(rod(kRciVec), R), cv::norm(t - kTci) * 1e3, run.result["timeshift_cam_imu_s"].get<double>() * 1e3,
                                  run.diagnostics["correlation_peak"].get<double>()};
    std::printf("  %s\n  rotation %.3f deg, translation %.1f mm, time shift %.2f ms, correlation %.4f\n", run.message.c_str(), a[0], a[1], a[2], a[3]);
    return a;
  };

  recorded("imu0", 5, -20e-6, false);
  import();
  const auto run = run_camera_imu(Json::object(), ext);
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  const auto own = answer(run);
  EXPECT_LT(own[0], 0.5);
  EXPECT_LT(own[1], 20.0);
  EXPECT_NEAR(own[2], 5.0 - 30.0, 2.0);  // what the two need to arrive, at the least
  const auto by_arrival = run_camera_imu({{"stream_times", "arrival"}}, ext);
  ASSERT_EQ(by_arrival.status, model::RunStatus::Succeeded) << by_arrival.message;
  EXPECT_LT(answer(by_arrival)[3], own[3]);
  for (const char* sensor : {"camera", "IMU"}) {  // asked for: no clock failed
    const auto c = data::recorded_clock(by_arrival.diagnostics, sensor);
    EXPECT_EQ(c.reason, "as the setting asks");
    EXPECT_FALSE(c.failed);
  }
  const Json times = run.diagnostics["stream_times"];
  ASSERT_EQ(times.size(), 2u);
  EXPECT_EQ(times[0]["timed_by"], "own");
  EXPECT_EQ(times[1]["timed_by"], "own");
  EXPECT_NEAR(times[0]["drift_ppm"].get<double>(), 40, 40);  // 12 s say little about it
  EXPECT_NE(run.message.find("timed: camera by its own clock, IMU by its own clock"), std::string::npos) << run.message;

  // The review after Stop looks at the motion at the same times.
  EXPECT_TRUE(review({{{"intrinsics", ext}}, 0.0}).enough);
  // What it says when the two agree too little. Here they agree well, so the task of this test alone sets its limit just above what they reach; the product's 0.9 stays.
  const auto refused = [&](const model::Run& of, double agree) {
    auto task = engine_->store().task(of.task_id).value();
    task.acceptance.thresholds["correlation_peak"] = (1 + agree) / 2;
    const auto st = review({{{"intrinsics", ext}}, 0.0}, &task);
    EXPECT_TRUE(st.motions_differ()) << st.correlation;
    std::string said;
    for (std::size_t i = 0; i < st.hints.size(); ++i) {
      if (st.asks[i].ask == Ask::AgreeTooLittle || st.asks[i].ask == Ask::AgreeTooLittleByArrival) said += st.hints[i];
    }
    return said;
  };
  const std::string little = refused(run, own[3]);
  EXPECT_NE(little.find("Keep the whole target in the picture all the time: turn less far, or step back."), std::string::npos) << little;

  // Validated as it is; an edit of the stamps alone, which the fingerprint does not cover, is noticed.
  auto v = engine_->validate(run.id, model::ValidationMode::Acceptance).value();
  EXPECT_EQ(v.compatibility, "compatible");
  EXPECT_EQ(v.data["source_datasets"][0]["state"], "unchanged");
  EXPECT_TRUE(engine_->run_issues(run, true).empty());
  const auto notes = collect_result_notes(CollectKind::CameraImu, run, v);
  ASSERT_FALSE(notes.empty());
  EXPECT_EQ(notes[0], "Timed: camera by its own clock, IMU by its own clock.");
  ExportOptions eo;
  eo.out_dir = root_ / "export";
  const auto ex = engine_->export_run(run.id, v.id, eo);
  ASSERT_TRUE(ex.ok()) << ex.error().to_string();
  for (const char* f : {"report.html", "camchain-imucam.yaml"}) {
    EXPECT_NE(read_file(eo.out_dir / f).value().find("camera by its own clock, IMU by its own clock"), std::string::npos) << f;
  }
  const fs::path stamps = rec / "mav0" / "cam0" / "device_stamps.csv";
  const auto kept = read_file(stamps).value();
  std::ofstream(stamps, std::ios::app) << "1,2,3\n";
  v = engine_->validate(run.id, model::ValidationMode::Acceptance).value();
  EXPECT_NE(v.compatibility, "compatible");
  EXPECT_EQ(v.data["source_datasets"][0]["state"], "CHANGED");
  EXPECT_EQ(v.data["source_datasets"][0]["changed_device_stamps"], Json::array({"mav0/cam0/device_stamps.csv"}));
  EXPECT_FALSE(engine_->preview_adopt(v.id).value().allowed);
  EXPECT_FALSE(engine_->run_issues(run, true).empty());
  ASSERT_TRUE(write_file_atomic(stamps, kept).ok());
  EXPECT_EQ(engine_->validate(run.id, model::ValidationMode::Acceptance).value().compatibility, "compatible");

  // The rig's IMU without satellite time: its clock stands still, so it stays on arrival, and that is said.
  recorded("imu0", 5, 0, true);
  import();
  const auto mixed = run_camera_imu(Json::object(), ext);
  ASSERT_EQ(mixed.status, model::RunStatus::Succeeded) << mixed.message;
  std::printf("  IMU samples late by %.2f ms on average\n", usual_ms);
  const auto part = answer(mixed);
  EXPECT_NEAR(part[2], usual_ms - 30.0, 2.0);  // from the camera's shortest delay to the IMU's usual one
  EXPECT_NE(mixed.message.find("camera by its own clock, IMU by arrival (its clock stands still)"), std::string::npos) << mixed.message;
  EXPECT_FALSE(data::recorded_clock(mixed.diagnostics, "camera").failed);
  EXPECT_TRUE(data::recorded_clock(mixed.diagnostics, "IMU").failed);
  // The review names that clock too, not how the rig was turned.
  const std::string named = refused(mixed, part[3]);
  EXPECT_EQ(named.find("The IMU was timed by arrival (its clock stands still), which is less exact, and the board's motion and the IMU's agree too little. "
                       "Collect again. (Correlation "), 0u) << named;
}

TEST_F(CameraImuAreaTest, ExternalIntrinsicsAreNeverFormallyValidatedEvenWithADeclaredArea) {
  const std::string ext = external_intrinsics();
  // Without an area: every corner used; the area check is skipped, the outcome Inconclusive.
  const auto all = run_camera_imu(Json::object(), ext);
  ASSERT_EQ(all.status, model::RunStatus::Succeeded) << all.message;
  print_area(all);
  EXPECT_EQ(all.diagnostics["intrinsics_area_of_use"]["source"], "none");
  EXPECT_EQ(all.diagnostics["intrinsics_area_of_use"]["corners_excluded"].get<int>(), 0);
  EXPECT_GT(all.diagnostics["intrinsics_area_of_use"]["max_corner_radius_used_px"].get<double>(), 250.0);
  expect_known_answer(all);
  auto v = engine_->validate(all.id, model::ValidationMode::Acceptance).value();
  EXPECT_EQ(check(v, "intrinsics_area_of_use").status, model::CheckStatus::Skipped);
  EXPECT_NE(check(v, "intrinsics_area_of_use").reason.find("no validated area of use"), std::string::npos);
  EXPECT_EQ(v.outcome, model::Outcome::Inconclusive);
  EXPECT_FALSE(engine_->preview_adopt(v.id).value().allowed);

  // The review says the result cannot be formally validated with external intrinsics.
  const auto st = review({{{"intrinsics", ext}}, 0.0});
  EXPECT_EQ(st.area_source, "none");
  EXPECT_TRUE(st.intrinsics_external);
  bool external_hint = false;
  for (const auto& h : st.hints) external_hint |= h.find("external intrinsics") != std::string::npos;
  EXPECT_TRUE(external_hint);

  // A declared area restricts the corners but is not a validated one: still Inconclusive.
  const auto declared = run_camera_imu({{"intrinsics_area_px", 250.0}}, ext);
  ASSERT_EQ(declared.status, model::RunStatus::Succeeded) << declared.message;
  print_area(declared);
  EXPECT_EQ(declared.diagnostics["intrinsics_area_of_use"]["source"], "declared");
  EXPECT_LE(declared.diagnostics["intrinsics_area_of_use"]["max_corner_radius_used_px"].get<double>(), 250.0);
  expect_known_answer(declared);
  v = engine_->validate(declared.id, model::ValidationMode::Acceptance).value();
  EXPECT_EQ(check(v, "intrinsics_area_of_use").status, model::CheckStatus::Skipped);
  EXPECT_NE(check(v, "intrinsics_area_of_use").reason.find("declared by the task, not validated"), std::string::npos);
  EXPECT_EQ(v.outcome, model::Outcome::Inconclusive);
}

// An mscal intrinsics export re-imported as an external parameter set carries validation.area_of_use in the file,
// but an external set is never a validated input: the area source is "none" and the result stays Inconclusive.
TEST_F(CameraImuAreaTest, AnMscalExportReimportedAsExternalIsNotAValidatedArea) {
  adopt_intrinsics(250);
  std::string slot;
  for (const auto& st : engine_->active_slots()) {
    if (st.run.kind == "camera_intrinsics") slot = st.slot_key;
  }
  ASSERT_FALSE(slot.empty());
  ExportOptions eo;
  eo.out_dir = root_ / "intrinsics_export";
  eo.yaml = eo.html = false;
  const auto ex = engine_->export_slot(slot, eo);
  ASSERT_TRUE(ex.ok()) << ex.error().to_string();
  std::ifstream f(root_ / "intrinsics_export" / "calibration.json");
  const Json doc = Json::parse(f);
  ASSERT_EQ(doc["validation"]["area_of_use"]["radius_px"].get<double>(), 250.0);  // the file says where it was validated
  ParameterImport pi;
  pi.kind = "camera_intrinsics";
  pi.sensors = {cam_};
  pi.file = root_ / "intrinsics_export" / "calibration.json";
  pi.source_type = "prior_system";
  const auto ext = engine_->import_parameters(pi);
  ASSERT_TRUE(ext.ok()) << ext.error().to_string();
  EXPECT_EQ(ext.value().source.format, "mscal_json");

  const auto run = run_camera_imu(Json::object(), ext.value().id);
  ASSERT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
  print_area(run);
  EXPECT_EQ(run.diagnostics["intrinsics_area_of_use"]["source"], "none");
  EXPECT_EQ(run.diagnostics["intrinsics_area_of_use"]["corners_excluded"].get<int>(), 0);
  for (const auto& in : run.inputs) EXPECT_FALSE(in.area_of_use.is_object()) << in.name;
  auto v = engine_->validate(run.id, model::ValidationMode::Acceptance).value();
  EXPECT_EQ(check(v, "intrinsics_area_of_use").status, model::CheckStatus::Skipped);
  EXPECT_EQ(v.outcome, model::Outcome::Inconclusive);
}


// KI-41: one picture of which the area of use leaves a single line of corners. Each method used to fail for it, and none said
// why: "gyro attitude" asked for turning about more axes. Now the picture is left out and the run's message says so.
TEST_F(CameraImuAreaTest, APictureWithOneLineOfCornersLeftIsLeftOutAndNamed) {
  constexpr int rows = 3, cols = 12, odd = 120;
  const fs::path m = root_ / "line" / "mav0";
  fs::create_directories(m / "cam0" / "data");
  fs::create_directories(m / "imu0");
  fs::copy_file(root_ / "rig" / "mav0" / "imu0" / "data.csv", m / "imu0" / "data.csv");
  std::ofstream cams(m / "cam0" / "data.csv");
  cams << "#timestamp [ns],filename\n";
  const cv::Vec3d middle(4 * kSquare - 5.5 * kSquare, 2.5 * kSquare - 1 * kSquare, 0);  // this board has its middle where the other has it
  for (int i = 0; i < 240; ++i) {
    cv::Matx33d R_wc;
    cv::Vec3d p_wc, rvec;
    camera_pose(i * 0.05, R_wc, p_wc);
    cv::Vec3d tvec = R_wc.t() * (middle - p_wc);
    cv::Rodrigues(R_wc.t(), rvec);
    if (i == odd) {  // far away, upright and at the side: only the first of its lines of 12 is within 240 px of the centre
      const double z = 500 * kSquare / 11;
      rvec = {0, 0, -M_PI / 2}, tvec = {230.5 / 500 * z, 60.5 / 500 * z, z};
    }
    const long long ns = 2'000'000'000LL + static_cast<long long>(i) * 50'000'000LL;
    cv::imwrite((m / "cam0" / "data" / (std::to_string(ns) + ".png")).string(),
                testing::render_checkerboard(kK, {rvec, tvec}, rows, cols, kSquare, {640, 480}));
    cams << ns << "," << ns << ".png\n";
  }
  cams.close();
  DatasetImport di;
  di.path = root_ / "line";
  di.reader = "euroc_asl";
  di.bindings = {{"cam0", cam_}, {"imu0", imu_}};
  const auto data = engine_->import_dataset(di);
  ASSERT_TRUE(data.ok()) << data.error().to_string();
  const auto intrinsics = external_intrinsics();
  const Json board = {{"type", "checkerboard"}, {"rows", rows}, {"cols", cols}, {"square_size_m", kSquare}};
  const auto run = [&](const std::string& algorithm, const Json& extra) {
    TaskSpec spec;
    spec.kind = algorithm == "camera_imu_rotation.gyro_alignment" ? "camera_imu_rotation" : "camera_imu", spec.algorithm_id = algorithm;
    spec.sensors = {cam_, imu_};
    spec.dataset_ids = {data.value().id};
    spec.settings = {{"target", board}, {"intrinsics_area_px", 240.0}};
    for (const auto& [k, v] : extra.items()) spec.settings[k] = v;
    spec.input_sources["intrinsics"] = intrinsics;
    const auto task = engine_->create_task(spec);
    EXPECT_TRUE(task.ok()) << task.error().to_string();
    return engine_->start_run(task.value().id).value()->wait().value();
  };
  const std::string standard = "camera_imu.accel_lever_arm", rotation_only = "camera_imu_rotation.gyro_alignment";
  std::vector<std::pair<std::string, Json>> methods = {{standard, Json::object()}, {rotation_only, Json::object()}, {"camera_imu.gyro_attitude", Json::object()}};
  if (algorithms::Registry::builtin().algorithm(standard)->check_settings({{"target", board}, {"refine", "ceres"}}).ok()) methods.push_back({standard, {{"refine", "ceres"}}});  // a build with Ceres
  for (const auto& [algorithm, extra] : methods) {
    const auto r = run(algorithm, extra);
    const std::string which = algorithm + " " + extra.dump();
    std::printf("  %s: %s\n", which.c_str(), r.message.c_str());
    EXPECT_EQ(r.status, model::RunStatus::Succeeded) << which << ": " << r.message;
    const auto& a = r.diagnostics["intrinsics_area_of_use"];
    print_area(r);
    // The picture was found and is not one of those with too few corners left; it is not among the posed ones either.
    EXPECT_EQ(a["views_detected"].get<int>() - a["views_excluded"].get<int>() - a["views_posed"].get<int>(), 1) << which;
    EXPECT_NE(r.message.find("1 picture left out"), std::string::npos) << which << ": " << r.message;
    EXPECT_NE(r.message.find("on one line"), std::string::npos) << which << ": " << r.message;
    if (algorithm != rotation_only && r.status == model::RunStatus::Succeeded) expect_known_answer(r);
  }
}

}  // namespace
}  // namespace mscal::engine
