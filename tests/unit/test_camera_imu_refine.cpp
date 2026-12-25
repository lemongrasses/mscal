// Camera-IMU: linear baseline vs vector time-shift refinement vs Ceres refinement on synthetic target
// corners with a known answer (synthetic evidence). The same corners feed every variant; several
// seeds; pinhole-radtan and fisheye cameras; Ceres also from a perturbed start.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <random>

#include <opencv2/calib3d.hpp>

#include "camera_imu/lever_arm.hpp"
#include "camera_imu/rotation_offset.hpp"
#include "camera_imu/vi_refine.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "draws.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

namespace ci = camera_intrinsics;

cv::Matx33d rodrigues(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

struct Truth {
  cv::Matx33d R_ci = rodrigues({0.02, -0.03, 0.01}) * cv::Matx33d(0, -1, 0, 1, 0, 0, 0, 0, 1);  // EuRoC-like
  cv::Vec3d t_ci{-0.021, 0.064, 0.009};  // IMU origin in the camera frame (~7 cm)
  double shift = 0.012;                  // t_imu = t_cam + shift
  cv::Vec3d bg{0.002, -0.003, 0.001}, ba{0.05, -0.04, 0.08};
  cv::Vec3d g{0, 9.81, 0};               // gravity in the target frame
};

// Camera pose in the target frame (camera looks along +z at the board at z = 0).
void camera_pose(double t, cv::Matx33d* R_tc, cv::Vec3d* p_tc) {
  // Calibration-like motion: rotation rates up to ~0.7 rad/s about every axis, ~1 rad/s^2.
  *p_tc = {0.25 * std::sin(1.2 * t), 0.2 * std::sin(1.5 * t + 1.0), -1.1 + 0.15 * std::sin(1.9 * t + 2.0)};
  *R_tc = rodrigues({0.4 * std::sin(1.7 * t), 0.4 * std::sin(1.3 * t + 0.5), 0.5 * std::sin(1.1 * t + 1.0)});
}
void imu_pose(const Truth& x, double t, cv::Matx33d* R_ti, cv::Vec3d* p_ti) {
  cv::Matx33d R_tc;
  cv::Vec3d p_tc;
  camera_pose(t, &R_tc, &p_tc);
  *R_ti = R_tc * x.R_ci;
  *p_ti = p_tc + R_tc * x.t_ci;
}

struct Data {
  ci::CameraModel cam;
  std::vector<PoseSample> poses;  // PnP
  std::vector<ci::View> views;
  std::vector<ImuSample> imu;
};

// noise scales that of the IMU and of the corners.
Data simulate(const Truth& x, bool fisheye, unsigned seed, double duration = 40.0, double rate = 200, double noise = 1.0) {
  Data d;
  if (fisheye) {
    d.cam.model = "pinhole-equi", d.cam.width = 512, d.cam.height = 512;
    d.cam.fx = 190.97, d.cam.fy = 190.98, d.cam.cx = 254.93, d.cam.cy = 256.90;
    d.cam.dist = {0.0034, 0.0007, -0.0020, 0.0002};
  } else {
    d.cam.model = "pinhole-radtan", d.cam.width = 752, d.cam.height = 480;
    d.cam.fx = 458.65, d.cam.fy = 457.30, d.cam.cx = 367.22, d.cam.cy = 248.38;
    d.cam.dist = {-0.2834, 0.0739, 0.0002, 0.00002};
  }
  std::mt19937 rng(seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  // IMU (true time); EuRoC-class densities: gyro 1.7e-4 rad/s/sqrt(Hz), accel 2e-3 m/s^2/sqrt(Hz).
  const double sg = noise * 1.7e-4 * std::sqrt(rate), sa = noise * 2.0e-3 * std::sqrt(rate);
  for (int i = 0; i <= static_cast<int>(duration * rate); ++i) {
    const double t = i / rate, h = 1e-4;
    cv::Matx33d R0, R1, Rm;
    cv::Vec3d p0, p1, pm;
    imu_pose(x, t - h, &R0, &p0);
    imu_pose(x, t + h, &R1, &p1);
    imu_pose(x, t, &Rm, &pm);
    cv::Vec3d w;
    cv::Rodrigues(R0.t() * R1, w);
    w *= 1.0 / (2 * h);
    const cv::Vec3d acc = (p1 - 2 * pm + p0) * (1.0 / (h * h));
    ImuSample s;
    s.t = t;
    s.gyro = w + x.bg + sg * testing::draw_vec3(n01, rng);
    s.accel = Rm.t() * (acc - x.g) + x.ba + sa * testing::draw_vec3(n01, rng);
    d.imu.push_back(s);
  }
  // Camera 20 Hz on the camera clock: frame at camera time tc is taken at IMU time tc + shift.
  std::vector<cv::Point3f> board;
  for (int r = 0; r < 7; ++r) {
    for (int c = 0; c < 9; ++c) board.emplace_back(-0.24f + 0.06f * c, -0.18f + 0.06f * r, 0.f);
  }
  for (double tc = 0.5; tc + x.shift < duration - 0.5; tc += 0.05) {
    cv::Matx33d R_tc;
    cv::Vec3d p_tc;
    camera_pose(tc + x.shift, &R_tc, &p_tc);
    const cv::Matx33d R_ct = R_tc.t();
    const cv::Vec3d t_ct = -(R_ct * p_tc);
    cv::Vec3d rvec;
    cv::Rodrigues(R_ct, rvec);
    std::vector<cv::Point2f> img;
    if (fisheye) {
      std::vector<cv::Point3f> cam_pts;
      for (const auto& b : board) {
        const cv::Vec3d q = R_ct * cv::Vec3d(b.x, b.y, b.z) + t_ct;
        cam_pts.emplace_back(static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]));
      }
      cv::fisheye::projectPoints(cam_pts, img, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), d.cam.K(), d.cam.dist);
    } else {
      cv::projectPoints(board, rvec, t_ct, d.cam.K(), d.cam.opencv_radtan(), img);
    }
    ci::View v;
    for (std::size_t j = 0; j < board.size(); ++j) {
      const float dy = static_cast<float>(noise) * 0.3f * static_cast<float>(n01(rng));  // y first: draws.hpp
      const float dx = static_cast<float>(noise) * 0.3f * static_cast<float>(n01(rng));
      const cv::Point2f q(img[j].x + dx, img[j].y + dy);
      if (q.x < 5 || q.y < 5 || q.x > d.cam.width - 5 || q.y > d.cam.height - 5) continue;
      v.ids.push_back(static_cast<int>(j));
      v.image_points.push_back(q);
      v.object_points.push_back(board[j]);
    }
    if (v.ids.size() < 12 || !ci::solve_pose(d.cam, v)) continue;
    cv::Matx33d R;
    cv::Rodrigues(v.rvec, R);
    d.poses.push_back({tc, R, -(R.t() * v.tvec)});
    d.views.push_back(v);
  }
  return d;
}

struct Errors {
  double rot_deg = 0, trans_mm = 0, shift_ms = 0, seconds = 0;
};
Errors errors(const Truth& x, const cv::Matx33d& R, const cv::Vec3d& t, double shift, double seconds) {
  return {rotation_angle_deg(R, x.R_ci), cv::norm(t - x.t_ci) * 1e3, (shift - x.shift) * 1e3, seconds};
}
double since(std::chrono::steady_clock::time_point a) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
}

struct Variants {
  Errors linear, vector, ceres, ceres_perturbed;
  ViRefineResult refined;
};

Variants run_all(const Truth& x, const Data& d) {
  Variants out;
  std::vector<double> gt, tc;
  std::vector<cv::Vec3d> gw;
  std::vector<cv::Matx33d> Rct;
  for (const auto& s : d.imu) gt.push_back(s.t), gw.push_back(s.gyro);
  for (const auto& p : d.poses) tc.push_back(p.t), Rct.push_back(p.R_ct);
  const GyroSeries gyro(gt, gw);
  LeverArmParams lp;
  // Baseline (camera_imu as shipped): |w| correlation, Kabsch, linear lever arm.
  auto a = std::chrono::steady_clock::now();
  const auto rates = camera_rates(tc, Rct, 1.6 * 0.05);
  const auto sh = estimate_shift(rates, gyro, 0.1);
  const auto rot = estimate_rotation(rates, gyro, sh.shift_s);
  const auto lever = estimate_lever_arm(d.poses, d.imu, rot.R_cam_imu, rot.gyro_bias, sh.shift_s, lp);
  std::printf("  (linear: correlation peak %.4f, excitation %.2f/%.2f/%.2f rad/s)\n", sh.peak, rot.excitation[0],
              rot.excitation[1], rot.excitation[2]);
  out.linear = errors(x, rot.R_cam_imu, lever.t_ci, sh.shift_s, since(a));
  // Vector time-shift refinement, then the same linear lever arm.
  a = std::chrono::steady_clock::now();
  const auto ref = refine_shift(rates, gyro, sh.shift_s, rot);
  const auto lever_v = estimate_lever_arm(d.poses, d.imu, ref.rotation.R_cam_imu, ref.rotation.gyro_bias, ref.shift_s, lp);
  out.vector = errors(x, ref.rotation.R_cam_imu, lever_v.t_ci, ref.shift_s, out.linear.seconds + since(a));
  // Ceres from the baseline.
  ViRefineInput in;
  in.cam = d.cam, in.poses = d.poses, in.views = d.views, in.imu = d.imu;
  in.R_ci = rot.R_cam_imu, in.t_ci = lever.t_ci, in.shift_s = sh.shift_s;
  in.gyro_bias = rot.gyro_bias, in.accel_bias = lever.accel_bias, in.gravity_t = lever.gravity_t;
  out.refined = refine_camera_imu(in, ViRefineOptions{});
  out.ceres = errors(x, out.refined.R_ci, out.refined.t_ci, out.refined.shift_s, out.linear.seconds + out.refined.seconds);
  // Ceres from a perturbed start (1 deg, 2 cm, 5 ms).
  ViRefineInput bad = in;
  bad.R_ci = rodrigues({0.01, -0.012, 0.008}) * in.R_ci;
  bad.t_ci = in.t_ci + cv::Vec3d(0.012, -0.012, 0.01);
  bad.shift_s = in.shift_s + 0.005;
  const auto rb = refine_camera_imu(bad, ViRefineOptions{});
  out.ceres_perturbed = errors(x, rb.R_ci, rb.t_ci, rb.shift_s, rb.seconds);
  return out;
}

void print(const char* name, const Errors& e) {
  std::printf("  %-16s rot %.4f deg  trans %6.2f mm  shift %+6.2f ms  %.2f s\n", name, e.rot_deg, e.trans_mm, e.shift_ms, e.seconds);
}

TEST(CameraImuRefine, AvailableInThisBuild) {
  if (!vi_refine_available()) GTEST_SKIP() << "built without Ceres";
}

TEST(CameraImuRefine, SyntheticComparison) {
  if (!vi_refine_available()) GTEST_SKIP() << "built without Ceres";
  const Truth x;
  // One seed per camera by default (the test also runs under ASan and on ARM); MSCAL_REFINE_SEEDS=3
  // reproduces the evidence table.
  const unsigned seeds = std::getenv("MSCAL_REFINE_SEEDS") ? static_cast<unsigned>(std::atoi(std::getenv("MSCAL_REFINE_SEEDS"))) : 1u;
  for (const bool fisheye : {false, true}) {
    for (unsigned seed = 1; seed <= seeds; ++seed) {
      const Data d = simulate(x, fisheye, seed);
      const auto v = run_all(x, d);
      std::printf("%s seed %u: %zu frames, %zu corners; Ceres: reprojection %.3f px (sigma %.3f), IMU whitened %.2f,"
                  " gyro/accel factor %.2e/%.2e, shift steps %s, %d iterations, %d threads\n",
                  fisheye ? "fisheye" : "radtan", seed, v.refined.frames, v.refined.corners, v.refined.reprojection_rms_px,
                  v.refined.sigma_px, v.refined.imu_whitened_rms, v.refined.gyro_factor, v.refined.accel_factor,
                  [&] {
                    std::string s;
                    for (double m : v.refined.shift_steps_ms) s += std::to_string(m).substr(0, 6) + " ";
                    return s;
                  }().c_str(),
                  v.refined.solver_iterations, v.refined.threads);
      print("linear", v.linear);
      print("vector shift", v.vector);
      print("ceres", v.ceres);
      print("ceres perturbed", v.ceres_perturbed);
      ASSERT_TRUE(v.refined.ok) << v.refined.message;
      // Regression guards (synthetic, known truth; not acceptance tolerances). Observed 2026-10-23
      // over 3 seeds x 2 cameras: Ceres 0.005-0.035 deg, 1.3-1.8 mm, |shift| <= 0.44 ms, also from
      // a 1 deg / 2 cm / 5 ms perturbed start; linear 0.18-0.30 deg, 19-84 mm.
      for (const auto* e : {&v.ceres, &v.ceres_perturbed}) {
        EXPECT_LT(e->rot_deg, 0.1);
        EXPECT_LT(e->trans_mm, 5.0);
        EXPECT_LT(std::abs(e->shift_ms), 1.0);
      }
      EXPECT_LT(v.ceres.trans_mm, v.linear.trans_mm);  // large margin (2 mm vs > 15 mm)
      EXPECT_LT(v.refined.shift_steps_ms.back(), v.refined.shift_steps_ms.front() + 1e-9);  // shrinking
      EXPECT_NEAR(v.refined.sigma_px, 0.3, 0.05);  // the injected corner noise
    }
  }
}

// KI-57: the acceleration of an interval was turned by the attitude at its start, half a sample too early. On clean data
// (no noise, 100 Hz as the rig's IMU) nothing else is left that could be wrong.
TEST(CameraImuRefine, CleanDataGiveTheTrueLeverArmAndShift) {
  if (!vi_refine_available()) GTEST_SKIP() << "built without Ceres";
  const Truth x;
  const auto v = run_all(x, simulate(x, false, 1, 15.0, 100, 0.0));
  ASSERT_TRUE(v.refined.ok) << v.refined.message;
  print("ceres", v.ceres);
  std::printf("  accelerometer bias off by %.4f m/s^2\n", cv::norm(v.refined.accel_bias - x.ba));
  // Regression guards. Observed 2026-12-25: 0.13 mm, 0.00 ms, 0.0003 m/s^2; with the fault 12.93 mm, -0.54 ms, 0.0431 m/s^2.
  EXPECT_LT(v.ceres.trans_mm, 0.5);
  EXPECT_LT(std::abs(v.ceres.shift_ms), 0.1);
  EXPECT_LT(cv::norm(v.refined.accel_bias - x.ba), 0.002);
}

}  // namespace
}  // namespace mscal::algorithms::camera_imu
