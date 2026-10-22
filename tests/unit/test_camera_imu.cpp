// Camera-IMU rotation / time-offset: synthetic known answers that pin the conventions
// (T_cam_imu direction and the sign of timeshift_cam_imu, t_imu = t_cam + shift).

#include <gtest/gtest.h>

#include <random>

#include <opencv2/calib3d.hpp>

#include "camera_imu/rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {
namespace {

cv::Vec3d true_rate(double t) {  // rotation about all axes, IMU frame
  return {0.9 * std::sin(2 * M_PI * 0.31 * t + 0.2) + 0.4 * std::sin(2 * M_PI * 1.3 * t),
          0.7 * std::sin(2 * M_PI * 0.47 * t + 1.1) + 0.3 * std::sin(2 * M_PI * 0.9 * t + 2.0),
          1.1 * std::sin(2 * M_PI * 0.23 * t + 2.3) + 0.2 * std::sin(2 * M_PI * 1.7 * t + 0.5)};
}

struct Scene {
  GyroSeries measured;
  std::vector<CameraRate> cam;
};

Scene make_scene(const cv::Matx33d& R, double shift, const cv::Vec3d& bias, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> gyro_noise(0, 0.005), cam_noise(0, 0.01);
  // Noise-free fine signal for exact interval means.
  std::vector<double> tf;
  std::vector<cv::Vec3d> wf;
  for (double t = 0; t <= 62.0; t += 0.0005) {
    tf.push_back(t);
    wf.push_back(true_rate(t));
  }
  const GyroSeries truth(tf, wf);
  std::vector<double> tg;
  std::vector<cv::Vec3d> wg;
  for (double t = 0; t <= 62.0; t += 0.005) {  // 200 Hz gyro with bias and noise (IMU clock)
    tg.push_back(t);
    wg.push_back(true_rate(t) + bias + cv::Vec3d(gyro_noise(rng), gyro_noise(rng), gyro_noise(rng)));
  }
  std::vector<CameraRate> cam;
  for (double t = 1.0; t + 0.05 <= 60.0; t += 0.05) {  // 20 Hz camera (camera clock)
    const cv::Vec3d w = R * truth.mean(t + shift, t + 0.05 + shift);  // t_imu = t_cam + shift
    cam.push_back({t, t + 0.05, w + cv::Vec3d(cam_noise(rng), cam_noise(rng), cam_noise(rng))});
  }
  return {GyroSeries(tg, wg), cam};
}

void expect_recovers(double shift) {
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.3, -1.2, 2.0), R);
  const cv::Vec3d bias(0.01, -0.02, 0.005);
  const Scene s = make_scene(R, shift, bias, 3);
  const auto e = estimate_shift(s.cam, s.measured, 0.1);
  ASSERT_TRUE(e.ok);
  EXPECT_NEAR(e.shift_s, shift, 0.001) << "timeshift sign or value wrong";
  EXPECT_GT(e.peak, 0.95);
  const auto r = estimate_rotation(s.cam, s.measured, e.shift_s);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.R_cam_imu, R), 0.2) << "T_cam_imu direction wrong";
  EXPECT_LT(cv::norm(r.gyro_bias - bias), 0.002);
  EXPECT_LT(r.residual_rms, 0.03);
  EXPECT_GT(r.excitation[0], 0.2);  // all axes excited
}

TEST(CameraImu, RecoversPositiveShiftRotationAndBias) { expect_recovers(+0.0123); }
TEST(CameraImu, RecoversNegativeShift) { expect_recovers(-0.020); }

TEST(CameraImu, CameraRatesFromPoses) {
  // Camera rotating at a constant body rate w: R_tc(t) = R0 exp([w]x t), R_ct = R_tc^T.
  const cv::Vec3d w(0.2, -0.5, 0.9);
  std::vector<double> t;
  std::vector<cv::Matx33d> Rct;
  cv::Matx33d R0;
  cv::Rodrigues(cv::Vec3d(0.1, 0.2, 0.3), R0);
  for (int k = 0; k < 20; ++k) {
    cv::Matx33d E;
    cv::Rodrigues(w * (0.05 * k), E);
    t.push_back(0.05 * k);
    Rct.push_back((R0 * E).t());
  }
  t.erase(t.begin() + 10);  // a missed detection creates a 0.1 s gap
  Rct.erase(Rct.begin() + 10);
  const auto rates = camera_rates(t, Rct, 0.075);
  ASSERT_EQ(rates.size(), 17u);  // 18 pairs minus the gap
  for (const auto& r : rates) EXPECT_LT(cv::norm(r.w - w), 1e-9);
}

TEST(CameraImu, EurocTbsConvention) {
  // EuRoC sensor.yaml T_BS maps sensor -> body (body = IMU): p_imu = T_BS p_cam,
  // so T_cam_imu = inverse(T_BS). Check with a point round trip.
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0.02, -0.03, 1.57), R);
  const cv::Vec3d t(-0.0216, -0.0647, 0.0098);
  const cv::Vec3d p_cam(0.3, -0.2, 1.5);
  const cv::Vec3d p_imu = R * p_cam + t;              // T_BS
  const cv::Vec3d back = R.t() * p_imu - R.t() * t;   // T_cam_imu = [R^T, -R^T t]
  EXPECT_LT(cv::norm(back - p_cam), 1e-12);
  EXPECT_NEAR(rotation_angle_deg(R.t(), R.t()), 0.0, 1e-9);
}

TEST(CameraImu, QuaternionOfIdentityAndHalfTurn) {
  const auto q = quaternion_xyzw(cv::Matx33d::eye());
  EXPECT_NEAR(q[3], 1.0, 1e-12);
  cv::Matx33d R;
  cv::Rodrigues(cv::Vec3d(0, 0, M_PI), R);
  const auto h = quaternion_xyzw(R);
  EXPECT_NEAR(std::abs(h[2]), 1.0, 1e-9);
}

}  // namespace
}  // namespace mscal::algorithms::camera_imu
