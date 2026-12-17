#pragma once

// Camera-IMU translation (lever arm) from the accelerometer, given the rotation, time shift and
// gyro bias. Target frame = world; T_cam_imu: p_cam = R_ci p_imu + t_ci (Kalibr), IMU time =
// camera time + shift.
//
// Linear visual-inertial alignment: the IMU is pre-integrated between camera poses a, b, c about
// `window_s` apart (rotation from the bias-corrected gyro, relative to the IMU frame at the start
// of each interval). Eliminating the IMU velocities at a and b, each triple gives
//   [s dp_bc + (R_tc(c) - R_tc(b)) t_ci] / D2 - [s dp_ab + (R_tc(b) - R_tc(a)) t_ci] / D1
//     = g (D1 + D2) / 2 + R_a (beta_ab - alpha_ab / D1) + R_b alpha_bc / D2
// with alpha/beta the pre-integrated position/velocity (linear in the accelerometer bias),
// R_a = R_tc(a) R_ci, and s the scale of the camera trajectory (1 for a correct target size).
// Camera positions enter only as differences over the window, so pose noise is not amplified
// by differentiation. Unknowns t_ci, g, b_a (and s): unweighted linear least squares.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace mscal::algorithms::camera_imu {

struct PoseSample {
  double t = 0;           // camera time [s]
  cv::Matx33d R_ct;       // camera <- target
  cv::Vec3d p_tc;         // camera centre in the target frame
};

struct ImuSample {
  double t = 0;           // IMU time [s]
  cv::Vec3d gyro, accel;  // rad/s, m/s^2 (IMU frame)
};

// A sample interval over data::kImuGapS reaches into [t0, t1] (inside the span of `imu`).
bool imu_gap(const std::vector<ImuSample>& imu, double t0, double t1);

struct LeverArmParams {
  double window_s = 0.5;                  // spacing of the poses a, b, c
  double t_min = -1e300, t_max = 1e300;   // camera-time window used (for consistency halves)
  bool estimate_scale = false;
};

constexpr std::size_t kMinTriples = 20;  // pose triples with IMU data throughout; fewer: no estimate

struct LeverArmEstimate {
  bool ok = false;
  cv::Vec3d t_ci{0, 0, 0};       // IMU origin in the camera frame [m]
  cv::Vec3d gravity_t{0, 0, 0};  // gravity in the target frame [m/s^2]
  cv::Vec3d accel_bias{0, 0, 0}; // IMU frame [m/s^2]
  double scale = 1.0;
  double residual_rms = 0;       // m/s per axis (velocity-difference equations), inliers
  std::size_t triples = 0, inliers = 0;
  std::size_t gap_triples = 0;   // left out: an IMU gap within
  // Covariance of t_ci [m^2] from the residual, inflated by the overlap of the sliding windows.
  cv::Matx33d cov_t;
};

LeverArmEstimate estimate_lever_arm(const std::vector<PoseSample>& poses, const std::vector<ImuSample>& imu,
                                    const cv::Matx33d& R_ci, const cv::Vec3d& gyro_bias, double shift_s,
                                    const LeverArmParams& params);

// Why an estimate is not ok, for a run's message: too few stretches of motion (and how many an IMU gap took), or
// equations without a solution. `poses`: "camera poses" / "LiDAR poses".
std::string lever_arm_failure(const LeverArmEstimate& est, double window_s, const std::string& poses);

}  // namespace mscal::algorithms::camera_imu
