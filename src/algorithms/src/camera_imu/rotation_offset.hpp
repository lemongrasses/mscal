#pragma once

// Camera-IMU rotation and time-offset initialisation from angular velocities.
//
// Conventions (Kalibr camchain; see docs/evidence/camera_imu.md):
//   T_cam_imu      p_cam = T_cam_imu * p_imu        (Kalibr "T_ci: imu0 to cam0")
//   timeshift      t_imu = t_cam + timeshift_cam_imu
// Hence the camera's angular velocity over a camera-clock interval [t0, t1] matches
//   w_cam = R_cam_imu * (mean gyro over [t0 + shift, t1 + shift] - gyro_bias).

#include <utility>
#include <vector>

#include <opencv2/core.hpp>

namespace mscal::algorithms::camera_imu {

// Mean camera angular velocity (camera frame, rad/s) over [t0, t1] in camera time [s].
struct CameraRate {
  double t0 = 0, t1 = 0;
  cv::Vec3d w;
};

// From camera-from-target rotations R_ct at times t (target static): exp([w]x dt) = R_ct(k) R_ct(k+1)^T.
// Pairs further apart than `max_gap_s` are skipped (missed detections).
std::vector<CameraRate> camera_rates(const std::vector<double>& t, const std::vector<cv::Matx33d>& R_ct,
                                     double max_gap_s);

// Gyro samples with exact interval means (the gyro is treated as piecewise linear in time). A mean is only
// meaningful over an interval that covers() accepts: across a gap it would be a straight line, not the motion.
class GyroSeries {
 public:
  GyroSeries(std::vector<double> t, std::vector<cv::Vec3d> w);
  bool spans(double a, double b) const { return !t_.empty() && a >= t_.front() && b <= t_.back(); }
  // Spans it and no sample interval over data::kImuGapS reaches into it.
  bool covers(double a, double b) const;
  cv::Vec3d mean(double a, double b) const;

 private:
  cv::Vec3d integral(double t) const;
  std::vector<double> t_;
  std::vector<cv::Vec3d> w_, cum_;
  std::vector<std::pair<double, double>> gaps_;
};

struct ShiftEstimate {
  bool ok = false;
  double shift_s = 0;   // timeshift_cam_imu
  double peak = 0;      // correlation coefficient at the peak
  std::vector<std::pair<double, double>> curve;  // (shift, correlation)
};

// Maximises the correlation of |w_cam| with |mean gyro| over shifts in [-max_shift, max_shift].
ShiftEstimate estimate_shift(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double max_shift_s,
                             double step_s = 0.001);

// Difference between the time shifts of the two halves of a recording [ms], for segment_timeshift_diff. A half without
// an estimate has shift 0, which is no agreement: 1e9 then, as for the other differences between halves.
double shift_diff_ms(const ShiftEstimate& first, const ShiftEstimate& second);

struct RotationEstimate {
  bool ok = false;
  cv::Matx33d R_cam_imu = cv::Matx33d::eye();
  cv::Vec3d gyro_bias{0, 0, 0};
  double residual_rms = 0;          // rad/s, inliers
  std::size_t pairs = 0, inliers = 0;
  cv::Vec3d rate_rms{0, 0, 0};      // of the gyro about each IMU axis (rad/s), inliers
  cv::Vec3d excitation{0, 0, 0};    // sqrt of eigenvalues of the gyro rate second moment (rad/s), ascending
};

// Solves w_cam = R (w_gyro - b) by alternating Kabsch/SVD and bias updates with outlier rejection.
RotationEstimate estimate_rotation(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double shift_s);

// Refines a time shift with the full angular velocity: with the rotation and bias of `start` fixed,
// shifts within +-range_s of `start_shift` are scored by the trimmed vector residual
// |w_cam - R (mean gyro - b)| (residuals capped at 3x the median at the start); the rotation and bias
// are then re-estimated at the best shift, and the search repeats on a 10x finer grid. The |w|
// correlation of estimate_shift ignores the axes, so its peak is broad for smooth motion and can be
// pulled several ms by gyro bias and noise.
struct RefinedShift {
  bool ok = false;
  double shift_s = 0;
  RotationEstimate rotation;
};
RefinedShift refine_shift(const std::vector<CameraRate>& cam, const GyroSeries& gyro, double start_shift,
                          const RotationEstimate& start, double range_s = 0.02, double step_s = 0.0005);

double rotation_angle_deg(const cv::Matx33d& a, const cv::Matx33d& b);  // angle of a^T b
cv::Vec4d quaternion_xyzw(const cv::Matx33d& R);

}  // namespace mscal::algorithms::camera_imu
