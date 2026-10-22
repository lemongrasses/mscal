#pragma once

// Camera-IMU nonlinear refinement (visual-inertial batch adjustment with Ceres), started from the
// linear solution. Unknowns: per posed frame the IMU orientation, position and velocity in the
// target frame; T_cam_imu, the time shift, constant gyro and accelerometer biases and gravity (target
// frame, free 3-vector). Residuals:
//   - every target corner: predicted vs observed bearing (unit ray from the fixed Active intrinsics;
//     difference on the tangent plane of the observed ray, scaled by the focal length, i.e. about
//     pixels; works for pinhole and wide fisheye), Huber loss. The camera exposure (camera time t)
//     is the IMU state at t + shift; the state is kept at t + shift0 and the pose moved to
//     t + shift by the gyro rate and the velocity (first order in shift - shift0).
//   - IMU pre-integration between consecutive posed frames (Forster et al., first-order bias
//     correction), whitened by the covariance propagated with unit noise densities and scaled by a
//     gyro and an accelerometer variance factor estimated from the residuals (no IMU noise model
//     is assumed or invented).
// Rotations are small perturbations around a reference, re-linearised in an outer loop (works with
// Ceres 2.0 and 2.2); the pre-integration is recomputed there at the updated shift and biases.
// Conventions as camera_imu: p_cam = R_ci p_imu + t_ci; t_imu = t_cam + shift.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "../camera_intrinsics/camera_intrinsics.hpp"
#include "lever_arm.hpp"

namespace mscal::algorithms::camera_imu {

struct ViRefineInput {
  camera_intrinsics::CameraModel cam;
  std::vector<PoseSample> poses;                // camera time [s], PnP poses (target frame)
  std::vector<camera_intrinsics::View> views;   // corners of each pose (same order)
  std::vector<ImuSample> imu;                   // IMU time [s], same origin
  // Start (the linear solution).
  cv::Matx33d R_ci = cv::Matx33d::eye();
  cv::Vec3d t_ci{0, 0, 0};
  double shift_s = 0;
  cv::Vec3d gyro_bias{0, 0, 0}, accel_bias{0, 0, 0};
  cv::Vec3d gravity_t{0, 0, -9.81};
  double t_min = -1e300, t_max = 1e300;  // camera-time window used (for the halves)
};

struct ViRefineOptions {
  int outer_iterations = 4;
  int max_solver_iterations = 50;
  double huber_px = 1.0;
  double max_gap_s = 0.2;  // consecutive posed frames further apart are not linked by the IMU
  int threads = 0;          // 0 = hardware concurrency
};

struct ViRefineResult {
  bool ok = false;
  std::string message;
  cv::Matx33d R_ci = cv::Matx33d::eye();
  cv::Vec3d t_ci{0, 0, 0};
  double shift_s = 0;
  cv::Vec3d gyro_bias{0, 0, 0}, accel_bias{0, 0, 0}, gravity_t{0, 0, 0};
  std::size_t frames = 0, corners = 0, imu_links = 0;
  double reprojection_rms_px = 0;        // unweighted, all corners
  double sigma_px = 0;                   // corner noise (Huber-robust RMS) used in the last outer pass
  double gyro_factor = 1, accel_factor = 1;  // noise densities relative to unit (variance-component estimates)
  double imu_whitened_rms = 0;           // pre-integration residuals after whitening (about 1 when consistent)
  std::vector<double> shift_steps_ms;    // |shift change| per outer iteration (should shrink)
  int solver_iterations = 0;
  double seconds = 0;
  int threads = 0;
};

// Ceres is optional at build time; without it this returns ok = false with a message.
bool vi_refine_available();
ViRefineResult refine_camera_imu(const ViRefineInput& in, const ViRefineOptions& opt);

}  // namespace mscal::algorithms::camera_imu
