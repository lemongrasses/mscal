#pragma once

// Camera-IMU extrinsic with the turning taken from the gyro ("gyro attitude"; evidence and formulas in
// docs/evidence/camera_imu_methods.md and camera_imu_gyro_attitude_handover.md; own work, reference in
// research/camera_imu/gyroatt.py).
//
//   1. turning: the attitude integrated from the gyro over stretches of some seconds is fitted to the target rotation of
//      every picture at once: one R_ci, one time shift, one gyro bias, one free attitude for each stretch. A picture lost
//      inside a stretch does not break it: those before and after measure the same turning.
//   2. place: the camera's place is solved again from the corners of each picture with that attitude held.
//   3. lever arm: from pre-integrated triples of pictures as in lever_arm.hpp, each weighed by the places' covariance.
//
// Conventions as everywhere here: p_cam = R_ci p_imu + t_ci; IMU time = camera time + shift. Nothing is integrated across
// an IMU gap (data::kImuGapS): a new stretch begins there. A focal length or a board size is never corrected; what the
// motion says about them is reported.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "lever_arm.hpp"

namespace mscal::algorithms::camera_imu {

struct GyroAttitudeInput {
  camera_intrinsics::CameraModel cam;
  std::vector<PoseSample> poses;                // PnP, camera time
  std::vector<camera_intrinsics::View> views;   // the corners behind each pose (same order)
  std::vector<ImuSample> imu;
  // The start: estimate_shift and estimate_rotation. One 5 deg and 15 ms off leads to the same result.
  cv::Matx33d R_ci = cv::Matx33d::eye();
  cv::Vec3d gyro_bias{0, 0, 0};
  double shift_s = 0;
};

struct GyroAttitudeParams {
  double stretch_s = 10.0;                // at most; shorter where the IMU has a gap
  double window_s = 0.5;                  // spacing of the poses of a triple
  double t_min = -1e300, t_max = 1e300;   // camera-time window used (for the halves)
  // The least error the integrated gyro is given, beside corners with an error of kCornerErrorPx. Without it a picture's
  // turning about the view axis is believed to 0.01 deg, and small gyro errors are magnified. Chosen on simulated
  // recordings; on public data they help the rotation on EuRoC and cost about 1 mm of the lever arm on TUM-VI.
  double attitude_error_deg = 0.02;
  double velocity_error_m_s = 0.002;
  // Step 1 leaves out a picture whose turning is more than 6 sigma from the gyro's, instead of only weighing it down. Until
  // 1.0.0 always; no use shown at the rig's picture error (docs/evidence/camera_imu_comparison.md), so off.
  bool leave_out_beyond_6_sigma = false;
  bool coning = true;                     // the axis turns between two samples; false only to show what it is worth
};
constexpr double kCornerErrorPx = 0.5;
constexpr std::size_t kMinStretchPictures = 5;  // a stretch with fewer says nothing about the turning: left out

// Step 1. The vectors have one entry for each picture used, in the order of time.
struct TurnFit {
  bool ok = false;
  std::string message;  // why not
  cv::Matx33d R_ci = cv::Matx33d::eye();
  cv::Vec3d gyro_bias{0, 0, 0};
  double shift_s = 0;
  cv::Vec3d rotation_std_rad{0, 0, 0};    // stated; 2 to 3 times too small (see the evidence)
  double shift_std_s = 0;
  double sigma = 0;                       // corner error in px the pictures' turning agrees with
  double median_error_deg = 0;            // between a picture's turning and the gyro's
  std::size_t pictures = 0, inliers = 0;
  std::size_t beyond_6_sigma = 0;         // left out by that rule; 0 when it is off
  std::size_t pictures_out = 0;           // inside the window, but beside an IMU gap or in a stretch with too few
  std::size_t stretches = 0;
  double held_s = 0, span_s = 0;          // time inside stretches, and from the first to the last picture
  cv::Vec3d excitation{0, 0, 0};          // of the gyro over the stretches: as RotationEstimate::excitation
  std::vector<std::size_t> index;         // into the poses
  std::vector<std::size_t> stretch;
  std::vector<cv::Matx33d> R_ti;          // target <- IMU
  std::vector<cv::Matx33d> R_ts;          // target <- start of the stretch's integration
};
TurnFit fit_turning(const GyroAttitudeInput& in, const GyroAttitudeParams& p);
// For a run's message: how many pictures the 6 sigma rule left out; "" when it is off.
std::string left_out_note(const TurnFit& f, const GyroAttitudeParams& p);

// Step 2: one entry for each entry of TurnFit::index.
struct CameraPlace {
  cv::Vec3d p_tc;
  cv::Matx33d cov;       // per px^2 of corner error, target frame
  double depth_m = 0;    // mean distance of the corners along the view
  double rms_px = 0;
};
std::vector<CameraPlace> camera_places(const GyroAttitudeInput& in, const TurnFit& turn);

// Step 3.
struct GyroLeverArm {
  bool ok = false;
  cv::Vec3d t_ci{0, 0, 0}, gravity_t{0, 0, 0}, accel_bias{0, 0, 0};
  cv::Vec3d t_std{0, 0, 0};               // stated; 2 to 3 times too small
  double residual_rms = 0;                // m/s per axis, weighed as in the solution
  std::size_t triples = 0;                // all of them count
  std::size_t inliers = 0;                // those not weighed down
  std::size_t gap_triples = 0;            // left out: an IMU gap within
  bool scale_ok = false;
  double scale = 1.0;                     // of the camera's path against the accelerometer
  // Focal length and board size, only together: how much too long / too large they look, as fractions, with what is
  // stated and how alike the two are. For information: nothing is corrected with it.
  bool size_ok = false;
  double focal_error = 0, board_error = 0, focal_std = 0, board_std = 0, focal_board_corr = 0;
};
GyroLeverArm fit_lever_arm(const GyroAttitudeInput& in, const TurnFit& turn, const std::vector<CameraPlace>& places,
                           const GyroAttitudeParams& p);

}  // namespace mscal::algorithms::camera_imu
