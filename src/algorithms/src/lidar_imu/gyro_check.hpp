#pragma once

// The LiDAR's turning against the gyro's (KI-38, KI-52, KI-65). An odometry can place every scan and still turn the wrong way or not at all, because a scan can
// fit well at a wrong place; nothing in the odometry can tell. The gyro can: the odometry does not use it. (Should it ever start from the gyro, this check
// is no longer independent of it.)
//
// Every pose that the result was calculated from is looked at, and no step is left out for not fitting, unlike in the rotation fit.
// A steady drift is taken up by the gyro bias of the fit and is not seen; a path of the wrong length neither.

#include <cstddef>
#include <vector>

#include "../camera_imu/rotation_offset.hpp"
#include "lidar_odometry.hpp"

namespace mscal::algorithms::lidar_imu {

struct AgainstGyro {
  std::size_t steps = 0, without_gyro = 0;  // from one used pose to the next; those where the gyro has a gap are not compared
  double turning_deg = 0;                   // of the gyro, summed over the steps
  double share = 0;                         // the LiDAR's turning along the gyro's, over the gyro's
  double largest_step_deg = 0, largest_step_t = 0;  // largest angle between the two turns from one used pose to the next, and when
  double drift_deg = 0;                     // over kDriftWindow_s, less kDriftScale of the turning in it: the largest
};

constexpr double kDriftWindow_s = 10;
constexpr double kDriftScale = 0.01;      // a gyro's scale is no better
constexpr double kShareNeeds_deg = 20;    // with less turning the share says nothing

// `poses`: those the result was calculated from, in order. R_il turns LiDAR axes into IMU axes; t_imu = t_lidar + shift_s.
AgainstGyro against_gyro(const std::vector<ScanPose>& poses, const camera_imu::GyroSeries& gyro, const cv::Matx33d& R_il, const cv::Vec3d& gyro_bias, double shift_s);

}  // namespace mscal::algorithms::lidar_imu
