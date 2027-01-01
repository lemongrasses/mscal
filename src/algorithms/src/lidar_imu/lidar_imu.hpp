#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::lidar_imu {

constexpr const char* kAlgorithmId = "lidar_imu.odometry_alignment";
// 1.4.2: with the surroundings a short first scan no longer shifts the time of every pose (KI-67). 1.4.1: the run also records how the LiDAR's path turned against the gyro (diagnostics.against_gyro); the result is calculated as before. 1.4.0: setting odometry_map = surroundings, on trial: the scans are matched with those before and after them, in cells split until flat (KI-52); the
// usual way stays last_scans. 1.3.2: the rotations of the scan poses stay rotations over many passes (KI-55); 1.3.1: a half without a time
// shift does not count as agreeing; 1.3: the motion across an IMU gap is left out instead of interpolated
constexpr const char* kAlgorithmVersion = "1.4.2";
constexpr const char* kValidatorId = "lidar_imu.checks";
constexpr const char* kValidatorVersion = "1.3.0";  // 1.3: the LiDAR's turning against the gyro's (Advisory); 1.2: lever_arm_support (Advisory); 1.1: imu_support

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::lidar_imu
