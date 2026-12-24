#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::lidar_imu {

constexpr const char* kAlgorithmId = "lidar_imu.odometry_alignment";
constexpr const char* kAlgorithmVersion = "1.3.2";  // 1.3.2: the rotations of the scan poses stay rotations over many passes (KI-55); 1.3.1: a half without a time shift does not count as agreeing; 1.3: the motion across an IMU gap is left out instead of interpolated
constexpr const char* kValidatorId = "lidar_imu.checks";
constexpr const char* kValidatorVersion = "1.2.0";  // 1.2: lever_arm_support (Advisory); 1.1: imu_support

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::lidar_imu
