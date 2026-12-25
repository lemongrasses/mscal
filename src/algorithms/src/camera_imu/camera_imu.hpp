#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::camera_imu {

constexpr const char* kAlgorithmId = "camera_imu_rotation.gyro_alignment";
constexpr const char* kAlgorithmVersion = "1.6.2";  // 1.6.2: a picture in which a checkerboard cannot be whole is told by a quick look and not searched further (KI-51); 1.6.1: a picture whose corners do not fix a pose, all on one line, is left out and named (KI-41); 1.6: AprilGrid tags at the edge of the picture can be left out, a setting, off by default (KI-35); 1.5: AprilGrid corners without the half pixel (KI-18); 1.4: how an AprilGrid is printed is decided by how well its corners fit a flat board (KI-17); 1.3: each stream timed by its own clock where that runs; 1.2.1: a half without a time shift does not count as agreeing; 1.2: the motion across an IMU gap is left out instead of interpolated
constexpr const char* kValidatorId = "camera_imu_rotation.checks";
constexpr const char* kValidatorVersion = "1.2.0";  // 1.2: imu_support

AlgorithmInfo make_info();
void register_builtin(Registry& reg);  // camera_imu_rotation and camera_imu
void register_full(Registry& reg);     // camera_imu (full extrinsic)
void register_gyro_attitude(Registry& reg);  // camera_imu, a second method: the turning from the gyro (candidate)

}  // namespace mscal::algorithms::camera_imu
