#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::lidar_camera {

constexpr const char* kAlgorithmId = "lidar_camera.target_planes";
constexpr const char* kAlgorithmVersion = "1.2.0";
constexpr const char* kValidatorId = "lidar_camera.plane_checks";
constexpr const char* kValidatorVersion = "1.2.0";

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::lidar_camera
