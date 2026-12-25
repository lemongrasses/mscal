#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::lidar_camera {

constexpr const char* kAlgorithmId = "lidar_camera.target_planes";
constexpr const char* kAlgorithmVersion = "1.8.2";  // 1.8.2: a picture in which a checkerboard cannot be whole is told by a quick look and not searched further (KI-51); 1.8.1: a board whose corners do not fix a pose, all on one line, is left out and named (KI-41); 1.8: AprilGrid tags at the edge of the picture can be left out, a setting, off by default (KI-35); 1.7: AprilGrid corners without the half pixel (KI-18); 1.6: how an AprilGrid is printed is decided by how well its corners fit a flat board (KI-17)
constexpr const char* kValidatorId = "lidar_camera.plane_checks";
constexpr const char* kValidatorVersion = "1.5.0";

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::lidar_camera
