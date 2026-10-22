#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::imu_noise {

constexpr const char* kAlgorithmId = "imu_noise.allan";
constexpr const char* kAlgorithmVersion = "1.0.0";
constexpr const char* kValidatorId = "imu_noise.allan_checks";
constexpr const char* kValidatorVersion = "1.0.0";

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::imu_noise
