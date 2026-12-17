#pragma once

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::imu_noise {

constexpr const char* kAlgorithmId = "imu_noise.allan";
constexpr const char* kAlgorithmVersion = "1.2.0";  // 1.2: missing samples measured (estimates unchanged)
constexpr const char* kValidatorId = "imu_noise.allan_checks";
constexpr const char* kValidatorVersion = "1.2.0";  // 1.2: rate_jitter counts missing samples

AlgorithmInfo make_info();
void register_builtin(Registry& reg);

}  // namespace mscal::algorithms::imu_noise
