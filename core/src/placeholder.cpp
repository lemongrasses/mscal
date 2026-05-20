// Wave 0a placeholder translation unit.
//
// mscal_core is intentionally empty at Wave 0a. This file exists only to
// ensure the static library has at least one TU and to verify that the
// configured compiler can build a real C++20 source file with the warning
// flags from cmake/CompileOptions.cmake.
//
// Wave 0b will replace this file with the canonical type implementations
// (Status, Expected, Timestamp, SensorId, ImuSample, ImageBuffer/ImageView,
// TargetType, CalibrationRequest/Result, BackendContext, CapabilityRegistry).

#include <mscal/capabilities.hpp>

namespace mscal {

// Compile-time anchor so the linker keeps this TU and so the capabilities
// header is exercised by every build, ensuring CMake regenerates it
// whenever cmake/Capabilities.cmake changes.
constexpr int build_capabilities_anchor() noexcept {
  return MSCAL_WITH_GUI
       + MSCAL_WITH_APRILGRID
       + MSCAL_WITH_CERES
       + MSCAL_WITH_KALIBR_BRIDGE
       + MSCAL_USE_SYSTEM_DEPS;
}

static_assert(build_capabilities_anchor() >= 0,
              "mscal capabilities header must define all expected macros");

}  // namespace mscal
