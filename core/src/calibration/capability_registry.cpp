// CapabilityRegistry::from_build — read build-time capability macros and
// populate a registry. Keeps the macro -> string mapping in one place.

#include "mscal/calibration/capability_registry.hpp"

#include "mscal/capabilities.hpp"

namespace mscal {

CapabilityRegistry CapabilityRegistry::from_build() {
  CapabilityRegistry reg;
#if MSCAL_WITH_GUI
  reg.enable(std::string{capability::kGui});
#endif
#if MSCAL_WITH_APRILGRID
  reg.enable(std::string{capability::kAprilGridDetector});
#endif
#if MSCAL_WITH_CERES
  reg.enable(std::string{capability::kCeres});
#endif
#if MSCAL_WITH_KALIBR_BRIDGE
  reg.enable(std::string{capability::kKalibrBridge});
#endif
  return reg;
}

}  // namespace mscal
