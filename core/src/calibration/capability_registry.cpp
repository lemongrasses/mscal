// CapabilityRegistry::from_build — read build-time capability macros and
// populate a registry. Keeps the macro -> string mapping in one place.

#include "mscal/calibration/capability_registry.hpp"

#include "mscal/capabilities.hpp"

namespace mscal {

CapabilityRegistry CapabilityRegistry::from_build() {
  CapabilityRegistry reg;
#if MSCAL_WITH_GUI
  reg.enable(std::string{capability::kGui});
  // Fakes are a small always-buildable library with no external dependency;
  // they are linked only into the GUI target, so the capability tracks
  // MSCAL_WITH_GUI until a real backend (M8f/M8g) needs its own flag.
  reg.enable(std::string{capability::kLiveCameraFakes});
  reg.enable(std::string{capability::kLiveImuFakes});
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
#if MSCAL_WITH_OPENCV_CAMERA_BACKEND
  reg.enable(std::string{capability::kLiveCameraOpenCv});
#endif
#if MSCAL_WITH_SERIAL_IMU_BACKEND
  reg.enable(std::string{capability::kLiveImuSerial});
#endif
#if MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND
  reg.enable(std::string{capability::kLiveCameraBaslerPylon});
#endif
  return reg;
}

}  // namespace mscal
