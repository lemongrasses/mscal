#pragma once

// Basler cameras through the native pylon SDK (ADR-0007, the first hardware adapter): the CameraPort of
// native_camera.hpp. Built only with MSCAL_WITH_PYLON (default OFF; off in CI and in the ARM64 package). Run with the camera
// that the SDK itself emulates (tests/emulation), never with a real one: none has been enumerated, opened or configured by mscal.
//
// Every entry into the SDK is behind the gates, and only the camera that the owner's file names is opened (gates.hpp).
// What is ours and what is the SDK's:
//   - ours: no setting of the camera is written. The instant camera's default configuration handler, which writes
//     trigger, compression, component and acquisition mode and probes the packet size on open, is removed first. The number of
//     picture buffers in this computer's memory is raised (MaxNumBuffer); that is not a setting of the camera.
//   - the SDK's, as its headers say: open() takes control of the camera, start() sends AcquisitionStart, stop()
//     AcquisitionStop. Whether it writes anything more is not stated there and not known without a camera.
//   - to find the camera the SDK looks for it: on the network that is a broadcast.

#include <cstddef>
#include <memory>
#include <string>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/devices/gates.hpp"

namespace mscal::devices::pylon {

// A device for the camera with `serial`. Refused while a gate is closed or for a camera the owner's file does not
// name; nothing in the SDK is touched before open().
Result<std::unique_ptr<Device>> make_device(const std::string& serial, const HardwarePolicy& policy);

// Calls into the pylon SDK made so far (test seam: stays 0 while the gate is closed).
std::size_t sdk_calls();

}  // namespace mscal::devices::pylon
