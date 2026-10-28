#pragma once

// Basler cameras through the native pylon SDK (ADR-0007, the first hardware adapter). Built only with
// MSCAL_WITH_PYLON (default OFF; off in CI and in the ARM64 container). Compiled, never run against a
// camera: no device has been enumerated, opened or configured by mscal.
//
// Every entry into the SDK first checks the hardware gate. There is no configuration code: settings are
// read for the snapshot, never written; the instant camera's default configuration handler (which writes
// acquisition and trigger settings on open) is removed; acquisition uses the camera as it is configured.
// Device timestamps are the camera's counter as pylon reports it; its unit and epoch depend on the model
// and are recorded as unconfirmed (docs/timing.md).

#include <cstddef>
#include <memory>
#include <string>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/devices/gates.hpp"

namespace mscal::devices::pylon {

// A device for the camera with `serial` (empty: the only camera). Refused while the hardware gate is
// closed; nothing in the SDK is touched before open().
Result<std::unique_ptr<Device>> make_device(const std::string& serial, const HardwarePolicy& policy);

// Calls into the pylon SDK made so far (test seam: stays 0 while the gate is closed).
std::size_t sdk_calls();

}  // namespace mscal::devices::pylon
