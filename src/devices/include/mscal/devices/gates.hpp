#pragma once

// The gates in front of real hardware (ADR-0007 §3), all closed by default:
//   1. build: an adapter exists only when its build option is on (MSCAL_WITH_PYLON, MSCAL_WITH_ROS2);
//   2. hardware enabled: a machine-level setting only the owner turns on (a file mscal never writes);
//      without it no adapter is loaded and nothing is opened or enumerated. It lets mscal listen to ROS 2 topics. To open
//      a camera itself (pylon) mscal needs a second file of the owner's beside it, camera.json, which names that one camera;
//   3. configuration: writing device settings; not implemented (mscal records settings, never changes them).

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"

namespace mscal::devices {

// The one camera that mscal may open itself.
struct CameraPolicy {
  bool allowed = false;
  std::string adapter, serial;
  std::string source;  // where it came from, or why it is closed
};

struct HardwarePolicy {
  bool hardware_enabled = false;
  bool configuration_enabled = false;  // read and reported; no code path acts on it
  std::string source;                  // where the policy came from, or why it is closed
  CameraPolicy camera;                 // camera.json beside the policy file; allowed only when hardware is enabled as well
};

// $MSCAL_HARDWARE_POLICY, else $XDG_CONFIG_HOME/mscal/hardware.json, else ~/.config/mscal/hardware.json.
fs::path default_policy_path();
// {"schema": "mscal.hardware_policy/1", "hardware_enabled": bool, "configuration_enabled": bool}.
// A missing, unreadable or malformed file means closed.
// camera.json in the same folder: {"schema": "mscal.camera_policy/1", "adapter": "pylon", "serial": "<of the camera>"}; the same.
HardwarePolicy read_hardware_policy(const fs::path& file);
inline HardwarePolicy read_hardware_policy() { return read_hardware_policy(default_policy_path()); }

// Adapters compiled into this build (gate 1); none by default.
std::vector<std::string> compiled_adapters();

// The serial of the camera that `adapter` may open; `asked` is empty or must be the same. An error names the closed gate.
Result<std::string> permitted_camera(const std::string& adapter, const std::string& asked, const HardwarePolicy& policy);

// Opens a hardware device through `adapter` (e.g. "pylon") when gates 1 and 2 are open; otherwise an
// error naming the closed gate, before any SDK is touched. `selector`: a serial number
// (pylon; empty: the one camera.json names) or ros2::to_selector().
Result<std::unique_ptr<Device>> open_hardware(const std::string& adapter, const std::string& selector,
                                              const HardwarePolicy& policy);

}  // namespace mscal::devices
