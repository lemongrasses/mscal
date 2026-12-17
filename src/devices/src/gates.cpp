#include "mscal/devices/gates.hpp"

#include <algorithm>
#include <cstdlib>

#include "mscal/core/fs.hpp"

#ifdef MSCAL_WITH_PYLON
#include "mscal/devices/pylon_device.hpp"
#endif
#ifdef MSCAL_WITH_ROS2
#include "mscal/devices/ros2_device.hpp"
#endif

namespace mscal::devices {

fs::path default_policy_path() {
  if (const char* p = std::getenv("MSCAL_HARDWARE_POLICY"); p && *p) return p;
  if (const char* x = std::getenv("XDG_CONFIG_HOME"); x && *x) return fs::path(x) / "mscal" / "hardware.json";
  if (const char* h = std::getenv("HOME"); h && *h) return fs::path(h) / ".config" / "mscal" / "hardware.json";
  return {};
}

HardwarePolicy read_hardware_policy(const fs::path& file) {
  HardwarePolicy p;
  if (file.empty()) {
    p.source = "closed: no policy location (no HOME)";
    return p;
  }
  std::error_code ec;
  if (!fs::exists(file, ec)) {
    p.source = "closed: " + file.string() + " does not exist (only the owner creates it)";
    return p;
  }
  auto text = read_file(file);
  if (!text.ok()) {
    p.source = "closed: cannot read " + file.string();
    return p;
  }
  try {
    const Json j = Json::parse(text.value());
    if (j.value("schema", std::string()) != "mscal.hardware_policy/1") {
      p.source = "closed: " + file.string() + " is not an mscal.hardware_policy/1 file";
      return p;
    }
    p.hardware_enabled = j.value("hardware_enabled", false);
    p.configuration_enabled = j.value("configuration_enabled", false);
    p.source = file.string();
  } catch (const std::exception& e) {
    p = HardwarePolicy{};
    p.source = "closed: " + file.string() + " is not valid JSON (" + e.what() + ")";
  }
  return p;
}

std::vector<std::string> compiled_adapters() {
  std::vector<std::string> out;
#ifdef MSCAL_WITH_PYLON
  out.push_back("pylon");
#endif
#ifdef MSCAL_WITH_ROS2
  out.push_back("ros2");
#endif
  return out;
}

Result<std::unique_ptr<Device>> open_hardware(const std::string& adapter, const std::string& selector,
                                              const HardwarePolicy& policy) {
  const auto compiled = compiled_adapters();
  if (std::find(compiled.begin(), compiled.end(), adapter) == compiled.end()) {
    return make_error("device.gate.build", "adapter '" + adapter + "' is not in this build (build option off)");
  }
  if (!policy.hardware_enabled) {
    return make_error("device.gate.hardware", "hardware is disabled on this machine (" + policy.source + ")");
  }
#ifdef MSCAL_WITH_PYLON
  if (adapter == "pylon") return pylon::make_device(selector, policy);
#endif
#ifdef MSCAL_WITH_ROS2
  if (adapter == "ros2") {
    auto o = ros2::from_selector(selector);
    if (!o.ok()) return o.error();
    return ros2::make_device(o.value(), policy);
  }
#endif
  (void)selector;
  return make_error("device.adapter", "no adapter '" + adapter + "'");
}

}  // namespace mscal::devices
