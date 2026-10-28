// Basler pylon adapter, built with MSCAL_WITH_PYLON only. Compile check plus the refusal path: with the
// hardware gate closed nothing in the SDK is called. No camera is enumerated, opened or configured here;
// the adapter has never been run against hardware.

#include <gtest/gtest.h>

#include <algorithm>

#include "mscal/devices/gates.hpp"
#include "mscal/devices/pylon_device.hpp"

namespace mscal {
namespace {

TEST(PylonGate, ClosedGateRefusesBeforeTheSdk) {
  const auto adapters = devices::compiled_adapters();
  EXPECT_NE(std::find(adapters.begin(), adapters.end(), "pylon"), adapters.end());
  const devices::HardwarePolicy closed;  // never an open policy in tests: that would enumerate cameras
  auto via_gates = devices::open_hardware("pylon", "", closed);
  ASSERT_FALSE(via_gates.ok());
  EXPECT_EQ(via_gates.error().code, "device.gate.hardware");
  auto direct = devices::pylon::make_device("", closed);
  ASSERT_FALSE(direct.ok());
  EXPECT_EQ(direct.error().code, "device.gate.hardware");
  EXPECT_EQ(devices::pylon::sdk_calls(), 0u);
}

}  // namespace
}  // namespace mscal
