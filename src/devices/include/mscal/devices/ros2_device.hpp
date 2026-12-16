#pragma once

// Camera and IMU topics of ROS 2 drivers that already run (ADR-0008). Reachable through open_hardware() only in a build
// with MSCAL_WITH_ROS2 (default OFF), and behind the same hardware gate as a native adapter (gates.hpp): the topics
// carry real sensors' data.
//
// Listening only. The adapter starts scripts/ros2/mscal_ros2_stream.py, one process per topic, in the machine's ROS
// environment; it subscribes and passes the serialised messages through a pipe. mscal itself does not link ROS, so it
// starts on machines without ROS. Nothing is published and no driver setting is read or changed.
//
// Time: host receive time = CLOCK_MONOTONIC when the message reached the helper (so it contains the driver's and the
// middleware's delay); device time = header.stamp, on a clock the driver does not state ("unknown", docs/timing.md).

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"
#include "mscal/devices/gates.hpp"

namespace mscal::devices::ros2 {

struct Options {
  std::string camera_topic;  // sensor_msgs/msg/Image; empty: not used
  std::string imu_topic;     // sensor_msgs/msg/Imu; empty: not used
  // Used when the environment mscal runs in does not set ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY.
  int domain_id = 0;
  bool localhost_only = true;
  double open_timeout_s = 10;  // for the first message of every topic
  std::vector<std::string> helper;  // command to run instead of the installed helper (tests)
};

// The selector of open_hardware("ros2", ...): these fields as JSON.
std::string to_selector(const Options& o);
Result<Options> from_selector(const std::string& text);

// Refused while the hardware gate is closed; nothing is started before open(). open() waits for the first message of
// every topic (the picture format comes from it).
Result<std::unique_ptr<Device>> make_device(const Options& options, const HardwarePolicy& policy);

// The messages as serialised (CDR); errors for anything that is not such a message or a picture mscal cannot record.
Result<ImageSample> parse_image(const std::uint8_t* data, std::size_t size);
Result<ImuSample> parse_imu(const std::uint8_t* data, std::size_t size);

// Helper processes started so far (test seam: stays 0 while the gate is closed).
std::size_t helpers_started();

}  // namespace mscal::devices::ros2
