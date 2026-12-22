#pragma once

// Devices that need no hardware: ReplayDevice plays a recorded dataset through the Device interface
// (tests, the capture windows, and converted ROS 2 recordings), MockDevice simulates a rig with the clock
// effects real ones have (offset, drift, jitter, latency, dropped samples) so time handling can be
// tested without hardware.

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "mscal/devices/device.hpp"

namespace mscal::devices {

struct MockClock {
  double offset_s = 0;     // device time at true time 0
  double drift_ppm = 0;    // device clock rate error
  double jitter_s = 0;     // std of the device timestamp noise
  double latency_s = 0;    // host receive delay (mean)
  double latency_jitter_s = 0;  // std of the receive delay
};

struct ReplayOptions {
  // Pace: 1 = real time, 2 = twice as fast, 0 = as fast as the sink takes samples.
  double speed = 0;
  std::vector<std::string> streams;  // empty = every image, IMU and LiDAR stream
  // Simulated device clocks (tests, rehearsal without hardware): a stream listed here gets its own clock
  // ("simulated:<stream>"): device stamp = offset + (1 + drift) * t + jitter, host receive time = start + t +
  // latency (+ |noise| * latency_jitter), t = dataset time since the dataset's first sample. The samples are then
  // emitted in host receive order, like a live rig whose devices each have their own clock and transport delay.
  std::map<std::string, MockClock> clocks;
  std::uint32_t seed = 1;
  // A stream that an mscal recording keeps the device's stamps of (device_stamps.csv) comes with those, and by the times it arrived at then:
  // host time = start + time in the recording, whatever the speed. So late and early samples are the recording's, not made new. A stream
  // without them, and every other dataset, is played as without this. Not together with `clocks`.
  bool recorded_stamps = false;
};

// Plays the dataset at `path` read by `reader` ("auto", "euroc_asl", "kitti_raw", ...) in timestamp
// order. Device timestamps are the dataset's; every stream declares the clock "dataset:<root name>" (unless
// options.clocks simulates its own).
// Images are passed as their files (encoding "png" / "jpeg") with the pixel format their stream states, so a
// recording of a replay is byte-identical and a raw Bayer dataset stays one.
Result<std::unique_ptr<Device>> make_replay_device(const fs::path& path, const std::string& reader = "auto",
                                                   ReplayOptions options = {});


struct MockStream {
  StreamDesc desc;          // kind "images" | "imu" | "lidar"; desc.device_clock as the simulated device declares it
  MockClock clock;
  double drop_probability = 0;  // samples the device itself loses
  int width = 320, height = 240;  // images; desc.pixel_format: mono8 (also when empty), mono10 / 12 / 16, bayer_*, bgr8
};

struct MockOptions {
  std::vector<MockStream> streams;
  double duration_s = 5;
  // false: samples as fast as the sink takes them (host times simulated); true: each sample is emitted at its
  // host receive time, like a live device (the sink must keep up or drop).
  bool realtime = false;
  std::uint32_t seed = 1;
  DeviceIdentity identity{"mock", "mscal", "simulated rig", "0000", "0", "simulated"};
};

// A simulated rig: the camera sees a moving pattern, the IMU rotates about every axis with gravity, the
// LiDAR sees a box room. Host receive times = steady clock at start + true time + latency; samples are
// generated as fast as the sink takes them, or at those times with `realtime`.
std::unique_ptr<Device> make_mock_device(MockOptions options);
// Camera 20 Hz + IMU 200 Hz with their own clocks (different offsets, 30 ppm drift between them).
MockOptions mock_camera_imu_rig(double duration_s = 5, const std::string& pixel_format = "mono8");

}  // namespace mscal::devices
