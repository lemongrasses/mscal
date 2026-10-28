#pragma once

// Data acquisition (ADR-0007, accepted 2026-10-28): every source of sensor data (a replayed dataset, a
// simulated device, later a native SDK adapter) is a Device that pushes samples into a StreamSink. The
// Recorder is the sink that writes an ordinary dataset; calibration always reads such a recording, never
// a live device. Plain types only: no SDK, OpenCV or GUI types in these headers.
//
// Time: every sample carries the host receive time (steady clock) and, when the device reports one, the
// device's own timestamp. Which clock a device timestamp is on (free-running since power-on, PTP, GNSS,
// a dataset's time base) is declared per stream; nothing here assumes two devices share a clock.

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::devices {

namespace fs = std::filesystem;
using model::Json;

struct DeviceIdentity {
  std::string adapter;   // "replay", "mock", "pylon", ...
  std::string vendor, model, serial, firmware;
  std::string transport;  // "file", "simulated", "usb3", "gige", ...
};

struct StreamDesc {
  std::string name;           // ASL stream directory: "cam0", "imu0", "lidar0"
  std::string kind;           // "images" | "imu" | "lidar"
  double nominal_rate_hz = 0;
  // Clock of the device timestamps: e.g. "dataset:<name>" (replay), "device:<serial> since power-on",
  // "ptp", "gnss"; "" or "unknown" when the device reports none or it is not known.
  std::string device_clock;
};

struct Stamp {
  std::int64_t host_ns = 0;              // host receive time, steady (monotonic) clock
  std::optional<std::int64_t> device_ns;  // the device's own timestamp, when it reports one
};

struct ImageSample {
  std::string stream;
  Stamp stamp;
  // Raw pixels ("mono8", "mono16", "bgr8", "rgb8": width x height, row-major, no padding) or an encoded
  // file ("png", "jpeg": `data` holds the file bytes, written as they are).
  std::string encoding;
  int width = 0, height = 0;
  std::vector<std::uint8_t> data;
};

struct ImuSample {
  std::string stream;
  Stamp stamp;
  std::array<double, 3> gyro{};   // rad/s
  std::array<double, 3> accel{};  // m/s^2
};

struct CloudSample {
  std::string stream;
  Stamp stamp;
  std::vector<std::array<float, 4>> points;  // x, y, z [m], intensity
  std::vector<float> time_s;                 // per point, after the scan stamp; empty if not reported
};

class StreamSink {
 public:
  virtual ~StreamSink() = default;
  // Called from the device's thread; must not block for long (the Recorder queues and counts drops).
  virtual void image(ImageSample s) = 0;
  virtual void imu(ImuSample s) = 0;
  virtual void cloud(CloudSample s) = 0;
};

// A source of samples. No setters: a device is observed, never configured, through this interface.
// Writing device settings is a separate interface behind its own gate (ADR-0007 §3), not implemented.
class Device {
 public:
  virtual ~Device() = default;
  virtual DeviceIdentity identity() const = 0;
  virtual std::vector<StreamDesc> streams() const = 0;
  virtual Status open() = 0;
  // Starts delivering samples to `sink` on the device's own thread.
  virtual Status start(StreamSink& sink) = 0;
  // Stops delivering; no sample reaches the sink after it returns.
  virtual void stop() = 0;
  // True once a finite source (replay, simulation) has delivered everything; waits up to `timeout_s`.
  // A live device never finishes on its own.
  virtual bool wait_finished(double timeout_s) = 0;
  // Read-only description of the device settings at capture time (exposure, gain, trigger mode, rates).
  virtual Json settings_snapshot() const = 0;
};

}  // namespace mscal::devices
