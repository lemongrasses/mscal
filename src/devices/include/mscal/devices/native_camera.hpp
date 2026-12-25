#pragma once

// A camera read through its own SDK, without the ROS 2 driver in between (ADR-0007). Everything that is not a call into
// the SDK is here, free of its types and always compiled, so it is tested without the SDK and without a camera. The SDK
// is behind CameraPort; the one real port is Basler's (pylon_device.cpp, only with MSCAL_WITH_PYLON), which is reached
// through open_hardware() alone, behind the gates (gates.hpp).
//
// The camera is used as it is configured. No setting is written here, and CameraPort has nothing to write one with.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"

namespace mscal::devices {

// One answer of the SDK to "the next picture". `data` is valid until the next call of CameraPort::next().
struct PortPicture {
  bool ok = false;     // false: the SDK says that this picture failed
  std::string error;   // then why
  std::uint64_t ticks = 0;               // the camera's counter; 0: the camera gives none
  std::optional<std::uint64_t> number;   // the camera's own number of the picture (block ID); nullopt: none
  std::size_t skipped = 0;               // pictures the SDK threw away before this one
  int width = 0, height = 0;
  std::string format;                    // the SDK's name of the pixel type ("BayerBG8")
  const std::uint8_t* data = nullptr;
  std::size_t bytes = 0, row_padding = 0;
};

class CameraPort {
 public:
  enum class Next { Picture, Nothing, Gone };  // Nothing: none in time; Gone: the camera or the grabbing ended (`why`)
  virtual ~CameraPort() = default;
  virtual Status open() = 0;  // finds and opens the one camera it was made for
  virtual DeviceIdentity identity() const = 0;
  virtual std::string read(const std::string& name) = 0;  // a setting as text; "": not there or not readable
  virtual Status start() = 0;                             // every picture, in order
  virtual Result<Next> next(int timeout_ms, PortPicture& out, std::string& why) = 0;  // an error: this call failed
  virtual bool to_bgr(std::vector<std::uint8_t>& out) = 0;  // the last picture, when it is neither mono nor Bayer
  virtual Json statistics() = 0;                            // the SDK's own counts, while it grabs
  virtual void stop() = 0;
};

struct NativeCameraOptions {
  double no_picture_s = 5;   // none at all for this long after the start: the recording ends and says why
  double silence_s = 10;     // none any more for this long: the same
  int errors_in_a_row = 20;  // of next()
  double error_pause_s = 0.1;
  int timeout_ms = 200;
};

std::unique_ptr<Device> make_native_camera(std::unique_ptr<CameraPort> port, NativeCameraOptions options = {});

// Camera ticks as nanoseconds. nullopt: the camera gave no stamp, or the value does not fit.
std::optional<std::int64_t> ticks_to_ns(std::uint64_t ticks, std::uint64_t ticks_per_s);

// Pictures missing among the camera's own numbers. GigE Vision counts 1 to 65535 and starts again at 1 (or uses 64 bits), USB3
// Vision counts in 64 bits. A number that goes back otherwise is a break: what was counted before it stays, counting goes on after.
class PictureNumbers {
 public:
  explicit PictureNumbers(bool wraps_at_16_bits = false) : wraps_(wraps_at_16_bits) {}
  void add(std::uint64_t number);
  std::size_t missing() const { return missing_; }
  std::size_t breaks() const { return breaks_; }
  bool any() const { return last_.has_value(); }
  std::optional<std::uint64_t> first() const { return first_; }

 private:
  bool wraps_;
  std::optional<std::uint64_t> first_, last_;
  std::size_t missing_ = 0, breaks_ = 0;
};

// What decides how the pictures look, from a settings snapshot, one line each: flip, exposure and whether it is automatic,
// frame rate, trigger, pixel format. A value the camera does not give is said to be unknown.
std::vector<std::string> camera_settings_lines(const Json& settings_snapshot);
// The settings that differ between two snapshots: {"ExposureTime": ["2000", "2500"], ...}.
Json changed_settings(const Json& before, const Json& after);
// The end of a direct recording in words, from its `device_report` (capture.json); empty without one.
std::vector<std::string> device_report_lines(const Json& device_report);

}  // namespace mscal::devices
