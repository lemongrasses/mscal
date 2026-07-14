// ILiveCameraSource — contract for ONE local live camera (M8b).
//
// Deliberately sensor-specific: mscal supports exactly one live Camera
// source and one live IMU source, so there is no generic multi-sensor
// streaming framework and no stereo/rig/pair/multi-camera abstraction.
//
// Delivery model (docs/architecture/live_source_architecture.md §2, §6):
// bounded delivery instead of callbacks. The source's acquisition thread
// pushes frames into a bounded recording queue (loss-sensitive, counted
// rejections) and publishes copies into lossy latest-value preview and
// advisory slots. Consumers pop/take; nothing runs on the caller's thread.
// After stop() returns, the acquisition thread has been joined and no
// further deliveries occur.
//
// Record-then-calibrate stays the formal output model: consumers of the
// recording queue persist frames into a finite dataset that the existing
// image_folder adapter loads. Nothing here feeds detection or calibration
// directly. Recording writers land in M8c; the only M8b implementation is
// the deterministic fake (sources/live_fakes).
//
// Error handling matches the adapter rule: Status/Expected, no exceptions
// across the boundary. Illegal lifecycle requests return structured errors.

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/core/status.hpp"
#include "mscal/sources/live_common/live_delivery.hpp"
#include "mscal/sources/live_common/live_source_state.hpp"
#include "mscal/sources/live_common/live_source_stats.hpp"
#include "mscal/sources/live_common/live_timestamp.hpp"

namespace mscal::sources::live_common {

enum class LivePixelFormat {
  Unknown,
  Gray8,
  Rgb8,
  Bgr8,
  Yuyv,
  Mjpeg,
};

constexpr std::string_view live_pixel_format_name(LivePixelFormat f) noexcept {
  switch (f) {
    case LivePixelFormat::Unknown: return "unknown";
    case LivePixelFormat::Gray8:   return "gray8";
    case LivePixelFormat::Rgb8:    return "rgb8";
    case LivePixelFormat::Bgr8:    return "bgr8";
    case LivePixelFormat::Yuyv:    return "yuyv";
    case LivePixelFormat::Mjpeg:   return "mjpeg";
  }
  return "unknown";
}

// Bytes per pixel for fixed-size formats; nullopt for compressed/unknown.
constexpr std::optional<std::size_t> live_pixel_format_bytes_per_pixel(
    LivePixelFormat f) noexcept {
  switch (f) {
    case LivePixelFormat::Gray8: return std::size_t{1};
    case LivePixelFormat::Rgb8:  return std::size_t{3};
    case LivePixelFormat::Bgr8:  return std::size_t{3};
    case LivePixelFormat::Yuyv:  return std::size_t{2};
    case LivePixelFormat::Unknown:
    case LivePixelFormat::Mjpeg: return std::nullopt;
  }
  return std::nullopt;
}

// One live camera frame envelope. The payload is immutable shared storage:
// the acquisition thread creates it once; recording, preview, and advisory
// consumers share the same read-only bytes across thread boundaries with no
// mutable aliasing. All original timestamps are preserved; selected_ns is
// the separate normalized value (see live_timestamp.hpp).
struct LiveCameraFrame {
  std::string   source_id;
  std::uint64_t seq{0};  // backend delivery sequence, starts at 0

  int             width{0};
  int             height{0};
  LivePixelFormat pixel_format{LivePixelFormat::Unknown};
  std::shared_ptr<const std::vector<std::uint8_t>> payload;

  std::optional<std::int64_t> t_device_ns;
  std::int64_t                t_host_recv_ns{0};
  std::optional<std::int64_t> t_sync_ns;

  std::int64_t         selected_ns{0};
  LiveTimestampSource  selected_source{LiveTimestampSource::HostReceive};
  bool                 selected_repaired{false};
  LiveTimestampAnomaly timestamp_anomaly{LiveTimestampAnomaly::None};
  LiveClockDomain      device_clock_domain{LiveClockDomain::None};

  std::optional<double> exposure_s;
  std::optional<double> gain;

  // Frames the backend reported dropping immediately before this one.
  std::uint64_t backend_dropped_before{0};
};

struct LiveCameraSourceConfig {
  std::string sensor_id{"cam0"};   // user-supplied; sources never invent ids
  std::string device;              // backend-defined selector (path/id/url)

  int             width{0};        // requested; 0 = backend default
  int             height{0};
  LivePixelFormat pixel_format{LivePixelFormat::Gray8};
  double          frame_rate_hz{0.0};  // requested; 0 = backend default

  // Provisional M8a policy default (~2 s at 30 fps); not hardware-validated.
  std::size_t recording_queue_capacity{64};
};

// Capability report: what the backend SUPPORTS. Presence of a capability
// never implies a real device exists — fakes report capabilities too.
struct LiveCameraCapabilities {
  bool has_device_timestamps{false};
  bool has_synchronized_timestamps{false};  // reserved; PTP-class backends
  bool has_device_discovery{false};
  bool has_exposure_control{false};
  bool has_gain_control{false};
  bool has_frame_rate_configuration{false};
  bool has_reconnect{false};
  bool has_recording_metadata{false};
};

class ILiveCameraSource {
 public:
  virtual ~ILiveCameraSource() = default;

  // Lifecycle (see live_source_state.hpp). configure() is legal from
  // Unconfigured, Configured, and Stopped. open() requires Configured;
  // start() requires Ready. stop() and close() are idempotent from any
  // state. reset() recovers Error/Stopped back to Configured.
  virtual ::mscal::Status configure(const LiveCameraSourceConfig& config) = 0;
  virtual ::mscal::Status open()  = 0;
  virtual ::mscal::Status start() = 0;
  virtual ::mscal::Status stop()  = 0;
  virtual ::mscal::Status close() = 0;
  virtual ::mscal::Status reset() = 0;

  // Thread-safe queries.
  virtual LiveSourceState        state()        const = 0;
  virtual LiveCameraCapabilities capabilities() const = 0;
  virtual LiveSourceInfo         info()         const = 0;
  virtual LiveSourceStats        stats()        const = 0;
  virtual std::string            last_error()   const = 0;

  // Delivery seams. The recording queue is the loss-sensitive path; the
  // preview and advisory slots are independent lossy consumers and can
  // never backpressure recording. References stay valid until the next
  // configure()/reset() call.
  virtual BoundedDeliveryQueue<LiveCameraFrame>& recording_queue() = 0;
  virtual LatestValueSlot<LiveCameraFrame>&      preview_slot()    = 0;
  virtual LatestValueSlot<LiveCameraFrame>&      advisory_slot()   = 0;
};

}  // namespace mscal::sources::live_common
