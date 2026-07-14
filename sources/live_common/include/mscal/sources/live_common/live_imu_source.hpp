// ILiveImuSource — contract for ONE local live six-axis IMU (M8b).
//
// Mirrors ILiveCameraSource (see live_camera_source.hpp for the delivery,
// lifecycle, threading, and record-then-calibrate rules) but stays a
// separate sensor-specific contract: two concrete sensors do not justify a
// generic streaming framework.
//
// Units are canonical AT THE ENVELOPE BOUNDARY, matching the adapter rule:
// gyro in rad/s, accel in m/s². Backends convert vendor units inside the
// acquisition thread and may record the original device unit in metadata.
// Recording consumers persist samples into the canonical IMU CSV the
// existing imu_csv adapter loads (M8d); nothing here feeds Allan analysis
// or calibration directly.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "mscal/core/status.hpp"
#include "mscal/sources/live_common/live_delivery.hpp"
#include "mscal/sources/live_common/live_source_state.hpp"
#include "mscal/sources/live_common/live_source_stats.hpp"
#include "mscal/sources/live_common/live_timestamp.hpp"

namespace mscal::sources::live_common {

// One live IMU sample envelope. Small, always copied by value. All
// original timestamps are preserved; selected_ns is the separate
// normalized value (see live_timestamp.hpp).
struct LiveImuSample {
  std::string   source_id;
  std::uint64_t seq{0};  // backend delivery sequence, starts at 0

  double gyro_x_rad_s{0.0};
  double gyro_y_rad_s{0.0};
  double gyro_z_rad_s{0.0};
  double accel_x_m_s2{0.0};
  double accel_y_m_s2{0.0};
  double accel_z_m_s2{0.0};

  std::optional<std::int64_t> t_device_ns;
  std::int64_t                t_host_recv_ns{0};
  std::optional<std::int64_t> t_sync_ns;

  std::int64_t         selected_ns{0};
  LiveTimestampSource  selected_source{LiveTimestampSource::HostReceive};
  bool                 selected_repaired{false};
  LiveTimestampAnomaly timestamp_anomaly{LiveTimestampAnomaly::None};
  LiveClockDomain      device_clock_domain{LiveClockDomain::None};

  // Configured or backend-observed nominal rate, when known.
  std::optional<double> nominal_sample_rate_hz;

  // Samples the backend reported dropping immediately before this one.
  std::uint64_t backend_dropped_before{0};
};

struct LiveImuSourceConfig {
  std::string sensor_id{"imu0"};   // user-supplied; sources never invent ids
  std::string device;              // backend-defined selector (port/id/url)

  double sample_rate_hz{0.0};      // requested; 0 = backend default

  // Provisional M8a policy default (~80 s at 200 Hz); not
  // hardware-validated.
  std::size_t recording_queue_capacity{16384};
};

struct LiveImuCapabilities {
  bool has_device_timestamps{false};
  bool has_synchronized_timestamps{false};  // reserved; PTP-class backends
  bool has_device_discovery{false};
  bool has_sample_rate_configuration{false};
  bool has_reconnect{false};
  bool has_recording_metadata{false};
};

class ILiveImuSource {
 public:
  virtual ~ILiveImuSource() = default;

  // Same lifecycle contract as ILiveCameraSource.
  virtual ::mscal::Status configure(const LiveImuSourceConfig& config) = 0;
  virtual ::mscal::Status open()  = 0;
  virtual ::mscal::Status start() = 0;
  virtual ::mscal::Status stop()  = 0;
  virtual ::mscal::Status close() = 0;
  virtual ::mscal::Status reset() = 0;

  virtual LiveSourceState     state()        const = 0;
  virtual LiveImuCapabilities capabilities() const = 0;
  virtual LiveSourceInfo      info()         const = 0;
  virtual LiveSourceStats     stats()        const = 0;
  virtual std::string         last_error()   const = 0;

  virtual BoundedDeliveryQueue<LiveImuSample>& recording_queue() = 0;
  virtual LatestValueSlot<LiveImuSample>&      preview_slot()    = 0;
  virtual LatestValueSlot<LiveImuSample>&      advisory_slot()   = 0;
};

}  // namespace mscal::sources::live_common
