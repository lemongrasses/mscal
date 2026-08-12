// SerialLiveImuSource — generic ILiveImuSource backend using a POSIX
// serial (UART) byte stream (M8g).
//
// Purpose: the first real live IMU backend, selected by repository/hardware
// audit (see docs/agent_prompts/tasks/M8g_first_real_imu_backend.md and
// docs/architecture/live_source_architecture.md section 20). No serial/UDP
// transport or vendor IMU protocol code existed anywhere in this repository
// before this wave, and no IMU hardware is attached to the audited host; the
// only concrete, working IMU format asset was the imu_csv adapter's CSV row
// grammar. Rather than invent a new binary wire protocol with zero
// repository evidence, this backend reuses that EXACT CSV grammar (the same
// header aliases and column order adapters/imu_csv already recognizes) as
// the line-oriented wire format: one header row, then one CSV row per
// newline-terminated line. adapters/imu_csv itself is unmodified; this
// backend owns its own small line parser implementing the identical
// grammar, to keep the change scoped to one backend module.
//
// Device selector (LiveImuSourceConfig::device):
//   * a path naming a POSIX character device (e.g. "/dev/ttyACM0"), with an
//     optional "@<baud>" suffix (default 115200) -> opens a real serial
//     port in raw 8N1 mode with a bounded per-read timeout.
//   * any other existing regular-file path -> read as a deterministic
//     newline-delimited CSV fixture (same grammar), replayed once and
//     ending production at EOF -- the hardware-free path automated tests
//     use, mirroring live_opencv's CAP_IMAGES image-sequence fixture.
//
// Wire grammar (identical column set to adapters/imu_csv):
//   header  : one line, comma-separated column names from the recognized
//             alias set (t|timestamp|time|time_s|timestamp_ns, wx|gyro_x,
//             wy|gyro_y, wz|gyro_z, ax|accel_x, ay|accel_y, az|accel_z).
//   rows    : one six-axis IMU sample per line, same column order as the
//             header. A malformed line is a counted, skipped rejection
//             (recording_rejected_invalid) -- never a fatal error, since a
//             live byte stream can carry transient noise.
//   units   : gyro rad/s, accel m/s^2 (already canonical; this backend does
//             not reinterpret units). Timestamp unit is inferred exactly
//             like imu_csv: an explicit header hint ("timestamp_ns" -> ns,
//             "time_s" -> s) else a per-line magnitude heuristic (a
//             streaming approximation of imu_csv's whole-file median
//             heuristic, documented as such).
//
// Timestamps: the parsed line timestamp (when the row parses) is treated as
// t_device_ns with device_clock_domain = DeviceEpochUnknown -- the firmware
// clock's epoch and quality are not knowable from this backend alone. Host
// CLOCK_MONOTONIC receive time is always also recorded. Selection follows
// the shared M8b LiveTimestampSelector (device > host precedence, repair,
// anomaly counters) exactly like every other source. has_device_timestamps
// is honestly reported true because the wire grammar structurally carries a
// timestamp column, not because any real firmware was validated against it
// (no hardware was available for this wave; see the "still provisional"
// note in the architecture doc).
//
// Threading and shutdown: a dedicated acquisition thread owns the (blocking)
// read call. For the real-serial path, VTIME bounds every read attempt to a
// short, fixed timeout so stop() is checked frequently and completes
// promptly even on an idle line -- closing the M8a/M8c/M8d/M8f "unbounded
// read" stop-timeout gap for this backend specifically (still unvalidated
// against real hardware). A read error distinguishable as a device failure
// (EIO/ENXIO/a zero-byte read on a hung-up line) transitions Capturing ->
// Error, matching section 3 of the architecture doc; a benign read timeout
// with no data is not an error and the loop simply continues. For the
// fixture-file path, EOF ends production but -- mirroring
// FakeLiveImuSource/OpenCvLiveCameraSource's finite-script completion --
// does not itself change lifecycle state; the source stays Capturing until
// the caller calls stop(), which then finalizes a complete recording.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "mscal/sources/live_common/live_imu_source.hpp"

namespace mscal::sources::live_serial_imu {

namespace lc = ::mscal::sources::live_common;

class SerialLiveImuSource final : public lc::ILiveImuSource {
 public:
  SerialLiveImuSource();
  ~SerialLiveImuSource() override;

  SerialLiveImuSource(const SerialLiveImuSource&)            = delete;
  SerialLiveImuSource& operator=(const SerialLiveImuSource&) = delete;

  ::mscal::Status configure(const lc::LiveImuSourceConfig& config) override;
  ::mscal::Status open()  override;
  ::mscal::Status start() override;
  ::mscal::Status stop()  override;
  ::mscal::Status close() override;
  ::mscal::Status reset() override;

  lc::LiveSourceState     state()        const override;
  lc::LiveImuCapabilities capabilities() const override;
  lc::LiveSourceInfo      info()         const override;
  lc::LiveSourceStats     stats()        const override;
  std::string             last_error()   const override;

  lc::BoundedDeliveryQueue<lc::LiveImuSample>& recording_queue() override;
  lc::LatestValueSlot<lc::LiveImuSample>&      preview_slot()    override;
  lc::LatestValueSlot<lc::LiveImuSample>&      advisory_slot()   override;

  // Test/inspection helper (not part of the interface, mirrors
  // OpenCvLiveCameraSource::wait_for_production_end): blocks until the
  // acquisition thread has stopped producing (fixture EOF, or a real-serial
  // disconnect already set Error) or the bounded timeout elapses. A
  // deterministic fixture file reaches this almost immediately.
  bool wait_for_production_end(
      std::chrono::milliseconds timeout =
          std::chrono::milliseconds{10000}) const;

 private:
  void acquisition_loop();

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::sources::live_serial_imu
