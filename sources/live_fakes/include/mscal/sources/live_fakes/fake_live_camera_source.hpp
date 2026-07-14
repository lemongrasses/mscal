// FakeLiveCameraSource — deterministic fake camera backend (M8b).
//
// Test infrastructure only: implements ILiveCameraSource with a scripted,
// fully deterministic acquisition thread. No hardware, no wall-clock
// dependence — every timestamp comes from the script, and production is
// gated on explicit permits so tests step the source frame by frame.
//
// Stepping model:
//   * start() launches the acquisition thread in the paused state (unless
//     script.free_running). The thread produces one frame per permit.
//   * allow(n) grants n production permits; allow_all() lets the thread run
//     the remaining script freely.
//   * wait_for_received(n) blocks (with a generous failsafe timeout that
//     only fires on a real bug) until the backend has handed n envelopes to
//     the delivery stage or production ended.
//   * Withholding permits IS the "delayed production" scenario.
//
// Fault injection: skipped sequence numbers (gaps), device-timestamp
// overrides (repeats/regressions), backend-reported drops, invalid
// payloads, open/start failures, and a disconnect that consumes one permit
// and moves the source to Error. Queue overflow is scripted by configuring
// a small recording_queue_capacity and not popping.
//
// This fake is the reference lifecycle implementation for the contract;
// real backends (M8f) must satisfy the same tests.

#pragma once

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mscal/sources/live_common/live_camera_source.hpp"

namespace mscal::sources::live_fakes {

namespace lc = ::mscal::sources::live_common;

struct FakeLiveCameraScript {
  std::uint64_t frame_count{8};

  int                 width{4};
  int                 height{4};
  lc::LivePixelFormat pixel_format{lc::LivePixelFormat::Gray8};

  // Deterministic scripted clocks (no wall clock anywhere).
  bool         provide_device_timestamps{true};
  std::int64_t first_device_timestamp_ns{1'000'000'000};
  std::int64_t frame_interval_ns{33'000'000};
  std::int64_t first_host_receive_ns{500};
  std::int64_t host_receive_interval_ns{33'000'000};
  bool         provide_synchronized_timestamps{false};
  std::int64_t sync_offset_ns{0};

  // Fault injection.
  std::vector<std::uint64_t> skip_sequence;      // never delivered → gaps
  std::vector<std::pair<std::uint64_t, std::int64_t>>
      device_timestamp_overrides;                // repeats / regressions
  std::vector<std::uint64_t> backend_drops_before;  // reported driver drops
  std::vector<std::uint64_t> invalid_payload_at;    // null payload injection
  std::optional<std::uint64_t> disconnect_at_seq;   // → Error mid-capture
  bool fail_open{false};
  bool fail_start{false};

  // false (default): produce only on allow()/allow_all() permits.
  bool free_running{false};

  lc::LiveCameraCapabilities capabilities{};
  std::optional<lc::LiveClockDomain> clock_domain_override;
};

class FakeLiveCameraSource final : public lc::ILiveCameraSource {
 public:
  explicit FakeLiveCameraSource(FakeLiveCameraScript script);
  ~FakeLiveCameraSource() override;

  FakeLiveCameraSource(const FakeLiveCameraSource&)            = delete;
  FakeLiveCameraSource& operator=(const FakeLiveCameraSource&) = delete;

  // ILiveCameraSource.
  ::mscal::Status configure(const lc::LiveCameraSourceConfig& config) override;
  ::mscal::Status open() override;
  ::mscal::Status start() override;
  ::mscal::Status stop() override;
  ::mscal::Status close() override;
  ::mscal::Status reset() override;

  lc::LiveSourceState        state()        const override;
  lc::LiveCameraCapabilities capabilities() const override;
  lc::LiveSourceInfo         info()         const override;
  lc::LiveSourceStats        stats()        const override;
  std::string                last_error()   const override;

  lc::BoundedDeliveryQueue<lc::LiveCameraFrame>& recording_queue() override;
  lc::LatestValueSlot<lc::LiveCameraFrame>&      preview_slot() override;
  lc::LatestValueSlot<lc::LiveCameraFrame>&      advisory_slot() override;

  // Test controls (deterministic stepping).
  void allow(std::uint64_t permits);
  void allow_all();
  bool wait_for_received(std::uint64_t count);
  bool wait_for_production_end();
  std::uint64_t received_count() const;

 private:
  void acquisition_loop();
  void deliver_frame(std::uint64_t seq);
  void join_thread();

  FakeLiveCameraScript        script_;
  lc::LiveCameraSourceConfig  config_{};
  bool                        configured_{false};

  mutable std::mutex      mutex_;
  std::condition_variable cv_;
  lc::LiveSourceState     state_{lc::LiveSourceState::Unconfigured};
  std::string             last_error_;
  bool                    stop_requested_{false};
  bool                    free_running_{false};
  bool                    production_done_{false};
  std::uint64_t           permits_{0};
  std::uint64_t           received_{0};
  std::uint64_t           expected_next_seq_{0};

  // Source-side counters (queue/slot counters live in those objects).
  std::uint64_t rejected_invalid_{0};
  std::uint64_t sequence_gaps_{0};
  std::uint64_t backend_reported_drops_{0};

  lc::LiveTimestampSelector selector_{};
  std::thread               thread_;

  std::unique_ptr<lc::BoundedDeliveryQueue<lc::LiveCameraFrame>> queue_;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      preview_;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveCameraFrame>>      advisory_;
};

}  // namespace mscal::sources::live_fakes
