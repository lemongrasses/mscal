// FakeLiveImuSource — deterministic fake six-axis IMU backend (M8b).
//
// Test infrastructure only: implements ILiveImuSource with a scripted,
// fully deterministic acquisition thread. Same stepping and fault-injection
// model as FakeLiveCameraSource (see fake_live_camera_source.hpp):
// permit-gated production, scripted clocks (no wall clock), skipped
// sequence numbers, device-timestamp overrides, backend-reported drops,
// invalid samples (injected non-finite values), disconnect, and open/start
// failures. Queue overflow is scripted via a small
// recording_queue_capacity without popping.
//
// Sample values are a deterministic linear ramp per axis:
//   gyro_x  = gyro_base[0]  + seq * gyro_step[0]     (rad/s)
//   accel_x = accel_base[0] + seq * accel_step[0]    (m/s²)
// so tests can assert exact envelope contents.

#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mscal/sources/live_common/live_imu_source.hpp"

namespace mscal::sources::live_fakes {

namespace lc = ::mscal::sources::live_common;

struct FakeLiveImuScript {
  std::uint64_t sample_count{64};

  std::array<double, 3> gyro_base{0.001, -0.002, 0.003};
  std::array<double, 3> gyro_step{0.0, 0.0, 0.0};
  std::array<double, 3> accel_base{0.05, -0.05, 9.81};
  std::array<double, 3> accel_step{0.0, 0.0, 0.0};

  // Deterministic scripted clocks (no wall clock anywhere).
  bool         provide_device_timestamps{true};
  std::int64_t first_device_timestamp_ns{1'000'000'000};
  std::int64_t sample_interval_ns{5'000'000};  // 200 Hz nominal
  std::int64_t first_host_receive_ns{500};
  std::int64_t host_receive_interval_ns{5'000'000};
  bool         provide_synchronized_timestamps{false};
  std::int64_t sync_offset_ns{0};

  // Fault injection.
  std::vector<std::uint64_t> skip_sequence;      // never delivered → gaps
  std::vector<std::pair<std::uint64_t, std::int64_t>>
      device_timestamp_overrides;                // repeats / regressions
  std::vector<std::uint64_t> backend_drops_before;  // reported driver drops
  std::vector<std::uint64_t> invalid_sample_at;     // non-finite injection
  std::optional<std::uint64_t> disconnect_at_seq;   // → Error mid-capture
  bool fail_open{false};
  bool fail_start{false};

  // false (default): produce only on allow()/allow_all() permits.
  bool free_running{false};

  lc::LiveImuCapabilities capabilities{};
  std::optional<lc::LiveClockDomain> clock_domain_override;
};

class FakeLiveImuSource final : public lc::ILiveImuSource {
 public:
  explicit FakeLiveImuSource(FakeLiveImuScript script);
  ~FakeLiveImuSource() override;

  FakeLiveImuSource(const FakeLiveImuSource&)            = delete;
  FakeLiveImuSource& operator=(const FakeLiveImuSource&) = delete;

  // ILiveImuSource.
  ::mscal::Status configure(const lc::LiveImuSourceConfig& config) override;
  ::mscal::Status open() override;
  ::mscal::Status start() override;
  ::mscal::Status stop() override;
  ::mscal::Status close() override;
  ::mscal::Status reset() override;

  lc::LiveSourceState     state()        const override;
  lc::LiveImuCapabilities capabilities() const override;
  lc::LiveSourceInfo      info()         const override;
  lc::LiveSourceStats     stats()        const override;
  std::string             last_error()   const override;

  lc::BoundedDeliveryQueue<lc::LiveImuSample>& recording_queue() override;
  lc::LatestValueSlot<lc::LiveImuSample>&      preview_slot() override;
  lc::LatestValueSlot<lc::LiveImuSample>&      advisory_slot() override;

  // Test controls (deterministic stepping).
  void allow(std::uint64_t permits);
  void allow_all();
  bool wait_for_received(std::uint64_t count);
  bool wait_for_production_end();
  std::uint64_t received_count() const;

 private:
  void acquisition_loop();
  void deliver_sample(std::uint64_t seq);
  void join_thread();

  FakeLiveImuScript       script_;
  lc::LiveImuSourceConfig config_{};
  bool                    configured_{false};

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

  std::unique_ptr<lc::BoundedDeliveryQueue<lc::LiveImuSample>> queue_;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveImuSample>>      preview_;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveImuSample>>      advisory_;
};

}  // namespace mscal::sources::live_fakes
