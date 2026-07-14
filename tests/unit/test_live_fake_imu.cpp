// M8b: deterministic fake live IMU source — canonical units, scripted
// signals, fault injection, and lifecycle/shutdown behavior.

#include "check_macros.hpp"

#include <cstdint>
#include <optional>

#include "mscal/sources/live_fakes/fake_live_imu_source.hpp"

using namespace mscal::sources::live_common;
using mscal::sources::live_fakes::FakeLiveImuScript;
using mscal::sources::live_fakes::FakeLiveImuSource;

namespace {

LiveImuSourceConfig small_config(std::size_t queue_capacity = 256) {
  LiveImuSourceConfig cfg;
  cfg.sensor_id                = "imu0";
  cfg.device                   = "fake:serial0";
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

}  // namespace

int main() {
  // --- normal lifecycle and deterministic canonical-unit samples ---------
  {
    FakeLiveImuScript script;
    script.sample_count = 5;
    script.gyro_base    = {0.01, -0.02, 0.03};
    script.gyro_step    = {0.001, 0.0, 0.0};
    script.accel_base   = {0.1, -0.1, 9.81};
    script.accel_step   = {0.0, 0.0, 0.01};
    FakeLiveImuSource src{script};

    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Unconfigured);
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);

    auto& q = src.recording_queue();
    for (std::uint64_t i = 0; i < 5; ++i) {
      const std::optional<LiveImuSample> s = q.try_pop();
      MSCAL_CHECK(s.has_value());
      MSCAL_CHECK_EQ(s->seq, i);
      MSCAL_CHECK(s->source_id == "imu0");
      const double n = static_cast<double>(i);
      MSCAL_CHECK_NEAR(s->gyro_x_rad_s, 0.01 + n * 0.001, 1e-12);
      MSCAL_CHECK_NEAR(s->gyro_y_rad_s, -0.02, 1e-12);
      MSCAL_CHECK_NEAR(s->gyro_z_rad_s, 0.03, 1e-12);
      MSCAL_CHECK_NEAR(s->accel_x_m_s2, 0.1, 1e-12);
      MSCAL_CHECK_NEAR(s->accel_y_m_s2, -0.1, 1e-12);
      MSCAL_CHECK_NEAR(s->accel_z_m_s2, 9.81 + n * 0.01, 1e-12);
      MSCAL_CHECK(s->t_device_ns.has_value());
      MSCAL_CHECK_EQ(*s->t_device_ns,
                     1'000'000'000 +
                         static_cast<std::int64_t>(i) * 5'000'000);
      MSCAL_CHECK_EQ(s->selected_source, LiveTimestampSource::Device);
      MSCAL_CHECK_EQ(s->selected_ns, *s->t_device_ns);
      MSCAL_CHECK(s->nominal_sample_rate_hz.has_value());
      MSCAL_CHECK_NEAR(*s->nominal_sample_rate_hz, 200.0, 1e-9);
    }
    MSCAL_CHECK(!q.try_pop().has_value());

    const LiveSourceInfo inf = src.info();
    MSCAL_CHECK(inf.backend_name == "fake_live_imu");
    MSCAL_CHECK(inf.source_id == "imu0");
  }

  // --- host-timestamp fallback when device timestamps are absent ---------
  {
    FakeLiveImuScript script;
    script.sample_count              = 2;
    script.provide_device_timestamps = false;
    script.first_host_receive_ns     = 40;
    script.host_receive_interval_ns  = 10;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());
    const auto s0 = src.recording_queue().try_pop();
    MSCAL_CHECK(!s0->t_device_ns.has_value());
    MSCAL_CHECK_EQ(s0->selected_source, LiveTimestampSource::HostReceive);
    MSCAL_CHECK_EQ(s0->selected_ns, 40);
    MSCAL_CHECK_EQ(s0->device_clock_domain, LiveClockDomain::None);
  }

  // --- timestamp repeat: repaired, original preserved, counted -----------
  {
    FakeLiveImuScript script;
    script.sample_count              = 3;
    script.first_device_timestamp_ns = 100;
    script.sample_interval_ns        = 10;
    script.device_timestamp_overrides = {{1, 100}};  // repeats seq0's value
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());

    auto& q = src.recording_queue();
    MSCAL_CHECK_EQ(q.try_pop()->selected_ns, 100);
    const auto s1 = q.try_pop();
    MSCAL_CHECK_EQ(s1->timestamp_anomaly, LiveTimestampAnomaly::Repeated);
    MSCAL_CHECK(s1->selected_repaired);
    MSCAL_CHECK_EQ(s1->selected_ns, 110);   // repaired
    MSCAL_CHECK_EQ(*s1->t_device_ns, 100);  // original preserved
    MSCAL_CHECK_EQ(q.try_pop()->selected_ns, 120);

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.timestamp_repeated, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.timestamp_repaired, std::uint64_t{1});
  }

  // --- sequence gaps + backend drops + invalid sample accounting ---------
  {
    FakeLiveImuScript script;
    script.sample_count         = 8;
    script.skip_sequence        = {1};
    script.backend_drops_before = {4, 4};  // two reported drops before 4
    script.invalid_sample_at    = {5};     // NaN gyro injection
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, std::uint64_t{7});
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{6});
    MSCAL_CHECK_EQ(stats.recording_rejected_invalid, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.sequence_gaps, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.backend_reported_drops, std::uint64_t{2});
    // Loss causes stay separate — nothing is folded into one number.
    MSCAL_CHECK_EQ(stats.recording_rejected_overflow, std::uint64_t{0});
  }

  // --- queue overflow with recording/preview independence ----------------
  {
    FakeLiveImuScript script;
    script.sample_count = 6;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config(3)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(6);
    MSCAL_CHECK(src.wait_for_received(6));
    MSCAL_CHECK(src.stop().ok());

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{3});
    MSCAL_CHECK_EQ(stats.recording_rejected_overflow, std::uint64_t{3});
    MSCAL_CHECK_EQ(stats.preview_published, std::uint64_t{6});
    MSCAL_CHECK_EQ(stats.preview_replaced, std::uint64_t{5});
    MSCAL_CHECK_EQ(src.preview_slot().take()->seq, std::uint64_t{5});
    // Recording kept oldest contiguous history.
    MSCAL_CHECK_EQ(src.recording_queue().try_pop()->seq, std::uint64_t{0});
  }

  // --- stepped (delayed) production and stop while capturing -------------
  {
    FakeLiveImuScript script;
    script.sample_count = 1000;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(4);
    MSCAL_CHECK(src.wait_for_received(4));
    MSCAL_CHECK_EQ(src.received_count(), std::uint64_t{4});  // delayed: 4 only
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);
    // No delivery after shutdown.
    src.allow(100);
    MSCAL_CHECK_EQ(src.received_count(), std::uint64_t{4});
    // Repeated stop/close stay no-ops; destruction while stopped is safe.
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.close().ok());
    MSCAL_CHECK(src.close().ok());
  }

  // --- disconnect mid-capture: Error, safe stop, reset recovers ----------
  {
    FakeLiveImuScript script;
    script.sample_count      = 10;
    script.disconnect_at_seq = 1;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(2);
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK_EQ(src.recording_queue().pushed_count(), std::uint64_t{1});
    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Configured);
  }

  // --- illegal transitions and injected failures -------------------------
  {
    FakeLiveImuSource src{FakeLiveImuScript{}};
    MSCAL_CHECK_EQ(src.open().code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(src.start().code(), mscal::ErrorCode::InvalidArgument);
    LiveImuSourceConfig bad;
    bad.sensor_id = "";
    MSCAL_CHECK_EQ(src.configure(bad).code(),
                   mscal::ErrorCode::InvalidArgument);
  }
  {
    FakeLiveImuScript script;
    script.fail_open = true;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK_EQ(src.open().code(), mscal::ErrorCode::BackendUnavailable);
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
  }

  MSCAL_TEST_REPORT("unit_live_fake_imu");
}
