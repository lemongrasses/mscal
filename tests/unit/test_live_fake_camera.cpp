// M8b: deterministic fake live Camera source — lifecycle, stepping, fault
// injection, drop accounting, and shutdown behavior.

#include "check_macros.hpp"

#include <cstdint>
#include <optional>

#include "mscal/sources/live_fakes/fake_live_camera_source.hpp"

using namespace mscal::sources::live_common;
using mscal::sources::live_fakes::FakeLiveCameraScript;
using mscal::sources::live_fakes::FakeLiveCameraSource;

namespace {

LiveCameraSourceConfig small_config(std::size_t queue_capacity = 64) {
  LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = "fake:0";
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

}  // namespace

int main() {
  // --- normal lifecycle and deterministic envelopes ----------------------
  {
    FakeLiveCameraScript script;
    script.frame_count       = 4;
    script.capabilities.has_device_timestamps = true;
    FakeLiveCameraSource src{script};

    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Unconfigured);
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Configured);
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Ready);
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Capturing);

    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, std::uint64_t{4});
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{4});
    MSCAL_CHECK_EQ(stats.recording_rejected_overflow, std::uint64_t{0});
    MSCAL_CHECK_EQ(stats.sequence_gaps, std::uint64_t{0});

    // Drain in deterministic FIFO order and check envelope contents.
    auto& q = src.recording_queue();
    for (std::uint64_t i = 0; i < 4; ++i) {
      const std::optional<LiveCameraFrame> f = q.try_pop();
      MSCAL_CHECK(f.has_value());
      MSCAL_CHECK_EQ(f->seq, i);
      MSCAL_CHECK(f->source_id == "cam0");
      MSCAL_CHECK_EQ(f->width, 4);
      MSCAL_CHECK_EQ(f->height, 4);
      MSCAL_CHECK_EQ(f->pixel_format, LivePixelFormat::Gray8);
      MSCAL_CHECK(f->payload != nullptr);
      MSCAL_CHECK_EQ(f->payload->size(), std::size_t{16});
      // Deterministic pattern: byte k of frame seq is (seq + k) & 0xFF.
      MSCAL_CHECK_EQ((*f->payload)[3],
                     static_cast<std::uint8_t>((i + 3) & 0xFF));
      // Device timestamps ride the scripted clock; host time preserved
      // separately; device wins selection.
      MSCAL_CHECK(f->t_device_ns.has_value());
      MSCAL_CHECK_EQ(*f->t_device_ns,
                     1'000'000'000 +
                         static_cast<std::int64_t>(i) * 33'000'000);
      MSCAL_CHECK_EQ(f->t_host_recv_ns,
                     500 + static_cast<std::int64_t>(i) * 33'000'000);
      MSCAL_CHECK_EQ(f->selected_source, LiveTimestampSource::Device);
      MSCAL_CHECK_EQ(f->selected_ns, *f->t_device_ns);
      MSCAL_CHECK(!f->selected_repaired);
      MSCAL_CHECK_EQ(f->device_clock_domain,
                     LiveClockDomain::DeviceMonotonic);
    }
    MSCAL_CHECK(!q.try_pop().has_value());

    const LiveSourceInfo inf = src.info();
    MSCAL_CHECK(inf.backend_name == "fake_live_camera");
    MSCAL_CHECK(inf.source_id == "cam0");
    MSCAL_CHECK(inf.negotiated_rate_hz.has_value());
  }

  // --- illegal transitions return structured errors ----------------------
  {
    FakeLiveCameraSource src{FakeLiveCameraScript{}};
    MSCAL_CHECK_EQ(src.open().code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(src.start().code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(src.reset().code(), mscal::ErrorCode::InvalidArgument);

    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK_EQ(src.start().code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK_EQ(src.open().code(), mscal::ErrorCode::InvalidArgument);
    // configure() is illegal while Ready (device open).
    MSCAL_CHECK_EQ(src.configure(small_config()).code(),
                   mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK_EQ(src.configure(small_config()).code(),
                   mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(src.reset().code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK(src.stop().ok());
  }

  // --- stop while capturing; no delivery after shutdown; idempotence -----
  {
    FakeLiveCameraScript script;
    script.frame_count = 100;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    src.allow(3);
    MSCAL_CHECK(src.wait_for_received(3));
    MSCAL_CHECK(src.stop().ok());  // thread blocked on permits → clean stop
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);

    const std::uint64_t pushed = src.recording_queue().pushed_count();
    MSCAL_CHECK_EQ(pushed, std::uint64_t{3});

    // No delivery after final shutdown, even if "permits" arrive late.
    src.allow(10);
    MSCAL_CHECK_EQ(src.recording_queue().pushed_count(), pushed);
    MSCAL_CHECK_EQ(src.received_count(), std::uint64_t{3});

    // Repeated stop and close are idempotent no-ops.
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.close().ok());
    MSCAL_CHECK(src.close().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);
    // close() closes the recording queue; late pushes would be counted as
    // closed rejections (none can occur — the thread is joined).
    MSCAL_CHECK(src.recording_queue().closed());
  }

  // --- destruction while capturing joins the thread (no leak/UAF) --------
  {
    FakeLiveCameraScript script;
    script.frame_count = 1000;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(2);
    MSCAL_CHECK(src.wait_for_received(2));
    // Destructor runs here with the acquisition thread alive and paused.
  }

  // --- sequence gaps and backend-reported drops --------------------------
  {
    FakeLiveCameraScript script;
    script.frame_count         = 6;
    script.skip_sequence       = {2, 3};  // backend never delivers 2 and 3
    script.backend_drops_before = {5};    // driver reports a drop before 5
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, std::uint64_t{4});
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{4});
    MSCAL_CHECK_EQ(stats.sequence_gaps, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.backend_reported_drops, std::uint64_t{1});

    // seq 4 follows seq 1 in the recording; the gap is visible, not silent.
    auto& q = src.recording_queue();
    MSCAL_CHECK_EQ(q.try_pop()->seq, std::uint64_t{0});
    MSCAL_CHECK_EQ(q.try_pop()->seq, std::uint64_t{1});
    MSCAL_CHECK_EQ(q.try_pop()->seq, std::uint64_t{4});
    const auto f5 = q.try_pop();
    MSCAL_CHECK_EQ(f5->seq, std::uint64_t{5});
    MSCAL_CHECK_EQ(f5->backend_dropped_before, std::uint64_t{1});
  }

  // --- queue overflow: reject newest, counted, preview unaffected --------
  {
    FakeLiveCameraScript script;
    script.frame_count = 5;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config(2)).ok());  // capacity 2
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(5);
    MSCAL_CHECK(src.wait_for_received(5));
    MSCAL_CHECK(src.stop().ok());

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, std::uint64_t{5});
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.recording_rejected_overflow, std::uint64_t{3});
    // Recording kept the OLDEST contiguous history (reject newest).
    auto& q = src.recording_queue();
    MSCAL_CHECK_EQ(q.try_pop()->seq, std::uint64_t{0});
    MSCAL_CHECK_EQ(q.try_pop()->seq, std::uint64_t{1});
    // Preview kept flowing independently: latest frame is seq 4.
    MSCAL_CHECK_EQ(stats.preview_published, std::uint64_t{5});
    MSCAL_CHECK_EQ(stats.preview_replaced, std::uint64_t{4});
    MSCAL_CHECK_EQ(src.preview_slot().take()->seq, std::uint64_t{4});
    MSCAL_CHECK_EQ(stats.advisory_published, std::uint64_t{5});
    MSCAL_CHECK_EQ(src.advisory_slot().take()->seq, std::uint64_t{4});
  }

  // --- timestamp regression/repeat: repaired with originals preserved ----
  {
    FakeLiveCameraScript script;
    script.frame_count               = 4;
    script.first_device_timestamp_ns = 1000;
    script.frame_interval_ns         = 100;
    // seq2 regresses; seq3 repeats seq2's original.
    script.device_timestamp_overrides = {{2, 900}, {3, 900}};
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());

    auto& q = src.recording_queue();
    MSCAL_CHECK_EQ(q.try_pop()->selected_ns, 1000);
    MSCAL_CHECK_EQ(q.try_pop()->selected_ns, 1100);
    const auto f2 = q.try_pop();
    MSCAL_CHECK_EQ(f2->timestamp_anomaly, LiveTimestampAnomaly::Regressed);
    MSCAL_CHECK(f2->selected_repaired);
    MSCAL_CHECK_EQ(f2->selected_ns, 1200);       // repaired
    MSCAL_CHECK_EQ(*f2->t_device_ns, 900);       // original preserved
    const auto f3 = q.try_pop();
    MSCAL_CHECK_EQ(f3->timestamp_anomaly, LiveTimestampAnomaly::Regressed);
    MSCAL_CHECK_EQ(f3->selected_ns, 1300);
    MSCAL_CHECK_EQ(*f3->t_device_ns, 900);

    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.timestamp_regressed, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.timestamp_repaired, std::uint64_t{2});
  }

  // --- synchronized timestamps win precedence ----------------------------
  {
    FakeLiveCameraScript script;
    script.frame_count                     = 1;
    script.provide_synchronized_timestamps = true;
    script.sync_offset_ns                  = 7;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());
    const auto f = src.recording_queue().try_pop();
    MSCAL_CHECK_EQ(f->selected_source, LiveTimestampSource::Synchronized);
    MSCAL_CHECK_EQ(f->selected_ns, *f->t_sync_ns);
    MSCAL_CHECK_EQ(*f->t_sync_ns, *f->t_device_ns + 7);
  }

  // --- invalid payload: counted rejection, never delivered anywhere ------
  {
    FakeLiveCameraScript script;
    script.frame_count       = 3;
    script.invalid_payload_at = {1};
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());
    const LiveSourceStats stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, std::uint64_t{3});
    MSCAL_CHECK_EQ(stats.recording_accepted, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.recording_rejected_invalid, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.preview_published, std::uint64_t{2});
  }

  // --- disconnect: Error state, partial data retained, reset recovers ----
  {
    FakeLiveCameraScript script;
    script.frame_count       = 10;
    script.disconnect_at_seq = 2;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(3);  // frames 0,1 deliver; third permit hits the disconnect
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());

    // Safe stop from Error; partial recording remains drainable.
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK_EQ(src.recording_queue().pushed_count(), std::uint64_t{2});
    MSCAL_CHECK(src.close().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);

    // reset() recovers to Configured; a fresh run works.
    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Configured);
    MSCAL_CHECK(src.last_error().empty());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    src.allow(2);
    MSCAL_CHECK(src.wait_for_received(2));
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Stopped);
  }

  // --- injected open/start failures --------------------------------------
  {
    FakeLiveCameraScript script;
    script.fail_open = true;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    const auto st = src.open();
    MSCAL_CHECK_EQ(st.code(), mscal::ErrorCode::BackendUnavailable);
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK(src.reset().ok());
  }
  {
    FakeLiveCameraScript script;
    script.fail_start = true;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(small_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK_EQ(src.start().code(), mscal::ErrorCode::BackendUnavailable);
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
  }

  MSCAL_TEST_REPORT("unit_live_fake_camera");
}
