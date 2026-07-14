// M8d: IMU recording session — workspace, canonical CSV, finalization,
// partial/failure recovery, and detailed loss accounting.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <unistd.h>

#include "mscal/sources/live_common/live_source_manifest.hpp"
#include "mscal/sources/live_fakes/fake_live_imu_source.hpp"
#include "mscal/sources/live_recording/imu_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::sources::live_fakes::FakeLiveImuScript;
using mscal::sources::live_fakes::FakeLiveImuSource;
using mscal::sources::live_recording::ImuRecordingConfig;
using mscal::sources::live_recording::ImuRecordingSession;
using mscal::sources::live_recording::ImuRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8d_rec_" + std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p / "imu" / "recording";
}

LiveImuSourceConfig source_config(std::size_t queue_capacity = 64) {
  LiveImuSourceConfig cfg;
  cfg.sensor_id                = "imu0";
  cfg.device                   = "fake:0";
  cfg.sample_rate_hz           = 200.0;
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

std::vector<std::string> csv_lines(const fs::path& csv) {
  std::ifstream in(csv);
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(in, line)) lines.push_back(line);
  return lines;
}

}  // namespace

int main() {
  const bool can_test_permissions = ::geteuid() != 0;

  // --- normal finalized recording: layout, csv rows, manifest -------------
  {
    FakeLiveImuScript script;
    script.sample_count               = 3;
    script.first_device_timestamp_ns  = 1000;
    script.sample_interval_ns         = 100;
    script.capabilities.has_device_timestamps = true;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path dir = fresh_dir();
    ImuRecordingSession rec{ImuRecordingConfig{dir}};
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Idle);
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Recording);

    // Initial manifest is the recoverable-partial marker.
    {
      const auto initial = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(initial.ok());
      MSCAL_CHECK(initial.value().status == kManifestStatusRecording);
    }

    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);

    // Deterministic canonical CSV: header + one row per sample.
    const auto lines = csv_lines(rec.csv_path());
    MSCAL_CHECK_EQ(lines.size(), std::size_t{4});
    MSCAL_CHECK(lines[0] == "timestamp_ns,wx,wy,wz,ax,ay,az,"
                            "device_timestamp_ns");
    MSCAL_CHECK(lines[1] ==
                "1000,0.001,-0.002,0.0030000000000000001,"
                "0.050000000000000003,-0.050000000000000003,"
                "9.8100000000000005,1000");
    MSCAL_CHECK(lines[2] ==
                "1100,0.001,-0.002,0.0030000000000000001,"
                "0.050000000000000003,-0.050000000000000003,"
                "9.8100000000000005,1100");
    MSCAL_CHECK(lines[3] ==
                "1200,0.001,-0.002,0.0030000000000000001,"
                "0.050000000000000003,-0.050000000000000003,"
                "9.8100000000000005,1200");

    // Final manifest: complete, counters, writer block, window.
    const auto loaded = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(loaded.ok());
    const LiveSourceManifest& m = loaded.value();
    MSCAL_CHECK(m.status == kManifestStatusComplete);
    MSCAL_CHECK(m.source_type == "imu");
    MSCAL_CHECK(m.source_id == "imu0");
    MSCAL_CHECK(m.backend_name == "fake_live_imu");
    MSCAL_CHECK(m.timestamp_policy == "device");
    MSCAL_CHECK_EQ(m.counters.received_from_backend, std::uint64_t{3});
    MSCAL_CHECK_EQ(m.counters.recording_accepted, std::uint64_t{3});
    MSCAL_CHECK(m.writer_counters.has_value());
    MSCAL_CHECK_EQ(m.writer_counters->writer_consumed, std::uint64_t{3});
    MSCAL_CHECK_EQ(m.writer_counters->items_written, std::uint64_t{3});
    MSCAL_CHECK_EQ(m.writer_counters->encode_failures, std::uint64_t{0});
    MSCAL_CHECK(m.recording_started_ns == std::int64_t{1000});
    MSCAL_CHECK(m.recording_ended_ns == std::int64_t{1200});

    const auto stats = rec.stats();
    MSCAL_CHECK_EQ(stats.final_row_count, std::uint64_t{3});

    // Repeated stop/finalize is an idempotent no-op with the same outcome.
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);
    // Destruction after stop is safe (scope exit).
  }

  // --- stop with zero samples: well-formed empty complete recording -------
  {
    FakeLiveImuScript script;
    script.sample_count = 10;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());  // no permits ever granted
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusComplete);
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{0});
    MSCAL_CHECK(!m.value().recording_started_ns.has_value());
    MSCAL_CHECK_EQ(csv_lines(rec.csv_path()).size(), std::size_t{1});
  }

  // --- queued samples pending at stop are drained, not lost ---------------
  {
    FakeLiveImuScript script;
    script.sample_count = 5;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // No writer yet: samples pile up in the queue first.
    src.allow(5);
    MSCAL_CHECK(src.wait_for_received(5));
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);
    MSCAL_CHECK_EQ(rec.stats().final_row_count, std::uint64_t{5});
  }

  // --- output directory collision: never overwrite, structured error ------
  {
    FakeLiveImuScript script;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path dir = fresh_dir();
    fs::create_directories(dir);
    {
      std::ofstream old(dir / "source_manifest.yaml");
      old << "schema: mscal.live_source_manifest.v1\n";
    }
    ImuRecordingSession rec{ImuRecordingConfig{dir}};
    const auto st = rec.start(src);
    MSCAL_CHECK(!st.ok());
    MSCAL_CHECK_EQ(st.code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Idle);
    // The pre-existing (partial) manifest is untouched.
    std::ifstream kept(dir / "source_manifest.yaml");
    std::string first;
    MSCAL_CHECK(std::getline(kept, first));
    MSCAL_CHECK(first == "schema: mscal.live_source_manifest.v1");
    MSCAL_CHECK(src.stop().ok());
  }

  // --- disconnect mid-capture: partial, data inspectable -------------------
  {
    FakeLiveImuScript script;
    script.sample_count       = 10;
    script.disconnect_at_seq  = 2;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    src.allow(3);  // 0,1 deliver; third permit triggers the disconnect
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK(rec.stop_and_finalize().ok());  // partial is a valid outcome
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Partial);
    // Partial guarantee: everything accepted before the disconnect is on
    // disk with an honest, parseable manifest.
    MSCAL_CHECK_EQ(csv_lines(rec.csv_path()).size(), std::size_t{3});
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusPartial);
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{2});

    // A new session must refuse to overwrite the partial recording.
    ImuRecordingSession again{ImuRecordingConfig{rec.recording_dir()}};
    FakeLiveImuSource src2{FakeLiveImuScript{}};
    MSCAL_CHECK(src2.configure(source_config()).ok());
    MSCAL_CHECK(src2.open().ok());
    MSCAL_CHECK(src2.start().ok());
    MSCAL_CHECK(!again.start(src2).ok());
    MSCAL_CHECK(src2.stop().ok());
  }

  // --- queue overflow: attributed loss, written = accepted -----------------
  {
    FakeLiveImuScript script;
    script.sample_count = 6;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config(2)).ok());  // capacity 2
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // Produce all 6 with no writer attached: 2 accepted, 4 overflow.
    src.allow(6);
    MSCAL_CHECK(src.wait_for_received(6));
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK_EQ(m.value().counters.received_from_backend,
                   std::uint64_t{6});
    MSCAL_CHECK_EQ(m.value().counters.recording_accepted, std::uint64_t{2});
    MSCAL_CHECK_EQ(m.value().counters.recording_rejected_overflow,
                   std::uint64_t{4});
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{2});
    // Preview stayed independent of the recording overflow.
    MSCAL_CHECK_EQ(m.value().counters.preview_published, std::uint64_t{6});
    MSCAL_CHECK_EQ(src.preview_slot().take()->seq, std::uint64_t{5});
  }

  // --- invalid (non-finite) sample hand-pushed into the queue --------------
  {
    FakeLiveImuScript script;
    script.sample_count = 2;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // Handcraft a non-finite sample directly in the queue (the fake source
    // itself never delivers non-finite values past its own check).
    LiveImuSample bad;
    bad.source_id     = "imu0";
    bad.seq           = 99;
    bad.gyro_x_rad_s  = std::numeric_limits<double>::quiet_NaN();
    bad.selected_ns   = 5;
    MSCAL_CHECK(src.recording_queue().try_push(bad));
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Finalized);
    const auto stats = rec.stats();
    MSCAL_CHECK_EQ(stats.writer.invalid_payloads, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.writer.items_written, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.writer.writer_consumed, std::uint64_t{3});
  }

  if (can_test_permissions) {
    // --- csv write failure: read-only csv file -----------------------------
    {
      FakeLiveImuScript script;
      script.sample_count = 3;
      FakeLiveImuSource src{script};
      MSCAL_CHECK(src.configure(source_config()).ok());
      MSCAL_CHECK(src.open().ok());
      MSCAL_CHECK(src.start().ok());
      ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
      MSCAL_CHECK(rec.start(src).ok());
      fs::permissions(rec.csv_path(), fs::perms::owner_read,
                      fs::perm_options::replace);
      src.allow(1);
      MSCAL_CHECK(src.wait_for_received(1));
      const auto st = rec.stop_and_finalize();
      MSCAL_CHECK(!st.ok());
      MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Failed);
      MSCAL_CHECK_EQ(rec.stats().writer.sidecar_failures, std::uint64_t{1});
      const auto m = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(m.ok());
      MSCAL_CHECK(m.value().status == kManifestStatusFailed);
      // Idempotent repeated finalize reports the same failure.
      MSCAL_CHECK(!rec.stop_and_finalize().ok());
      fs::permissions(rec.csv_path(), fs::perms::owner_all,
                      fs::perm_options::replace);
    }

    // --- interrupted finalization: manifest never claims success ----------
    {
      FakeLiveImuScript script;
      script.sample_count = 2;
      FakeLiveImuSource src{script};
      MSCAL_CHECK(src.configure(source_config()).ok());
      MSCAL_CHECK(src.open().ok());
      MSCAL_CHECK(src.start().ok());
      ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
      MSCAL_CHECK(rec.start(src).ok());
      src.allow_all();
      MSCAL_CHECK(src.wait_for_production_end());
      // Make the recording dir unwritable: the final manifest tmp+rename
      // must fail while the old manifest survives.
      fs::permissions(rec.recording_dir(), fs::perms::owner_read |
                                               fs::perms::owner_exec,
                      fs::perm_options::replace);
      const auto st = rec.stop_and_finalize();
      MSCAL_CHECK(!st.ok());
      MSCAL_CHECK_EQ(rec.state(), ImuRecordingState::Failed);
      fs::permissions(rec.recording_dir(), fs::perms::owner_all,
                      fs::perm_options::replace);
      const auto m = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(m.ok());
      MSCAL_CHECK(m.value().status == kManifestStatusRecording);  // honest
    }
  }

  // --- stop_and_finalize before start is a structured error ----------------
  {
    ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
    const auto st = rec.stop_and_finalize();
    MSCAL_CHECK(!st.ok());
    MSCAL_CHECK_EQ(st.code(), mscal::ErrorCode::InvalidArgument);
  }

  // --- destruction while recording finalizes deterministically ------------
  {
    FakeLiveImuScript script;
    script.sample_count = 4;
    FakeLiveImuSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    fs::path dir;
    {
      ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
      MSCAL_CHECK(rec.start(src).ok());
      src.allow(2);
      MSCAL_CHECK(src.wait_for_received(2));
      dir = rec.recording_dir();
      // Destructor runs here while state is Recording.
    }
    const auto m =
        load_live_source_manifest(dir / "source_manifest.yaml");
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusComplete);
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{2});
  }

  MSCAL_TEST_REPORT("unit_live_imu_recording");
}
