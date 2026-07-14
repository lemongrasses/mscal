// M8c: Camera recording session — workspace, filenames, finalization,
// partial/failure recovery, and detailed loss accounting.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <unistd.h>

#include "mscal/sources/live_common/live_source_manifest.hpp"
#include "mscal/sources/live_fakes/fake_live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::sources::live_fakes::FakeLiveCameraScript;
using mscal::sources::live_fakes::FakeLiveCameraSource;
using mscal::sources::live_recording::CameraRecordingConfig;
using mscal::sources::live_recording::CameraRecordingSession;
using mscal::sources::live_recording::CameraRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8c_rec_" + std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p / "camera" / "recording";
}

LiveCameraSourceConfig source_config(std::size_t queue_capacity = 64) {
  LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = "fake:0";
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

std::vector<std::string> sorted_image_names(const fs::path& images_dir) {
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto& e : fs::directory_iterator(images_dir, ec)) {
    if (e.is_regular_file(ec) && !ec) names.push_back(e.path().filename().string());
  }
  std::sort(names.begin(), names.end());
  return names;
}

}  // namespace

int main() {
  const bool can_test_permissions = ::geteuid() != 0;

  // --- normal finalized recording: layout, filenames, manifest ------------
  {
    FakeLiveCameraScript script;
    script.frame_count               = 3;
    script.first_device_timestamp_ns = 1000;
    script.frame_interval_ns         = 100;
    script.capabilities.has_device_timestamps = true;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path dir = fresh_dir();
    CameraRecordingSession rec{CameraRecordingConfig{dir}};
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Idle);
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Recording);

    // Initial manifest is the recoverable-partial marker.
    {
      const auto initial = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(initial.ok());
      MSCAL_CHECK(initial.value().status == kManifestStatusRecording);
    }

    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);

    // Deterministic filenames: seq-prefixed, selected timestamp suffix.
    const auto names = sorted_image_names(rec.images_dir());
    MSCAL_CHECK_EQ(names.size(), std::size_t{3});
    MSCAL_CHECK(names[0] == "frame_0000000000_1000.png");
    MSCAL_CHECK(names[1] == "frame_0000000001_1100.png");
    MSCAL_CHECK(names[2] == "frame_0000000002_1200.png");

    // Sidecar: header + one row per image, deterministic order.
    std::ifstream sidecar(rec.sidecar_path());
    std::string line;
    MSCAL_CHECK(std::getline(sidecar, line));
    MSCAL_CHECK(line == "filename,timestamp_ns");
    MSCAL_CHECK(std::getline(sidecar, line));
    MSCAL_CHECK(line == "frame_0000000000_1000.png,1000");
    MSCAL_CHECK(std::getline(sidecar, line));
    MSCAL_CHECK(line == "frame_0000000001_1100.png,1100");
    MSCAL_CHECK(std::getline(sidecar, line));
    MSCAL_CHECK(line == "frame_0000000002_1200.png,1200");
    MSCAL_CHECK(!std::getline(sidecar, line));

    // Final manifest: complete, counters, writer block, window.
    const auto loaded = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(loaded.ok());
    const LiveSourceManifest& m = loaded.value();
    MSCAL_CHECK(m.status == kManifestStatusComplete);
    MSCAL_CHECK(m.source_type == "camera");
    MSCAL_CHECK(m.source_id == "cam0");
    MSCAL_CHECK(m.backend_name == "fake_live_camera");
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
    MSCAL_CHECK_EQ(stats.final_image_count, std::uint64_t{3});

    // Repeated stop/finalize is an idempotent no-op with the same outcome.
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);
    // Destruction after stop is safe (scope exit).
  }

  // --- stop with zero frames: well-formed empty complete recording --------
  {
    FakeLiveCameraScript script;
    script.frame_count = 10;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());  // no permits ever granted
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusComplete);
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{0});
    MSCAL_CHECK(!m.value().recording_started_ns.has_value());
  }

  // --- queued frames pending at stop are drained, not lost ----------------
  {
    FakeLiveCameraScript script;
    script.frame_count = 5;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // No writer yet: frames pile up in the queue first.
    src.allow(5);
    MSCAL_CHECK(src.wait_for_received(5));
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);
    MSCAL_CHECK_EQ(rec.stats().final_image_count, std::uint64_t{5});
  }

  // --- output directory collision: never overwrite, structured error ------
  {
    FakeLiveCameraScript script;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path dir = fresh_dir();
    fs::create_directories(dir);
    {
      std::ofstream old(dir / "source_manifest.yaml");
      old << "schema: mscal.live_source_manifest.v1\n";
    }
    CameraRecordingSession rec{CameraRecordingConfig{dir}};
    const auto st = rec.start(src);
    MSCAL_CHECK(!st.ok());
    MSCAL_CHECK_EQ(st.code(), mscal::ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Idle);
    // The pre-existing (partial) manifest is untouched.
    std::ifstream kept(dir / "source_manifest.yaml");
    std::string first;
    MSCAL_CHECK(std::getline(kept, first));
    MSCAL_CHECK(first == "schema: mscal.live_source_manifest.v1");
    MSCAL_CHECK(src.stop().ok());
  }

  // --- disconnect mid-capture: partial, data inspectable ------------------
  {
    FakeLiveCameraScript script;
    script.frame_count       = 10;
    script.disconnect_at_seq = 2;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    src.allow(3);  // 0,1 deliver; third permit triggers the disconnect
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK_EQ(src.state(), LiveSourceState::Error);
    MSCAL_CHECK(rec.stop_and_finalize().ok());  // partial is a valid outcome
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Partial);
    // Partial guarantee: everything accepted before the disconnect is on
    // disk with matching sidecar rows and an honest manifest.
    MSCAL_CHECK_EQ(sorted_image_names(rec.images_dir()).size(),
                   std::size_t{2});
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusPartial);
    MSCAL_CHECK_EQ(m.value().writer_counters->items_written,
                   std::uint64_t{2});

    // A new session must refuse to overwrite the partial recording.
    CameraRecordingSession again{CameraRecordingConfig{rec.recording_dir()}};
    FakeLiveCameraSource src2{FakeLiveCameraScript{}};
    MSCAL_CHECK(src2.configure(source_config()).ok());
    MSCAL_CHECK(src2.open().ok());
    MSCAL_CHECK(src2.start().ok());
    MSCAL_CHECK(!again.start(src2).ok());
    MSCAL_CHECK(src2.stop().ok());
  }

  // --- queue overflow: attributed loss, written = accepted ----------------
  {
    FakeLiveCameraScript script;
    script.frame_count = 6;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config(2)).ok());  // capacity 2
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // Produce all 6 with no writer attached: 2 accepted, 4 overflow.
    src.allow(6);
    MSCAL_CHECK(src.wait_for_received(6));
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);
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

  // --- invalid payload in the queue: attributed writer rejection ----------
  {
    FakeLiveCameraScript script;
    script.frame_count = 2;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    // Handcraft a corrupt-but-encodable-format frame in the queue.
    LiveCameraFrame bad;
    bad.source_id    = "cam0";
    bad.seq          = 99;
    bad.width        = 4;
    bad.height       = 4;
    bad.pixel_format = LivePixelFormat::Gray8;
    bad.payload = std::make_shared<const std::vector<std::uint8_t>>(3);  // short
    bad.selected_ns = 5;
    MSCAL_CHECK(src.recording_queue().try_push(bad));
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    src.allow_all();
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Finalized);
    const auto stats = rec.stats();
    MSCAL_CHECK_EQ(stats.writer.invalid_payloads, std::uint64_t{1});
    MSCAL_CHECK_EQ(stats.writer.items_written, std::uint64_t{2});
    MSCAL_CHECK_EQ(stats.writer.writer_consumed, std::uint64_t{3});
  }

  // --- unencodable pixel format: structured writer failure ----------------
  {
    FakeLiveCameraScript script;
    script.frame_count  = 2;
    script.pixel_format = LivePixelFormat::Mjpeg;  // cannot safely encode
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    MSCAL_CHECK(rec.start(src).ok());
    // Give MJPEG frames a non-empty payload so the SOURCE accepts them and
    // the WRITER is the one to refuse the format.
    src.allow(1);
    MSCAL_CHECK(src.wait_for_received(1));
    const auto st = rec.stop_and_finalize();
    MSCAL_CHECK(!st.ok());
    MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Failed);
    MSCAL_CHECK(!rec.last_error().empty());
    const auto m = load_live_source_manifest(rec.manifest_path());
    MSCAL_CHECK(m.ok());
    MSCAL_CHECK(m.value().status == kManifestStatusFailed);
    MSCAL_CHECK_EQ(m.value().writer_counters->encode_failures,
                   std::uint64_t{1});
    // Idempotent repeated finalize reports the same failure.
    MSCAL_CHECK(!rec.stop_and_finalize().ok());
  }

  if (can_test_permissions) {
    // --- image writer failure: read-only images directory -----------------
    {
      FakeLiveCameraScript script;
      script.frame_count = 3;
      FakeLiveCameraSource src{script};
      MSCAL_CHECK(src.configure(source_config()).ok());
      MSCAL_CHECK(src.open().ok());
      MSCAL_CHECK(src.start().ok());
      CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
      MSCAL_CHECK(rec.start(src).ok());
      fs::permissions(rec.images_dir(), fs::perms::owner_read |
                                            fs::perms::owner_exec,
                      fs::perm_options::replace);
      src.allow(1);
      MSCAL_CHECK(src.wait_for_received(1));
      const auto st = rec.stop_and_finalize();
      MSCAL_CHECK(!st.ok());
      MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Failed);
      MSCAL_CHECK_EQ(rec.stats().writer.encode_failures, std::uint64_t{1});
      const auto m = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(m.ok());
      MSCAL_CHECK(m.value().status == kManifestStatusFailed);
      fs::permissions(rec.images_dir(), fs::perms::owner_all,
                      fs::perm_options::replace);
    }

    // --- sidecar write failure: read-only sidecar file ---------------------
    {
      FakeLiveCameraScript script;
      script.frame_count = 3;
      FakeLiveCameraSource src{script};
      MSCAL_CHECK(src.configure(source_config()).ok());
      MSCAL_CHECK(src.open().ok());
      MSCAL_CHECK(src.start().ok());
      CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
      MSCAL_CHECK(rec.start(src).ok());
      fs::permissions(rec.sidecar_path(), fs::perms::owner_read,
                      fs::perm_options::replace);
      src.allow(1);
      MSCAL_CHECK(src.wait_for_received(1));
      const auto st = rec.stop_and_finalize();
      MSCAL_CHECK(!st.ok());
      MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Failed);
      MSCAL_CHECK_EQ(rec.stats().writer.sidecar_failures, std::uint64_t{1});
      // The orphan image was removed: images and rows still agree (0 rows
      // beyond header, 0 images).
      MSCAL_CHECK_EQ(sorted_image_names(rec.images_dir()).size(),
                     std::size_t{0});
      fs::permissions(rec.sidecar_path(), fs::perms::owner_all,
                      fs::perm_options::replace);
    }

    // --- interrupted finalization: manifest never claims success ----------
    {
      FakeLiveCameraScript script;
      script.frame_count = 2;
      FakeLiveCameraSource src{script};
      MSCAL_CHECK(src.configure(source_config()).ok());
      MSCAL_CHECK(src.open().ok());
      MSCAL_CHECK(src.start().ok());
      CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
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
      MSCAL_CHECK_EQ(rec.state(), CameraRecordingState::Failed);
      fs::permissions(rec.recording_dir(), fs::perms::owner_all,
                      fs::perm_options::replace);
      const auto m = load_live_source_manifest(rec.manifest_path());
      MSCAL_CHECK(m.ok());
      MSCAL_CHECK(m.value().status == kManifestStatusRecording);  // honest
    }
  }

  // --- stop_and_finalize before start is a structured error ---------------
  {
    CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
    const auto st = rec.stop_and_finalize();
    MSCAL_CHECK(!st.ok());
    MSCAL_CHECK_EQ(st.code(), mscal::ErrorCode::InvalidArgument);
  }

  // --- destruction while recording finalizes deterministically ------------
  {
    FakeLiveCameraScript script;
    script.frame_count = 4;
    FakeLiveCameraSource src{script};
    MSCAL_CHECK(src.configure(source_config()).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    fs::path dir;
    {
      CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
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

  MSCAL_TEST_REPORT("unit_live_camera_recording");
}
