// M8e: guided Live Camera capture controller — pure-logic coverage (no
// ImGui). Drives camera_live_capture_* through the deterministic fake
// profiles via the same bounded autorun sequence the GUI's screenshot/
// smoke flows use, so tests never sleep or race a background thread.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>

#include <unistd.h>

#include "workbench/camera_live_capture.hpp"

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8e_cam_" + std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p;
}

}  // namespace

int main() {
  MSCAL_CHECK(camera_live_capture_available());

  // --- profile name round-trip ---------------------------------------------
  MSCAL_CHECK(std::string{live_fake_profile_name(LiveFakeProfile::Normal)} ==
             "normal");
  MSCAL_CHECK(parse_live_fake_profile("disconnect") ==
             LiveFakeProfile::Disconnect);
  MSCAL_CHECK(parse_live_fake_profile("overflow") == LiveFakeProfile::Overflow);
  MSCAL_CHECK(parse_live_fake_profile("bogus") == LiveFakeProfile::Normal);

  // --- normal profile: full deterministic capture to Finalized -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(camera_live_capture_autorun(dir.string(), LiveFakeProfile::Normal));
    const auto snap = camera_live_capture_snapshot();
    MSCAL_CHECK(snap.configured);
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK_EQ(snap.frames_written, std::uint64_t{12});
    MSCAL_CHECK_EQ(snap.recording_accepted, std::uint64_t{12});
    MSCAL_CHECK_EQ(snap.recording_rejected_overflow, std::uint64_t{0});
    MSCAL_CHECK(snap.last_error.empty());
    MSCAL_CHECK(!snap.recording_dir.empty());
    MSCAL_CHECK(fs::exists(fs::path(snap.manifest_path)));

    // Idempotent stop: calling stop again reports the same outcome.
    MSCAL_CHECK(camera_live_capture_stop_recording());
    const auto snap2 = camera_live_capture_snapshot();
    MSCAL_CHECK_EQ(snap2.frames_written, std::uint64_t{12});

    // Directory collision: a fresh configure/open/start at the same
    // directory must refuse to overwrite.
    camera_live_capture_configure("fake:0", LiveFakeProfile::Normal);
    MSCAL_CHECK(camera_live_capture_open());
    MSCAL_CHECK(!camera_live_capture_start_recording(dir.string()));

    camera_live_capture_reset();
    MSCAL_CHECK(!camera_live_capture_snapshot().configured);
  }

  // --- disconnect profile: partial recording, never handed off -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(
        camera_live_capture_autorun(dir.string(), LiveFakeProfile::Disconnect));
    const auto snap = camera_live_capture_snapshot();
    MSCAL_CHECK(snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK_EQ(snap.frames_written, std::uint64_t{6});  // 12 / 2
    camera_live_capture_reset();
  }

  // --- overflow profile: recording loss independent of preview -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(
        camera_live_capture_autorun(dir.string(), LiveFakeProfile::Overflow));
    const auto snap = camera_live_capture_snapshot();
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK_EQ(snap.received_from_backend, std::uint64_t{12});
    MSCAL_CHECK(snap.recording_rejected_overflow > 0);
    MSCAL_CHECK(snap.frames_written < snap.received_from_backend);
    // Preview stayed independent: every produced frame was still published.
    MSCAL_CHECK_EQ(snap.preview_published, std::uint64_t{12});
    camera_live_capture_reset();
  }

  MSCAL_TEST_REPORT("unit_camera_live_capture");
}
