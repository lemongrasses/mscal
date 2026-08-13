// M8h: guided Basler/pylon Live Camera capture controller -- pure-logic
// coverage (no ImGui). Drives camera_basler_pylon_live_capture_* through the
// bounded autorun sequence the GUI's screenshot/smoke flows use, against
// pylon's camera EMULATOR transport (PYLON_CAMEMU, set in the test
// environment by CMake). No physical Basler camera is used or required.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>

#include <unistd.h>

#include "workbench/camera_basler_pylon_live_capture.hpp"

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8h_gui_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

}  // namespace

int main() {
  MSCAL_CHECK(basler_pylon_live_capture_available());

  // --- full deterministic capture to Finalized (emulator) ---------------
  {
    const fs::path dir     = fresh_dir("normal");
    const fs::path rec_dir = dir / "camera" / "recording";

    MSCAL_CHECK(camera_basler_pylon_live_capture_autorun(rec_dir.string(),
                                                         "camemu://0", 5));
    const auto snap = camera_basler_pylon_live_capture_snapshot();
    MSCAL_CHECK(snap.configured);
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK(snap.frames_written >= 1);
    MSCAL_CHECK(snap.last_error.empty());
    MSCAL_CHECK(!snap.recording_dir.empty());
    MSCAL_CHECK(fs::exists(fs::path(snap.manifest_path)));
    MSCAL_CHECK(!snap.device_description.empty());
    // Emulator exposes no PTP; timestamp source is host.
    MSCAL_CHECK(!snap.has_ptp);
    MSCAL_CHECK(snap.timestamp_source == "host");

    // Idempotent stop.
    MSCAL_CHECK(camera_basler_pylon_live_capture_stop_recording());

    // Directory collision: a fresh configure/open/start at the same dir must
    // refuse to overwrite.
    camera_basler_pylon_live_capture_configure("camemu://0");
    MSCAL_CHECK(camera_basler_pylon_live_capture_open());
    MSCAL_CHECK(!camera_basler_pylon_live_capture_start_recording(
        rec_dir.string()));

    camera_basler_pylon_live_capture_reset();
    MSCAL_CHECK(!camera_basler_pylon_live_capture_snapshot().configured);
  }

  // --- invalid device: open() fails structurally, never crashes ----------
  {
    camera_basler_pylon_live_capture_configure("9999");
    MSCAL_CHECK(!camera_basler_pylon_live_capture_open());
    const auto snap = camera_basler_pylon_live_capture_snapshot();
    MSCAL_CHECK(snap.source_state == "error");
    MSCAL_CHECK(!snap.last_error.empty());
    camera_basler_pylon_live_capture_reset();
  }

  MSCAL_TEST_REPORT("unit_camera_basler_pylon_live_capture");
}
