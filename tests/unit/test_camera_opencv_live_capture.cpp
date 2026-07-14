// M8f: guided OpenCV Live Camera capture controller — pure-logic coverage
// (no ImGui). Drives camera_opencv_live_capture_* through the bounded
// autorun sequence the GUI's screenshot/smoke flows use, against a tiny
// deterministic image-sequence built from the EXISTING aprilgrid_synthetic
// fixture PNGs (tests/fixtures/images/aprilgrid_synthetic) copied into a
// temp dir under the numeric pattern OpenCV's CAP_IMAGES backend requires
// -- no new binary fixture is added, and no ffmpeg/gstreamer dependency is
// exercised.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <unistd.h>

#include "workbench/camera_opencv_live_capture.hpp"

#ifndef MSCAL_TEST_FIXTURE_ROOT
#error "MSCAL_TEST_FIXTURE_ROOT must be defined"
#endif

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8f_gui_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

// Copies the repository's existing aprilgrid_synthetic fixture PNGs into
// `dir` renamed frame_0.png.. so cv::VideoCapture can open them as a
// deterministic image-sequence via CAP_IMAGES. Returns the pattern path.
std::string image_sequence_from_fixtures(const fs::path& dir) {
  static const char* const kNames[] = {
      "aprilgrid_3x3.png",
      "aprilgrid_3x3_rot90.png",
      "aprilgrid_3x3_rot180.png",
      "aprilgrid_3x3_rot270.png",
  };
  const fs::path fixture_dir =
      fs::path(MSCAL_TEST_FIXTURE_ROOT) / "images" / "aprilgrid_synthetic";
  fs::create_directories(dir);
  int i = 0;
  for (const char* name : kNames) {
    std::error_code ec;
    fs::copy_file(fixture_dir / name,
                 dir / ("frame_" + std::to_string(i) + ".png"), ec);
    MSCAL_CHECK(!ec);
    ++i;
  }
  return (dir / "frame_%d.png").string();
}

}  // namespace

int main() {
  MSCAL_CHECK(opencv_live_capture_available());

  // --- full deterministic capture to Finalized, then image-folder handoff
  //     is exercised by the GUI panel itself (camera_data_source_panel.cpp);
  //     this test covers the controller in isolation. ---------------------
  {
    const fs::path dir    = fresh_dir("normal");
    const std::string src = image_sequence_from_fixtures(dir / "src");
    const fs::path rec_dir = dir / "camera" / "recording";

    MSCAL_CHECK(camera_opencv_live_capture_autorun(rec_dir.string(), src));
    const auto snap = camera_opencv_live_capture_snapshot();
    MSCAL_CHECK(snap.configured);
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK_EQ(snap.frames_written, std::uint64_t{4});
    MSCAL_CHECK_EQ(snap.recording_accepted, std::uint64_t{4});
    MSCAL_CHECK_EQ(snap.recording_rejected_overflow, std::uint64_t{0});
    MSCAL_CHECK(snap.last_error.empty());
    MSCAL_CHECK(!snap.recording_dir.empty());
    MSCAL_CHECK(fs::exists(fs::path(snap.manifest_path)));

    // Idempotent stop: calling stop again reports the same outcome.
    MSCAL_CHECK(camera_opencv_live_capture_stop_recording());
    const auto snap2 = camera_opencv_live_capture_snapshot();
    MSCAL_CHECK_EQ(snap2.frames_written, std::uint64_t{4});

    // Directory collision: a fresh configure/open/start at the same
    // directory must refuse to overwrite.
    camera_opencv_live_capture_configure(src);
    MSCAL_CHECK(camera_opencv_live_capture_open());
    MSCAL_CHECK(!camera_opencv_live_capture_start_recording(rec_dir.string()));

    camera_opencv_live_capture_reset();
    MSCAL_CHECK(!camera_opencv_live_capture_snapshot().configured);
  }

  // --- invalid source: open() fails structurally, never crashes ----------
  {
    const fs::path dir = fresh_dir("invalid");
    const std::string bogus =
        (dir / "does_not_exist_%d.png").string();
    camera_opencv_live_capture_configure(bogus);
    MSCAL_CHECK(!camera_opencv_live_capture_open());
    const auto snap = camera_opencv_live_capture_snapshot();
    MSCAL_CHECK(snap.source_state == "error");
    MSCAL_CHECK(!snap.last_error.empty());
    camera_opencv_live_capture_reset();
  }

  MSCAL_TEST_REPORT("unit_camera_opencv_live_capture");
}
