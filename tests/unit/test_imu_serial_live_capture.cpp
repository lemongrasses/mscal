// M8g: guided Serial Live IMU capture controller — pure-logic coverage (no
// ImGui). Drives imu_serial_live_capture_* through the bounded autorun
// sequence the GUI's screenshot/smoke flows use, against a deterministic
// newline-delimited CSV fixture file written at test runtime -- the same
// wire grammar a real serial device would send, no real hardware, no new
// binary fixture.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include "workbench/imu_serial_live_capture.hpp"

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8g_gui_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

std::string write_fixture(const fs::path& dir, int count) {
  fs::create_directories(dir);
  const fs::path path = dir / "imu.csv";
  std::ofstream out{path};
  out << "timestamp_ns,wx,wy,wz,ax,ay,az\n";
  for (int i = 0; i < count; ++i) {
    const std::int64_t t = 1'000'000'000 + static_cast<std::int64_t>(i) * 5'000'000;
    out << t << ",0.0" << i << ",-0.02,0.03,0.1,-0.1,9.81\n";
  }
  return path.string();
}

}  // namespace

int main() {
  MSCAL_CHECK(imu_serial_live_capture_available());

  // --- full deterministic capture to Finalized ----------------------------
  {
    const fs::path dir    = fresh_dir("normal");
    const std::string src = write_fixture(dir / "src", 4);
    const fs::path rec_dir = dir / "imu" / "recording";

    MSCAL_CHECK(imu_serial_live_capture_autorun(rec_dir.string(), src));
    const auto snap = imu_serial_live_capture_snapshot();
    MSCAL_CHECK(snap.configured);
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK_EQ(snap.rows_written, std::uint64_t{4});
    MSCAL_CHECK_EQ(snap.recording_accepted, std::uint64_t{4});
    MSCAL_CHECK_EQ(snap.recording_rejected_overflow, std::uint64_t{0});
    MSCAL_CHECK(snap.last_error.empty());
    MSCAL_CHECK(!snap.recording_dir.empty());
    MSCAL_CHECK(fs::exists(fs::path(snap.manifest_path)));

    // Idempotent stop: calling stop again reports the same outcome.
    MSCAL_CHECK(imu_serial_live_capture_stop_recording());
    const auto snap2 = imu_serial_live_capture_snapshot();
    MSCAL_CHECK_EQ(snap2.rows_written, std::uint64_t{4});

    // Directory collision: a fresh configure/open/start at the same
    // directory must refuse to overwrite.
    imu_serial_live_capture_configure(src);
    MSCAL_CHECK(imu_serial_live_capture_open());
    MSCAL_CHECK(!imu_serial_live_capture_start_recording(rec_dir.string()));

    imu_serial_live_capture_reset();
    MSCAL_CHECK(!imu_serial_live_capture_snapshot().configured);
  }

  // --- invalid source: open() fails structurally, never crashes ----------
  {
    const fs::path dir = fresh_dir("invalid");
    const std::string bogus = (dir / "does_not_exist.csv").string();
    imu_serial_live_capture_configure(bogus);
    MSCAL_CHECK(!imu_serial_live_capture_open());
    const auto snap = imu_serial_live_capture_snapshot();
    MSCAL_CHECK(snap.source_state == "error");
    MSCAL_CHECK(!snap.last_error.empty());
    imu_serial_live_capture_reset();
  }

  MSCAL_TEST_REPORT("unit_imu_serial_live_capture");
}
