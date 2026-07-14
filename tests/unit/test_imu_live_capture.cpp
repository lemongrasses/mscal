// M8e: guided Live IMU capture controller — pure-logic coverage (no
// ImGui). Mirrors test_camera_live_capture.cpp exactly.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>

#include <unistd.h>

#include "workbench/imu_live_capture.hpp"

namespace fs = std::filesystem;
using namespace mscal::gui::workbench;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8e_imu_" + std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p;
}

}  // namespace

int main() {
  MSCAL_CHECK(imu_live_capture_available());

  // --- normal profile: full deterministic capture to Finalized -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(imu_live_capture_autorun(dir.string(), LiveFakeProfile::Normal));
    const auto snap = imu_live_capture_snapshot();
    MSCAL_CHECK(snap.configured);
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK(!snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_failed);
    MSCAL_CHECK_EQ(snap.rows_written, std::uint64_t{64});
    MSCAL_CHECK_EQ(snap.recording_accepted, std::uint64_t{64});
    MSCAL_CHECK_EQ(snap.recording_rejected_overflow, std::uint64_t{0});
    MSCAL_CHECK(snap.last_error.empty());
    MSCAL_CHECK(fs::exists(fs::path(snap.manifest_path)));

    MSCAL_CHECK(imu_live_capture_stop_recording());
    MSCAL_CHECK_EQ(imu_live_capture_snapshot().rows_written, std::uint64_t{64});

    // Directory collision: refuse to overwrite.
    imu_live_capture_configure("fake:0", LiveFakeProfile::Normal);
    MSCAL_CHECK(imu_live_capture_open());
    MSCAL_CHECK(!imu_live_capture_start_recording(dir.string()));

    imu_live_capture_reset();
    MSCAL_CHECK(!imu_live_capture_snapshot().configured);
  }

  // --- disconnect profile: partial recording, never handed off -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(
        imu_live_capture_autorun(dir.string(), LiveFakeProfile::Disconnect));
    const auto snap = imu_live_capture_snapshot();
    MSCAL_CHECK(snap.finalized_partial);
    MSCAL_CHECK(!snap.finalized_complete);
    MSCAL_CHECK_EQ(snap.rows_written, std::uint64_t{32});  // 64 / 2
    imu_live_capture_reset();
  }

  // --- overflow profile: recording loss independent of preview -------------
  {
    const fs::path dir = fresh_dir();
    MSCAL_CHECK(
        imu_live_capture_autorun(dir.string(), LiveFakeProfile::Overflow));
    const auto snap = imu_live_capture_snapshot();
    MSCAL_CHECK(snap.finalized_complete);
    MSCAL_CHECK_EQ(snap.received_from_backend, std::uint64_t{64});
    MSCAL_CHECK(snap.recording_rejected_overflow > 0);
    MSCAL_CHECK(snap.rows_written < snap.received_from_backend);
    MSCAL_CHECK_EQ(snap.preview_published, std::uint64_t{64});
    imu_live_capture_reset();
  }

  MSCAL_TEST_REPORT("unit_imu_live_capture");
}
