// imu_live_capture.hpp — guided Live IMU capture (M8e).
//
// Mirrors camera_live_capture.hpp for the six-axis IMU: owns a
// FakeLiveImuSource + ImuRecordingSession behind non-blocking Configure/
// Open/Start Recording/Stop Recording/Reset commands. No Allan calculation
// or calibration logic runs here — the recorded imu.csv is handed to the
// existing CSV guided workflow unchanged. Only the M8b deterministic fake
// is used, honestly labeled as a test source.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "workbench/camera_live_capture.hpp"  // LiveFakeProfile, shared profile enum

namespace mscal::gui::workbench {

// True when this build links the deterministic fake IMU backend
// (mscal::capability::kLiveImuFakes).
bool imu_live_capture_available();

struct LiveImuCaptureSnapshot {
  bool        configured{false};
  std::string source_state;     // LiveSourceState name
  std::string recording_state;  // ImuRecordingState name
  std::string last_error;

  std::uint64_t received_from_backend{0};
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};
  std::uint64_t recording_rejected_invalid{0};
  std::uint64_t rows_written{0};
  std::uint64_t sequence_gaps{0};
  std::uint64_t backend_reported_drops{0};
  std::uint64_t timestamp_repeated{0};
  std::uint64_t timestamp_regressed{0};
  std::uint64_t timestamp_repaired{0};
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};

  bool   has_preview{false};
  std::uint64_t preview_seq{0};
  double gyro_x{0.0}, gyro_y{0.0}, gyro_z{0.0};
  double accel_x{0.0}, accel_y{0.0}, accel_z{0.0};

  double effective_sample_rate_hz{0.0};
  double duration_s{0.0};

  std::string recording_dir;
  std::string csv_path;
  std::string manifest_path;

  bool finalized_complete{false};
  bool finalized_partial{false};
  bool finalized_failed{false};
};

void imu_live_capture_configure(const std::string& device,
                                LiveFakeProfile profile);
bool imu_live_capture_open();
bool imu_live_capture_start_recording(const std::string& recording_dir);
bool imu_live_capture_stop_recording();
void imu_live_capture_reset();

LiveImuCaptureSnapshot imu_live_capture_snapshot();

// Deterministic autorun for --live-capture-autorun screenshot/inspection
// flows; see camera_live_capture_autorun for the identical rationale.
bool imu_live_capture_autorun(const std::string& recording_dir,
                              LiveFakeProfile profile);

// Draws the Live IMU lifecycle/monitoring section. Returns true the frame
// a Finalized (complete) recording becomes available.
bool draw_imu_live_capture_section(const std::string& session_name);

struct LiveImuSmokeResult {
  bool          ok{false};
  std::string   manifest_status;
  std::uint64_t rows_written{0};
  std::string   error;
};
LiveImuSmokeResult smoke_run_live_imu_record(
    const std::string& recording_dir, LiveFakeProfile profile,
    std::uint64_t sample_count = 64);

}  // namespace mscal::gui::workbench
