// imu_serial_live_capture.hpp — guided Live IMU capture using the POSIX
// serial (UART) backend (M8g).
//
// Sibling of imu_live_capture.hpp (the M8e fake) and
// camera_opencv_live_capture.hpp (the M8f real Camera backend precedent):
// same non-blocking Configure/Open/Start Recording/Stop Recording/Reset
// lifecycle and the same M8d ImuRecordingSession + CSV handoff, but backed
// by mscal::sources::live_serial_imu::SerialLiveImuSource -- a serial (UART)
// backend that speaks the existing canonical CSV grammar over a
// line-oriented byte stream (device path), or a deterministic fixture file
// for tests. When the build omits MSCAL_WITH_SERIAL_IMU_BACKEND, every
// function below is a safe stub and imu_serial_live_capture_available()
// returns false -- the GUI shows the option disabled with an explanatory
// tooltip, exactly like MSCAL_WITH_NATIVE_FILE_DIALOGS and the M8f OpenCV
// Camera panel.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace mscal::gui::workbench {

// True when this build links the serial (UART) live IMU backend
// (mscal::capability::kLiveImuSerial). Independent of whether a real
// serial device is actually attached -- opening a bad path still fails
// structurally at Open time, exactly like the fake's illegal-transition
// errors.
bool imu_serial_live_capture_available();

struct ImuSerialLiveCaptureSnapshot {
  bool        configured{false};
  std::string source_state;     // LiveSourceState name
  std::string recording_state;  // ImuRecordingState name
  std::string last_error;

  std::uint64_t received_from_backend{0};
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};
  std::uint64_t recording_rejected_invalid{0};
  std::uint64_t rows_written{0};
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};
  std::uint64_t timestamp_repeated{0};
  std::uint64_t timestamp_regressed{0};
  std::uint64_t timestamp_repaired{0};

  bool   has_preview{false};
  std::uint64_t preview_seq{0};
  double gyro_x{0.0}, gyro_y{0.0}, gyro_z{0.0};
  double accel_x{0.0}, accel_y{0.0}, accel_z{0.0};

  double duration_s{0.0};

  std::string recording_dir;
  std::string csv_path;
  std::string manifest_path;

  bool finalized_complete{false};
  bool finalized_partial{false};
  bool finalized_failed{false};
};

// Non-blocking commands (safe to call every frame; each is a no-op /
// structured-error return when illegal in the current state). `device` is
// a serial port path ("/dev/ttyACM0", optionally "@<baud>") or, for
// hardware-free tests, a deterministic newline-delimited CSV fixture path.
void imu_serial_live_capture_configure(const std::string& device);
bool imu_serial_live_capture_open();
bool imu_serial_live_capture_start_recording(const std::string& recording_dir);
// Idempotent: stops the source, drains and joins the writer, and atomically
// finalizes the manifest. Bounded by the recording queue depth and, for a
// real device, by the backend's 0.5 s VTIME read timeout -- not the full
// M8a 5 s stop timeout, but a tighter bound than M8f's OpenCV backend
// achieves (see the architecture doc's M8g section).
bool imu_serial_live_capture_stop_recording();
void imu_serial_live_capture_reset();

ImuSerialLiveCaptureSnapshot imu_serial_live_capture_snapshot();

// Deterministic autorun for --live-capture-autorun screenshot/inspection
// flows: drives a full configure/open/start/wait/stop cycle against the
// same shared panel state draw_imu_serial_live_capture_section() reads.
// Bounded by wait_for_production_end()'s timeout, effectively immediate for
// a fixture-file device.
bool imu_serial_live_capture_autorun(const std::string& recording_dir,
                                     const std::string& device);

// Draws the Serial Live IMU lifecycle/monitoring section, including the
// device input field and capability-limitation notes (host-fallback
// timestamps when the wire grammar's timestamp column is absent, no
// sample-rate negotiation, no reconnect). session_name is used only to
// compute the default recording directory
// (managed_imu_workspace(session_name).recording). Returns true the frame a
// Finalized (complete) recording becomes available so the caller can hand
// off into the existing CSV guided workflow.
bool draw_imu_serial_live_capture_section(const std::string& session_name);

// Headless test/smoke hook: runs a full configure/open/start/wait/stop
// cycle in-process (no GUI, no subprocess) against recording_dir and
// device. Used by --smoke-exit-after-serial-imu-record and by unit tests.
struct ImuSerialLiveSmokeResult {
  bool          ok{false};
  std::string   manifest_status;
  std::uint64_t rows_written{0};
  std::string   error;
};
ImuSerialLiveSmokeResult smoke_run_serial_imu_record(
    const std::string& recording_dir, const std::string& device);

}  // namespace mscal::gui::workbench
