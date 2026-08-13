// camera_basler_pylon_live_capture.hpp — guided Live Camera capture using
// the Basler pylon production backend (M8h).
//
// Sibling of camera_opencv_live_capture.hpp (the M8f generic backend) and
// camera_live_capture.hpp (the M8e fake): same non-blocking Configure/Open/
// Start Recording/Stop Recording/Reset lifecycle and the same M8c
// CameraRecordingSession + image-folder handoff, but backed by
// mscal::sources::live_basler_pylon::PylonLiveCameraSource -- the industrial
// single-Camera backend on the proprietary pylon SDK. When the build omits
// MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND (the default; or the SDK is absent),
// every function below is a safe stub and basler_pylon_live_capture_available()
// returns false -- the GUI shows the option disabled with an explanatory
// tooltip, exactly like the M8f OpenCV panel.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace mscal::gui::workbench {

// True when this build links the Basler pylon Camera backend
// (mscal::capability::kLiveCameraBaslerPylon). Independent of whether a real
// device is attached -- opening a bad device selector still fails
// structurally at Open time.
bool basler_pylon_live_capture_available();

struct BaslerPylonLiveCaptureSnapshot {
  bool        configured{false};
  std::string source_state;     // LiveSourceState name
  std::string recording_state;  // CameraRecordingState name
  std::string last_error;

  // Device metadata (from LiveSourceInfo / capabilities).
  std::string device_description;   // "model (serial)" when open
  bool        has_ptp{false};
  std::string timestamp_source;     // "host" | "device"

  std::uint64_t received_from_backend{0};
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};
  std::uint64_t recording_rejected_invalid{0};
  std::uint64_t backend_reported_drops{0};
  std::uint64_t frames_written{0};
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};

  bool        has_preview{false};
  std::uint64_t preview_seq{0};
  int         preview_width{0};
  int         preview_height{0};
  std::string preview_format;
  bool        has_exposure{false};
  double      exposure_s{0.0};
  bool        has_gain{false};
  double      gain{0.0};
  bool        has_fps{false};
  double      fps{0.0};

  double duration_s{0.0};

  std::string recording_dir;
  std::string images_dir;
  std::string manifest_path;

  bool finalized_complete{false};
  bool finalized_partial{false};
  bool finalized_failed{false};
};

// Non-blocking commands (safe to call every frame; each is a no-op /
// structured-error return when illegal in the current state). `device` is a
// pylon device selector: "" (first device), a decimal index, a serial
// number, or "camemu://N" for the pylon camera emulator.
void camera_basler_pylon_live_capture_configure(const std::string& device);
bool camera_basler_pylon_live_capture_open();
bool camera_basler_pylon_live_capture_start_recording(
    const std::string& recording_dir);
// Idempotent: stops the source, drains and joins the writer, and atomically
// finalizes the manifest.
bool camera_basler_pylon_live_capture_stop_recording();
void camera_basler_pylon_live_capture_reset();

BaslerPylonLiveCaptureSnapshot camera_basler_pylon_live_capture_snapshot();

// Deterministic autorun for --live-capture-autorun screenshot/inspection and
// for the headless smoke: a full configure/open/start/grab-N/stop cycle
// against the same shared panel state the section draws. A free-running
// camera/emulator has no EOF, so this grabs a bounded frame count then stops.
bool camera_basler_pylon_live_capture_autorun(const std::string& recording_dir,
                                              const std::string& device,
                                              std::uint64_t frame_count = 5);

// Draws the Basler/pylon Live Camera lifecycle/monitoring section, including
// the device selector field and capability/status notes. session_name is used
// only to compute the default recording directory. Returns true the frame a
// Finalized (complete) recording becomes available so the caller can hand off
// into the existing image-folder guided workflow.
bool draw_camera_basler_pylon_live_capture_section(
    const std::string& session_name);

// Headless test/smoke hook.
struct BaslerPylonLiveSmokeResult {
  bool          ok{false};
  std::string   manifest_status;
  std::uint64_t frames_written{0};
  std::string   error;
};
BaslerPylonLiveSmokeResult smoke_run_basler_pylon_camera_record(
    const std::string& recording_dir, const std::string& device);

}  // namespace mscal::gui::workbench
