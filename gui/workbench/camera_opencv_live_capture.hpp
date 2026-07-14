// camera_opencv_live_capture.hpp — guided Live Camera capture using the
// OpenCV VideoCapture backend (M8f).
//
// Sibling of camera_live_capture.hpp (the M8e fake): same non-blocking
// Configure/Open/Start Recording/Stop Recording/Reset lifecycle and the
// same M8c CameraRecordingSession + image-folder handoff, but backed by
// mscal::sources::live_opencv::OpenCvLiveCameraSource -- a generic
// smoke-test backend (a real camera device by index, or a video file/
// image-sequence path). Not the final Basler/PTP backend: no device
// discovery, no PTP, no hardware trigger, no exposure/gain control. When
// the build omits MSCAL_WITH_OPENCV_CAMERA_BACKEND, every function below
// is a safe stub and opencv_live_capture_available() returns false -- the
// GUI shows the option disabled with an explanatory tooltip, exactly like
// MSCAL_WITH_NATIVE_FILE_DIALOGS.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace mscal::gui::workbench {

// True when this build links the OpenCV VideoCapture Camera backend
// (mscal::capability::kLiveCameraOpenCv). Independent of whether a real
// device is actually attached -- opening a bad index/path still fails
// structurally at Open time, exactly like the fake's illegal-transition
// errors.
bool opencv_live_capture_available();

struct OpenCvLiveCameraCaptureSnapshot {
  bool        configured{false};
  std::string source_state;     // LiveSourceState name
  std::string recording_state;  // CameraRecordingState name
  std::string last_error;

  std::uint64_t received_from_backend{0};
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};
  std::uint64_t recording_rejected_invalid{0};
  std::uint64_t frames_written{0};
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};

  bool        has_preview{false};
  std::uint64_t preview_seq{0};
  int         preview_width{0};
  int         preview_height{0};
  std::string preview_format;

  double duration_s{0.0};

  std::string recording_dir;
  std::string images_dir;
  std::string manifest_path;

  bool finalized_complete{false};
  bool finalized_partial{false};
  bool finalized_failed{false};
};

// Non-blocking commands (safe to call every frame; each is a no-op /
// structured-error return when illegal in the current state). `device` is
// a decimal camera index ("0") or a video file/image-sequence path.
void camera_opencv_live_capture_configure(const std::string& device);
bool camera_opencv_live_capture_open();
// Starts source acquisition and attaches a CameraRecordingSession at
// recording_dir. recording_dir must not already contain a recording. For a
// video-file/image-sequence device this call returns once acquisition has
// started; production ends on its own at EOF (see
// OpenCvLiveCameraSource's header) without changing lifecycle state until
// Stop Recording is called.
bool camera_opencv_live_capture_start_recording(
    const std::string& recording_dir);
// Idempotent: stops the source, drains and joins the writer, and
// atomically finalizes the manifest. Bounded by the recording queue depth
// and, for a real device, by at most one in-flight VideoCapture::read()
// call -- not the full M8a 5 s stop timeout (still unimplemented; see the
// architecture doc's M8f section).
bool camera_opencv_live_capture_stop_recording();
// Tears down the current source/session (safe even mid-recording) so a
// fresh Configure can start a new capture cycle.
void camera_opencv_live_capture_reset();

OpenCvLiveCameraCaptureSnapshot camera_opencv_live_capture_snapshot();

// Deterministic autorun for --live-capture-autorun screenshot/inspection
// flows: drives a full configure/open/start/wait/stop cycle against the
// same shared panel state draw_camera_opencv_live_capture_section() reads.
// Bounded by wait_for_production_end()'s timeout, which is effectively
// immediate for a video-file/image-sequence device.
bool camera_opencv_live_capture_autorun(const std::string& recording_dir,
                                        const std::string& device);

// Draws the OpenCV Live Camera lifecycle/monitoring section, including the
// device input field and capability-limitation notes (host timestamps
// only, no PTP, no hardware trigger, no exposure/gain control).
// session_name is used only to compute the default recording directory
// (managed_camera_workspace(session_name).recording). Returns true the
// frame a Finalized (complete) recording becomes available so the caller
// can hand off into the existing image-folder guided workflow.
bool draw_camera_opencv_live_capture_section(const std::string& session_name);

// Headless test/smoke hook: runs a full configure/open/start/wait/stop
// cycle in-process (no GUI, no subprocess) against recording_dir and
// device. Used by --smoke-exit-after-opencv-camera-record and by unit
// tests.
struct OpenCvLiveCameraSmokeResult {
  bool          ok{false};
  std::string   manifest_status;
  std::uint64_t frames_written{0};
  std::string   error;
};
OpenCvLiveCameraSmokeResult smoke_run_opencv_camera_record(
    const std::string& recording_dir, const std::string& device);

}  // namespace mscal::gui::workbench
