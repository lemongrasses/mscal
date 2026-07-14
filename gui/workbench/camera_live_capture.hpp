// camera_live_capture.hpp — guided Live Camera capture (M8e).
//
// Owns a FakeLiveCameraSource + CameraRecordingSession behind non-blocking
// Configure/Open/Start Recording/Stop Recording/Reset commands, following
// docs/architecture/live_source_architecture.md §10: the GUI thread never
// calls a blocking device or file API here — start()/open()/configure() are
// cheap, and stop_and_finalize() is a bounded, user-initiated drain+join
// (not a per-frame call), exactly like the acquisition/writer threads it
// joins. There is no real Camera backend anywhere in this file: only the
// M8b deterministic fake, honestly labeled as a test source in the UI.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace mscal::gui::workbench {

// Deterministic fake-source test profile — never a real device.
//   normal:     clean finite capture, all frames accepted and written.
//   disconnect: backend reports Error mid-capture -> Partial recording.
//   overflow:   frames are produced (and overflow a small queue) before the
//               recording writer attaches, demonstrating that recording
//               loss is independent of and does not corrupt preview.
enum class LiveFakeProfile { Normal, Disconnect, Overflow };

const char* live_fake_profile_name(LiveFakeProfile profile) noexcept;
LiveFakeProfile parse_live_fake_profile(const std::string& name) noexcept;

// True when this build links the deterministic fake Camera backend
// (mscal::capability::kLiveCameraFakes). Used to gate the Live Camera
// source option with the existing disabled+tooltip pattern; never true for
// a real device in this wave.
bool camera_live_capture_available();

struct LiveCameraCaptureSnapshot {
  bool        configured{false};
  std::string source_state;     // LiveSourceState name
  std::string recording_state;  // CameraRecordingState name
  std::string last_error;

  std::uint64_t received_from_backend{0};
  std::uint64_t recording_accepted{0};
  std::uint64_t recording_rejected_overflow{0};
  std::uint64_t recording_rejected_invalid{0};
  std::uint64_t frames_written{0};
  std::uint64_t sequence_gaps{0};
  std::uint64_t backend_reported_drops{0};
  std::uint64_t timestamp_repeated{0};
  std::uint64_t timestamp_regressed{0};
  std::uint64_t timestamp_repaired{0};
  std::uint64_t preview_published{0};
  std::uint64_t preview_replaced{0};

  bool          has_preview{false};
  std::uint64_t preview_seq{0};
  int           preview_width{0};
  int           preview_height{0};
  std::string   preview_format;

  double duration_s{0.0};

  std::string recording_dir;
  std::string images_dir;
  std::string manifest_path;

  bool finalized_complete{false};
  bool finalized_partial{false};
  bool finalized_failed{false};
};

// Non-blocking commands (safe to call every frame; each is a no-op /
// structured-error return when illegal in the current state).
void camera_live_capture_configure(const std::string& device,
                                   LiveFakeProfile profile);
bool camera_live_capture_open();
// Starts source acquisition, attaches a CameraRecordingSession at
// recording_dir, and lets the deterministic (wall-clock-free) fake run to
// completion. recording_dir must not already contain a recording.
bool camera_live_capture_start_recording(const std::string& recording_dir);
// Idempotent: stops the source, drains and joins the writer, and
// atomically finalizes the manifest. Bounded by the recording queue depth,
// not real time.
bool camera_live_capture_stop_recording();
// Tears down the current source/session (safe even mid-recording) so a
// fresh Configure can start a new capture cycle.
void camera_live_capture_reset();

LiveCameraCaptureSnapshot camera_live_capture_snapshot();

// Deterministic autorun for --live-capture-autorun screenshot/inspection
// flows: drives a full configure/open/start/wait/stop cycle against the
// same shared state draw_camera_live_capture_section() reads, so the panel
// shows a Finalized recording before the first interactive frame renders.
// Bounded by the scripted fake's finite production, not real time.
bool camera_live_capture_autorun(const std::string& recording_dir,
                                 LiveFakeProfile profile);

// Draws the Live Camera lifecycle/monitoring section. session_name is used
// only to compute the default recording directory
// (managed_camera_workspace(session_name).recording). Returns true the
// frame a Finalized (complete) recording becomes available so the caller
// can hand off into the existing image-folder guided workflow.
bool draw_camera_live_capture_section(const std::string& session_name);

// Headless test/smoke hook: runs a full configure/open/start/allow/wait/
// stop cycle in-process (no GUI, no subprocess) against recording_dir.
// Used by --smoke-exit-after-live-camera-record and by unit tests.
struct LiveCameraSmokeResult {
  bool          ok{false};
  std::string   manifest_status;
  std::uint64_t frames_written{0};
  std::string   error;
};
LiveCameraSmokeResult smoke_run_live_camera_record(
    const std::string& recording_dir, LiveFakeProfile profile,
    std::uint64_t frame_count = 12);

}  // namespace mscal::gui::workbench
