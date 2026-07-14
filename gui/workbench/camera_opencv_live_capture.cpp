#include "workbench/camera_opencv_live_capture.hpp"
#include "workbench/camera_guided_workflow.hpp"
#include "workbench/ui_util.hpp"

#include <imgui.h>

#include "mscal/capabilities.hpp"
#include "mscal/calibration/capability_registry.hpp"

#if MSCAL_WITH_OPENCV_CAMERA_BACKEND

#include <chrono>
#include <memory>

#include "mscal/sources/live_common/live_camera_source.hpp"
#include "mscal/sources/live_opencv/opencv_live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace mscal::gui::workbench {
namespace lc  = ::mscal::sources::live_common;
namespace lo  = ::mscal::sources::live_opencv;
namespace lr  = ::mscal::sources::live_recording;

bool opencv_live_capture_available() {
  return ::mscal::CapabilityRegistry::from_build().has(
      ::mscal::capability::kLiveCameraOpenCv);
}

namespace {

// State owned by the panel (not part of GuidedCameraWorkflowState: threads
// and open handles are never serialized, see architecture doc §8.3).
struct OpenCvLiveCaptureState {
  std::unique_ptr<lo::OpenCvLiveCameraSource> source;
  std::unique_ptr<lr::CameraRecordingSession> session;
  std::string device{"0"};
  std::string last_error;
  std::string recording_dir;

  std::chrono::steady_clock::time_point recording_started_at;
  bool   timing_started{false};
  double last_duration_s{0.0};
};

OpenCvLiveCaptureState& state() {
  static OpenCvLiveCaptureState s;
  return s;
}

}  // namespace

void camera_opencv_live_capture_configure(const std::string& device) {
  auto& st = state();
  st.device = device;
  st.session.reset();
  st.source = std::make_unique<lo::OpenCvLiveCameraSource>();

  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = 64;
  const auto status = st.source->configure(cfg);
  st.last_error      = status.ok() ? std::string{} : status.message();
  st.timing_started  = false;
  st.last_duration_s = 0.0;
}

bool camera_opencv_live_capture_open() {
  auto& st = state();
  if (!st.source) return false;
  const auto status = st.source->open();
  if (!status.ok()) st.last_error = status.message();
  return status.ok();
}

bool camera_opencv_live_capture_start_recording(
    const std::string& recording_dir) {
  auto& st = state();
  if (!st.source) return false;

  const auto start_status = st.source->start();
  if (!start_status.ok()) {
    st.last_error = start_status.message();
    return false;
  }

  st.recording_dir = recording_dir;
  st.session = std::make_unique<lr::CameraRecordingSession>(
      lr::CameraRecordingConfig{recording_dir});
  const auto rec_status = st.session->start(*st.source);
  if (!rec_status.ok()) {
    st.last_error = rec_status.message();
    st.session.reset();
    return false;
  }

  st.recording_started_at = std::chrono::steady_clock::now();
  st.timing_started       = true;
  st.last_error.clear();
  return true;
}

bool camera_opencv_live_capture_stop_recording() {
  auto& st = state();
  if (!st.session) return false;
  if (st.timing_started) {
    st.last_duration_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      st.recording_started_at)
            .count();
    st.timing_started = false;
  }
  const auto status = st.session->stop_and_finalize();
  if (!status.ok()) st.last_error = status.message();
  return status.ok() ||
         st.session->state() == lr::CameraRecordingState::Partial;
}

void camera_opencv_live_capture_reset() {
  auto& st = state();
  if (st.session) (void)st.session->stop_and_finalize();
  st.session.reset();
  if (st.source) (void)st.source->close();
  st.source.reset();
  st.last_error.clear();
  st.recording_dir.clear();
  st.timing_started  = false;
  st.last_duration_s = 0.0;
}

OpenCvLiveCameraCaptureSnapshot camera_opencv_live_capture_snapshot() {
  OpenCvLiveCameraCaptureSnapshot out;
  const auto& st = state();
  if (!st.source) return out;

  out.configured   = true;
  out.source_state = std::string{lc::live_source_state_name(st.source->state())};
  out.last_error   = st.last_error;

  const lc::LiveSourceStats stats = st.source->stats();
  out.received_from_backend       = stats.received_from_backend;
  out.recording_accepted          = stats.recording_accepted;
  out.recording_rejected_overflow = stats.recording_rejected_overflow;
  out.recording_rejected_invalid  = stats.recording_rejected_invalid;
  out.preview_published           = stats.preview_published;
  out.preview_replaced            = stats.preview_replaced;

  if (auto frame = st.source->preview_slot().take()) {
    out.has_preview    = true;
    out.preview_seq    = frame->seq;
    out.preview_width  = frame->width;
    out.preview_height = frame->height;
    out.preview_format =
        std::string{lc::live_pixel_format_name(frame->pixel_format)};
  }

  if (st.session) {
    out.recording_state = std::string{
        lr::camera_recording_state_name(st.session->state())};
    const lr::CameraRecordingStats rstats = st.session->stats();
    out.frames_written = rstats.final_image_count;
    out.recording_dir  = st.session->recording_dir().string();
    out.images_dir     = st.session->images_dir().string();
    out.manifest_path  = st.session->manifest_path().string();
    out.duration_s     = st.timing_started
                             ? std::chrono::duration<double>(
                                   std::chrono::steady_clock::now() -
                                   st.recording_started_at)
                                   .count()
                             : st.last_duration_s;
    out.finalized_complete = st.session->state() == lr::CameraRecordingState::Finalized;
    out.finalized_partial  = st.session->state() == lr::CameraRecordingState::Partial;
    out.finalized_failed   = st.session->state() == lr::CameraRecordingState::Failed;
    if (out.last_error.empty()) out.last_error = st.session->last_error();
  } else {
    out.recording_state = "idle";
  }
  return out;
}

bool draw_camera_opencv_live_capture_section(const std::string& session_name) {
  bool finalized_this_frame = false;

  ImGui::TextDisabled("Data source: OpenCV Live Camera");
  ImGui::TextWrapped(
      "Generic smoke-test backend (OpenCV VideoCapture) -- a real camera "
      "device by index or a video file/image-sequence path. Not the final "
      "Basler/PTP backend: host timestamps only, no PTP, no hardware "
      "trigger, no exposure/gain control.");

  static char device_buf[256] = "0";
  ImGui::SetNextItemWidth(240.0f);
  ImGui::InputText("Device (index or path)", device_buf, sizeof(device_buf));

  const OpenCvLiveCameraCaptureSnapshot snap = camera_opencv_live_capture_snapshot();

  const bool can_configure = !snap.configured || snap.source_state == "error" ||
                             snap.source_state == "stopped";
  if (draw_action_button("Configure", can_configure,
                         "Reset first to reconfigure a running source.")) {
    camera_opencv_live_capture_configure(device_buf);
  }
  ImGui::SameLine();
  const bool can_open = snap.configured && snap.source_state == "configured";
  if (draw_action_button("Open", can_open,
                         "Configure the source first.")) {
    camera_opencv_live_capture_open();
  }
  ImGui::SameLine();
  const bool can_start = snap.configured && snap.source_state == "ready";
  if (draw_action_button("Start Recording", can_start,
                         "Open the source first.")) {
    const std::string dir =
        managed_camera_workspace(session_name).recording.string();
    camera_opencv_live_capture_start_recording(dir);
  }
  ImGui::SameLine();
  const bool can_stop =
      snap.configured && snap.recording_state == "recording";
  if (draw_action_button("Stop Recording", can_stop,
                         "No recording is in progress.")) {
    camera_opencv_live_capture_stop_recording();
  }
  ImGui::SameLine();
  if (draw_action_button("Reset", snap.configured, "Nothing to reset.")) {
    camera_opencv_live_capture_reset();
  }

  const OpenCvLiveCameraCaptureSnapshot after = camera_opencv_live_capture_snapshot();
  ImGui::Spacing();
  ImGui::Text("Source state: %s", after.source_state.empty()
                                      ? "unconfigured"
                                      : after.source_state.c_str());
  ImGui::Text("Recording state: %s", after.recording_state.c_str());
  if (!after.last_error.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "Error: %s",
                      after.last_error.c_str());
  }

  ImGui::SeparatorText("Preview (lossy, independent of recording)");
  if (after.has_preview) {
    ImGui::Text("Latest frame: seq %llu, %dx%d, %s",
               static_cast<unsigned long long>(after.preview_seq),
               after.preview_width, after.preview_height,
               after.preview_format.c_str());
  } else {
    ImGui::TextDisabled("No preview frame yet.");
  }
  ImGui::Text("Published: %llu  Replaced: %llu",
             static_cast<unsigned long long>(after.preview_published),
             static_cast<unsigned long long>(after.preview_replaced));

  ImGui::SeparatorText("Recording monitoring");
  ImGui::Text("Duration: %.3f s", after.duration_s);
  ImGui::Text("Backend received: %llu",
             static_cast<unsigned long long>(after.received_from_backend));
  ImGui::Text("Queue accepted/rejected: %llu / overflow %llu / invalid %llu",
             static_cast<unsigned long long>(after.recording_accepted),
             static_cast<unsigned long long>(after.recording_rejected_overflow),
             static_cast<unsigned long long>(after.recording_rejected_invalid));
  ImGui::Text("Frames written: %llu",
             static_cast<unsigned long long>(after.frames_written));
  ImGui::TextDisabled(
      "Timestamp policy: host (this backend never claims device "
      "timestamps).");

  if (after.finalized_complete) {
    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f),
                       "Recording complete - continuing into the existing "
                       "image-folder guided workflow.");
    finalized_this_frame = true;
  } else if (after.finalized_partial) {
    ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.3f, 1.0f),
                       "Recording partial - data preserved for inspection, "
                       "not handed off automatically.");
  } else if (after.finalized_failed) {
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                       "Recording failed - data preserved for inspection.");
  }
  if (!after.recording_dir.empty()) {
    draw_value_ellipsized(after.recording_dir.c_str());
  }

  return finalized_this_frame;
}

bool camera_opencv_live_capture_autorun(const std::string& recording_dir,
                                        const std::string& device) {
  camera_opencv_live_capture_configure(device);
  if (!camera_opencv_live_capture_open()) return false;
  if (!camera_opencv_live_capture_start_recording(recording_dir)) return false;
  if (state().source) state().source->wait_for_production_end();
  return camera_opencv_live_capture_stop_recording();
}

OpenCvLiveCameraSmokeResult smoke_run_opencv_camera_record(
    const std::string& recording_dir, const std::string& device) {
  OpenCvLiveCameraSmokeResult out;
  lo::OpenCvLiveCameraSource source;
  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = 64;

  if (!source.configure(cfg).ok() || !source.open().ok() ||
      !source.start().ok()) {
    out.error = "source setup failed";
    return out;
  }

  lr::CameraRecordingSession session{lr::CameraRecordingConfig{recording_dir}};
  if (auto st = session.start(source); !st.ok()) {
    out.error = st.message();
    return out;
  }
  source.wait_for_production_end();
  const auto final_status = session.stop_and_finalize();

  out.ok = final_status.ok() ||
           session.state() == lr::CameraRecordingState::Partial;
  out.manifest_status =
      std::string{lr::camera_recording_state_name(session.state())};
  out.frames_written = session.stats().final_image_count;
  if (!final_status.ok()) out.error = final_status.message();
  return out;
}

}  // namespace mscal::gui::workbench

#else  // !MSCAL_WITH_OPENCV_CAMERA_BACKEND -- safe stub, never claims a backend.

namespace mscal::gui::workbench {

bool opencv_live_capture_available() { return false; }

void camera_opencv_live_capture_configure(const std::string&) {}
bool camera_opencv_live_capture_open() { return false; }
bool camera_opencv_live_capture_start_recording(const std::string&) {
  return false;
}
bool camera_opencv_live_capture_stop_recording() { return false; }
void camera_opencv_live_capture_reset() {}

OpenCvLiveCameraCaptureSnapshot camera_opencv_live_capture_snapshot() {
  return {};
}

bool camera_opencv_live_capture_autorun(const std::string&,
                                        const std::string&) {
  return false;
}

bool draw_camera_opencv_live_capture_section(const std::string&) {
  ImGui::TextDisabled(
      "OpenCV camera backend requires a camera backend; not included in "
      "this build.");
  return false;
}

OpenCvLiveCameraSmokeResult smoke_run_opencv_camera_record(
    const std::string&, const std::string&) {
  OpenCvLiveCameraSmokeResult out;
  out.error = "opencv camera backend not built (MSCAL_WITH_OPENCV_CAMERA_"
              "BACKEND=OFF)";
  return out;
}

}  // namespace mscal::gui::workbench

#endif  // MSCAL_WITH_OPENCV_CAMERA_BACKEND
