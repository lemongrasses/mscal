#include "workbench/camera_basler_pylon_live_capture.hpp"
#include "workbench/camera_guided_workflow.hpp"
#include "workbench/ui_util.hpp"

#include <imgui.h>

#include "mscal/capabilities.hpp"
#include "mscal/calibration/capability_registry.hpp"

#if MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND

#include <chrono>
#include <memory>

#include "mscal/sources/live_basler_pylon/pylon_live_camera_source.hpp"
#include "mscal/sources/live_common/live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace mscal::gui::workbench {
namespace lc = ::mscal::sources::live_common;
namespace lb = ::mscal::sources::live_basler_pylon;
namespace lr = ::mscal::sources::live_recording;

bool basler_pylon_live_capture_available() {
  return ::mscal::CapabilityRegistry::from_build().has(
      ::mscal::capability::kLiveCameraBaslerPylon);
}

namespace {

struct BaslerPylonLiveCaptureState {
  std::unique_ptr<lb::PylonLiveCameraSource> source;
  std::unique_ptr<lr::CameraRecordingSession> session;
  std::string device{"0"};
  std::string last_error;
  std::string recording_dir;

  std::chrono::steady_clock::time_point recording_started_at;
  bool   timing_started{false};
  double last_duration_s{0.0};
};

BaslerPylonLiveCaptureState& state() {
  static BaslerPylonLiveCaptureState s;
  return s;
}

}  // namespace

void camera_basler_pylon_live_capture_configure(const std::string& device) {
  auto& st = state();
  st.device = device;
  st.session.reset();
  st.source = std::make_unique<lb::PylonLiveCameraSource>();

  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = 64;
  const auto status = st.source->configure(cfg);
  st.last_error      = status.ok() ? std::string{} : status.message();
  st.timing_started  = false;
  st.last_duration_s = 0.0;
}

bool camera_basler_pylon_live_capture_open() {
  auto& st = state();
  if (!st.source) return false;
  const auto status = st.source->open();
  if (!status.ok()) st.last_error = status.message();
  return status.ok();
}

bool camera_basler_pylon_live_capture_start_recording(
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

bool camera_basler_pylon_live_capture_stop_recording() {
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

void camera_basler_pylon_live_capture_reset() {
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

BaslerPylonLiveCaptureSnapshot camera_basler_pylon_live_capture_snapshot() {
  BaslerPylonLiveCaptureSnapshot out;
  const auto& st = state();
  if (!st.source) return out;

  out.configured   = true;
  out.source_state = std::string{lc::live_source_state_name(st.source->state())};
  out.last_error   = st.last_error;

  const lc::LiveSourceInfo info = st.source->info();
  out.device_description = info.device_description;
  const lc::LiveCameraCapabilities caps = st.source->capabilities();
  out.has_ptp = caps.has_synchronized_timestamps;
  out.timestamp_source =
      info.device_clock_domain == lc::LiveClockDomain::None ? "host" : "device";

  const lc::LiveSourceStats stats = st.source->stats();
  out.received_from_backend       = stats.received_from_backend;
  out.recording_accepted          = stats.recording_accepted;
  out.recording_rejected_overflow = stats.recording_rejected_overflow;
  out.recording_rejected_invalid  = stats.recording_rejected_invalid;
  out.backend_reported_drops      = stats.backend_reported_drops;
  out.preview_published           = stats.preview_published;
  out.preview_replaced            = stats.preview_replaced;

  if (auto frame = st.source->preview_slot().take()) {
    out.has_preview    = true;
    out.preview_seq    = frame->seq;
    out.preview_width  = frame->width;
    out.preview_height = frame->height;
    out.preview_format =
        std::string{lc::live_pixel_format_name(frame->pixel_format)};
    if (frame->exposure_s.has_value()) {
      out.has_exposure = true;
      out.exposure_s   = *frame->exposure_s;
    }
    if (frame->gain.has_value()) {
      out.has_gain = true;
      out.gain     = *frame->gain;
    }
  }
  if (info.negotiated_rate_hz.has_value()) {
    out.has_fps = true;
    out.fps     = *info.negotiated_rate_hz;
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

bool draw_camera_basler_pylon_live_capture_section(
    const std::string& session_name) {
  bool finalized_this_frame = false;

  ImGui::TextDisabled("Data source: Basler/pylon Live Camera");
  ImGui::TextWrapped(
      "Industrial single-camera backend on the Basler pylon SDK. Device: "
      "blank for the first camera, a decimal index, a serial number, or "
      "camemu://N for the pylon camera emulator. Device timestamps are "
      "preserved only when the camera provides them (no tick-frequency "
      "normalization or PTP-accuracy claim in this build).");

  static char device_buf[256] = "0";
  ImGui::SetNextItemWidth(240.0f);
  ImGui::InputText("Device (blank/index/serial/camemu://N)", device_buf,
                   sizeof(device_buf));

  const BaslerPylonLiveCaptureSnapshot snap =
      camera_basler_pylon_live_capture_snapshot();

  const bool can_configure = !snap.configured || snap.source_state == "error" ||
                             snap.source_state == "stopped";
  if (draw_action_button("Configure", can_configure,
                         "Reset first to reconfigure a running source.")) {
    camera_basler_pylon_live_capture_configure(device_buf);
  }
  ImGui::SameLine();
  const bool can_open = snap.configured && snap.source_state == "configured";
  if (draw_action_button("Open", can_open, "Configure the source first.")) {
    camera_basler_pylon_live_capture_open();
  }
  ImGui::SameLine();
  const bool can_start = snap.configured && snap.source_state == "ready";
  if (draw_action_button("Start Recording", can_start,
                         "Open the source first.")) {
    const std::string dir =
        managed_camera_workspace(session_name).recording.string();
    camera_basler_pylon_live_capture_start_recording(dir);
  }
  ImGui::SameLine();
  const bool can_stop =
      snap.configured && snap.recording_state == "recording";
  if (draw_action_button("Stop Recording", can_stop,
                         "No recording is in progress.")) {
    camera_basler_pylon_live_capture_stop_recording();
  }
  ImGui::SameLine();
  if (draw_action_button("Reset", snap.configured, "Nothing to reset.")) {
    camera_basler_pylon_live_capture_reset();
  }

  const BaslerPylonLiveCaptureSnapshot after =
      camera_basler_pylon_live_capture_snapshot();
  ImGui::Spacing();
  ImGui::Text("Source state: %s", after.source_state.empty()
                                      ? "unconfigured"
                                      : after.source_state.c_str());
  ImGui::Text("Recording state: %s", after.recording_state.c_str());
  if (!after.device_description.empty()) {
    ImGui::Text("Device: %s", after.device_description.c_str());
  }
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
  if (after.has_exposure) ImGui::Text("Exposure: %.6f s", after.exposure_s);
  if (after.has_gain)     ImGui::Text("Gain: %.3f", after.gain);
  if (after.has_fps)      ImGui::Text("Frame rate: %.3f Hz", after.fps);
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
  ImGui::Text("Backend-reported loss: %llu",
             static_cast<unsigned long long>(after.backend_reported_drops));
  ImGui::Text("Timestamp source: %s", after.timestamp_source.c_str());
  ImGui::Text("PTP: %s", after.has_ptp ? "reported by device" : "none");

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

bool camera_basler_pylon_live_capture_autorun(const std::string& recording_dir,
                                              const std::string& device,
                                              std::uint64_t frame_count) {
  camera_basler_pylon_live_capture_configure(device);
  if (!camera_basler_pylon_live_capture_open()) return false;
  if (!camera_basler_pylon_live_capture_start_recording(recording_dir)) {
    return false;
  }
  // A free-running camera has no EOF: grab a bounded number of frames, then
  // stop. wait_for_frames is a bounded wait on the real (or emulated) device.
  if (state().source) state().source->wait_for_frames(frame_count);
  return camera_basler_pylon_live_capture_stop_recording();
}

BaslerPylonLiveSmokeResult smoke_run_basler_pylon_camera_record(
    const std::string& recording_dir, const std::string& device) {
  BaslerPylonLiveSmokeResult out;
  lb::PylonLiveCameraSource source;
  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = 64;

  if (!source.configure(cfg).ok() || !source.open().ok() ||
      !source.start().ok()) {
    out.error = source.last_error().empty() ? "source setup failed"
                                            : source.last_error();
    return out;
  }

  lr::CameraRecordingSession session{lr::CameraRecordingConfig{recording_dir}};
  if (auto st = session.start(source); !st.ok()) {
    out.error = st.message();
    return out;
  }
  source.wait_for_frames(5);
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

#else  // !MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND -- safe stub, no backend.

namespace mscal::gui::workbench {

bool basler_pylon_live_capture_available() { return false; }

void camera_basler_pylon_live_capture_configure(const std::string&) {}
bool camera_basler_pylon_live_capture_open() { return false; }
bool camera_basler_pylon_live_capture_start_recording(const std::string&) {
  return false;
}
bool camera_basler_pylon_live_capture_stop_recording() { return false; }
void camera_basler_pylon_live_capture_reset() {}

BaslerPylonLiveCaptureSnapshot camera_basler_pylon_live_capture_snapshot() {
  return {};
}

bool camera_basler_pylon_live_capture_autorun(const std::string&,
                                              const std::string&,
                                              std::uint64_t) {
  return false;
}

bool draw_camera_basler_pylon_live_capture_section(const std::string&) {
  ImGui::TextDisabled(
      "Basler/pylon camera backend requires the pylon SDK; not included in "
      "this build.");
  return false;
}

BaslerPylonLiveSmokeResult smoke_run_basler_pylon_camera_record(
    const std::string&, const std::string&) {
  BaslerPylonLiveSmokeResult out;
  out.error = "basler pylon backend not built "
              "(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=OFF)";
  return out;
}

}  // namespace mscal::gui::workbench

#endif  // MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND
