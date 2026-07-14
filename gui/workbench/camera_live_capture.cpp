#include "workbench/camera_live_capture.hpp"
#include "workbench/camera_guided_workflow.hpp"
#include "workbench/ui_util.hpp"

#include <chrono>
#include <memory>

#include <imgui.h>

#include "mscal/calibration/capability_registry.hpp"
#include "mscal/sources/live_fakes/fake_live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace mscal::gui::workbench {
namespace lc  = ::mscal::sources::live_common;
namespace lf  = ::mscal::sources::live_fakes;
namespace lr  = ::mscal::sources::live_recording;

const char* live_fake_profile_name(LiveFakeProfile profile) noexcept {
  switch (profile) {
    case LiveFakeProfile::Normal:     return "normal";
    case LiveFakeProfile::Disconnect: return "disconnect";
    case LiveFakeProfile::Overflow:   return "overflow";
  }
  return "normal";
}

LiveFakeProfile parse_live_fake_profile(const std::string& name) noexcept {
  if (name == "disconnect") return LiveFakeProfile::Disconnect;
  if (name == "overflow") return LiveFakeProfile::Overflow;
  return LiveFakeProfile::Normal;
}

bool camera_live_capture_available() {
  return ::mscal::CapabilityRegistry::from_build().has(
      ::mscal::capability::kLiveCameraFakes);
}

namespace {

lf::FakeLiveCameraScript build_script(LiveFakeProfile profile,
                                      std::uint64_t frame_count) {
  lf::FakeLiveCameraScript script;
  script.frame_count               = frame_count;
  script.width                     = 8;
  script.height                    = 6;
  script.first_device_timestamp_ns = 1'000'000'000;
  script.frame_interval_ns         = 33'000'000;
  script.capabilities.has_device_timestamps = true;
  switch (profile) {
    case LiveFakeProfile::Normal:
      break;
    case LiveFakeProfile::Disconnect:
      script.disconnect_at_seq = frame_count / 2;
      break;
    case LiveFakeProfile::Overflow:
      break;  // queue capacity is set small by the caller instead
  }
  return script;
}

// State owned by the panel (not part of GuidedCameraWorkflowState: threads
// and open handles are never serialized, see architecture doc §8.3).
struct LiveCameraCaptureState {
  std::unique_ptr<lf::FakeLiveCameraSource> source;
  std::unique_ptr<lr::CameraRecordingSession> session;
  LiveFakeProfile profile{LiveFakeProfile::Normal};
  std::string device{"fake:0"};
  std::string last_error;
  std::string recording_dir;

  std::chrono::steady_clock::time_point recording_started_at;
  bool timing_started{false};
  double last_duration_s{0.0};
};

LiveCameraCaptureState& state() {
  static LiveCameraCaptureState s;
  return s;
}

}  // namespace

void camera_live_capture_configure(const std::string& device,
                                   LiveFakeProfile profile) {
  auto& st = state();
  st.profile = profile;
  st.device  = device;
  st.session.reset();

  const std::size_t capacity = profile == LiveFakeProfile::Overflow
                                    ? std::size_t{4}
                                    : std::size_t{64};
  st.source = std::make_unique<lf::FakeLiveCameraSource>(
      build_script(profile, 12));

  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = capacity;
  const auto status = st.source->configure(cfg);
  st.last_error = status.ok() ? std::string{} : status.message();
  st.timing_started   = false;
  st.last_duration_s  = 0.0;
}

bool camera_live_capture_open() {
  auto& st = state();
  if (!st.source) return false;
  const auto status = st.source->open();
  if (!status.ok()) st.last_error = status.message();
  return status.ok();
}

bool camera_live_capture_start_recording(const std::string& recording_dir) {
  auto& st = state();
  if (!st.source) return false;

  const auto start_status = st.source->start();
  if (!start_status.ok()) {
    st.last_error = start_status.message();
    return false;
  }

  // Overflow profile only: produce (and overflow a small queue) BEFORE a
  // writer attaches, so recording loss is deterministic and demonstrably
  // independent of preview. This is a bounded, wall-clock-free wait on a
  // finite scripted fake (never real device/disk I/O) — the same pattern
  // sources/live_recording's own unit tests already rely on instead of an
  // arbitrary sleep.
  if (st.profile == LiveFakeProfile::Overflow) {
    st.source->allow_all();
    st.source->wait_for_production_end();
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

  if (st.profile != LiveFakeProfile::Overflow) {
    st.source->allow_all();
  }
  st.last_error.clear();
  return true;
}

bool camera_live_capture_stop_recording() {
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

void camera_live_capture_reset() {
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

LiveCameraCaptureSnapshot camera_live_capture_snapshot() {
  LiveCameraCaptureSnapshot out;
  const auto& st = state();
  if (!st.source) return out;

  out.configured    = true;
  out.source_state  = std::string{lc::live_source_state_name(st.source->state())};
  out.last_error    = st.last_error;

  const lc::LiveSourceStats stats = st.source->stats();
  out.received_from_backend       = stats.received_from_backend;
  out.recording_accepted          = stats.recording_accepted;
  out.recording_rejected_overflow = stats.recording_rejected_overflow;
  out.recording_rejected_invalid  = stats.recording_rejected_invalid;
  out.sequence_gaps               = stats.sequence_gaps;
  out.backend_reported_drops      = stats.backend_reported_drops;
  out.timestamp_repeated          = stats.timestamp_repeated;
  out.timestamp_regressed         = stats.timestamp_regressed;
  out.timestamp_repaired          = stats.timestamp_repaired;
  out.preview_published           = stats.preview_published;
  out.preview_replaced            = stats.preview_replaced;

  if (auto frame = st.source->preview_slot().take()) {
    out.has_preview     = true;
    out.preview_seq     = frame->seq;
    out.preview_width   = frame->width;
    out.preview_height  = frame->height;
    out.preview_format  = std::string{lc::live_pixel_format_name(frame->pixel_format)};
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

bool draw_camera_live_capture_section(const std::string& session_name) {
  bool finalized_this_frame = false;

  ImGui::TextDisabled("Data source: Live Camera (fake/test source)");
  ImGui::TextWrapped(
      "Deterministic fake backend for development and testing only - no "
      "real camera hardware is operated by this control.");

  static int profile_index = 0;
  const char* profiles[] = {"Normal", "Disconnect", "Overflow"};
  ImGui::SetNextItemWidth(160.0f);
  ImGui::Combo("Fake profile", &profile_index, profiles, 3);
  const auto profile = static_cast<LiveFakeProfile>(profile_index);

  const LiveCameraCaptureSnapshot snap = camera_live_capture_snapshot();

  const bool can_configure = !snap.configured || snap.source_state == "error" ||
                             snap.source_state == "stopped";
  if (draw_action_button("Configure", can_configure,
                         "Reset first to reconfigure a running source.")) {
    camera_live_capture_configure("fake:0", profile);
  }
  ImGui::SameLine();
  const bool can_open = snap.configured && snap.source_state == "configured";
  if (draw_action_button("Open", can_open,
                         "Configure the source first.")) {
    camera_live_capture_open();
  }
  ImGui::SameLine();
  const bool can_start = snap.configured && snap.source_state == "ready";
  if (draw_action_button("Start Recording", can_start,
                         "Open the source first.")) {
    const std::string dir =
        managed_camera_workspace(session_name).recording.string();
    camera_live_capture_start_recording(dir);
  }
  ImGui::SameLine();
  const bool can_stop =
      snap.configured && snap.recording_state == "recording";
  if (draw_action_button("Stop Recording", can_stop,
                         "No recording is in progress.")) {
    camera_live_capture_stop_recording();
  }
  ImGui::SameLine();
  if (draw_action_button("Reset", snap.configured, "Nothing to reset.")) {
    camera_live_capture_reset();
  }

  const LiveCameraCaptureSnapshot after = camera_live_capture_snapshot();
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
  ImGui::Text("Sequence gaps: %llu",
             static_cast<unsigned long long>(after.sequence_gaps));
  ImGui::Text("Backend-reported loss: %llu",
             static_cast<unsigned long long>(after.backend_reported_drops));
  ImGui::Text(
      "Timestamp anomalies: repeated %llu / regressed %llu / repaired %llu",
      static_cast<unsigned long long>(after.timestamp_repeated),
      static_cast<unsigned long long>(after.timestamp_regressed),
      static_cast<unsigned long long>(after.timestamp_repaired));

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

bool camera_live_capture_autorun(const std::string& recording_dir,
                                 LiveFakeProfile profile) {
  camera_live_capture_configure("fake:0", profile);
  if (!camera_live_capture_open()) return false;
  if (!camera_live_capture_start_recording(recording_dir)) return false;
  if (state().source) state().source->wait_for_production_end();
  return camera_live_capture_stop_recording();
}

LiveCameraSmokeResult smoke_run_live_camera_record(
    const std::string& recording_dir, LiveFakeProfile profile,
    std::uint64_t frame_count) {
  LiveCameraSmokeResult out;
  lf::FakeLiveCameraSource source{build_script(profile, frame_count)};
  lc::LiveCameraSourceConfig cfg;
  cfg.sensor_id = "cam0";
  cfg.device    = "fake:0";
  cfg.recording_queue_capacity =
      profile == LiveFakeProfile::Overflow ? std::size_t{4} : std::size_t{64};

  if (!source.configure(cfg).ok() || !source.open().ok() ||
      !source.start().ok()) {
    out.error = "source setup failed";
    return out;
  }

  if (profile == LiveFakeProfile::Overflow) {
    source.allow_all();
    source.wait_for_production_end();
  }

  lr::CameraRecordingSession session{lr::CameraRecordingConfig{recording_dir}};
  if (auto st = session.start(source); !st.ok()) {
    out.error = st.message();
    return out;
  }
  if (profile != LiveFakeProfile::Overflow) {
    source.allow_all();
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
