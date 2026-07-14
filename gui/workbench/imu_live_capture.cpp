#include "workbench/imu_live_capture.hpp"
#include "workbench/imu_guided_workflow.hpp"
#include "workbench/ui_util.hpp"

#include <chrono>
#include <memory>

#include <imgui.h>

#include "mscal/calibration/capability_registry.hpp"
#include "mscal/sources/live_fakes/fake_live_imu_source.hpp"
#include "mscal/sources/live_recording/imu_recording_session.hpp"

namespace mscal::gui::workbench {
namespace lc = ::mscal::sources::live_common;
namespace lf = ::mscal::sources::live_fakes;
namespace lr = ::mscal::sources::live_recording;

bool imu_live_capture_available() {
  return ::mscal::CapabilityRegistry::from_build().has(
      ::mscal::capability::kLiveImuFakes);
}

namespace {

lf::FakeLiveImuScript build_script(LiveFakeProfile profile,
                                   std::uint64_t sample_count) {
  lf::FakeLiveImuScript script;
  script.sample_count               = sample_count;
  script.first_device_timestamp_ns  = 1'000'000'000;
  script.sample_interval_ns         = 5'000'000;  // 200 Hz
  script.capabilities.has_device_timestamps = true;
  switch (profile) {
    case LiveFakeProfile::Normal:
      break;
    case LiveFakeProfile::Disconnect:
      script.disconnect_at_seq = sample_count / 2;
      break;
    case LiveFakeProfile::Overflow:
      break;  // queue capacity is set small by the caller instead
  }
  return script;
}

struct LiveImuCaptureState {
  std::unique_ptr<lf::FakeLiveImuSource> source;
  std::unique_ptr<lr::ImuRecordingSession> session;
  LiveFakeProfile profile{LiveFakeProfile::Normal};
  std::string device{"fake:0"};
  std::string last_error;
  std::string recording_dir;

  std::chrono::steady_clock::time_point recording_started_at;
  bool timing_started{false};
  double last_duration_s{0.0};
};

LiveImuCaptureState& state() {
  static LiveImuCaptureState s;
  return s;
}

}  // namespace

void imu_live_capture_configure(const std::string& device,
                                LiveFakeProfile profile) {
  auto& st = state();
  st.profile = profile;
  st.device  = device;
  st.session.reset();

  const std::size_t capacity =
      profile == LiveFakeProfile::Overflow ? std::size_t{4} : std::size_t{4096};
  st.source =
      std::make_unique<lf::FakeLiveImuSource>(build_script(profile, 64));

  lc::LiveImuSourceConfig cfg;
  cfg.sensor_id                = "imu0";
  cfg.device                   = device;
  cfg.sample_rate_hz           = 200.0;
  cfg.recording_queue_capacity = capacity;
  const auto status = st.source->configure(cfg);
  st.last_error      = status.ok() ? std::string{} : status.message();
  st.timing_started  = false;
  st.last_duration_s = 0.0;
}

bool imu_live_capture_open() {
  auto& st = state();
  if (!st.source) return false;
  const auto status = st.source->open();
  if (!status.ok()) st.last_error = status.message();
  return status.ok();
}

bool imu_live_capture_start_recording(const std::string& recording_dir) {
  auto& st = state();
  if (!st.source) return false;

  const auto start_status = st.source->start();
  if (!start_status.ok()) {
    st.last_error = start_status.message();
    return false;
  }

  // Overflow profile only: see camera_live_capture.cpp for the identical
  // bounded, wall-clock-free rationale.
  if (st.profile == LiveFakeProfile::Overflow) {
    st.source->allow_all();
    st.source->wait_for_production_end();
  }

  st.recording_dir = recording_dir;
  st.session = std::make_unique<lr::ImuRecordingSession>(
      lr::ImuRecordingConfig{recording_dir});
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

bool imu_live_capture_stop_recording() {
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
  return status.ok() || st.session->state() == lr::ImuRecordingState::Partial;
}

void imu_live_capture_reset() {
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

LiveImuCaptureSnapshot imu_live_capture_snapshot() {
  LiveImuCaptureSnapshot out;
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
  out.sequence_gaps               = stats.sequence_gaps;
  out.backend_reported_drops      = stats.backend_reported_drops;
  out.timestamp_repeated          = stats.timestamp_repeated;
  out.timestamp_regressed         = stats.timestamp_regressed;
  out.timestamp_repaired          = stats.timestamp_repaired;
  out.preview_published           = stats.preview_published;
  out.preview_replaced            = stats.preview_replaced;

  if (auto sample = st.source->preview_slot().take()) {
    out.has_preview = true;
    out.preview_seq = sample->seq;
    out.gyro_x = sample->gyro_x_rad_s;
    out.gyro_y = sample->gyro_y_rad_s;
    out.gyro_z = sample->gyro_z_rad_s;
    out.accel_x = sample->accel_x_m_s2;
    out.accel_y = sample->accel_y_m_s2;
    out.accel_z = sample->accel_z_m_s2;
    if (sample->nominal_sample_rate_hz.has_value()) {
      out.effective_sample_rate_hz = *sample->nominal_sample_rate_hz;
    }
  }

  if (st.session) {
    out.recording_state =
        std::string{lr::imu_recording_state_name(st.session->state())};
    const lr::ImuRecordingStats rstats = st.session->stats();
    out.rows_written  = rstats.final_row_count;
    out.recording_dir = st.session->recording_dir().string();
    out.csv_path      = st.session->csv_path().string();
    out.manifest_path = st.session->manifest_path().string();
    out.duration_s    = st.timing_started
                            ? std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() -
                                  st.recording_started_at)
                                  .count()
                            : st.last_duration_s;
    out.finalized_complete = st.session->state() == lr::ImuRecordingState::Finalized;
    out.finalized_partial  = st.session->state() == lr::ImuRecordingState::Partial;
    out.finalized_failed   = st.session->state() == lr::ImuRecordingState::Failed;
    if (out.last_error.empty()) out.last_error = st.session->last_error();
  } else {
    out.recording_state = "idle";
  }
  return out;
}

bool draw_imu_live_capture_section(const std::string& session_name) {
  bool finalized_this_frame = false;

  ImGui::TextDisabled("Data source: Live IMU (fake/test source)");
  ImGui::TextWrapped(
      "Deterministic fake backend for development and testing only - no "
      "real IMU hardware is operated by this control.");

  static int profile_index = 0;
  const char* profiles[] = {"Normal", "Disconnect", "Overflow"};
  ImGui::SetNextItemWidth(160.0f);
  ImGui::Combo("Fake profile", &profile_index, profiles, 3);
  const auto profile = static_cast<LiveFakeProfile>(profile_index);

  const LiveImuCaptureSnapshot snap = imu_live_capture_snapshot();

  const bool can_configure = !snap.configured || snap.source_state == "error" ||
                            snap.source_state == "stopped";
  if (draw_action_button("Configure", can_configure,
                         "Reset first to reconfigure a running source.")) {
    imu_live_capture_configure("fake:0", profile);
  }
  ImGui::SameLine();
  const bool can_open = snap.configured && snap.source_state == "configured";
  if (draw_action_button("Open", can_open, "Configure the source first.")) {
    imu_live_capture_open();
  }
  ImGui::SameLine();
  const bool can_start = snap.configured && snap.source_state == "ready";
  if (draw_action_button("Start Recording", can_start,
                         "Open the source first.")) {
    const std::string dir = managed_imu_workspace(session_name).recording.string();
    imu_live_capture_start_recording(dir);
  }
  ImGui::SameLine();
  const bool can_stop = snap.configured && snap.recording_state == "recording";
  if (draw_action_button("Stop Recording", can_stop,
                         "No recording is in progress.")) {
    imu_live_capture_stop_recording();
  }
  ImGui::SameLine();
  if (draw_action_button("Reset", snap.configured, "Nothing to reset.")) {
    imu_live_capture_reset();
  }

  const LiveImuCaptureSnapshot after = imu_live_capture_snapshot();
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
    ImGui::Text("Latest sample: seq %llu",
               static_cast<unsigned long long>(after.preview_seq));
    ImGui::Text("gyro  (rad/s): % .6f % .6f % .6f", after.gyro_x, after.gyro_y,
               after.gyro_z);
    ImGui::Text("accel (m/s2):  % .6f % .6f % .6f", after.accel_x,
               after.accel_y, after.accel_z);
  } else {
    ImGui::TextDisabled("No preview sample yet.");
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
  ImGui::Text("Rows written: %llu",
             static_cast<unsigned long long>(after.rows_written));
  ImGui::Text("Effective sample rate: %.3f Hz", after.effective_sample_rate_hz);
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
                       "CSV guided workflow.");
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

bool imu_live_capture_autorun(const std::string& recording_dir,
                              LiveFakeProfile profile) {
  imu_live_capture_configure("fake:0", profile);
  if (!imu_live_capture_open()) return false;
  if (!imu_live_capture_start_recording(recording_dir)) return false;
  if (state().source) state().source->wait_for_production_end();
  return imu_live_capture_stop_recording();
}

LiveImuSmokeResult smoke_run_live_imu_record(const std::string& recording_dir,
                                             LiveFakeProfile profile,
                                             std::uint64_t sample_count) {
  LiveImuSmokeResult out;
  lf::FakeLiveImuSource source{build_script(profile, sample_count)};
  lc::LiveImuSourceConfig cfg;
  cfg.sensor_id      = "imu0";
  cfg.device         = "fake:0";
  cfg.sample_rate_hz = 200.0;
  cfg.recording_queue_capacity =
      profile == LiveFakeProfile::Overflow ? std::size_t{4} : std::size_t{4096};

  if (!source.configure(cfg).ok() || !source.open().ok() ||
      !source.start().ok()) {
    out.error = "source setup failed";
    return out;
  }

  if (profile == LiveFakeProfile::Overflow) {
    source.allow_all();
    source.wait_for_production_end();
  }

  lr::ImuRecordingSession session{lr::ImuRecordingConfig{recording_dir}};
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
           session.state() == lr::ImuRecordingState::Partial;
  out.manifest_status =
      std::string{lr::imu_recording_state_name(session.state())};
  out.rows_written = session.stats().final_row_count;
  if (!final_status.ok()) out.error = final_status.message();
  return out;
}

}  // namespace mscal::gui::workbench
