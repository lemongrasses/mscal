// camera_detector_execution.cpp — M6h4a GUI detector execution hook.
//
// Synchronous (blocking) prototype. Runs detect-targets-debug via popen(),
// captures combined stdout+stderr, shows status + exit code in the panel.
// On success, sets generated_observations_path and optionally triggers
// auto-load via trigger_load_camera_target_observations().

#include "workbench/camera_detector_execution.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/camera_target_observation_panel.hpp"
#include "workbench/camera_workflow_config.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <sys/wait.h>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

// Per-session detector execution state.
// target_config_path is now owned by CameraWorkflowConfigState (M6h4b);
// the detector reads it from get_camera_workflow_config().
struct DetectorPanelState {
  CameraDetectorExecutionState exec;

  // ImGui InputText buffers (null-terminated)
  char output_dir_input[512]{};
  char checkerboard_profile_input[32]{"robust"};
};

DetectorPanelState& panel_state() {
  static DetectorPanelState s;
  return s;
}

// Find the mscal-cli binary next to mscal-gui in the build tree.
std::string find_mscal_cli_binary() {
  std::error_code ec;
  auto self = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    // Build layout: .../apps/mscal_gui/mscal-gui → .../apps/mscal_cli/mscal-cli
    auto candidate = self.parent_path().parent_path() / "mscal_cli" / "mscal-cli";
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate.string();
    }
    // Same directory (installed layout)
    candidate = self.parent_path() / "mscal-cli";
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate.string();
    }
  }
  return "mscal-cli";  // fall back to PATH
}

// Single-quote-wrap a string for safe shell argument passing.
// Internal single quotes are replaced with '\''.
std::string shell_quote(const std::string& s) {
  std::string out = "'";
  for (char c : s) {
    if (c == '\'') {
      out += "'\\''";
    } else {
      out += c;
    }
  }
  out += "'";
  return out;
}

// Build the detect-targets-debug command line from loaded data source state
// and the current detector configuration.
std::string build_detect_command(const CameraDetectorExecutionState& exec,
                                  const CameraDataSourceInfo& src) {
  const std::string cli = find_mscal_cli_binary();
  std::string cmd;
  cmd += shell_quote(cli);
  cmd += " detect-targets-debug";
  cmd += " --images ";
  cmd += shell_quote(src.images_path);
  cmd += " --image-format ";
  cmd += shell_quote(src.image_format);
  cmd += " --sensor-id ";
  cmd += shell_quote(src.sensor_id);
  cmd += " --target-config ";
  cmd += shell_quote(exec.target_config_path);
  if (exec.detector == "opencv_checkerboard" && !exec.checkerboard_profile.empty()) {
    cmd += " --checkerboard-profile ";
    cmd += shell_quote(exec.checkerboard_profile);
  }
  cmd += " --out ";
  cmd += shell_quote(exec.output_dir);
  return cmd;
}

// Run command via popen (blocking). Combined stdout+stderr are returned in
// `output`. Returns the process exit code (0 = success).
int run_command_capture(const std::string& cmd, std::string& output) {
  output.clear();
  std::string full_cmd = cmd + " 2>&1";
  FILE* pipe = popen(full_cmd.c_str(), "r");
  if (!pipe) {
    output = "(popen failed)";
    return -1;
  }
  std::array<char, 256> buf{};
  while (fgets(buf.data(), static_cast<int>(buf.size()), pipe) != nullptr) {
    output += buf.data();
  }
  const int rc = pclose(pipe);
  return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
}

void do_run_detection() {
  auto& ps  = panel_state();
  auto& ex  = ps.exec;

  // Sync input buffers → state (target config comes from CameraWorkflowConfigState)
  const auto* wfg = get_camera_workflow_config();
  ex.target_config_path   = (wfg != nullptr) ? wfg->target_config_path : "";
  ex.output_dir           = ps.output_dir_input;
  ex.checkerboard_profile = ps.checkerboard_profile_input[0] != '\0'
                                ? ps.checkerboard_profile_input
                                : "robust";

  const CameraDataSourceInfo src = get_camera_data_source_info();

  // Pre-flight validation — report and abort without running the CLI.
  if (!src.loaded) {
    ex.status        = CameraDetectorRunStatus::Failed;
    ex.error_message = "No camera dataset loaded. Load a data source first.";
    return;
  }
  if (ex.target_config_path.empty()) {
    ex.status        = CameraDetectorRunStatus::Failed;
    ex.error_message = "Target config path is empty.";
    return;
  }
  if (ex.output_dir.empty()) {
    ex.status        = CameraDetectorRunStatus::Failed;
    ex.error_message = "Output directory is empty.";
    return;
  }

  // Build command and run.
  ex.command_line   = build_detect_command(ex, src);
  ex.status         = CameraDetectorRunStatus::Running;
  ex.stdout_text.clear();
  ex.stderr_text.clear();
  ex.status_message.clear();
  ex.error_message.clear();
  ex.generated_observations_path.clear();
  ex.exit_code = -1;

  std::string combined;
  ex.exit_code = run_command_capture(ex.command_line, combined);
  // popen merges stdout+stderr; store in stdout_text for display.
  ex.stdout_text = combined;

  if (ex.exit_code == 0) {
    ex.status = CameraDetectorRunStatus::Succeeded;

    // Construct expected output path and trigger auto-load.
    ex.generated_observations_path =
        (std::filesystem::path(ex.output_dir) / "target_observations.yaml")
            .string();
    ex.status_message = "Detection succeeded. Exit code: 0";

    if (ex.auto_load_observations) {
      trigger_load_camera_target_observations(ex.generated_observations_path);
    }
  } else {
    ex.status        = CameraDetectorRunStatus::Failed;
    ex.error_message = "Detection failed. Exit code: " +
                       std::to_string(ex.exit_code);
  }
}

void draw_run_button_and_status() {
  auto& ps = panel_state();
  auto& ex = ps.exec;

  const bool can_run =
      ex.status != CameraDetectorRunStatus::Running;

  if (!can_run) {
    ImGui::BeginDisabled(true);
  }
  const bool clicked = ImGui::Button("Run Target Detection");
  if (!can_run) {
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::TextDisabled("(running…)");
  }

  if (clicked && can_run) {
    do_run_detection();
  }

  if (ex.status == CameraDetectorRunStatus::Running) {
    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Running…");
    return;
  }

  if (!ex.command_line.empty()) {
    ImGui::Spacing();
    ImGui::TextDisabled("Command:");
    ImGui::TextWrapped("%s", ex.command_line.c_str());
  }

  if (ex.status == CameraDetectorRunStatus::Succeeded) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.5f, 1.0f), "%s",
                       ex.status_message.c_str());
    if (!ex.generated_observations_path.empty()) {
      ImGui::TextDisabled("Output:");
      ImGui::TextWrapped("%s", ex.generated_observations_path.c_str());
    }
  } else if (ex.status == CameraDetectorRunStatus::Failed) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s",
                       ex.error_message.c_str());
  }

  if (!ex.stdout_text.empty()) {
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Output (stdout + stderr)")) {
      ImGui::InputTextMultiline(
          "##det_out", const_cast<char*>(ex.stdout_text.c_str()),
          ex.stdout_text.size() + 1,
          ImVec2(-1.0f, 160.0f),
          ImGuiInputTextFlags_ReadOnly);
    }
  }
}

}  // namespace

void draw_camera_detector_section(bool dataset_loaded) {
  ImGui::SeparatorText("Target Detection");

  auto& ps = panel_state();
  auto& ex = ps.exec;

  if (!dataset_loaded) {
    ImGui::TextDisabled(
        "Load a camera data source first to enable target detection.");
  }

  // Show selected target-config from the shared Sensor / Target Config state.
  const auto* wfg = get_camera_workflow_config();
  const std::string cur_target =
      (wfg != nullptr && !wfg->target_config_path.empty())
          ? wfg->target_config_path
          : "";
  if (cur_target.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f),
                       "Select a target-config YAML in Sensor / Target Config first.");
  } else {
    ImGui::TextDisabled("Target config:");
    ImGui::TextWrapped("%s", cur_target.c_str());
  }

  // Output directory
  ImGui::TextUnformatted("Output directory");
  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::InputText("##det_output_dir", ps.output_dir_input,
                       sizeof(ps.output_dir_input))) {
    ex.output_dir = ps.output_dir_input;
  }

  // Detector + profile (read-only display for now; only opencv_checkerboard supported)
  ImGui::TextDisabled("Detector: %s", ex.detector.c_str());

  ImGui::TextUnformatted("Checkerboard profile");
  ImGui::SetNextItemWidth(120.0f);
  if (ImGui::InputText("##det_cb_profile", ps.checkerboard_profile_input,
                       sizeof(ps.checkerboard_profile_input))) {
    ex.checkerboard_profile = ps.checkerboard_profile_input;
  }

  // Auto-load checkbox
  ImGui::Checkbox("Auto-load generated target_observations.yaml",
                  &ex.auto_load_observations);

  ImGui::Spacing();
  draw_run_button_and_status();
  ImGui::Spacing();
  ImGui::TextDisabled(
      "(M6h4a prototype — detection blocks the GUI while running)");
}

const CameraDetectorExecutionState* get_detector_execution_state() {
  return &panel_state().exec;
}

}  // namespace mscal::gui::workbench
