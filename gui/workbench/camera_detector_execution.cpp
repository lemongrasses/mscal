// camera_detector_execution.cpp — M6h4a GUI detector execution hook.
//
// Synchronous (blocking) prototype. Runs detect-targets-debug via popen(),
// captures combined stdout+stderr, shows status + exit code in the panel.
// On success, sets generated_observations_path and optionally triggers
// auto-load via trigger_load_camera_target_observations().
//
// M6h5: subprocess helpers (find_mscal_cli_binary, shell_quote,
// run_command_capture) moved to camera_cli_utils.cpp to be shared with
// camera_calibration_run.cpp.

#include "workbench/camera_detector_execution.hpp"
#include "workbench/camera_cli_utils.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/camera_target_observation_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/ui_util.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>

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

void do_run_detection() {
  auto& ps  = panel_state();
  auto& ex  = ps.exec;

  const auto prepared = prepare_camera_workflow_configuration();
  if (!prepared.ok) {
    ex.status        = CameraDetectorRunStatus::Failed;
    ex.error_message = "Guided configuration: " + prepared.error;
    return;
  }

  const auto* guided = get_guided_camera_workflow();
  if (guided != nullptr &&
      guided->configuration_source == GuidedConfigurationSource::Imported) {
    ex.detector = "configured_by_target_yaml";
  } else {
    ex.detector =
        guided != nullptr &&
                guided->target.type == GuidedTargetType::AprilGrid
            ? "apriltag_aprilgrid"
            : "opencv_checkerboard";
  }

  // Sync input buffers -> state (target config comes from CameraWorkflowConfigState)
  const auto* wfg = get_camera_workflow_config();
  ex.target_config_path   = (wfg != nullptr) ? wfg->target_config_path : "";
  // Normalize the output dir (expand "~", resolve relative) so a literal
  // "./~" directory can never be created in the working directory.
  {
    std::string norm_error;
    const std::string requested = ps.output_dir_input[0] != '\0'
                                      ? ps.output_dir_input
                                      : prepared.workspace.detect.string();
    const std::string norm =
        normalized_picker_path(requested.c_str(), &norm_error);
    if (!norm_error.empty()) {
      ex.status        = CameraDetectorRunStatus::Failed;
      ex.error_message = "Output directory error: " + norm_error;
      return;
    }
    ex.output_dir = norm;
  }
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

  // Create output directory if it does not exist.
  {
    std::error_code ec;
    std::filesystem::create_directories(ex.output_dir, ec);
    if (ec) {
      ex.status        = CameraDetectorRunStatus::Failed;
      ex.error_message = "Failed to create output directory: " +
                         ex.output_dir + " (" + ec.message() + ")";
      return;
    }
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

void draw_run_button_and_status(bool dataset_loaded) {
  auto& ps = panel_state();
  auto& ex = ps.exec;

  // Prerequisites (M6j6): dataset loaded, target config exists, output dir set.
  const auto* guided = get_guided_camera_workflow();
  const bool  has_target =
      guided != nullptr &&
      validate_guided_configuration_choice(*guided).ok;
  const bool  has_output = true;
  const bool  running    = ex.status == CameraDetectorRunStatus::Running;
  const bool  can_run = !running && dataset_loaded && has_target && has_output;

  if (!can_run) {
    ImGui::BeginDisabled(true);
  }
  const bool clicked = ImGui::Button("Detect");
  if (!can_run) {
    ImGui::EndDisabled();
    if (running) {
      ImGui::SameLine();
      ImGui::TextDisabled("(running...)");
    } else if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      if (!dataset_loaded) {
        ImGui::SetTooltip("Load a camera data source first.");
      } else if (!has_target) {
        ImGui::SetTooltip(
            "Complete Target and Camera settings or select both imported YAML files.");
      } else {
        ImGui::SetTooltip("Set an output directory.");
      }
    }
  }

  if (clicked && can_run) {
    do_run_detection();
  }

  if (ex.status == CameraDetectorRunStatus::Running) {
    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Running...");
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
  ImGui::SeparatorText("4. Detect");

  auto& ps = panel_state();
  auto& ex = ps.exec;

  if (!dataset_loaded) {
    ImGui::TextDisabled(
        "Load a camera data source first to enable target detection.");
  }

  ImGui::TextDisabled(
      "Uses the active generated settings or the complete imported YAML pair.");

  if (ImGui::CollapsingHeader("Advanced detector output override")) {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::SelectFolder;
    opt.default_path     = default_session_output_dir("camera/detect");
    opt.show_use_default = true;
    if (draw_path_picker_row("Output directory", ps.output_dir_input,
                             sizeof(ps.output_dir_input), opt)) {
      ex.output_dir = ps.output_dir_input;
    }
  }

  const auto* guided = get_guided_camera_workflow();
  const bool imported =
      guided != nullptr &&
      guided->configuration_source == GuidedConfigurationSource::Imported;
  const bool aprilgrid =
      guided != nullptr &&
      guided->target.type == GuidedTargetType::AprilGrid;
  ImGui::TextDisabled("Detector: %s",
                      imported ? "selected by imported target YAML"
                               : (aprilgrid ? "apriltag_aprilgrid"
                                            : "opencv_checkerboard"));

  if (!imported && !aprilgrid) {
    ImGui::TextUnformatted("Checkerboard profile");
    ImGui::SetNextItemWidth(120.0f);
    if (ImGui::InputText("##det_cb_profile", ps.checkerboard_profile_input,
                         sizeof(ps.checkerboard_profile_input))) {
      ex.checkerboard_profile = ps.checkerboard_profile_input;
    }
  }

  // Auto-load checkbox
  ImGui::Checkbox("Auto-load generated target_observations.yaml",
                  &ex.auto_load_observations);

  ImGui::Spacing();
  draw_run_button_and_status(dataset_loaded);
  ImGui::Spacing();
  ImGui::TextDisabled(
      "Detection uses the existing CLI and blocks the GUI while running.");
}

const CameraDetectorExecutionState* get_detector_execution_state() {
  return &panel_state().exec;
}

}  // namespace mscal::gui::workbench
