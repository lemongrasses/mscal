// camera_calibration_run.cpp — M6h5 GUI camera calibration run integration.
//
// Runs select-target-observations then camera-calibrate synchronously via
// popen(), capturing stdout/stderr and exit codes. On success (exit 0) or
// quality-gate failure (exit 3) with an artifacts.yaml present, optionally
// auto-loads the result into Existing Artifact Review mode.

#include "workbench/camera_calibration_run.hpp"
#include "workbench/camera_cli_utils.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/camera_target_observation_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/ui_util.hpp"
#include "workbench/workbench_shell.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

// Per-session calibration run panel state (ImGui input buffers + run state).
struct CalibrationRunPanelState {
  char observations_input[512]{};
  char camera_config_input[512]{};
  char selection_output_dir_input[512]{};
  char calibration_output_dir_input[512]{};
  int  max_views = 100;

  CameraCalibrationRunState run;
};

CalibrationRunPanelState& panel_state() {
  static CalibrationRunPanelState s;
  return s;
}

// Build the select-target-observations command.
std::string build_select_command(const std::string& obs_path,
                                 const std::string& sel_out,
                                 const std::string& strategy,
                                 int max_views) {
  const std::string cli = find_mscal_cli_binary();
  std::string cmd = shell_quote(cli);
  cmd += " select-target-observations";
  cmd += " --observations ";
  cmd += shell_quote(obs_path);
  cmd += " --out ";
  cmd += shell_quote(sel_out);
  cmd += " --strategy ";
  cmd += shell_quote(strategy);
  cmd += " --max-views ";
  cmd += std::to_string(max_views);
  return cmd;
}

// Build the camera-calibrate command.
// sensor_id is optional — omitted when empty.
std::string build_calibrate_command(const std::string& obs_path,
                                    const std::string& camera_config,
                                    const std::string& sensor_id,
                                    const std::string& solver,
                                    const std::string& camera_model,
                                    const std::string& profile,
                                    const std::string& cal_out) {
  const std::string cli = find_mscal_cli_binary();
  std::string cmd = shell_quote(cli);
  cmd += " camera-calibrate";
  cmd += " --observations ";
  cmd += shell_quote(obs_path);
  if (!camera_config.empty()) {
    cmd += " --camera-config ";
    cmd += shell_quote(camera_config);
  }
  if (!sensor_id.empty()) {
    cmd += " --sensor-id ";
    cmd += shell_quote(sensor_id);
  }
  cmd += " --solver ";
  cmd += shell_quote(solver);
  cmd += " --camera-model ";
  cmd += shell_quote(camera_model);
  cmd += " --profile ";
  cmd += shell_quote(profile);
  cmd += " --out ";
  cmd += shell_quote(cal_out);
  return cmd;
}

void do_run_calibration() {
  auto& ps  = panel_state();
  auto& run = ps.run;

  const auto prepared = prepare_camera_workflow_configuration();
  if (!prepared.ok) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Guided configuration: " + prepared.error;
    return;
  }

  // Sync buffers -> state, normalizing every path (expand "~", resolve
  // relative) so no literal "./~" directory can be created on run.
  {
    std::string norm_error;
    run.input_observations_path =
        normalized_picker_path(ps.observations_input, &norm_error);
    if (ps.observations_input[0] != '\0' && !norm_error.empty()) {
      run.status        = CameraCalibrationRunStatus::Failed;
      run.error_message = "Observations path error: " + norm_error;
      return;
    }
    const std::string selection_requested =
        ps.selection_output_dir_input[0] != '\0'
            ? ps.selection_output_dir_input
            : prepared.workspace.selected.string();
    run.selection_output_dir =
        normalized_picker_path(selection_requested.c_str(), &norm_error);
    if (!norm_error.empty()) {
      run.status        = CameraCalibrationRunStatus::Failed;
      run.error_message = "Selection output directory error: " + norm_error;
      return;
    }
    const std::string calibration_requested =
        ps.calibration_output_dir_input[0] != '\0'
            ? ps.calibration_output_dir_input
            : prepared.workspace.calibration.string();
    run.calibration_output_dir =
        normalized_picker_path(calibration_requested.c_str(), &norm_error);
    if (!norm_error.empty()) {
      run.status        = CameraCalibrationRunStatus::Failed;
      run.error_message = "Calibration output directory error: " + norm_error;
      return;
    }
  }
  run.max_views               = ps.max_views;

  const std::string cam_cfg = prepared.camera_config_path;
  const CameraDataSourceInfo src = get_camera_data_source_info();

  // Pre-flight validation.
  if (run.input_observations_path.empty()) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "No target_observations.yaml path. Load or generate observations first.";
    return;
  }
  if (cam_cfg.empty()) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message =
        "Camera configuration is unavailable. Complete Camera settings or "
        "select both imported YAML files.";
    return;
  }
  if (run.selection_output_dir.empty()) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Selection output directory is empty.";
    return;
  }
  if (run.calibration_output_dir.empty()) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Calibration output directory is empty.";
    return;
  }
  if (run.max_views <= 0) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Max views must be > 0.";
    return;
  }

  // Create output directories if they do not yet exist.
  {
    std::error_code ec;
    std::filesystem::create_directories(run.selection_output_dir, ec);
    if (ec) {
      run.status        = CameraCalibrationRunStatus::Failed;
      run.error_message = "Failed to create selection output directory: " +
                          run.selection_output_dir + " (" + ec.message() + ")";
      return;
    }
  }
  {
    std::error_code ec;
    std::filesystem::create_directories(run.calibration_output_dir, ec);
    if (ec) {
      run.status        = CameraCalibrationRunStatus::Failed;
      run.error_message = "Failed to create calibration output directory: " +
                          run.calibration_output_dir + " (" + ec.message() + ")";
      return;
    }
  }

  // Reset run state.
  run.selection_exit_code          = -1;
  run.calibration_exit_code        = -1;
  run.selected_observations_path.clear();
  run.generated_artifacts_path.clear();
  run.selection_command_line.clear();
  run.calibration_command_line.clear();
  run.selection_stdout_text.clear();
  run.selection_stderr_text.clear();
  run.calibration_stdout_text.clear();
  run.calibration_stderr_text.clear();
  run.status_message.clear();
  run.error_message.clear();

  // Step 1 — select-target-observations.
  run.status               = CameraCalibrationRunStatus::RunningSelection;
  run.selection_command_line = build_select_command(
      run.input_observations_path, run.selection_output_dir,
      run.selection_strategy, run.max_views);

  std::string combined;
  run.selection_exit_code = run_command_capture(run.selection_command_line, combined);
  run.selection_stdout_text = combined;  // popen merges stdout+stderr

  if (run.selection_exit_code != 0) {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Selection failed. Exit code: " +
                        std::to_string(run.selection_exit_code);
    return;
  }

  run.selected_observations_path =
      (std::filesystem::path(run.selection_output_dir) /
       "target_observations.yaml")
          .string();

  // Step 2 — camera-calibrate.
  run.status = CameraCalibrationRunStatus::RunningCalibration;
  run.calibration_command_line = build_calibrate_command(
      run.selected_observations_path, cam_cfg, src.sensor_id,
      run.solver, run.camera_model, run.profile, run.calibration_output_dir);

  combined.clear();
  run.calibration_exit_code =
      run_command_capture(run.calibration_command_line, combined);
  run.calibration_stdout_text = combined;

  const std::string artifacts_path =
      (std::filesystem::path(run.calibration_output_dir) / "artifacts.yaml")
          .string();
  const bool artifacts_exist = std::filesystem::is_regular_file(artifacts_path);

  if (run.calibration_exit_code == 0) {
    run.status                = CameraCalibrationRunStatus::Succeeded;
    run.generated_artifacts_path = artifacts_path;
    run.status_message        = "Calibration succeeded. Exit code: 0";
  } else if (run.calibration_exit_code == 3 && artifacts_exist) {
    // Quality-gate failure — artifacts may still be useful for review.
    run.status                = CameraCalibrationRunStatus::Succeeded;
    run.generated_artifacts_path = artifacts_path;
    run.status_message        = "Calibration complete with quality-gate failure (exit 3). "
                                "Artifacts available for review.";
  } else {
    run.status        = CameraCalibrationRunStatus::Failed;
    run.error_message = "Calibration failed. Exit code: " +
                        std::to_string(run.calibration_exit_code);
    return;
  }

  // Auto-load artifacts into Existing Artifact Review.
  if (run.auto_load_artifacts && !run.generated_artifacts_path.empty()) {
    const std::string dir =
        std::filesystem::path(run.generated_artifacts_path).parent_path().string();
    workbench_load_artifact_directory(dir.c_str());
    workbench_set_mode(CalibrationWorkflowMode::ArtifactReview);
  }
}

void draw_command_preview(const CameraCalibrationRunState& run,
                          const std::string& cam_cfg) {
  const auto& ps = panel_state();
  const std::string obs_path = ps.observations_input;
  const std::string sel_out  = ps.selection_output_dir_input;
  const std::string cal_out  = ps.calibration_output_dir_input;

  if (obs_path.empty() || sel_out.empty() || cal_out.empty() ||
      cam_cfg.empty()) {
    return;
  }

  if (ImGui::CollapsingHeader("Command preview")) {
    const std::string sel_cmd = build_select_command(
        obs_path, sel_out, run.selection_strategy, ps.max_views);
    const CameraDataSourceInfo src = get_camera_data_source_info();
    const std::string cal_sel_obs =
        (std::filesystem::path(sel_out) / "target_observations.yaml").string();
    const std::string cal_cmd = build_calibrate_command(
        cal_sel_obs, cam_cfg, src.sensor_id, run.solver, run.camera_model,
        run.profile, cal_out);

    ImGui::TextDisabled("1. select-target-observations:");
    ImGui::TextWrapped("%s", sel_cmd.c_str());
    ImGui::Spacing();
    ImGui::TextDisabled("2. camera-calibrate:");
    ImGui::TextWrapped("%s", cal_cmd.c_str());
  }
}

void draw_run_status(const CameraCalibrationRunState& run) {
  if (run.status == CameraCalibrationRunStatus::Idle ||
      run.status == CameraCalibrationRunStatus::Ready) {
    return;
  }

  ImGui::Spacing();
  ImGui::Separator();

  if (run.status == CameraCalibrationRunStatus::Succeeded) {
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.5f, 1.0f), "%s",
                       run.status_message.c_str());
    if (run.selection_exit_code >= 0) {
      ImGui::TextDisabled("Selection exit code: %d", run.selection_exit_code);
    }
    if (run.calibration_exit_code >= 0) {
      ImGui::TextDisabled("Calibration exit code: %d", run.calibration_exit_code);
    }
    if (!run.generated_artifacts_path.empty()) {
      ImGui::TextDisabled("Generated artifacts:");
      ImGui::TextWrapped("%s", run.generated_artifacts_path.c_str());
      if (!run.auto_load_artifacts) {
        ImGui::Spacing();
        if (ImGui::Button("Open Generated Artifacts")) {
          const std::string dir =
              std::filesystem::path(run.generated_artifacts_path)
                  .parent_path()
                  .string();
          workbench_load_artifact_directory(dir.c_str());
          workbench_set_mode(CalibrationWorkflowMode::ArtifactReview);
        }
      }
    }
  } else if (run.status == CameraCalibrationRunStatus::Failed) {
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "%s",
                       run.error_message.c_str());
    if (run.selection_exit_code >= 0) {
      ImGui::TextDisabled("Selection exit code: %d", run.selection_exit_code);
    }
    if (run.calibration_exit_code >= 0) {
      ImGui::TextDisabled("Calibration exit code: %d", run.calibration_exit_code);
    }
  }

  if (!run.selection_stdout_text.empty()) {
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Selection output (stdout + stderr)")) {
      ImGui::InputTextMultiline(
          "##sel_out",
          const_cast<char*>(run.selection_stdout_text.c_str()),
          run.selection_stdout_text.size() + 1,
          ImVec2(-1.0f, 120.0f),
          ImGuiInputTextFlags_ReadOnly);
    }
  }

  if (!run.calibration_stdout_text.empty()) {
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Calibration output (stdout + stderr)")) {
      ImGui::InputTextMultiline(
          "##cal_out",
          const_cast<char*>(run.calibration_stdout_text.c_str()),
          run.calibration_stdout_text.size() + 1,
          ImVec2(-1.0f, 160.0f),
          ImGuiInputTextFlags_ReadOnly);
    }
  }
}

}  // namespace

void draw_camera_calibration_run_section() {
  ImGui::SeparatorText("6. Calibrate");

  auto& ps  = panel_state();
  auto& run = ps.run;

  // Auto-populate observations path when empty.
  if (ps.observations_input[0] == '\0') {
    const std::string obs = get_loaded_observations_path();
    if (!obs.empty()) {
      const std::size_t n = std::min(obs.size(), sizeof(ps.observations_input) - 1);
      std::memcpy(ps.observations_input, obs.c_str(), n);
      ps.observations_input[n] = '\0';
    }
  }
  // Auto-populate camera-config when empty.
  if (ps.camera_config_input[0] == '\0') {
    const auto* wfg = get_camera_workflow_config();
    if (wfg && !wfg->camera_config_path.empty()) {
      const std::size_t n = std::min(wfg->camera_config_path.size(),
                                     sizeof(ps.camera_config_input) - 1);
      std::memcpy(ps.camera_config_input, wfg->camera_config_path.c_str(), n);
      ps.camera_config_input[n] = '\0';
    }
  }

  // Show current camera-config from shared state (overrides buffer if set).
  const auto* wfg = get_camera_workflow_config();
  const std::string cam_cfg =
      (wfg && !wfg->camera_config_path.empty()) ? wfg->camera_config_path
                                                 : std::string(ps.camera_config_input);

  // Prerequisite warnings.
  const bool has_obs = ps.observations_input[0] != '\0';
  const auto* guided = get_guided_camera_workflow();
  const bool has_cfg =
      guided != nullptr &&
      validate_guided_configuration_choice(*guided).ok;
  if (!has_obs) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f),
                       "Load or generate target_observations.yaml before running calibration.");
  }
  if (!has_cfg) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f),
                       "Complete Camera settings or select both imported YAML files.");
  }

  ImGui::TextDisabled(
      "Selection and calibration outputs use the managed workspace.");

  if (ImGui::CollapsingHeader("Advanced calibration path overrides")) {
    // Existing file-driven workflow remains available here.
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::OpenFile;
    opt.filters          = {{"YAML", "yaml,yml"}};
    opt.require_existing = true;
    draw_path_picker_row("Input observations", ps.observations_input,
                         sizeof(ps.observations_input), opt);

    ImGui::TextUnformatted("Camera config (sensor.yaml)");
    if (wfg && !wfg->camera_config_path.empty()) {
      draw_value_ellipsized(wfg->camera_config_path.c_str());
    } else {
      PathPickerOptions camera_opt;
      camera_opt.mode             = PathPickerMode::OpenFile;
      camera_opt.filters          = {{"YAML", "yaml,yml"}};
      camera_opt.require_existing = true;
      draw_path_picker_row("##cal_cam_cfg", ps.camera_config_input,
                           sizeof(ps.camera_config_input), camera_opt);
    }

    PathPickerOptions selection_opt;
    selection_opt.mode             = PathPickerMode::SelectFolder;
    selection_opt.default_path     = default_session_output_dir("camera/selected");
    selection_opt.show_use_default = true;
    draw_path_picker_row("Selection output directory",
                         ps.selection_output_dir_input,
                         sizeof(ps.selection_output_dir_input), selection_opt);

    PathPickerOptions calibration_opt;
    calibration_opt.mode             = PathPickerMode::SelectFolder;
    calibration_opt.default_path     = default_session_output_dir("camera/calibration");
    calibration_opt.show_use_default = true;
    draw_path_picker_row("Calibration output directory",
                         ps.calibration_output_dir_input,
                         sizeof(ps.calibration_output_dir_input), calibration_opt);

    ImGui::TextUnformatted("Max views");
    ImGui::SetNextItemWidth(100.0f);
    ImGui::InputInt("##cal_max_views", &ps.max_views);
    if (ps.max_views < 1) ps.max_views = 1;
  }

  ImGui::Checkbox("Auto-load generated artifacts for review",
                  &run.auto_load_artifacts);

  ImGui::Spacing();
  draw_command_preview(run, cam_cfg);
  ImGui::Spacing();

  const bool running =
      run.status == CameraCalibrationRunStatus::RunningSelection ||
      run.status == CameraCalibrationRunStatus::RunningCalibration;
  const bool has_sel_out = true;
  const bool has_cal_out = true;
  const bool can_run =
      !running && has_obs && has_cfg && has_sel_out && has_cal_out;

  if (!can_run) {
    ImGui::BeginDisabled(true);
  }
  const bool clicked = ImGui::Button("Calibrate");
  if (!can_run) {
    ImGui::EndDisabled();
    if (running) {
      ImGui::SameLine();
      ImGui::TextDisabled("(running...)");
    } else if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      if (!has_obs) {
        ImGui::SetTooltip("Load or generate target_observations.yaml first.");
      } else if (!has_cfg) {
        ImGui::SetTooltip(
            "Complete Camera settings or select both imported YAML files.");
      } else if (!has_sel_out) {
        ImGui::SetTooltip("Set a selection output directory.");
      } else {
        ImGui::SetTooltip("Set a calibration output directory.");
      }
    }
  }

  if (clicked && can_run) {
    do_run_calibration();
  }

  draw_run_status(run);

  ImGui::Spacing();
  ImGui::TextDisabled(
      "Runs existing selection and camera-calibrate CLI commands.");
}

const CameraCalibrationRunState* get_calibration_run_state() {
  return &panel_state().run;
}

CalibrationRunSmokeResult smoke_run_calibration(
    const char* input_observations,
    const char* camera_config,
    const char* selection_output_dir,
    const char* calibration_output_dir) {
  CalibrationRunSmokeResult out;

  if (!input_observations || input_observations[0] == '\0') {
    out.error = "input_observations is empty";
    return out;
  }
  if (!selection_output_dir || selection_output_dir[0] == '\0') {
    out.error = "selection_output_dir is empty";
    return out;
  }
  if (!calibration_output_dir || calibration_output_dir[0] == '\0') {
    out.error = "calibration_output_dir is empty";
    return out;
  }

  // Create output directories if missing (mirrors do_run_calibration behaviour).
  {
    std::error_code ec;
    std::filesystem::create_directories(selection_output_dir, ec);
    if (ec) {
      out.error = "failed to create selection output directory: " +
                  std::string(selection_output_dir) + " (" + ec.message() + ")";
      return out;
    }
  }
  {
    std::error_code ec;
    std::filesystem::create_directories(calibration_output_dir, ec);
    if (ec) {
      out.error = "failed to create calibration output directory: " +
                  std::string(calibration_output_dir) + " (" + ec.message() + ")";
      return out;
    }
  }

  // Step 1 — select-target-observations (max 100 views, default strategy).
  const std::string sel_cmd = build_select_command(
      input_observations, selection_output_dir,
      "uniform_by_observation_order", 100);

  std::string combined;
  out.selection_exit_code = run_command_capture(sel_cmd, combined);
  if (out.selection_exit_code != 0) {
    out.error = "select-target-observations failed (exit " +
                std::to_string(out.selection_exit_code) + "): " + combined;
    return out;
  }

  // Step 2 — camera-calibrate.
  const std::string sel_obs =
      (std::filesystem::path(selection_output_dir) / "target_observations.yaml")
          .string();
  const std::string cam_cfg = camera_config ? camera_config : "";
  const std::string cal_cmd = build_calibrate_command(
      sel_obs, cam_cfg, /*sensor_id*/ "",
      "opencv_pinhole", "pinhole", "default", calibration_output_dir);

  combined.clear();
  out.calibration_exit_code = run_command_capture(cal_cmd, combined);

  const std::string artifacts_path =
      (std::filesystem::path(calibration_output_dir) / "artifacts.yaml")
          .string();
  out.artifacts_exist = std::filesystem::is_regular_file(artifacts_path);
  out.artifacts_path  = artifacts_path;

  if (out.calibration_exit_code == 0 ||
      (out.calibration_exit_code == 3 && out.artifacts_exist)) {
    out.ok = true;
  } else {
    out.error = "camera-calibrate failed (exit " +
                std::to_string(out.calibration_exit_code) + "): " + combined;
  }
  return out;
}

}  // namespace mscal::gui::workbench
