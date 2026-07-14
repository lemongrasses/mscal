// imu_calibration_execution.cpp — IMU calibration execution hook (M6i4).

#include "workbench/imu_calibration_execution.hpp"

#include "workbench/camera_cli_utils.hpp"
#include "workbench/imu_allan_curve_preview.hpp"
#include "workbench/imu_raw_preview.hpp"
#include "workbench/ui_util.hpp"
#include "workbench/workbench_shell.hpp"

#include <imgui.h>

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

namespace mscal::gui::workbench {
namespace {

ImuCalibrationExecutionState& exec_state() {
  static ImuCalibrationExecutionState s;
  return s;
}

std::string build_imu_calibrate_command(const ImuCalibrationExecutionState& st) {
  const std::string cli = find_mscal_cli_binary();
  return cli + " imu-calibrate"
       + " --imu "        + shell_quote(st.imu_input_path_input)
       + " --imu-format " + shell_quote(st.imu_format_input)
       + " --sensor-id "  + shell_quote(st.sensor_id_input)
       + " --out "        + shell_quote(st.output_dir_input)
       + " --run-id "     + shell_quote(st.run_id_input)
       + " --profile "    + shell_quote(st.profile_input);
}

void do_run_imu_calibrate() {
  auto& st = exec_state();

  // Clear run state.
  st.exit_code = -1;
  st.command_line.clear();
  st.stdout_text.clear();
  st.stderr_text.clear();
  st.generated_artifact_dir.clear();
  st.generated_allan_curve_path.clear();
  st.generated_noise_summary_path.clear();
  st.status_message.clear();
  st.error_message.clear();

  const auto* guided = get_guided_imu_workflow();
  if (guided == nullptr) {
    st.status = ImuCalibrationRunStatus::Failed;
    st.error_message = "Guided IMU configuration is unavailable.";
    return;
  }
  const auto prepared = prepare_guided_imu_workspace(*guided);
  if (!prepared.ok) {
    st.status = ImuCalibrationRunStatus::Failed;
    st.error_message = prepared.error;
    return;
  }
  std::snprintf(st.imu_input_path_input, sizeof(st.imu_input_path_input), "%s",
                prepared.input_path.c_str());
  std::snprintf(st.output_dir_input, sizeof(st.output_dir_input), "%s",
                prepared.output_dir.c_str());
  std::snprintf(st.sensor_id_input, sizeof(st.sensor_id_input), "%s",
                guided->sensor_id.c_str());
  std::snprintf(st.imu_format_input, sizeof(st.imu_format_input), "%s", "csv");
  std::snprintf(st.run_id_input, sizeof(st.run_id_input), "%s",
                guided->run_id.c_str());
  std::snprintf(st.profile_input, sizeof(st.profile_input), "%s",
                guided->profile.c_str());

  if (st.imu_input_path_input[0] == '\0') {
    st.status      = ImuCalibrationRunStatus::Failed;
    st.error_message = "IMU input path is empty.";
    return;
  }
  if (st.output_dir_input[0] == '\0') {
    st.status      = ImuCalibrationRunStatus::Failed;
    st.error_message = "Output directory is empty.";
    return;
  }

  // Normalize paths (expand "~", resolve relative) before any directory is
  // created, so a literal "./~" output directory can never appear (M6j6).
  {
    std::string norm_error;
    const std::string in_norm =
        normalized_picker_path(st.imu_input_path_input, &norm_error);
    if (!norm_error.empty()) {
      st.status        = ImuCalibrationRunStatus::Failed;
      st.error_message = "IMU input path error: " + norm_error;
      return;
    }
    std::snprintf(st.imu_input_path_input, sizeof(st.imu_input_path_input),
                  "%s", in_norm.c_str());

    const std::string out_norm =
        normalized_picker_path(st.output_dir_input, &norm_error);
    if (!norm_error.empty()) {
      st.status        = ImuCalibrationRunStatus::Failed;
      st.error_message = "Output directory error: " + norm_error;
      return;
    }
    std::snprintf(st.output_dir_input, sizeof(st.output_dir_input), "%s",
                  out_norm.c_str());
  }

  // Create output directory.
  {
    std::error_code ec;
    std::filesystem::create_directories(st.output_dir_input, ec);
    if (ec) {
      st.status        = ImuCalibrationRunStatus::Failed;
      st.error_message = "Failed to create output directory: "
                         + std::string(st.output_dir_input)
                         + " (" + ec.message() + ")";
      return;
    }
  }

  st.command_line = build_imu_calibrate_command(st);
  st.status       = ImuCalibrationRunStatus::Running;

  std::string combined;
  st.exit_code = run_command_capture(st.command_line, combined);
  st.stdout_text = combined;  // popen merges stdout+stderr via 2>&1

  const std::string out_dir(st.output_dir_input);

  if (st.exit_code == 0) {
    st.status              = ImuCalibrationRunStatus::Succeeded;
    st.generated_artifact_dir = out_dir;
    st.generated_allan_curve_path =
        (std::filesystem::path(out_dir) / "allan_curve.csv").string();

    const auto csv_summary =
        std::filesystem::path(out_dir) / "allan_noise_summary.csv";
    if (std::filesystem::is_regular_file(csv_summary)) {
      st.generated_noise_summary_path = csv_summary.string();
    }

    char buf[256];
    std::snprintf(buf, sizeof(buf), "imu-calibrate succeeded (exit 0)");
    st.status_message = buf;

    if (st.auto_load_allan_artifacts) {
      trigger_imu_allan_load_from_dir(out_dir);
      workbench_load_artifact_directory(out_dir.c_str());
    }
  } else {
    st.status        = ImuCalibrationRunStatus::Failed;
    st.error_message = "imu-calibrate exited with code "
                       + std::to_string(st.exit_code);
  }
}

// Attempt to pre-fill imu_input_path from the current raw preview state.
void maybe_prefill_imu_input() {
  auto& st = exec_state();
  if (st.imu_input_path_input[0] != '\0') return;
  const auto* raw = get_imu_raw_preview_state();
  if (raw && raw->loaded && !raw->samples.empty()) {
    // raw preview stores the path in its own char buffer — read indirectly
    // via a dedicated accessor (we only prefill once on first draw).
  }
  // Prefill is a best-effort UI convenience; the user can type the path.
}

// ---------------------------------------------------------------------------
// UI sections
// ---------------------------------------------------------------------------

void draw_run_inputs_section() {
  auto& st = exec_state();
  auto* guided = get_guided_imu_workflow();

  if (!ImGui::CollapsingHeader("Advanced calibration overrides")) return;
  ImGui::TextDisabled(
      "Guided input and sensor settings take precedence. The output override "
      "is used only when enabled.");
  if (guided != nullptr) {
    ImGui::Checkbox("Override managed calibration output",
                    &guided->use_calibration_output_override);
    if (guided->use_calibration_output_override) {
      static char output_override[512] = {};
      if (guided->calibration_output_override != output_override) {
        std::snprintf(output_override, sizeof(output_override), "%s",
                      guided->calibration_output_override.c_str());
      }
      PathPickerOptions opt;
      opt.mode = PathPickerMode::SelectFolder;
      opt.default_path = default_session_output_dir("imu/calibration");
      opt.show_use_default = true;
      if (draw_path_picker_row("Calibration output override", output_override,
                               sizeof(output_override), opt)) {
        guided->calibration_output_override = output_override;
      }
    }
    ImGui::SetNextItemWidth(120.0f);
    static char profile[64] = "default";
    if (guided->profile != profile) {
      std::snprintf(profile, sizeof(profile), "%s", guided->profile.c_str());
    }
    if (ImGui::InputText("Profile", profile, sizeof(profile))) {
      guided->profile = profile;
    }
    ImGui::SetNextItemWidth(-1.0f);
    static char run_id[64] = "gui_imu_calibration";
    if (guided->run_id != run_id) {
      std::snprintf(run_id, sizeof(run_id), "%s", guided->run_id.c_str());
    }
    if (ImGui::InputText("Run ID", run_id, sizeof(run_id))) {
      guided->run_id = run_id;
    }
  }
  ImGui::Checkbox("Auto-load results after run",
                  &st.auto_load_allan_artifacts);
}

void draw_command_preview_and_button() {
  auto& st = exec_state();

  if (ImGui::CollapsingHeader("Generated command inspection")) {
    const auto* guided = get_guided_imu_workflow();
    if (guided != nullptr) {
      const auto prepared = prepare_guided_imu_workspace(*guided);
      if (prepared.ok) {
        ImuCalibrationExecutionState preview_state = st;
        std::snprintf(preview_state.imu_input_path_input,
                      sizeof(preview_state.imu_input_path_input), "%s",
                      prepared.input_path.c_str());
        std::snprintf(preview_state.output_dir_input,
                      sizeof(preview_state.output_dir_input), "%s",
                      prepared.output_dir.c_str());
        std::snprintf(preview_state.sensor_id_input,
                      sizeof(preview_state.sensor_id_input), "%s",
                      guided->sensor_id.c_str());
        ImGui::TextWrapped("%s",
                           build_imu_calibrate_command(preview_state).c_str());
      } else {
        ImGui::TextDisabled("%s", prepared.error.c_str());
      }
    }
  }

  ImGui::Spacing();

  const auto* raw = get_imu_raw_preview_state();
  const bool can_run = raw != nullptr && raw->loaded &&
                       st.status != ImuCalibrationRunStatus::Running;

  if (!can_run) ImGui::BeginDisabled();
  if (ImGui::Button("Calibrate")) {
    do_run_imu_calibrate();
  }
  if (!can_run) {
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      if (st.status == ImuCalibrationRunStatus::Running) {
        ImGui::SetTooltip("imu-calibrate is running.");
      } else if (raw == nullptr || !raw->loaded) {
        ImGui::SetTooltip("Load / Preview the guided IMU CSV first.");
      } else {
        ImGui::SetTooltip("Complete the guided IMU settings.");
      }
    }
  }
}

void draw_status_section() {
  const auto& st = exec_state();

  if (st.status == ImuCalibrationRunStatus::Idle) return;

  ImGui::Spacing();

  switch (st.status) {
    case ImuCalibrationRunStatus::Running:
      ImGui::TextColored({1.0f, 0.8f, 0.3f, 1.0f}, "Running imu-calibrate...");
      break;
    case ImuCalibrationRunStatus::Succeeded:
      ImGui::TextColored({0.4f, 1.0f, 0.5f, 1.0f}, "%s",
                         st.status_message.c_str());
      break;
    case ImuCalibrationRunStatus::Failed:
      ImGui::TextColored({1.0f, 0.4f, 0.4f, 1.0f}, "%s",
                         st.error_message.c_str());
      break;
    default:
      break;
  }

  if (st.exit_code >= 0) {
    ImGui::Text("Exit code: %d", st.exit_code);
  }

  if (!st.generated_artifact_dir.empty()) {
    // Long output paths are clipped with a full-value tooltip (M6j7).
    ImGui::TextDisabled("Artifacts:");
    draw_value_ellipsized(st.generated_artifact_dir.c_str());
    ImGui::TextDisabled("allan_curve.csv:");
    draw_value_ellipsized(st.generated_allan_curve_path.c_str());
  }

  if (!st.stdout_text.empty()) {
    if (ImGui::TreeNode("stdout_text##imu_cal_exe_out")) {
      ImGui::TextUnformatted(st.stdout_text.c_str());
      ImGui::TreePop();
    }
  }
  if (!st.stderr_text.empty()) {
    if (ImGui::TreeNode("stderr_text##imu_cal_exe_err")) {
      ImGui::TextUnformatted(st.stderr_text.c_str());
      ImGui::TreePop();
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

void draw_imu_calibration_execution_section() {
  maybe_prefill_imu_input();

  ImGui::SeparatorText("5. Calibrate");
  ImGui::TextDisabled("Blocking - GUI freezes while imu-calibrate runs.");

  draw_run_inputs_section();
  draw_command_preview_and_button();
  draw_status_section();
}

const ImuCalibrationExecutionState* get_imu_calibration_execution_state() {
  return &exec_state();
}

ImuCalibrateSmokeResult smoke_run_imu_calibrate(
    const char* imu_input,
    const char* output_dir,
    const char* sensor_id,
    const char* profile) {
  ImuCalibrateSmokeResult out;

  if (!imu_input || imu_input[0] == '\0') {
    out.error = "imu_input is empty";
    return out;
  }
  if (!output_dir || output_dir[0] == '\0') {
    out.error = "output_dir is empty";
    return out;
  }

  // Create output directory.
  {
    std::error_code ec;
    std::filesystem::create_directories(output_dir, ec);
    if (ec) {
      out.error = "Failed to create output_dir: " + std::string(output_dir)
                  + " (" + ec.message() + ")";
      return out;
    }
  }

  // Build and run imu-calibrate.
  const std::string cli = find_mscal_cli_binary();
  const std::string cmd = cli + " imu-calibrate"
      + " --imu "        + shell_quote(imu_input)
      + " --imu-format " + shell_quote("auto")
      + " --sensor-id "  + shell_quote(sensor_id ? sensor_id : "imu0")
      + " --out "        + shell_quote(output_dir)
      + " --run-id "     + shell_quote("gui_smoke")
      + " --profile "    + shell_quote(profile ? profile : "default");

  std::string combined;
  out.exit_code = run_command_capture(cmd, combined);

  if (out.exit_code != 0) {
    out.error = "imu-calibrate exited " + std::to_string(out.exit_code)
                + ": " + combined.substr(0, 400);
    return out;
  }

  out.artifact_dir       = output_dir;
  out.allan_curve_exists = std::filesystem::is_regular_file(
      std::filesystem::path(output_dir) / "allan_curve.csv");

  if (!out.allan_curve_exists) {
    out.error = "imu-calibrate succeeded but allan_curve.csv not found";
    return out;
  }

  out.ok = true;
  return out;
}

}  // namespace mscal::gui::workbench
