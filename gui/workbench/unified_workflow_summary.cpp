// unified_workflow_summary.cpp — Reports / Export panel (M6j1).

#include "workbench/unified_workflow_summary.hpp"

#include "workbench/camera_calibration_run.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/imu_calibration_execution.hpp"
#include "workbench/imu_raw_preview.hpp"
#include "workbench/ui_util.hpp"

#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

namespace mscal::gui::workbench {
namespace {

// ---------------------------------------------------------------------------
// Module-level panel state (char buffers for ImGui InputText)
// ---------------------------------------------------------------------------

struct PanelState {
  char export_output_dir_input[512] = {};
  UnifiedWorkflowSummaryState summary;
};

PanelState& panel_state() {
  static PanelState s;
  return s;
}

// ---------------------------------------------------------------------------
// Artifact metadata helpers
// ---------------------------------------------------------------------------

// Load calibration_type / sensor_id / report_path from an artifacts.yaml.
// Returns false if the file cannot be loaded; fields may still be partially set.
bool load_artifact_metadata(const std::string& artifacts_yaml_path,
                             std::string& out_calibration_type,
                             std::string& out_sensor_id,
                             std::string& out_report_rel) {
  auto result = mscal::io::load_artifact_index_from_file(artifacts_yaml_path);
  if (!result.ok()) return false;
  const auto& idx = result.value();
  out_calibration_type = idx.calibration_type.empty() ? "unknown" : idx.calibration_type;
  out_sensor_id        = idx.sensor_id;
  auto it = idx.named.find("calibration_report");
  if (it != idx.named.end()) out_report_rel = it->second;
  return true;
}

// ---------------------------------------------------------------------------
// Collect summaries from live run states
// ---------------------------------------------------------------------------

UnifiedArtifactSummary collect_camera_summary() {
  UnifiedArtifactSummary s;
  const auto* run = get_calibration_run_state();
  if (!run || run->generated_artifacts_path.empty()) {
    s.status_message = "not started";
    return s;
  }

  s.artifact_path = run->generated_artifacts_path;
  s.available     = true;

  if (run->status == CameraCalibrationRunStatus::Succeeded) {
    s.status_message = "calibrated - artifacts available";
  } else if (run->status == CameraCalibrationRunStatus::Failed) {
    s.status_message = "calibration failed - partial artifacts may exist";
  } else {
    s.status_message = "artifacts available";
  }

  std::string report_rel;
  load_artifact_metadata(s.artifact_path, s.calibration_type, s.sensor_id, report_rel);

  if (!report_rel.empty()) {
    namespace fs = std::filesystem;
    auto report_path =
        (fs::path(s.artifact_path).parent_path() / report_rel).string();
    if (fs::is_regular_file(report_path)) s.report_path = report_path;
  }

  return s;
}

UnifiedArtifactSummary collect_imu_summary() {
  UnifiedArtifactSummary s;
  const auto* exec = get_imu_calibration_execution_state();
  if (!exec || exec->generated_artifact_dir.empty()) {
    s.status_message = "not started";
    return s;
  }

  namespace fs = std::filesystem;
  const auto& dir = exec->generated_artifact_dir;
  if (!fs::is_directory(dir)) {
    s.status_message = "artifact dir not found";
    return s;
  }

  s.artifact_path = dir;
  s.available     = true;
  s.calibration_type = "imu_allan";

  if (exec->status == ImuCalibrationRunStatus::Succeeded) {
    s.status_message = "calibrated - artifacts available";
  } else if (exec->status == ImuCalibrationRunStatus::Failed) {
    s.status_message = "calibration failed - partial artifacts may exist";
  } else {
    s.status_message = "artifacts available";
  }

  // Read artifacts.yaml for sensor_id and report path.
  auto arts_path = (fs::path(dir) / "artifacts.yaml").string();
  std::string report_rel;
  std::string cal_type_from_file;
  if (load_artifact_metadata(arts_path, cal_type_from_file, s.sensor_id, report_rel)) {
    if (!cal_type_from_file.empty() && cal_type_from_file != "unknown")
      s.calibration_type = cal_type_from_file;
  }

  if (!report_rel.empty()) {
    auto report_path = (fs::path(dir) / report_rel).string();
    if (fs::is_regular_file(report_path)) s.report_path = report_path;
  } else {
    // Fallback: look for calibration_report.md directly.
    auto default_report = (fs::path(dir) / "calibration_report.md").string();
    if (fs::is_regular_file(default_report)) s.report_path = default_report;
  }

  return s;
}

// ---------------------------------------------------------------------------
// Camera workflow status label
// ---------------------------------------------------------------------------

const char* camera_status_label() {
  const auto* run = get_calibration_run_state();
  if (!run) return "not started";
  switch (run->status) {
    case CameraCalibrationRunStatus::Idle:
      return run->generated_artifacts_path.empty() ? "not started"
                                                   : "artifacts available";
    case CameraCalibrationRunStatus::Ready:          return "ready to calibrate";
    case CameraCalibrationRunStatus::RunningSelection:  return "running selection...";
    case CameraCalibrationRunStatus::RunningCalibration: return "running calibration...";
    case CameraCalibrationRunStatus::Succeeded:      return "calibrated - artifacts available";
    case CameraCalibrationRunStatus::Failed:         return "calibration failed";
  }
  return "unknown";
}

const char* imu_status_label() {
  const auto* exec = get_imu_calibration_execution_state();
  if (!exec) return "not started";
  switch (exec->status) {
    case ImuCalibrationRunStatus::Idle:
      return exec->generated_artifact_dir.empty() ? "not started"
                                                   : "artifacts available";
    case ImuCalibrationRunStatus::Running:    return "running imu-calibrate...";
    case ImuCalibrationRunStatus::Succeeded:  return "calibrated - artifacts available";
    case ImuCalibrationRunStatus::Failed:     return "calibration failed";
  }
  return "unknown";
}

// ---------------------------------------------------------------------------
// Export writer helpers
// ---------------------------------------------------------------------------

bool write_manifest_yaml(const std::string& path,
                          const UnifiedArtifactSummary& cam,
                          const UnifiedArtifactSummary& imu) {
  std::ofstream f(path);
  if (!f.is_open()) return false;

  f << "schema: mscal.unified_calibration_summary.v1\n";
  f << "\n";

  f << "camera:\n";
  if (cam.available) {
    f << "  artifact_path: \"" << cam.artifact_path << "\"\n";
    f << "  calibration_type: \"" << cam.calibration_type << "\"\n";
    f << "  sensor_id: \"" << cam.sensor_id << "\"\n";
    f << "  report_path: \"" << cam.report_path << "\"\n";
    f << "  status: \"" << cam.status_message << "\"\n";
  } else {
    f << "  available: false\n";
    f << "  status: \"" << cam.status_message << "\"\n";
  }

  f << "\n";
  f << "imu:\n";
  if (imu.available) {
    f << "  artifact_path: \"" << imu.artifact_path << "\"\n";
    f << "  calibration_type: \"" << imu.calibration_type << "\"\n";
    f << "  sensor_id: \"" << imu.sensor_id << "\"\n";
    f << "  report_path: \"" << imu.report_path << "\"\n";
    f << "  status: \"" << imu.status_message << "\"\n";
  } else {
    f << "  available: false\n";
    f << "  status: \"" << imu.status_message << "\"\n";
  }

  f << "\n";
  f << "notes:\n";
  if (!cam.available) f << "  - camera artifacts not available\n";
  if (!imu.available) f << "  - imu artifacts not available\n";
  if (cam.available && imu.available) f << "  - all components available\n";

  return f.good();
}

bool write_summary_markdown(const std::string& path,
                             const UnifiedArtifactSummary& cam,
                             const UnifiedArtifactSummary& imu,
                             const std::string& manifest_path) {
  std::ofstream f(path);
  if (!f.is_open()) return false;

  f << "# Unified Camera + IMU Calibration Summary\n\n";
  f << "Generated by mscal workbench (M6j1).\n\n";

  f << "---\n\n";
  f << "## Camera Calibration\n\n";
  if (cam.available) {
    f << "- **Status:** " << cam.status_message << "\n";
    f << "- **Artifact path:** `" << cam.artifact_path << "`\n";
    f << "- **Calibration type:** " << cam.calibration_type << "\n";
    if (!cam.sensor_id.empty()) f << "- **Sensor ID:** " << cam.sensor_id << "\n";
    if (!cam.report_path.empty()) f << "- **Report:** `" << cam.report_path << "`\n";
  } else {
    f << "Camera calibration artifacts not available.\n";
    f << "Run the Camera Calibration workflow to generate artifacts.\n";
  }

  f << "\n---\n\n";
  f << "## IMU Calibration\n\n";
  if (imu.available) {
    f << "- **Status:** " << imu.status_message << "\n";
    f << "- **Artifact directory:** `" << imu.artifact_path << "`\n";
    f << "- **Calibration type:** " << imu.calibration_type << "\n";
    if (!imu.sensor_id.empty()) f << "- **Sensor ID:** " << imu.sensor_id << "\n";
    if (!imu.report_path.empty()) f << "- **Report:** `" << imu.report_path << "`\n";
  } else {
    f << "IMU calibration artifacts not available.\n";
    f << "Run the IMU Calibration workflow to generate artifacts.\n";
  }

  f << "\n---\n\n";
  f << "## Generated Files\n\n";
  f << "- **Manifest:** `" << manifest_path << "`\n";
  f << "- **Summary:** `" << path << "`\n";

  f << "\n---\n\n";
  f << "## Known Limitations\n\n";
  f << "- No stereo or camera-IMU extrinsic calibration in Phase 1\n";
  f << "- No unified session persistence\n";
  f << "- No one-click full pipeline\n";
  f << "- Detector / calibration / imu-calibrate execution is synchronous (blocking)\n";
  f << "- No live camera or IMU streaming\n";
  f << "- Old artifact bundles may lack `calibration_type` (shown as `unknown`)\n";

  return f.good();
}

// ---------------------------------------------------------------------------
// Panel draw helpers
// ---------------------------------------------------------------------------

void draw_artifact_card(const char* label, const UnifiedArtifactSummary& s) {
  ImGui::PushID(label);
  if (ImGui::BeginTable(label, 2,
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV,
        ImVec2(0.0f, 0.0f))) {
    ImGui::TableSetupColumn("Field",  ImGuiTableColumnFlags_WidthFixed, 120.0f);
    ImGui::TableSetupColumn("Value",  ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();

    auto row = [](const char* field, const char* value) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(field);
      ImGui::TableSetColumnIndex(1);
      if (value && value[0]) ImGui::TextWrapped("%s", value);
      else ImGui::TextDisabled("(none)");
    };

    row("status",           s.status_message.c_str());
    row("calibration_type", s.calibration_type.c_str());
    row("sensor_id",        s.sensor_id.c_str());
    row("artifact path",    s.artifact_path.c_str());
    row("report path",      s.report_path.c_str());

    ImGui::EndTable();
  }
  ImGui::PopID();
}

}  // namespace

// ---------------------------------------------------------------------------
// Public panel
// ---------------------------------------------------------------------------

void draw_unified_workflow_summary_panel() {
  auto& ps = panel_state();

  // Refresh summaries from live run state each frame.
  auto& state = ps.summary;
  state.camera = collect_camera_summary();
  state.imu    = collect_imu_summary();

  draw_page_title(
      "Reports / Export",
      "Generate a unified summary from Camera and IMU calibration results.");

  // ---- Workflow Overview: side-by-side status cards (M6j5) ----------------
  // M6j7: status shown as a readable text badge; cards stack on narrow
  // viewports.
  ImGui::SeparatorText("Workflow Overview");

  const int overview_columns = use_narrow_layout(560.0f) ? 1 : 2;
  if (ImGui::BeginTable("##overview_cards", overview_columns,
                        ImGuiTableFlags_SizingStretchSame)) {
    ImGui::TableNextColumn();
    draw_section_card_begin("##overview_cam", "Camera Calibration");
    draw_badge(camera_status_label(),
               state.camera.available ? ImVec4(0.4f, 0.9f, 0.4f, 1.0f)
                                      : ImVec4(0.7f, 0.7f, 0.7f, 1.0f));
    draw_section_card_end();

    ImGui::TableNextColumn();
    draw_section_card_begin("##overview_imu", "IMU Calibration");
    draw_badge(imu_status_label(),
               state.imu.available ? ImVec4(0.4f, 0.9f, 0.4f, 1.0f)
                                   : ImVec4(0.7f, 0.7f, 0.7f, 1.0f));
    draw_section_card_end();

    ImGui::EndTable();
  }

  ImGui::Spacing();

  // ---- Artifact Summary --------------------------------------------------
  ImGui::SeparatorText("Artifact Summary");

  if (ImGui::CollapsingHeader("Camera Artifacts",
        ImGuiTreeNodeFlags_DefaultOpen)) {
    if (state.camera.available) {
      draw_artifact_card("##cam_card", state.camera);
    } else {
      ImGui::TextDisabled("No camera artifacts available.");
      ImGui::TextDisabled("Complete the Camera Calibration workflow first.");
    }
  }

  if (ImGui::CollapsingHeader("IMU Artifacts",
        ImGuiTreeNodeFlags_DefaultOpen)) {
    if (state.imu.available) {
      draw_artifact_card("##imu_card", state.imu);
    } else {
      ImGui::TextDisabled("No IMU artifacts available.");
      ImGui::TextDisabled("Complete the IMU Calibration workflow first.");
    }
  }

  ImGui::Spacing();

  // ---- Export Summary Package --------------------------------------------
  draw_section_card_begin("##export_card", "Export Summary Package");
  ImGui::TextWrapped(
      "Writes a lightweight manifest YAML and Markdown summary referencing "
      "existing artifact paths. No data files are copied.");
  ImGui::Spacing();

  if (state.camera.available && ps.export_output_dir_input[0] == '\0') {
    if (const auto* guided = get_guided_camera_workflow()) {
      const std::string reports =
          managed_camera_workspace(guided->session_name).reports.string();
      const std::size_t n =
          std::min(reports.size(), sizeof(ps.export_output_dir_input) - 1);
      std::memcpy(ps.export_output_dir_input, reports.c_str(), n);
      ps.export_output_dir_input[n] = '\0';
    }
  }
  if (state.imu.available && ps.export_output_dir_input[0] == '\0') {
    if (const auto* guided = get_guided_imu_workflow()) {
      const std::string reports =
          managed_imu_workspace(guided->session_name).reports.string();
      const std::size_t n =
          std::min(reports.size(), sizeof(ps.export_output_dir_input) - 1);
      std::memcpy(ps.export_output_dir_input, reports.c_str(), n);
      ps.export_output_dir_input[n] = '\0';
    }
  }

  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::SelectFolder;
    opt.default_path     = default_session_output_dir("unified-report");
    opt.show_use_default = true;
    draw_path_picker_row("Output directory", ps.export_output_dir_input,
                         sizeof(ps.export_output_dir_input), opt);
  }

  ImGui::Spacing();

  const bool can_export =
      ps.export_output_dir_input[0] != '\0' &&
      (state.camera.available || state.imu.available);
  const char* export_reason =
      ps.export_output_dir_input[0] == '\0'
          ? "Set an output directory first."
          : "Run a Camera or IMU calibration first - no artifacts available.";

  if (draw_primary_action_button("Generate Summary Package", can_export,
                                 export_reason)) {
    state.error_message.clear();
    state.status_message.clear();
    state.generated_manifest_path.clear();
    state.generated_markdown_report_path.clear();

    std::string norm_error;
    const std::string out_dir =
        normalized_picker_path(ps.export_output_dir_input, &norm_error);
    std::error_code ec;
    if (norm_error.empty()) {
      std::filesystem::create_directories(out_dir, ec);
    }
    if (!norm_error.empty()) {
      state.error_message = "output directory error: " + norm_error;
    } else if (ec) {
      state.error_message =
          "cannot create output directory: " + ec.message();
    } else {
      auto manifest_path =
          (std::filesystem::path(out_dir) / "unified_calibration_manifest.yaml")
              .string();
      auto markdown_path =
          (std::filesystem::path(out_dir) / "unified_calibration_summary.md")
              .string();

      bool ok_manifest = write_manifest_yaml(manifest_path, state.camera, state.imu);
      bool ok_markdown = write_summary_markdown(markdown_path, state.camera,
                                                 state.imu, manifest_path);
      if (ok_manifest && ok_markdown) {
        state.generated_manifest_path         = manifest_path;
        state.generated_markdown_report_path  = markdown_path;
        state.status_message                  = "export complete";
      } else {
        state.error_message = "failed to write one or more output files";
      }
    }
  }
  if (!can_export) {
    ImGui::SameLine();
    ImGui::TextDisabled(
        ps.export_output_dir_input[0] == '\0'
            ? "(set output directory)"
            : "(no artifacts available)");
  }

  if (!state.error_message.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                       "%s", state.error_message.c_str());
  }
  if (!state.status_message.empty()) {
    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f),
                       "%s", state.status_message.c_str());
  }

  if (!state.generated_manifest_path.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted("Generated files:");
    ImGui::BulletText("%s", state.generated_manifest_path.c_str());
    ImGui::BulletText("%s", state.generated_markdown_report_path.c_str());
  }
  draw_section_card_end();
}

// ---------------------------------------------------------------------------
// Headless smoke
// ---------------------------------------------------------------------------

UnifiedExportSmokeResult smoke_run_unified_export(
    const char* camera_artifact_path,
    const char* imu_artifact_dir,
    const char* export_dir) {
  UnifiedExportSmokeResult r;

  if (!export_dir || export_dir[0] == '\0') {
    r.error = "export_dir is required";
    return r;
  }

  // Build summaries from paths rather than live run state.
  UnifiedArtifactSummary cam;
  if (camera_artifact_path && camera_artifact_path[0] != '\0') {
    cam.artifact_path = camera_artifact_path;
    cam.available     = true;
    cam.status_message = "artifact path provided";
    std::string report_rel;
    load_artifact_metadata(camera_artifact_path, cam.calibration_type,
                            cam.sensor_id, report_rel);
    if (!report_rel.empty()) {
      namespace fs = std::filesystem;
      auto rp = (fs::path(camera_artifact_path).parent_path() / report_rel).string();
      if (fs::is_regular_file(rp)) cam.report_path = rp;
    }
  } else {
    cam.status_message = "not provided";
  }

  UnifiedArtifactSummary imu;
  if (imu_artifact_dir && imu_artifact_dir[0] != '\0') {
    namespace fs = std::filesystem;
    if (fs::is_directory(imu_artifact_dir)) {
      imu.artifact_path  = imu_artifact_dir;
      imu.available      = true;
      imu.status_message = "artifact dir provided";
      imu.calibration_type = "imu_allan";
      auto arts = (fs::path(imu_artifact_dir) / "artifacts.yaml").string();
      std::string report_rel;
      std::string cal_type;
      if (load_artifact_metadata(arts, cal_type, imu.sensor_id, report_rel)) {
        if (!cal_type.empty() && cal_type != "unknown") imu.calibration_type = cal_type;
      }
      if (!report_rel.empty()) {
        auto rp = (fs::path(imu_artifact_dir) / report_rel).string();
        if (fs::is_regular_file(rp)) imu.report_path = rp;
      } else {
        auto default_rp = (fs::path(imu_artifact_dir) / "calibration_report.md").string();
        if (fs::is_regular_file(default_rp)) imu.report_path = default_rp;
      }
    } else {
      imu.status_message = "artifact dir not found";
    }
  } else {
    imu.status_message = "not provided";
  }

  std::error_code ec;
  std::filesystem::create_directories(export_dir, ec);
  if (ec) {
    r.error = "cannot create export_dir: " + ec.message();
    return r;
  }

  auto manifest_path =
      (std::filesystem::path(export_dir) / "unified_calibration_manifest.yaml")
          .string();
  auto markdown_path =
      (std::filesystem::path(export_dir) / "unified_calibration_summary.md")
          .string();

  r.manifest_written = write_manifest_yaml(manifest_path, cam, imu);
  r.markdown_written = write_summary_markdown(markdown_path, cam, imu, manifest_path);

  if (!r.manifest_written) {
    r.error = "failed to write manifest YAML";
    return r;
  }
  if (!r.markdown_written) {
    r.error = "failed to write summary Markdown";
    return r;
  }

  r.manifest_path = manifest_path;
  r.markdown_path = markdown_path;
  r.ok            = true;
  return r;
}

}  // namespace mscal::gui::workbench
