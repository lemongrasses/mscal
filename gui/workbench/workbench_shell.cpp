// workbench_shell.cpp — native mscal workbench (M5f–M6j5).
// M6j5: mockup-driven GUI layout — fixed root window with left sidebar
// navigation and card-style pages (no docking, no floating workflow windows).

#include "workbench/workbench_shell.hpp"

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/calibration_session.hpp"
#include "workbench/camera_calibration_run.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/workbench_status.hpp"
#include "workbench/artifact_load_ux.hpp"
#include "workbench/camera_panel.hpp"
#include "workbench/imu_calibration_execution.hpp"
#include "workbench/imu_allan_curve_preview.hpp"
#include "workbench/imu_panel.hpp"
#include "workbench/imu_raw_preview.hpp"
#include "workbench/camera_overlay_session_status.hpp"
#include "workbench/native_file_dialog.hpp"
#include "workbench/session_file_loader.hpp"
#include "workbench/session_file_writer.hpp"
#include "workbench/ui_util.hpp"
#include "workbench/unified_workflow_summary.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <optional>
#include <string>

#include <imgui.h>

#include <mscal/capabilities.hpp>

namespace mscal::gui::workbench {
namespace {

enum class GuiSessionFileStatus {
  NotLoaded,
  Loaded,
  Failed,
};

enum class GuiSessionSaveStatus {
  None,
  Succeeded,
  Failed,
};

struct WorkbenchState {
  CalibrationWorkflowMode                active_mode{CalibrationWorkflowMode::Home};
  std::optional<CalibrationWorkflowMode> pending_mode;

  char path_input[512]{};
  LoadedArtifactBundle bundle{};
  bool                 has_bundle{false};
  bool                 show_about{false};
  char                 status_line[256]{"Ready"};
  SessionRecentPaths   recent_paths;
  int                  recent_combo_index{0};

  char                     session_path_input[512]{};
  LoadedGuiSessionDocument last_session{};
  bool                     has_session_attempt{false};
  GuiSessionFileStatus     session_status{GuiSessionFileStatus::NotLoaded};

  char                  session_save_path_input[512]{};
  char                  session_save_name_input[128]{};
  bool                  prefer_relative_paths{true};
  GuiSessionSaveStatus  save_status{GuiSessionSaveStatus::None};
  SaveGuiSessionResult  last_save_result{};
};

WorkbenchState& state() {
  static WorkbenchState s;
  return s;
}

void set_status(const char* msg) {
  std::snprintf(state().status_line, sizeof(state().status_line), "%s", msg);
}

void set_path_input(const char* path) {
  std::snprintf(state().path_input, sizeof(state().path_input), "%s", path);
}

void load_from_path_input() {
  // Normalize the typed path (expand "~", resolve relative against cwd).
  std::string norm_error;
  const std::string norm =
      normalized_picker_path(state().path_input, &norm_error);
  if (!norm_error.empty()) {
    set_status(("Artifact path error: " + norm_error).c_str());
    return;
  }
  std::filesystem::path path(norm);
  // Accept either the bundle directory or its artifacts.yaml file.
  if (std::filesystem::is_regular_file(path) &&
      path.filename() == "artifacts.yaml") {
    path = path.parent_path();
  }
  state().bundle     = load_artifact_bundle_summary(path);
  state().has_bundle = true;

  if (bundle_load_ok(state().bundle)) {
    autoload_camera_residuals_for_bundle(state().bundle);
    autoload_camera_calibration_report_for_bundle(state().bundle);
    state().recent_paths.push(state().bundle.directory.string());
    set_status(("Loaded " +
                std::string(artifact_bundle_type_name(state().bundle.type)) +
                ": " + state().bundle.directory.string())
                   .c_str());
  } else if (!state().bundle.errors.empty()) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "Load failed (%zu error%s)",
                  state().bundle.errors.size(),
                  state().bundle.errors.size() == 1 ? "" : "s");
    set_status(buf);
  } else {
    set_status("Failed to load artifact bundle");
  }
}

void set_path_and_load(const char* path) {
  set_path_input(path);
  load_from_path_input();
}

void load_gui_session_from_path(const char* session_path) {
  state().has_session_attempt = true;
  state().last_session        = load_gui_session_file(session_path);

  if (!gui_session_load_ok(state().last_session)) {
    state().session_status = GuiSessionFileStatus::Failed;
    set_status("Session file: parse failed");
    return;
  }

  if (state().last_session.document.session_type ==
      kGuiSessionTypeCameraCalibrationReview) {
    if (!apply_camera_calibration_review_session(state().last_session,
                                                 nullptr)) {
      state().session_status = GuiSessionFileStatus::Failed;
      set_status("Session file: apply failed");
      return;
    }
  }
  if (state().last_session.document.imu) {
    const auto& imu = *state().last_session.document.imu;
    if (imu.guided) {
      apply_guided_imu_workflow(*imu.guided, false);
    }
    if (!imu.artifact_bundle_dir.path.empty()) {
      std::filesystem::path path(imu.artifact_bundle_dir.path);
      if (path.is_relative()) {
        path = state().last_session.base_directory / path;
      }
      trigger_imu_allan_load_from_dir(path.string());
    }
  }

  state().session_status = GuiSessionFileStatus::Loaded;
  const auto& name = state().last_session.document.name;
  if (name.empty()) {
    set_status(("Session loaded (" +
                state().last_session.document.session_type + ")").c_str());
  } else {
    set_status(("Session loaded: " + name).c_str());
  }
}

void save_gui_session_from_inputs() {
  state().last_save_result = SaveGuiSessionResult{};
  state().save_status      = GuiSessionSaveStatus::Failed;

  if (!state().has_bundle || !bundle_load_ok(state().bundle)) {
    state().last_save_result.errors.push_back(
        "no calibration artifact bundle loaded");
    set_status("Session save failed: no artifact bundle");
    return;
  }
  if (state().session_save_path_input[0] == '\0') {
    state().last_save_result.errors.push_back("save session path is empty");
    set_status("Session save failed: empty path");
    return;
  }

  GuiSessionDocument doc;
  std::string name = state().session_save_name_input;
  if (name.empty()) {
    name = state().bundle.directory.filename().string();
  }

  const auto build =
      state().bundle.type == ArtifactBundleType::CameraCalibrate
          ? build_camera_gui_session_document(
                &doc, state().bundle.directory, name,
                workbench_camera_reprojection_views())
          : build_imu_gui_session_document(
                &doc, state().bundle.directory, name);
  state().last_save_result.warnings.insert(state().last_save_result.warnings.end(),
                                           build.warnings.begin(),
                                           build.warnings.end());
  if (!build.ok) {
    state().last_save_result.errors.insert(state().last_save_result.errors.end(),
                                           build.errors.begin(),
                                           build.errors.end());
    set_status("Session save failed: cannot build document");
    return;
  }

  std::string norm_error;
  const std::string norm =
      normalized_picker_path(state().session_save_path_input, &norm_error);
  if (!norm_error.empty()) {
    state().last_save_result.errors.push_back("save session path: " +
                                              norm_error);
    set_status("Session save failed: bad path");
    return;
  }
  const std::filesystem::path out_path(norm);
  auto save = save_gui_session_file(doc, out_path, state().prefer_relative_paths);
  state().last_save_result = save;
  if (!save.ok) {
    set_status("Session save failed");
    return;
  }

  state().save_status = GuiSessionSaveStatus::Succeeded;
  std::snprintf(state().session_path_input, sizeof(state().session_path_input), "%s",
                state().session_save_path_input);
  set_status(("Session saved: " + out_path.string()).c_str());
}

void draw_bundle_load_feedback(const LoadedArtifactBundle& b) {
  if (!state().has_bundle) {
    return;
  }

  ImGui::TextUnformatted("Resolved path:");
  ImGui::TextWrapped("%s", b.directory.string().c_str());

  if (!bundle_load_ok(b)) {
    ImGui::Spacing();
    ImGui::TextUnformatted("Load status: failed");
    if (!b.errors.empty()) {
      ImGui::TextUnformatted("Errors:");
      for (const auto& e : b.errors) {
        ImGui::BulletText("%s", e.c_str());
      }
    }
    if (!b.warnings.empty()) {
      ImGui::TextUnformatted("Warnings:");
      for (const auto& w : b.warnings) {
        ImGui::BulletText("%s", w.c_str());
      }
    }
    if (b.type == ArtifactBundleType::Unknown) {
      ImGui::Spacing();
      ImGui::TextUnformatted("Expected bundle contents:");
      ImGui::BulletText("%s", camera_bundle_expected_files_hint());
      ImGui::BulletText("%s", imu_bundle_expected_files_hint());
    }
    if (!b.files.empty()) {
      ImGui::Spacing();
      ImGui::TextUnformatted("Required artifact files:");
      if (ImGui::BeginTable("load_required_files", 2,
                            ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
        ImGui::TableSetupColumn("File");
        ImGui::TableSetupColumn("Status");
        ImGui::TableHeadersRow();
        for (const auto& f : b.files) {
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0);
          if (f.optional) {
            ImGui::Text("%s (optional)", f.name.c_str());
          } else {
            ImGui::TextUnformatted(f.name.c_str());
          }
          ImGui::TableSetColumnIndex(1);
          if (f.exists) {
            ImGui::TextUnformatted("present");
          } else if (f.optional) {
            ImGui::TextColored(ImVec4(0.75f, 0.75f, 0.35f, 1.0f),
                               "absent (optional)");
          } else {
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "missing");
          }
        }
        ImGui::EndTable();
      }
    }
  }
}

void draw_main_menu_bar() {
  if (!ImGui::BeginMainMenuBar()) {
    return;
  }

  if (ImGui::BeginMenu("File")) {
    if (ImGui::MenuItem("Open Artifact Directory...")) {
      load_from_path_input();
    }
    if (ImGui::MenuItem("Open Session...")) {
      load_gui_session_from_path(state().session_path_input);
    }
    if (ImGui::MenuItem("Save Session...")) {
      save_gui_session_from_inputs();
    }
    ImGui::EndMenu();
  }

  // M6j7: the M5f-era "View" menu (docking-panel placeholders) is gone; the
  // fixed sidebar is the only navigation surface.

  if (ImGui::BeginMenu("Help")) {
    if (ImGui::MenuItem("About mscal Workbench")) {
      state().show_about = true;
    }
    ImGui::EndMenu();
  }

  ImGui::EndMainMenuBar();
}

void draw_about_modal() {
  if (!state().show_about) {
    return;
  }
  ImGui::OpenPopup("About");
  if (ImGui::BeginPopupModal("About", &state().show_about,
                             ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::TextUnformatted("mscal Workbench");
    ImGui::Separator();
    ImGui::TextUnformatted("Native C++ calibration workbench (Phase 1).");
    ImGui::TextUnformatted(
        "M6j6: native file/folder dialogs (NFD-Extended) with editable "
        "path fields.");
    ImGui::Spacing();
    if (ImGui::Button("Close")) {
      state().show_about = false;
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
}

void draw_recent_paths_controls() {
  const auto& recent = state().recent_paths.paths();
  ImGui::TextUnformatted("Recent artifact directories");
  if (recent.empty()) {
    ImGui::TextDisabled("  (none yet - load a bundle to populate)");
    return;
  }

  if (state().recent_combo_index < 0 ||
      state().recent_combo_index >= static_cast<int>(recent.size())) {
    state().recent_combo_index = 0;
  }

  const char* preview = recent[static_cast<std::size_t>(state().recent_combo_index)]
                            .c_str();
  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::BeginCombo("##recent_paths", preview)) {
    for (int i = 0; i < static_cast<int>(recent.size()); ++i) {
      const bool selected = (i == state().recent_combo_index);
      if (ImGui::Selectable(recent[static_cast<std::size_t>(i)].c_str(),
                            selected)) {
        state().recent_combo_index = i;
      }
      // Long paths clip inside the combo; show the full value on hover.
      if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", recent[static_cast<std::size_t>(i)].c_str());
      }
      if (selected) {
        ImGui::SetItemDefaultFocus();
      }
    }
    ImGui::EndCombo();
  }
  if (ImGui::Button("Use selected recent")) {
    set_path_input(recent[static_cast<std::size_t>(state().recent_combo_index)]
                       .c_str());
  }
  ImGui::SameLine();
  if (ImGui::Button("Load selected recent")) {
    set_path_and_load(
        recent[static_cast<std::size_t>(state().recent_combo_index)].c_str());
  }
}

void draw_load_controls() {
  // Artifact bundle: browse for the bundle directory, or open its
  // artifacts.yaml directly (resolves to the parent bundle directory).
  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::SelectFolder;
    opt.require_existing = true;
    draw_path_picker_row("Artifact directory path", state().path_input,
                         sizeof(state().path_input), opt);
  }

  if (draw_action_button("Load", state().path_input[0] != '\0',
                         "Enter or browse an artifact directory first.")) {
    load_from_path_input();
  }
  ImGui::SameLine();
  {
    const bool dialogs_ok = native_file_dialogs_available();
    if (!dialogs_ok) ImGui::BeginDisabled(true);
    if (ImGui::Button("Open artifacts.yaml...")) {
      const FileDialogFilter yaml{"YAML", "yaml,yml"};
      const auto res = choose_open_file({&yaml, 1}, state().path_input);
      if (res.accepted) {
        set_path_and_load(res.path.c_str());
      } else if (!res.cancelled && !res.error.empty()) {
        set_status(("Dialog error: " + res.error).c_str());
      }
    }
    if (!dialogs_ok) {
      ImGui::EndDisabled();
      if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        ImGui::SetTooltip(
            "Native file dialogs are not available in this build.\n"
            "Type the bundle path manually.");
      }
    }
  }

  ImGui::Spacing();
  if (ImGui::Button("Load camera sample")) {
    set_path_and_load(kCameraArtifactSamplePath);
  }
  ImGui::SameLine();
  if (ImGui::Button("Load IMU sample")) {
    set_path_and_load(kImuArtifactSamplePath);
  }

  ImGui::Spacing();
  draw_recent_paths_controls();
}

void draw_session_file_controls() {
  ImGui::Spacing();
  ImGui::Separator();
  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::OpenFile;
    opt.filters          = {{"mscal session (*.mscal-session.yaml)",
                             "yaml,yml"}};
    opt.require_existing = true;
    draw_path_picker_row("Session file", state().session_path_input,
                         sizeof(state().session_path_input), opt);
  }

  if (draw_action_button("Load session", state().session_path_input[0] != '\0',
                         "Enter or browse a session file first.")) {
    std::string norm_error;
    const std::string norm =
        normalized_picker_path(state().session_path_input, &norm_error);
    if (!norm_error.empty()) {
      set_status(("Session path error: " + norm_error).c_str());
    } else {
      load_gui_session_from_path(norm.c_str());
    }
  }
  ImGui::SameLine();
  if (ImGui::Button("Load sample session")) {
    std::snprintf(state().session_path_input,
                  sizeof(state().session_path_input), "%s",
                  kSampleGuiSessionPath);
    load_gui_session_from_path(kSampleGuiSessionPath);
  }

  if (!state().has_session_attempt) {
    ImGui::TextDisabled("Session load: not loaded");
  } else {
    const auto& s = state().last_session;
    switch (state().session_status) {
      case GuiSessionFileStatus::Loaded:
        ImGui::TextUnformatted("Session load: loaded");
        break;
      case GuiSessionFileStatus::Failed:
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                           "Session load: failed");
        break;
      default:
        ImGui::TextDisabled("Session load: not loaded");
        break;
    }
    if (!s.document.session_type.empty()) {
      ImGui::Text("session_type: %s", s.document.session_type.c_str());
    }
    if (!s.document.name.empty()) {
      ImGui::Text("name: %s", s.document.name.c_str());
    }
    if (!s.session_path.empty()) {
      ImGui::TextWrapped("load path: %s", s.session_path.string().c_str());
    }
    for (const auto& e : s.errors) {
      ImGui::BulletText("%s", e.c_str());
    }
    if (!s.warnings.empty()) {
      ImGui::TextUnformatted("Load warnings:");
      for (const auto& w : s.warnings) {
        ImGui::BulletText("%s", w.c_str());
      }
    }
  }

  ImGui::Spacing();
  {
    PathPickerOptions opt;
    opt.mode         = PathPickerMode::SaveFile;
    opt.filters      = {{"mscal session (*.mscal-session.yaml)", "yaml,yml"}};
    opt.default_name = "session.mscal-session.yaml";
    draw_path_picker_row("Save session path", state().session_save_path_input,
                         sizeof(state().session_save_path_input), opt);
  }
  ImGui::TextUnformatted("Session name (optional)");
  ImGui::SetNextItemWidth(-1.0f);
  ImGui::InputText("##session_save_name", state().session_save_name_input,
                   sizeof(state().session_save_name_input));
  ImGui::Checkbox("Prefer relative paths", &state().prefer_relative_paths);

  const bool has_bundle =
      state().has_bundle && bundle_load_ok(state().bundle);
  const bool can_save = has_bundle &&
                        state().session_save_path_input[0] != '\0';
  const char* save_reason = !has_bundle
                                ? "Load a calibration artifact bundle first."
                                : "Enter a save session path.";
  if (draw_action_button("Save session", can_save, save_reason)) {
    save_gui_session_from_inputs();
  }

  switch (state().save_status) {
    case GuiSessionSaveStatus::Succeeded:
      ImGui::TextUnformatted("Session save: succeeded");
      break;
    case GuiSessionSaveStatus::Failed:
      ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                         "Session save: failed");
      break;
    default:
      ImGui::TextDisabled("Session save: not saved yet");
      break;
  }
  if (state().save_status != GuiSessionSaveStatus::None &&
      state().session_save_path_input[0] != '\0') {
    ImGui::TextWrapped("last save path: %s", state().session_save_path_input);
  }
  for (const auto& e : state().last_save_result.errors) {
    ImGui::BulletText("%s", e.c_str());
  }
  if (!state().last_save_result.warnings.empty()) {
    ImGui::TextUnformatted("Save warnings:");
    for (const auto& w : state().last_save_result.warnings) {
      ImGui::BulletText("%s", w.c_str());
    }
  }

  if (workbench_has_loaded_camera_bundle()) {
    const auto inputs = gather_overlay_session_inputs(
        workbench_camera_reprojection_views());
    const auto session_ready = compute_camera_overlay_session_status(inputs);
    const std::string next = camera_overlay_session_next_action(session_ready);
    if (!next.empty()) {
      ImGui::TextUnformatted("Next:");
      ImGui::SameLine();
      ImGui::TextWrapped("%s", next.c_str());
    }
  }
}

const char* home_camera_status_label() {
  const auto* run = get_calibration_run_state();
  if (run == nullptr) return "not started";
  if (run->status == CameraCalibrationRunStatus::Succeeded) return "calibrated";
  if (run->status == CameraCalibrationRunStatus::Failed) return "failed";
  if (!run->generated_artifacts_path.empty()) return "artifacts available";
  return "not started";
}

const char* home_imu_status_label() {
  const auto* exec = get_imu_calibration_execution_state();
  if (exec == nullptr) return "not started";
  if (exec->status == ImuCalibrationRunStatus::Succeeded) return "calibrated";
  if (exec->status == ImuCalibrationRunStatus::Failed) return "failed";
  if (!exec->generated_artifact_dir.empty()) return "artifacts available";
  return "not started";
}

void draw_home_workflow_card(const char* id, const char* title,
                             const char* workflow_text, const char* status,
                             const char* button_label,
                             CalibrationWorkflowMode target_mode) {
  draw_section_card_begin(id, title);
  ImGui::TextWrapped("%s", workflow_text);
  ImGui::Spacing();
  if (status != nullptr) {
    draw_key_value("Status", status);
    ImGui::Spacing();
  }
  if (draw_primary_button(button_label)) {
    state().pending_mode = target_mode;
  }
  draw_section_card_end();
}

void draw_home_content() {
  draw_page_title("Welcome to mscal Workbench",
                  "Start a calibration workflow or review existing results.");

  // Dashboard cards: 2x2 grid, stacking to one column on narrow viewports
  // (M6j7 deterministic narrow-layout fallback).
  const int home_columns = use_narrow_layout(640.0f) ? 1 : 2;
  if (ImGui::BeginTable("##home_cards", home_columns,
                        ImGuiTableFlags_SizingStretchSame)) {
    ImGui::TableNextColumn();
    draw_home_workflow_card(
        "##home_cam", "Camera Calibration",
        "Dataset -> Detect -> Coverage -> "
        "Calibrate camera intrinsics.",
        home_camera_status_label(), "Open Camera Workflow",
        CalibrationWorkflowMode::CameraCalibration);
    ImGui::TableNextColumn();
    draw_home_workflow_card(
        "##home_imu", "IMU Calibration",
        "CSV -> Raw Preview -> Allan variance noise "
        "estimation.",
        home_imu_status_label(), "Open IMU Workflow",
        CalibrationWorkflowMode::ImuCalibration);

    ImGui::TableNextColumn();
    draw_home_workflow_card(
        "##home_art", "Artifact Review",
        "Load and inspect existing calibration artifact bundles.", nullptr,
        "Open Artifact Review", CalibrationWorkflowMode::ArtifactReview);
    ImGui::TableNextColumn();
    draw_home_workflow_card(
        "##home_rep", "Reports / Export",
        "Generate a unified Camera + IMU summary package.", nullptr,
        "Open Reports / Export", CalibrationWorkflowMode::ReportsExport);

    ImGui::EndTable();
  }

  draw_section_card_begin("##home_session", "Current Session Summary");
  draw_key_value("Camera", home_camera_status_label());
  draw_key_value("IMU", home_imu_status_label());
  ImGui::Spacing();
  ImGui::TextDisabled(
      "Phase 1: camera intrinsics + IMU Allan-variance calibration.");
  draw_section_card_end();
}

// draw_camera_workflow_placeholder() replaced by draw_camera_data_source_panel()
// in M6h2 — see gui/workbench/camera_data_source_panel.cpp.
// draw_imu_workflow_placeholder() replaced by draw_imu_raw_preview_panel()
// in M6i2 — see gui/workbench/imu_raw_preview.cpp.


// draw_reports_export_placeholder() replaced by draw_unified_workflow_summary_panel()
// in M6j1 — see gui/workbench/unified_workflow_summary.cpp.

void draw_artifact_review_content() {
  draw_page_title("Artifact Review",
                  "Load and inspect existing calibration artifact bundles.");

  // Left child: bundle loader, recent paths, and file list.
  // M6j7: below the narrow threshold the two panels stack vertically instead
  // of overflowing horizontally.
  const bool  narrow = use_narrow_layout(720.0f);
  const float left_w = narrow ? 0.0f : 340.0f;
  const ImGuiChildFlags left_flags =
      narrow ? (ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY)
             : ImGuiChildFlags_Borders;
  if (ImGui::BeginChild("##artifact_left", ImVec2(left_w, 0.0f),
                        left_flags)) {
    ImGui::SeparatorText("Bundle Loader");

    draw_load_controls();
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Advanced / Session File")) {
      draw_session_file_controls();
    }
    ImGui::Separator();

    if (!state().has_bundle) {
      ImGui::TextDisabled("No bundle loaded.");
    } else {
      const auto& b = state().bundle;
      draw_bundle_load_feedback(b);

      if (bundle_load_ok(b)) {
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Text("Type: %s", artifact_bundle_type_name(b.type));

        if (ImGui::BeginTable("artifact_files", 2,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
          ImGui::TableSetupColumn("File");
          ImGui::TableSetupColumn("Status");
          ImGui::TableHeadersRow();
          for (const auto& f : b.files) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            if (f.optional) {
              ImGui::Text("%s (optional)", f.name.c_str());
            } else {
              ImGui::TextUnformatted(f.name.c_str());
            }
            ImGui::TableSetColumnIndex(1);
            if (f.exists) {
              ImGui::TextUnformatted("present");
            } else if (f.optional) {
              ImGui::TextUnformatted("absent (optional)");
            } else {
              ImGui::TextUnformatted("missing");
            }
          }
          ImGui::EndTable();
        }

        if (!b.warnings.empty()) {
          ImGui::Separator();
          ImGui::TextUnformatted("Warnings:");
          for (const auto& w : b.warnings) {
            ImGui::BulletText("%s", w.c_str());
          }
        }
      }
    }
  }
  ImGui::EndChild();

  // Right child: artifact details panel.
  if (!narrow) {
    ImGui::SameLine();
  }
  if (ImGui::BeginChild("##artifact_right", ImVec2(0.0f, 0.0f),
                         ImGuiChildFlags_None)) {
    if (!state().has_bundle) {
      ImGui::SeparatorText("Artifact Details");
      ImGui::TextWrapped(
          "Load an artifact directory using the left panel: type a path, use "
          "sample buttons, or pick a recent path. File -> Open Artifact "
          "Directory loads the current path text.");
    } else {
      const auto& b = state().bundle;
      if (!bundle_load_ok(b)) {
        ImGui::TextUnformatted("Artifact load failed");
        ImGui::Separator();
        draw_bundle_load_feedback(b);
      } else if (b.type == ArtifactBundleType::CameraCalibrate && b.camera) {
        draw_camera_artifact_panel(*b.camera, &b.camera->views);
      } else if (b.type == ArtifactBundleType::ImuCalibrate && b.imu) {
        draw_imu_artifact_panel(*b.imu);
      } else {
        ImGui::TextUnformatted("No summary available for this bundle.");
      }
      ImGui::Spacing();
      ImGui::TextDisabled(
          "Read-only artifact inspection. Does not run calibration.");
    }
  }
  ImGui::EndChild();
}

void draw_status_bar() {
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  const float height = 26.0f;
  ImGui::SetNextWindowPos(
      ImVec2(vp->WorkPos.x, vp->WorkPos.y + vp->WorkSize.y - height));
  ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x, height));
  ImGui::SetNextWindowViewport(vp->ID);

  const ImGuiWindowFlags flags =
      ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
      ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings |
      ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking;

  if (ImGui::Begin("WorkbenchStatus", nullptr, flags)) {
    ImGui::TextUnformatted(state().status_line);
  }
  ImGui::End();
}

}  // namespace

void workbench_load_artifact_directory(const char* path) {
  set_path_and_load(path);
}

void workbench_set_mode(CalibrationWorkflowMode mode) {
  state().pending_mode = mode;
}

bool workbench_has_loaded_camera_bundle() {
  const auto& b = state().bundle;
  return state().has_bundle && bundle_load_ok(b) &&
         b.type == ArtifactBundleType::CameraCalibrate;
}

const std::vector<CameraReprojectionViewSummary>*
workbench_camera_reprojection_views() {
  if (!workbench_has_loaded_camera_bundle() || !state().bundle.camera) {
    return nullptr;
  }
  return &state().bundle.camera->views;
}

const char* workbench_session_name() {
  if (state().session_save_name_input[0] != '\0') {
    return state().session_save_name_input;
  }
  if (!state().last_session.document.name.empty()) {
    return state().last_session.document.name.c_str();
  }
  return "";
}

void initialize() {
  workbench_register_set_status(set_status);
  state().active_mode = CalibrationWorkflowMode::Home;
  state().has_bundle = false;
  state().bundle     = LoadedArtifactBundle{};
  set_path_input(kCameraArtifactSamplePath);
  std::snprintf(state().session_path_input, sizeof(state().session_path_input),
                "%s", kSampleGuiSessionPath);
  std::snprintf(state().session_save_path_input,
                sizeof(state().session_save_path_input), "%s",
                "/tmp/mscal_camera_review_saved.mscal-session.yaml");
  state().prefer_relative_paths = true;
  state().has_session_attempt     = false;
  state().session_status          = GuiSessionFileStatus::NotLoaded;
  state().save_status             = GuiSessionSaveStatus::None;
  state().recent_paths        = SessionRecentPaths{};
  state().recent_combo_index = 0;
  set_status("Ready");
  state().show_about = false;
}

void render_frame() {
  draw_main_menu_bar();
  draw_about_modal();
  draw_status_bar();

  // Single fixed root window: fills the viewport between menu bar and status bar.
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  const float status_h   = 26.0f;
  const ImVec2 root_pos  = vp->WorkPos;
  const ImVec2 root_size = ImVec2(vp->WorkSize.x,
                                   vp->WorkSize.y - status_h);
  ImGui::SetNextWindowPos(root_pos);
  ImGui::SetNextWindowSize(root_size);

  constexpr ImGuiWindowFlags kRootFlags =
      ImGuiWindowFlags_NoTitleBar       |
      ImGuiWindowFlags_NoResize         |
      ImGuiWindowFlags_NoMove           |
      ImGuiWindowFlags_NoBringToFrontOnFocus |
      ImGuiWindowFlags_NoNavFocus       |
      ImGuiWindowFlags_NoDocking        |
      ImGuiWindowFlags_NoSavedSettings  |
      ImGuiWindowFlags_NoCollapse       |
      ImGuiWindowFlags_NoScrollbar      |
      ImGuiWindowFlags_NoScrollWithMouse;

  if (!ImGui::Begin("##mscal_root", nullptr, kRootFlags)) {
    ImGui::End();
    return;
  }

  // Left sidebar navigation — maps to CalibrationWorkflowMode.
  // Main workflow navigation uses no tab bar and no forced tab selection;
  // active_mode is the single source of truth.
  struct NavEntry {
    const char*             label;
    CalibrationWorkflowMode mode;
  };
  constexpr NavEntry kNavEntries[] = {
    { "Home / Session",            CalibrationWorkflowMode::Home               },
    { "Camera Calibration",        CalibrationWorkflowMode::CameraCalibration  },
    { "IMU Calibration",           CalibrationWorkflowMode::ImuCalibration     },
    { "Artifact Review",           CalibrationWorkflowMode::ArtifactReview     },
    { "Reports / Export",          CalibrationWorkflowMode::ReportsExport      },
  };

  // Consume a pending external mode change (e.g. from --open-artifacts or home
  // buttons) exactly once. Sidebar clicks below update the same active_mode.
  if (state().pending_mode.has_value()) {
    state().active_mode = state().pending_mode.value();
    state().pending_mode.reset();
  }

  // Fixed-width, non-resizable dark sidebar with explicit hover / pressed /
  // active feedback (M6j7). active_mode stays the single source of truth.
  const float sidebar_w = 180.0f;
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.09f, 0.10f, 0.12f, 1.0f));
  if (ImGui::BeginChild("##sidebar_nav", ImVec2(sidebar_w, 0.0f),
                        ImGuiChildFlags_Borders |
                            ImGuiChildFlags_AlwaysUseWindowPadding)) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.96f, 0.98f, 1.0f));
    ImGui::TextUnformatted("mscal Workbench");
    ImGui::PopStyleColor();
    ImGui::TextDisabled("Phase 1");
    ImGui::Separator();
    ImGui::Spacing();

    // Shared nav-entry feedback: dim hover, blue press, blue active row.
    ImGui::PushStyleColor(ImGuiCol_HeaderHovered,
                          ImVec4(0.22f, 0.28f, 0.40f, 0.55f));
    ImGui::PushStyleColor(ImGuiCol_HeaderActive,
                          ImVec4(0.16f, 0.42f, 0.83f, 1.00f));
    ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign,
                        ImVec2(0.0f, 0.5f));
    for (const auto& entry : kNavEntries) {
      const bool active = (state().active_mode == entry.mode);
      if (active) {
        ImGui::PushStyleColor(ImGuiCol_Header,
                              ImVec4(0.16f, 0.42f, 0.83f, 0.85f));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
      }
      if (ImGui::Selectable(entry.label, active,
                            ImGuiSelectableFlags_None,
                            ImVec2(0.0f, 26.0f))) {
        state().active_mode = entry.mode;
      }
      if (active) {
        ImGui::PopStyleColor(2);
      }
      ImGui::Spacing();
    }
    ImGui::PopStyleVar();
    ImGui::PopStyleColor(2);

    // Version footer pinned to the sidebar bottom.
    {
      const float footer_h = ImGui::GetTextLineHeightWithSpacing();
      const float free_y   = ImGui::GetContentRegionAvail().y;
      if (free_y > footer_h) {
        ImGui::Dummy(ImVec2(0.0f, free_y - footer_h));
      }
      ImGui::TextDisabled("mscal %s", MSCAL_VERSION_STRING);
    }
  }
  ImGui::EndChild();
  ImGui::PopStyleColor();

  ImGui::SameLine();

  // Page content — scrollable child region filling the rest of the frame.
  if (ImGui::BeginChild("##page_content", ImVec2(0.0f, 0.0f),
                         ImGuiChildFlags_AlwaysUseWindowPadding)) {
    switch (state().active_mode) {
      case CalibrationWorkflowMode::Home:
        draw_home_content();
        break;
      case CalibrationWorkflowMode::CameraCalibration:
        draw_camera_data_source_panel();
        break;
      case CalibrationWorkflowMode::ImuCalibration:
        draw_imu_raw_preview_panel();
        break;
      case CalibrationWorkflowMode::ArtifactReview:
        draw_artifact_review_content();
        break;
      case CalibrationWorkflowMode::ReportsExport:
        draw_unified_workflow_summary_panel();
        break;
    }
  }
  ImGui::EndChild();

  ImGui::End();
}

}  // namespace mscal::gui::workbench
