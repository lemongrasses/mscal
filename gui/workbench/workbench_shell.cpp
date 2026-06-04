// workbench_shell.cpp — native mscal workbench (M5f–M5l).

#include "workbench/workbench_shell.hpp"

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/workbench_status.hpp"
#include "workbench/artifact_load_ux.hpp"
#include "workbench/camera_panel.hpp"
#include "workbench/imu_panel.hpp"
#include "workbench/camera_overlay_session_status.hpp"
#include "workbench/session_file_loader.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

enum class GuiSessionFileStatus {
  NotLoaded,
  Loaded,
  Failed,
};

struct WorkbenchState {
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
  const std::filesystem::path path(state().path_input);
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

  if (!apply_camera_calibration_review_session(state().last_session, nullptr)) {
    state().session_status = GuiSessionFileStatus::Failed;
    set_status("Session file: apply failed");
    return;
  }

  state().session_status = GuiSessionFileStatus::Loaded;
  const auto& name = state().last_session.document.name;
  if (name.empty()) {
    set_status("Session loaded (camera_calibration_review)");
  } else {
    set_status(("Session loaded: " + name).c_str());
  }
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
    if (ImGui::MenuItem("Save Session...", nullptr, false, false)) {
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      ImGui::SetTooltip(
          "Session save planned (M5ae design). See "
          "docs/native_gui_session_file_design.md.");
    }
    ImGui::EndMenu();
  }

  if (ImGui::BeginMenu("View")) {
    ImGui::MenuItem("Sessions / Artifacts", nullptr, true, false);
    ImGui::MenuItem("Welcome / Artifact Summary", nullptr, true, false);
    ImGui::EndMenu();
  }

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
        "M5l: sample/recent path UX (no native folder picker dependency).");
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
    ImGui::TextDisabled("  (none yet — load a bundle to populate)");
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
  ImGui::TextUnformatted("Artifact directory path");
  ImGui::SetNextItemWidth(-1.0f);
  ImGui::InputText("##artifact_dir", state().path_input,
                   sizeof(state().path_input));

  if (ImGui::Button("Load")) {
    load_from_path_input();
  }
  ImGui::SameLine();
  ImGui::BeginDisabled(true);
  ImGui::Button("Browse...");
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
    ImGui::SetTooltip(
        "Native folder picker is not configured (M5l).\n"
        "Use sample buttons, recent paths, or type a path.");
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
  ImGui::TextUnformatted("Session file");
  ImGui::SetNextItemWidth(-1.0f);
  ImGui::InputText("##session_file_path", state().session_path_input,
                   sizeof(state().session_path_input));

  if (ImGui::Button("Load session")) {
    load_gui_session_from_path(state().session_path_input);
  }
  ImGui::SameLine();
  if (ImGui::Button("Load sample session")) {
    std::snprintf(state().session_path_input,
                  sizeof(state().session_path_input), "%s",
                  kSampleGuiSessionPath);
    load_gui_session_from_path(kSampleGuiSessionPath);
  }

  if (!state().has_session_attempt) {
    ImGui::TextDisabled("Session file: not loaded");
    return;
  }

  const auto& s = state().last_session;
  switch (state().session_status) {
    case GuiSessionFileStatus::Loaded:
      ImGui::TextUnformatted("Session file: loaded");
      break;
    case GuiSessionFileStatus::Failed:
      ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                         "Session file: load failed");
      break;
    default:
      ImGui::TextDisabled("Session file: not loaded");
      break;
  }

  if (!s.document.session_type.empty()) {
    ImGui::Text("session_type: %s", s.document.session_type.c_str());
  }
  if (!s.document.name.empty()) {
    ImGui::Text("name: %s", s.document.name.c_str());
  }
  if (!s.session_path.empty()) {
    ImGui::TextWrapped("path: %s", s.session_path.string().c_str());
  }

  for (const auto& e : s.errors) {
    ImGui::BulletText("%s", e.c_str());
  }
  if (!s.warnings.empty()) {
    ImGui::TextUnformatted("Session warnings:");
    for (const auto& w : s.warnings) {
      ImGui::BulletText("%s", w.c_str());
    }
  }

  if (state().session_status == GuiSessionFileStatus::Loaded &&
      workbench_has_loaded_camera_bundle()) {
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

void draw_sessions_panel() {
  ImGui::SetNextWindowSize(ImVec2(360.0f, -1.0f), ImGuiCond_FirstUseEver);
  const ImGuiWindowFlags flags = ImGuiWindowFlags_NoCollapse;
  if (!ImGui::Begin("Sessions / Artifacts", nullptr, flags)) {
    ImGui::End();
    return;
  }

  draw_load_controls();
  draw_session_file_controls();
  ImGui::Separator();

  if (!state().has_bundle) {
    ImGui::TextDisabled("No bundle loaded.");
    ImGui::End();
    return;
  }

  const auto& b = state().bundle;
  draw_bundle_load_feedback(b);

  if (!bundle_load_ok(b)) {
    ImGui::End();
    return;
  }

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

  ImGui::End();
}

void draw_welcome_panel() {
  if (!ImGui::Begin("Welcome / Artifact Summary")) {
    ImGui::End();
    return;
  }

  if (!state().has_bundle) {
    ImGui::TextUnformatted("Welcome to mscal Workbench");
    ImGui::Separator();
    ImGui::TextWrapped(
        "Load an artifact directory using the left panel: type a path, use "
        "sample buttons, or pick a recent path. File → Open Artifact Directory "
        "loads the current path text.");
    ImGui::End();
    return;
  }

  const auto& b = state().bundle;

  if (!bundle_load_ok(b)) {
    ImGui::TextUnformatted("Artifact load failed");
    ImGui::Separator();
    draw_bundle_load_feedback(b);
    ImGui::End();
    return;
  }

  if (b.type == ArtifactBundleType::CameraCalibrate && b.camera) {
    draw_camera_artifact_panel(*b.camera, &b.camera->views);
  } else if (b.type == ArtifactBundleType::ImuCalibrate && b.imu) {
    draw_imu_artifact_panel(*b.imu);
  } else {
    ImGui::TextUnformatted("No summary available for this bundle.");
  }

  ImGui::Spacing();
  ImGui::TextDisabled(
      "Read-only artifact inspection. Does not run calibration. "
      "apps/mscal_viewer/ still offers richer tables, sorting, and plots.");

  ImGui::End();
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

void initialize() {
  workbench_register_set_status(set_status);
  state().has_bundle = false;
  state().bundle     = LoadedArtifactBundle{};
  set_path_input(kCameraArtifactSamplePath);
  std::snprintf(state().session_path_input, sizeof(state().session_path_input),
                "%s", kSampleGuiSessionPath);
  state().has_session_attempt = false;
  state().session_status      = GuiSessionFileStatus::NotLoaded;
  state().recent_paths        = SessionRecentPaths{};
  state().recent_combo_index = 0;
  set_status("Ready");
  state().show_about = false;
}

void render_frame() {
  draw_main_menu_bar();
  draw_about_modal();

#ifdef IMGUI_HAS_DOCK
  ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport(),
                               ImGuiDockNodeFlags_PassthruCentralNode);
#endif

  draw_sessions_panel();
  draw_welcome_panel();
  draw_status_bar();
}

}  // namespace mscal::gui::workbench
