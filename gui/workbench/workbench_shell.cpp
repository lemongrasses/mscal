// workbench_shell.cpp — native mscal workbench layout (M5f skeleton).

#include "workbench_shell.hpp"

#include <cstdio>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

struct WorkbenchState {
  int  selected_session{0};
  bool show_about{false};
  char status_line[128]{"Ready"};
};

WorkbenchState& state() {
  static WorkbenchState s;
  return s;
}

void draw_main_menu_bar() {
  if (!ImGui::BeginMainMenuBar()) {
    return;
  }

  if (ImGui::BeginMenu("File")) {
    if (ImGui::MenuItem("Open artifact directory...", nullptr, false, false)) {
      // M5g+: load camera/IMU bundle from disk.
    }
    if (ImGui::MenuItem("Exit", "Alt+F4")) {
      // Handled by window close in application loop.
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
    ImGui::TextUnformatted("M5f: layout skeleton only — no artifact loading yet.");
    ImGui::Spacing();
    if (ImGui::Button("Close")) {
      state().show_about = false;
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
}

void draw_sessions_panel() {
  ImGui::SetNextWindowSize(ImVec2(280.0f, -1.0f), ImGuiCond_FirstUseEver);
  const ImGuiWindowFlags flags =
      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar;
  if (!ImGui::Begin("Sessions / Artifacts", nullptr, flags)) {
    ImGui::End();
    return;
  }

  ImGui::TextDisabled("Mock data (M5f)");
  ImGui::Separator();

  static const char* kSessions[] = {
      "(none)",
      "camera_calibrate_minimal",
      "imu_calibrate_minimal",
  };

  for (int i = 0; i < 3; ++i) {
    const bool selected = (state().selected_session == i);
    if (ImGui::Selectable(kSessions[i], selected)) {
      state().selected_session = i;
      if (i == 0) {
        snprintf(state().status_line, sizeof(state().status_line), "Ready");
      } else {
        snprintf(state().status_line, sizeof(state().status_line),
                 "Selected session: %s (mock)", kSessions[i]);
      }
    }
  }

  ImGui::Separator();
  ImGui::TextWrapped(
      "Future: scan artifact index YAML and list calibration runs.");

  ImGui::End();
}

void draw_welcome_panel() {
  if (!ImGui::Begin("Welcome / Artifact Summary")) {
    ImGui::End();
    return;
  }

  ImGui::TextUnformatted("Welcome to mscal Workbench");
  ImGui::Separator();

  ImGui::TextWrapped(
      "This is the long-term native GUI for multi-sensor calibration. "
      "Use File > Open artifact directory in a later milestone to load "
      "camera-calibrate or imu-calibrate outputs.");

  ImGui::Spacing();
  ImGui::Text("Selected session (mock):");
  static const char* kSessions[] = {
      "(none)",
      "camera_calibrate_minimal",
      "imu_calibrate_minimal",
  };
  ImGui::BulletText("%s", kSessions[state().selected_session]);

  ImGui::Spacing();
  ImGui::Separator();
  ImGui::TextUnformatted("Artifact summary (mock)");
  if (ImGui::BeginTable("mock_summary", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::TextUnformatted("bundle_type");
    ImGui::TableSetColumnIndex(1);
    ImGui::TextUnformatted(
        state().selected_session == 2 ? "imu-calibrate" : "camera-calibrate");
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::TextUnformatted("status");
    ImGui::TableSetColumnIndex(1);
    ImGui::TextUnformatted("passed (synthetic)");
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::TextUnformatted("notes");
    ImGui::TableSetColumnIndex(1);
    ImGui::TextUnformatted("No files loaded in M5f");
    ImGui::EndTable();
  }

  ImGui::Spacing();
  ImGui::TextDisabled(
      "Static viewer: apps/mscal_viewer/ (browser) remains available for "
      "quick YAML inspection.");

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

void initialize() {
  state().selected_session = 0;
  snprintf(state().status_line, sizeof(state().status_line), "Ready");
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
