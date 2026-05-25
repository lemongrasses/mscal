// workbench_shell.cpp — native mscal workbench (M5f/M5g).

#include "workbench/workbench_shell.hpp"

#include "workbench/artifact_bundle_loader.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

struct WorkbenchState {
  char path_input[512]{
      "examples/artifacts/camera_calibrate_minimal"};
  LoadedArtifactBundle bundle{};
  bool                 has_bundle{false};
  bool                 show_about{false};
  char                 status_line[256]{"Ready"};
};

WorkbenchState& state() {
  static WorkbenchState s;
  return s;
}

void set_status(const char* msg) {
  std::snprintf(state().status_line, sizeof(state().status_line), "%s", msg);
}

void load_from_path_input() {
  const std::filesystem::path path(state().path_input);
  state().bundle     = load_artifact_bundle_summary(path);
  state().has_bundle = true;

  if (bundle_load_ok(state().bundle)) {
    set_status(("Loaded " +
                std::string(artifact_bundle_type_name(state().bundle.type)) +
                ": " + state().bundle.directory.string())
                   .c_str());
  } else if (!state().bundle.errors.empty()) {
    set_status(state().bundle.errors.front().c_str());
  } else {
    set_status("Failed to load artifact bundle");
  }
}

void draw_scalar_row(const char* label, const char* value) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::TextUnformatted(label);
  ImGui::TableSetColumnIndex(1);
  ImGui::TextUnformatted(value);
}

void draw_double_row(const char* label, double value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%.4f", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

void draw_size_row(const char* label, std::size_t value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%zu", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

void draw_main_menu_bar() {
  if (!ImGui::BeginMainMenuBar()) {
    return;
  }

  if (ImGui::BeginMenu("File")) {
    if (ImGui::MenuItem("Open Artifact Directory...")) {
      load_from_path_input();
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
    ImGui::TextUnformatted("M5g: read-only artifact directory loading.");
    ImGui::Spacing();
    if (ImGui::Button("Close")) {
      state().show_about = false;
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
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
  ImGui::TextDisabled("e.g. examples/artifacts/camera_calibrate_minimal");
}

void draw_sessions_panel() {
  ImGui::SetNextWindowSize(ImVec2(320.0f, -1.0f), ImGuiCond_FirstUseEver);
  const ImGuiWindowFlags flags =
      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar;
  if (!ImGui::Begin("Sessions / Artifacts", nullptr, flags)) {
    ImGui::End();
    return;
  }

  draw_load_controls();
  ImGui::Separator();

  if (!state().has_bundle) {
    ImGui::TextDisabled("No bundle loaded.");
    ImGui::End();
    return;
  }

  const auto& b = state().bundle;
  ImGui::Text("Directory:");
  ImGui::TextWrapped("%s", b.directory.string().c_str());
  ImGui::Text("Type: %s", artifact_bundle_type_name(b.type));

  if (ImGui::BeginTable("artifact_files", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("File");
    ImGui::TableSetupColumn("Status");
    ImGui::TableHeadersRow();
    for (const auto& f : b.files) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(f.name.c_str());
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(f.exists ? "present" : "missing");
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

void draw_camera_summary(const CameraArtifactSummary& c) {
  ImGui::TextUnformatted("Camera calibration summary");
  ImGui::Separator();
  if (ImGui::BeginTable("camera_summary", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("status", c.status.empty() ? "n/a" : c.status.c_str());
    draw_scalar_row("sensor_id",
                    c.sensor_id.empty() ? "n/a" : c.sensor_id.c_str());
    draw_double_row("fx", c.fx, c.has_fx);
    draw_double_row("fy", c.fy, c.has_fy);
    draw_double_row("cx", c.cx, c.has_cx);
    draw_double_row("cy", c.cy, c.has_cy);
    draw_double_row("rms_reprojection_error", c.rms_reprojection_error,
                    c.has_rms);
    draw_double_row("reprojection_rmse_px", c.reprojection_rmse_px,
                    c.has_reproj_rmse);
    draw_double_row("reprojection_max_error_px", c.reprojection_max_error_px,
                    c.has_reproj_max);
    draw_size_row("view_count", c.view_count, c.has_view_count);
    draw_size_row("observation_count", c.observation_count,
                  c.has_observation_count);
    ImGui::EndTable();
  }
}

void draw_imu_summary(const ImuArtifactSummary& imu) {
  ImGui::TextUnformatted("IMU calibration summary");
  ImGui::Separator();
  if (ImGui::BeginTable("imu_summary", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("status", imu.status.empty() ? "n/a" : imu.status.c_str());
    draw_scalar_row("sensor_id",
                    imu.sensor_id.empty() ? "n/a" : imu.sensor_id.c_str());
    draw_size_row("sample_count", imu.sample_count, imu.has_sample_count);
    draw_double_row("duration_s", imu.duration_s, imu.has_duration_s);
    draw_double_row("sample_rate_hz", imu.sample_rate_hz,
                    imu.has_sample_rate_hz);
    draw_size_row("allan_curve_rows", imu.allan_curve_rows, true);
    draw_size_row("allan_noise_summary_rows", imu.allan_noise_summary_rows,
                  true);
    ImGui::EndTable();
  }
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
        "Enter an artifact directory path in the left panel and click Load. "
        "Supports camera-calibrate and imu-calibrate CLI output folders.");
    ImGui::End();
    return;
  }

  const auto& b = state().bundle;

  if (!b.errors.empty()) {
    ImGui::TextUnformatted("Load errors");
    ImGui::Separator();
    for (const auto& e : b.errors) {
      ImGui::BulletText("%s", e.c_str());
    }
    ImGui::End();
    return;
  }

  if (b.type == ArtifactBundleType::CameraCalibrate && b.camera) {
    draw_camera_summary(*b.camera);
  } else if (b.type == ArtifactBundleType::ImuCalibrate && b.imu) {
    draw_imu_summary(*b.imu);
  } else {
    ImGui::TextUnformatted("No summary available for this bundle.");
  }

  ImGui::Spacing();
  ImGui::TextDisabled(
      "Read-only summary. Does not run calibration. For detailed tables "
      "and plots, use apps/mscal_viewer/ until native panels expand.");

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
  state().has_bundle = false;
  state().bundle     = LoadedArtifactBundle{};
  std::snprintf(state().path_input, sizeof(state().path_input),
                "examples/artifacts/camera_calibrate_minimal");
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
