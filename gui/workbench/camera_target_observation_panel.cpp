// camera_target_observation_panel.cpp — M6h3 target observation loading and overlay.
//
// Loads target_observations.yaml (schema: mscal.target_observations.v1).
// Associates observations with preview frames by basename of the stored frame_path.
// Draws detected corners/tags over the image preview using draw_camera_corner_overlay().
//
// Checkerboard: corner markers with numeric IDs when show_labels is enabled.
// AprilGrid: corner markers with tag-aware labels (t<id> r<row>c<col> <TL|TR|BR|BL>)
//   when the target_config in target_observations.yaml supplies tag grid dimensions.

#include "workbench/camera_target_observation_panel.hpp"

#include "workbench/camera_overlay_draw.hpp"
#include "workbench/camera_overlay_model.hpp"
#include "workbench/camera_target_observations_loader.hpp"
#include "workbench/ui_util.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <unordered_map>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

struct TargetObsPanelState {
  char path_input[512]{};

  CameraTargetObservations doc;
  std::unordered_map<std::string, std::size_t> basename_to_obs_idx;

  // Mirror of CameraTargetObservationPreviewState fields (kept in sync on load)
  bool        loaded{false};
  std::string status_message;
  std::string error_message;
  bool        show_points{true};
  bool        show_labels{true};
};

TargetObsPanelState& panel_state() {
  static TargetObsPanelState s;
  return s;
}

void build_basename_map(TargetObsPanelState& ps) {
  ps.basename_to_obs_idx.clear();
  for (std::size_t i = 0; i < ps.doc.frames.size(); ++i) {
    const std::string base =
        std::filesystem::path(ps.doc.frames[i].frame_path).filename().string();
    if (!base.empty()) {
      ps.basename_to_obs_idx.emplace(base, i);
    }
  }
}

void do_load_observations() {
  auto& ps = panel_state();
  ps.loaded = false;
  ps.error_message.clear();
  ps.status_message.clear();
  ps.doc = CameraTargetObservations{};
  ps.basename_to_obs_idx.clear();

  if (ps.path_input[0] == '\0') {
    ps.error_message = "Path is empty.";
    return;
  }

  std::string norm_error;
  const std::string norm = normalized_picker_path(ps.path_input, &norm_error);
  if (!norm_error.empty()) {
    ps.error_message = "Path error: " + norm_error;
    return;
  }

  ps.doc = load_camera_target_observations(norm);
  if (!ps.doc.errors.empty()) {
    ps.error_message = ps.doc.errors[0];
    for (std::size_t i = 1; i < ps.doc.errors.size(); ++i) {
      ps.error_message += "; " + ps.doc.errors[i];
    }
    return;
  }

  build_basename_map(ps);
  ps.loaded = true;

  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "Loaded: %zu detected frame(s), target: %s",
                ps.doc.frames.size(), ps.doc.target_type.c_str());
  ps.status_message = buf;
}

void do_clear_observations() {
  auto& ps = panel_state();
  ps.loaded = false;
  ps.doc    = CameraTargetObservations{};
  ps.basename_to_obs_idx.clear();
  ps.error_message.clear();
  ps.status_message.clear();
  ps.path_input[0] = '\0';
}

const CameraObservationFrame* find_obs_for_frame_path(
    const TargetObsPanelState& ps, const std::string& frame_path) {
  if (!ps.loaded || frame_path.empty()) return nullptr;
  const std::string base =
      std::filesystem::path(frame_path).filename().string();
  const auto it = ps.basename_to_obs_idx.find(base);
  if (it == ps.basename_to_obs_idx.end()) return nullptr;
  const std::size_t idx = it->second;
  if (idx >= ps.doc.frames.size()) return nullptr;
  return &ps.doc.frames[idx];
}

}  // namespace

void draw_camera_target_observation_section(const std::string& frame_path,
                                            bool dataset_loaded) {
  auto& ps = panel_state();

  ImGui::SeparatorText("5. Dataset Quality");

  if (!dataset_loaded) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                       "Load a camera data source first.");
  }

  if (ImGui::CollapsingHeader("Advanced / Load existing observations")) {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::OpenFile;
    opt.filters          = {{"YAML", "yaml,yml"}};
    opt.require_existing = true;
    draw_path_picker_row("Observations path (target_observations.yaml)",
                         ps.path_input, sizeof(ps.path_input), opt);
    ImGui::Spacing();
    if (draw_action_button("Load Observations", ps.path_input[0] != '\0',
                           "Enter or browse a target_observations.yaml first.")) {
      do_load_observations();
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear Observations")) {
      do_clear_observations();
    }
  }

  if (!ps.error_message.empty()) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "Error:");
    ImGui::TextWrapped("%s", ps.error_message.c_str());
  } else if (!ps.status_message.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted(ps.status_message.c_str());
  }

  if (!ps.loaded) return;

  // --- Observation Summary ---
  ImGui::Spacing();
  ImGui::SeparatorText("Observation Summary");

  ImGui::Text("Target type:           %s", ps.doc.target_type.c_str());
  ImGui::Text("Total views:           %zu", ps.doc.frame_count);
  ImGui::Text("Frames with detections:%zu", ps.doc.frames.size());
  const std::size_t failed =
      (ps.doc.frame_count > ps.doc.frames.size())
          ? (ps.doc.frame_count - ps.doc.frames.size())
          : std::size_t{0};
  ImGui::Text("Frames no detection:   %zu", failed);
  ImGui::Text("Total observations:    %zu", ps.doc.observation_count);

  if (ps.doc.target_type == "checkerboard") {
    ImGui::TextDisabled("Checkerboard: corners with numeric labels.");
  } else if (ps.doc.target_type == "aprilgrid") {
    if (ps.doc.aprilgrid_label_config) {
      ImGui::Text("AprilGrid grid:        %dx%d tags",
                  ps.doc.aprilgrid_label_config->tag_rows,
                  ps.doc.aprilgrid_label_config->tag_cols);
    }
    ImGui::TextDisabled("AprilGrid: tag-aware labels (t<id> r<row>c<col>).");
  }

  for (const auto& w : ps.doc.warnings) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "Warning: %s",
                       w.c_str());
  }

  // --- Selected Frame Status ---
  ImGui::Spacing();
  ImGui::SeparatorText("Selected Frame");

  const CameraObservationFrame* obs = find_obs_for_frame_path(ps, frame_path);

  // Populate preview state fields for display.
  CameraTargetObservationPreviewState preview_state;
  preview_state.frames_with_observations       = ps.doc.frames.size();
  preview_state.selected_frame_observation_count =
      (obs != nullptr) ? obs->corners.size() : std::size_t{0};

  if (frame_path.empty()) {
    ImGui::TextDisabled("No frame selected.");
  } else if (!ps.loaded) {
    ImGui::TextDisabled("No observations loaded.");
  } else if (obs != nullptr) {
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "Detected");
    ImGui::Text("Corners / tags:  %zu",
                preview_state.selected_frame_observation_count);
  } else if (ps.basename_to_obs_idx.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                       "Observations loaded, but could not associate "
                       "with current frame list.");
  } else {
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "No detection");
  }

  // --- Display options ---
  ImGui::Spacing();
  ImGui::Checkbox("Show points", &ps.show_points);
  ImGui::SameLine();
  ImGui::Checkbox("Show labels", &ps.show_labels);
}

void draw_target_obs_frame_overlay(ImDrawList*         draw_list,
                                   OverlayDisplayPoint image_top_left,
                                   OverlayDisplaySize  image_display_size,
                                   int image_width, int image_height,
                                   const std::string& frame_path) {
  if (draw_list == nullptr) return;
  const auto& ps  = panel_state();
  if (!ps.show_points) return;
  const CameraObservationFrame* obs = find_obs_for_frame_path(ps, frame_path);
  if (obs == nullptr) return;

  CameraOverlayRenderOptions opts;
  opts.show_corners    = true;
  opts.show_corner_ids = ps.show_labels;
  if (ps.doc.aprilgrid_label_config) {
    opts.aprilgrid_config = ps.doc.aprilgrid_label_config;
  }

  draw_camera_corner_overlay(draw_list, image_top_left, image_display_size,
                             image_width, image_height, *obs, opts);
}

const CameraTargetObservations* get_loaded_camera_observations() {
  const auto& ps = panel_state();
  if (!ps.loaded) return nullptr;
  return &ps.doc;
}

std::string get_loaded_observations_path() {
  const auto& ps = panel_state();
  if (!ps.loaded) return "";
  return ps.path_input;
}

bool trigger_load_camera_target_observations(const std::string& path) {
  auto& ps = panel_state();
  // Copy path into the InputText buffer so the UI reflects the auto-loaded path.
  const std::size_t n = std::min(path.size(), sizeof(ps.path_input) - 1);
  std::memcpy(ps.path_input, path.c_str(), n);
  ps.path_input[n] = '\0';
  do_load_observations();
  return ps.loaded;
}

TargetObsScanResult smoke_scan_target_observations(const char* path) {
  TargetObsScanResult out;
  if (path == nullptr || path[0] == '\0') {
    out.error = "path is empty";
    return out;
  }

  const CameraTargetObservations doc = load_camera_target_observations(path);
  if (!doc.errors.empty()) {
    out.error = doc.errors[0];
    return out;
  }

  out.ok          = true;
  out.frame_count = doc.frame_count;
  out.obs_count   = doc.frames.size();
  out.target_type = doc.target_type;
  return out;
}

}  // namespace mscal::gui::workbench
