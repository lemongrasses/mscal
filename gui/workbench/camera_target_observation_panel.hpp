// camera_target_observation_panel.hpp — M6h3 target observation loading and overlay.
//
// Supports checkerboard (numeric corner labels) and AprilGrid (tag-aware labels).
// Loads target_observations.yaml (mscal.target_observations.v1) and associates
// observations with preview frames by basename of frame_path.
#pragma once

#include <cstddef>
#include <string>

#include "workbench/camera_overlay_draw.hpp"

struct ImDrawList;

namespace mscal::gui::workbench {

struct CameraTargetObservationPreviewState {
  std::string observations_path;
  bool        loaded{false};
  std::string status_message;
  std::string error_message;
  std::size_t view_count{0};
  std::size_t observation_count{0};
  std::size_t frames_with_observations{0};
  std::size_t selected_frame_observation_count{0};
  bool        show_points{true};
  bool        show_labels{true};
};

// Draw the Target Observations UI section: path input, Load/Clear buttons,
// summary counts, and per-frame detection status.
// frame_path: currently selected frame's full path (for per-frame status).
// dataset_loaded: whether a camera dataset is loaded; shows warning if not.
void draw_camera_target_observation_section(const std::string& frame_path,
                                            bool dataset_loaded);

// Draw detected corner/tag points over the last-rendered image widget.
// draw_list: pass ImGui::GetWindowDrawList().
// image_top_left / image_display_size: screen-space position and size of the
//   rendered image (use ImGui::GetItemRectMin/Max right after ImGui::Image()).
// image_width / image_height: original image pixel dimensions for coordinate
//   mapping.
// frame_path: current frame's full path; used for basename-based lookup.
// No-op if no observations are loaded or no match is found for frame_path.
void draw_target_obs_frame_overlay(ImDrawList*         draw_list,
                                   OverlayDisplayPoint image_top_left,
                                   OverlayDisplaySize  image_display_size,
                                   int image_width, int image_height,
                                   const std::string& frame_path);

// Headless smoke: parse target_observations.yaml and report results.
// No display required. Returns error string on failure.
struct TargetObsScanResult {
  bool        ok{false};
  std::size_t frame_count{0};
  std::size_t obs_count{0};
  std::string target_type;
  std::string error;
};

TargetObsScanResult smoke_scan_target_observations(const char* path);

// Returns a pointer to the currently loaded CameraTargetObservations document,
// or nullptr if no observations have been loaded.
// Used by the Coverage Guidance panel (M6h4) to access loaded observations.
const CameraTargetObservations* get_loaded_camera_observations();

// Programmatically load a target_observations.yaml from the given path.
// Used by the detector execution panel (M6h4a) to auto-load after a successful
// detect-targets-debug run. Sets the panel path input and triggers a load.
// Returns true if the file was loaded without errors.
bool trigger_load_camera_target_observations(const std::string& path);

// Return the path of the currently loaded target_observations.yaml.
// Returns an empty string if no observations are loaded.
// Used by the calibration run panel (M6h5) to auto-populate the input path.
std::string get_loaded_observations_path();

}  // namespace mscal::gui::workbench
