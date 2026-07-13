// camera_preflight_panel.hpp — M7b dataset preflight quality section.
//
// Renders the advisory-only dataset readiness assessment computed by
// calibration/camera_intrinsics/camera_dataset_preflight from the currently
// loaded target observations. Purely informational: never selects, rejects,
// or reorders frames and never feeds into detection or calibration.
#pragma once

#include <cstddef>
#include <string>

#include "workbench/camera_overlay_model.hpp"

namespace mscal::gui::workbench {

// Draw the Dataset Preflight UI section (call after Coverage Guidance).
// observations: pass get_loaded_camera_observations(); nullptr if not loaded.
// total_frames: frames in the loaded dataset preview; 0 if none loaded.
// image_width / image_height: from the current image preview; pass 0 when no
// image is loaded (geometry metrics then report unavailable).
void draw_camera_dataset_preflight_section(
    const CameraTargetObservations* observations,
    std::size_t total_frames,
    int image_width,
    int image_height);

// Headless smoke: compute preflight from an observations file.
struct PreflightSmokeResult {
  bool        ok{false};
  std::string readiness;
  std::size_t detected_view_count{0};
  std::size_t finding_count{0};
  std::string error;
};

PreflightSmokeResult smoke_compute_dataset_preflight(const char* obs_path,
                                                     int image_width,
                                                     int image_height);

}  // namespace mscal::gui::workbench
