// camera_coverage_guidance.hpp — M6h4 image-space coverage guidance.
//
// Computes a 3x3 image-space grid coverage summary from a loaded
// target_observations document. Provides conservative guidance messages
// for under-covered image regions.
//
// This is a GUI-level guidance tool, NOT a calibration quality gate.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "workbench/camera_overlay_draw.hpp"
#include "workbench/camera_overlay_model.hpp"

struct ImDrawList;

namespace mscal::gui::workbench {

struct CameraCoverageCell {
  std::size_t observation_count{0};
  bool        covered{false};
};

struct CameraCoverageSummary {
  bool        valid{false};
  std::string status_message;
  std::string warning_message;

  int image_width{0};
  int image_height{0};

  std::size_t frame_count{0};
  std::size_t detected_frame_count{0};
  std::size_t total_observation_count{0};

  double detected_frame_ratio{0.0};
  double image_area_coverage_ratio{0.0};

  // 3x3 grid, row-major: [row*3 + col], row 0=top, col 0=left.
  std::array<CameraCoverageCell, 9> grid_3x3{};

  // Named convenience accessors for the nine cells.
  bool top_left_covered{false};
  bool top_center_covered{false};
  bool top_right_covered{false};
  bool middle_left_covered{false};
  bool center_covered{false};
  bool middle_right_covered{false};
  bool bottom_left_covered{false};
  bool bottom_center_covered{false};
  bool bottom_right_covered{false};

  // Human-readable guidance messages; empty if coverage is good.
  std::vector<std::string> guidance_messages;
};

// Compute image-space coverage from observations.
// total_frames: number of frames in the camera dataset (used for
//   detected_frame_ratio); pass 0 if no dataset is loaded.
// image_width / image_height: image dimensions in pixels; both must be > 0.
//   If either is 0, returns an invalid summary with a status message.
CameraCoverageSummary compute_camera_coverage(
    const CameraTargetObservations& observations,
    std::size_t total_frames,
    int image_width,
    int image_height);

// Draw the Coverage Guidance UI section.
// observations: pass get_loaded_camera_observations(); nullptr if not loaded.
// total_frames: number of frames in dataset; 0 if not loaded.
// image_width / image_height: from the currently loaded image preview;
//   pass 0 if no image has been loaded yet.
void draw_camera_coverage_section(const CameraTargetObservations* observations,
                                  std::size_t total_frames,
                                  int image_width, int image_height);

// Draw optional 3x3 grid lines over the image preview.
// image_top_left / image_display_size: as used by other overlay functions.
// Only drawn if coverage has been computed (summary.valid == true).
void draw_coverage_grid_overlay(ImDrawList*         draw_list,
                                OverlayDisplayPoint image_top_left,
                                OverlayDisplaySize  image_display_size,
                                const CameraCoverageSummary& summary);

// Headless smoke: compute coverage from observations file.
// image_width / image_height: use 0 to trigger "unavailable" path; non-zero
//   for real computation.
struct CoverageSmokeScanResult {
  bool        ok{false};
  std::size_t covered_cells{0};
  double      coverage_ratio{0.0};
  std::string status;
  std::string error;
};

CoverageSmokeScanResult smoke_compute_coverage(const char* obs_path,
                                               int image_width,
                                               int image_height);

}  // namespace mscal::gui::workbench
