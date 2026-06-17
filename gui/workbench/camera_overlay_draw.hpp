// camera_overlay_draw.hpp — detected corner overlay on image preview (M5p/M6d2).
#pragma once

#include "workbench/camera_overlay_model.hpp"
#include "workbench/camera_residual_overlay_model.hpp"

#include <cstddef>

struct ImDrawList;
struct ImVec2;

namespace mscal::gui::workbench {

struct OverlayDisplayPoint {
  float x{0.0f};
  float y{0.0f};
};

struct OverlayDisplaySize {
  float width{0.0f};
  float height{0.0f};
};

struct CameraOverlayRenderOptions {
  bool  show_corners{true};
  bool  show_corner_ids{false};
  bool  color_by_row_col{false};
  float marker_radius{3.0f};
  std::optional<AprilGridLabelConfig> aprilgrid_config;
};

struct CameraOverlayDrawStats {
  std::size_t corner_count{0};
  std::size_t drawn_count{0};
  std::size_t skipped_non_finite{0};
  std::size_t skipped_out_of_bounds{0};
};

OverlayDisplayPoint map_image_pixel_to_display(OverlayDisplayPoint image_top_left,
                                               OverlayDisplaySize image_display_size,
                                               int image_width, int image_height,
                                               double image_x, double image_y);

// Format a tag-aware overlay label for an AprilGrid corner.
// Derives tag_id, tag_row, tag_col, and corner name (TL/TR/BR/BL) from the
// global corner_id using the convention: global_id = tag_id*4 + corner_k.
// Writes "t<tag_id> r<tag_row>c<tag_col> <TL|TR|BR|BL>" into buf.
// Returns the number of characters written (as snprintf), or -1 on invalid input.
int aprilgrid_corner_label(int corner_id, int tag_rows, int tag_cols,
                           char* buf, int buf_size);

CameraOverlayDrawStats draw_camera_corner_overlay(
    ImDrawList* draw_list, OverlayDisplayPoint image_top_left,
    OverlayDisplaySize image_display_size, int image_width, int image_height,
    const CameraObservationFrame& frame,
    const CameraOverlayRenderOptions& options);

enum class CameraResidualSeverity {
  Ok,
  Warning,
  Severe,
};

/// Visual-only severity for residual norm thresholds (M5w).
CameraResidualSeverity classify_residual_severity(double residual_norm_px,
                                                  double warning_threshold_px,
                                                  double severe_threshold_px);

struct CameraResidualOverlayRenderOptions {
  bool  show_projected_points{true};
  bool  show_residual_vectors{true};
  bool  color_by_residual_norm{true};
  float observed_radius{3.0f};
  float projected_radius{3.0f};
  float vector_thickness{1.5f};
  double warning_threshold_px{2.0};
  double severe_threshold_px{5.0};
  double vector_scale{1.0};
};

struct CameraResidualOverlayDrawStats {
  std::size_t corner_count{0};
  std::size_t drawn_count{0};
  std::size_t skipped_non_finite{0};
  std::size_t skipped_out_of_bounds{0};
  double      max_residual_norm_px{0.0};
};

CameraResidualOverlayDrawStats draw_camera_residual_overlay(
    ImDrawList* draw_list, OverlayDisplayPoint image_top_left,
    OverlayDisplaySize image_display_size, int image_width, int image_height,
    const CameraViewResiduals& residual_view,
    const CameraResidualOverlayRenderOptions& options);

}  // namespace mscal::gui::workbench
