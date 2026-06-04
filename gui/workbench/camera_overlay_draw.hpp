// camera_overlay_draw.hpp — detected corner overlay on image preview (M5p).
#pragma once

#include "workbench/camera_overlay_model.hpp"

#include <cstddef>

struct ImDrawList;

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

CameraOverlayDrawStats draw_camera_corner_overlay(
    ImDrawList* draw_list, OverlayDisplayPoint image_top_left,
    OverlayDisplaySize image_display_size, int image_width, int image_height,
    const CameraObservationFrame& frame,
    const CameraOverlayRenderOptions& options);

}  // namespace mscal::gui::workbench
