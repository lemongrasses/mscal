// camera_overlay_draw.cpp — detected corner overlay drawing (M5p).

#include "workbench/camera_overlay_draw.hpp"

#include <cmath>
#include <cstdio>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

constexpr ImU32 kCornerMarkerColor = IM_COL32(0, 220, 255, 255);
constexpr ImU32 kCornerIdTextColor = IM_COL32(255, 255, 255, 230);

bool pixel_in_image_bounds(int image_width, int image_height, double image_x,
                           double image_y) {
  if (image_width <= 0 || image_height <= 0) {
    return false;
  }
  return image_x >= 0.0 && image_y >= 0.0 &&
         image_x < static_cast<double>(image_width) &&
         image_y < static_cast<double>(image_height);
}

}  // namespace

OverlayDisplayPoint map_image_pixel_to_display(
    OverlayDisplayPoint image_top_left, OverlayDisplaySize image_display_size,
    int image_width, int image_height, double image_x, double image_y) {
  if (image_width <= 0 || image_height <= 0 || image_display_size.width <= 0.0f ||
      image_display_size.height <= 0.0f) {
    return image_top_left;
  }
  const float u = static_cast<float>(image_x / static_cast<double>(image_width));
  const float v = static_cast<float>(image_y / static_cast<double>(image_height));
  return OverlayDisplayPoint{
      image_top_left.x + u * image_display_size.width,
      image_top_left.y + v * image_display_size.height};
}

CameraOverlayDrawStats draw_camera_corner_overlay(
    ImDrawList* draw_list, OverlayDisplayPoint image_top_left,
    OverlayDisplaySize image_display_size, int image_width, int image_height,
    const CameraObservationFrame& frame,
    const CameraOverlayRenderOptions& options) {
  CameraOverlayDrawStats stats;
  stats.corner_count = frame.corners.size();

  if (!options.show_corners) {
    return stats;
  }

  const float radius =
      std::max(1.0f, std::min(options.marker_radius, 10.0f));

  for (const auto& corner : frame.corners) {
    if (!std::isfinite(corner.image_x) || !std::isfinite(corner.image_y)) {
      ++stats.skipped_non_finite;
      continue;
    }
    if (!pixel_in_image_bounds(image_width, image_height, corner.image_x,
                               corner.image_y)) {
      ++stats.skipped_out_of_bounds;
      continue;
    }

    ++stats.drawn_count;
    if (draw_list == nullptr) {
      continue;
    }

    const OverlayDisplayPoint mapped = map_image_pixel_to_display(
        image_top_left, image_display_size, image_width, image_height,
        corner.image_x, corner.image_y);
    const ImVec2 pos(mapped.x, mapped.y);

    draw_list->AddCircleFilled(pos, radius, kCornerMarkerColor);

    if (options.show_corner_ids) {
      char label[16];
      std::snprintf(label, sizeof(label), "%d", corner.id);
      draw_list->AddText(ImVec2(pos.x + radius + 1.0f, pos.y - radius),
                         kCornerIdTextColor, label);
    }
  }

  return stats;
}

}  // namespace mscal::gui::workbench
