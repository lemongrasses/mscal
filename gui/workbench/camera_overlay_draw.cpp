// camera_overlay_draw.cpp — detected corner overlay drawing (M5p/M6d2).

#include "workbench/camera_overlay_draw.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

constexpr ImU32 kCornerMarkerColor = IM_COL32(0, 220, 255, 255);
constexpr ImU32 kCornerIdTextColor = IM_COL32(255, 255, 255, 230);
constexpr ImU32 kResidualOkColor     = IM_COL32(80, 220, 120, 255);
constexpr ImU32 kResidualWarnColor   = IM_COL32(255, 200, 0, 255);
constexpr ImU32 kResidualSevereColor = IM_COL32(255, 60, 60, 255);
constexpr ImU32 kResidualFlatColor   = IM_COL32(255, 140, 40, 255);
constexpr ImU32 kProjectedMarkerColor = IM_COL32(255, 255, 255, 220);

bool pixel_in_image_bounds(int image_width, int image_height, double image_x,
                           double image_y) {
  if (image_width <= 0 || image_height <= 0) {
    return false;
  }
  return image_x >= 0.0 && image_y >= 0.0 &&
         image_x < static_cast<double>(image_width) &&
         image_y < static_cast<double>(image_height);
}

constexpr const char* kAprilCornerNames[] = {"TL", "TR", "BR", "BL"};

}  // namespace

int aprilgrid_corner_label(int corner_id, int tag_rows, int tag_cols,
                           char* buf, int buf_size) {
  if (corner_id < 0 || tag_rows <= 0 || tag_cols <= 0 || buf_size <= 0) {
    return -1;
  }
  const int tag_id   = corner_id / 4;
  const int corner_k = corner_id % 4;
  if (tag_id >= tag_rows * tag_cols) {
    return -1;
  }
  const int tag_row = tag_id / tag_cols;
  const int tag_col = tag_id % tag_cols;
  return std::snprintf(buf, static_cast<std::size_t>(buf_size),
                       "t%d r%dc%d %s",
                       tag_id, tag_row, tag_col, kAprilCornerNames[corner_k]);
}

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
      char label[32];
      bool tag_label = false;
      if (options.aprilgrid_config && frame.target_type == "aprilgrid") {
        tag_label = aprilgrid_corner_label(
                        corner.id,
                        options.aprilgrid_config->tag_rows,
                        options.aprilgrid_config->tag_cols,
                        label, static_cast<int>(sizeof(label))) >= 0;
      }
      if (!tag_label) {
        std::snprintf(label, sizeof(label), "%d", corner.id);
      }
      draw_list->AddText(ImVec2(pos.x + radius + 1.0f, pos.y - radius),
                         kCornerIdTextColor, label);
    }
  }

  return stats;
}

CameraResidualSeverity classify_residual_severity(
    double residual_norm_px, double warning_threshold_px,
    double severe_threshold_px) {
  if (!std::isfinite(residual_norm_px)) {
    return CameraResidualSeverity::Ok;
  }
  if (residual_norm_px >= severe_threshold_px) {
    return CameraResidualSeverity::Severe;
  }
  if (residual_norm_px >= warning_threshold_px) {
    return CameraResidualSeverity::Warning;
  }
  return CameraResidualSeverity::Ok;
}

ImU32 residual_color_for_severity(CameraResidualSeverity severity,
                                  bool color_by_norm) {
  if (!color_by_norm) {
    return kResidualFlatColor;
  }
  switch (severity) {
    case CameraResidualSeverity::Severe:
      return kResidualSevereColor;
    case CameraResidualSeverity::Warning:
      return kResidualWarnColor;
    default:
      return kResidualOkColor;
  }
}

void draw_projected_marker(ImDrawList* draw_list, const ImVec2& pos, float radius,
                           ImU32 color) {
  const float r = std::max(1.0f, std::min(radius, 8.0f));
  draw_list->AddLine(ImVec2(pos.x - r, pos.y), ImVec2(pos.x + r, pos.y), color, 1.0f);
  draw_list->AddLine(ImVec2(pos.x, pos.y - r), ImVec2(pos.x, pos.y + r), color, 1.0f);
  draw_list->AddRect(ImVec2(pos.x - r, pos.y - r), ImVec2(pos.x + r, pos.y + r),
                     color, 0.0f, 0, 1.0f);
}

CameraResidualOverlayDrawStats draw_camera_residual_overlay(
    ImDrawList* draw_list, OverlayDisplayPoint image_top_left,
    OverlayDisplaySize image_display_size, int image_width, int image_height,
    const CameraViewResiduals& residual_view,
    const CameraResidualOverlayRenderOptions& options) {
  CameraResidualOverlayDrawStats stats;
  stats.corner_count = residual_view.corners.size();

  const float observed_r =
      std::max(1.0f, std::min(options.observed_radius, 10.0f));
  const float projected_r =
      std::max(1.0f, std::min(options.projected_radius, 10.0f));
  const float thickness =
      std::max(0.5f, std::min(options.vector_thickness, 6.0f));
  const double scale =
      std::max(0.1, std::min(options.vector_scale, 10.0));

  for (const auto& corner : residual_view.corners) {
    if (!std::isfinite(corner.observed_x) || !std::isfinite(corner.observed_y) ||
        !std::isfinite(corner.projected_x) || !std::isfinite(corner.projected_y) ||
        !std::isfinite(corner.residual_norm_px)) {
      ++stats.skipped_non_finite;
      continue;
    }

    const bool obs_in = pixel_in_image_bounds(image_width, image_height,
                                              corner.observed_x, corner.observed_y);
    const bool proj_in =
        pixel_in_image_bounds(image_width, image_height, corner.projected_x,
                              corner.projected_y);
    if (!obs_in && !proj_in) {
      ++stats.skipped_out_of_bounds;
      continue;
    }

    stats.max_residual_norm_px =
        std::max(stats.max_residual_norm_px, corner.residual_norm_px);

    const double dx = (corner.projected_x - corner.observed_x) * scale;
    const double dy = (corner.projected_y - corner.observed_y) * scale;
    const double display_proj_x = corner.observed_x + dx;
    const double display_proj_y = corner.observed_y + dy;

    const OverlayDisplayPoint obs_mapped = map_image_pixel_to_display(
        image_top_left, image_display_size, image_width, image_height,
        corner.observed_x, corner.observed_y);
    const OverlayDisplayPoint proj_mapped = map_image_pixel_to_display(
        image_top_left, image_display_size, image_width, image_height,
        corner.projected_x, corner.projected_y);
    const OverlayDisplayPoint vec_end_mapped = map_image_pixel_to_display(
        image_top_left, image_display_size, image_width, image_height,
        display_proj_x, display_proj_y);

    const CameraResidualSeverity severity = classify_residual_severity(
        corner.residual_norm_px, options.warning_threshold_px,
        options.severe_threshold_px);
    const ImU32 color =
        residual_color_for_severity(severity, options.color_by_residual_norm);

    ++stats.drawn_count;
    if (draw_list == nullptr) {
      continue;
    }

    const ImVec2 obs_pos(obs_mapped.x, obs_mapped.y);
    if (obs_in) {
      draw_list->AddCircleFilled(obs_pos, observed_r, color);
    }

    if (options.show_projected_points && proj_in) {
      draw_projected_marker(draw_list, ImVec2(proj_mapped.x, proj_mapped.y),
                            projected_r, kProjectedMarkerColor);
    }

    if (options.show_residual_vectors && obs_in) {
      const ImVec2 end_pos(vec_end_mapped.x, vec_end_mapped.y);
      draw_list->AddLine(obs_pos, end_pos, color, thickness);
    }
  }

  return stats;
}

}  // namespace mscal::gui::workbench
