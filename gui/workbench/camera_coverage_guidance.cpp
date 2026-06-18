// camera_coverage_guidance.cpp — M6h4 image-space coverage guidance.
//
// Coverage thresholds (centralized, conservative, GUI guidance only):
//   GOOD_CELLS_THRESHOLD    = 7   (need at least 7/9 cells covered)
//   GOOD_FRAMES_THRESHOLD   = 20  (need at least 20 detected frames)
//   PARTIAL_CELLS_THRESHOLD = 4   (at least 4/9 cells)
//   CORNER_CELLS_REQUIRED   = 3   (at least 3 of the 4 corners covered for Good)
//
// These are conservative hints for a first calibration attempt. They do NOT
// guarantee successful calibration or low reprojection error.

#include "workbench/camera_coverage_guidance.hpp"

#include "workbench/camera_target_observations_loader.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

// --- Threshold constants ---
constexpr std::size_t kGoodCellsThreshold    = 7;
constexpr std::size_t kPartialCellsThreshold = 4;
constexpr std::size_t kGoodFramesThreshold   = 20;
constexpr std::size_t kCornerCellsRequired   = 3;

// 3x3 grid: row*3+col, row 0=top, col 0=left.
constexpr int kTopLeft      = 0;
constexpr int kTopCenter    = 1;
constexpr int kTopRight     = 2;
constexpr int kMiddleLeft   = 3;
constexpr int kCenter       = 4;
constexpr int kMiddleRight  = 5;
constexpr int kBottomLeft   = 6;
constexpr int kBottomCenter = 7;
constexpr int kBottomRight  = 8;

// Corner cell indices (for "at least N corners covered" check)
constexpr int kCornerCells[4] = {kTopLeft, kTopRight, kBottomLeft, kBottomRight};

void fill_cell_flags(CameraCoverageSummary& s) {
  s.top_left_covered      = s.grid_3x3[kTopLeft].covered;
  s.top_center_covered    = s.grid_3x3[kTopCenter].covered;
  s.top_right_covered     = s.grid_3x3[kTopRight].covered;
  s.middle_left_covered   = s.grid_3x3[kMiddleLeft].covered;
  s.center_covered        = s.grid_3x3[kCenter].covered;
  s.middle_right_covered  = s.grid_3x3[kMiddleRight].covered;
  s.bottom_left_covered   = s.grid_3x3[kBottomLeft].covered;
  s.bottom_center_covered = s.grid_3x3[kBottomCenter].covered;
  s.bottom_right_covered  = s.grid_3x3[kBottomRight].covered;
}

std::size_t count_covered_cells(const CameraCoverageSummary& s) {
  std::size_t n = 0;
  for (const auto& c : s.grid_3x3) {
    if (c.covered) ++n;
  }
  return n;
}

std::size_t count_covered_corners(const CameraCoverageSummary& s) {
  std::size_t n = 0;
  for (int ci : kCornerCells) {
    if (s.grid_3x3[static_cast<std::size_t>(ci)].covered) ++n;
  }
  return n;
}

const char* cell_name(int idx) {
  switch (idx) {
    case kTopLeft:      return "top-left";
    case kTopCenter:    return "top-center";
    case kTopRight:     return "top-right";
    case kMiddleLeft:   return "middle-left";
    case kCenter:       return "center";
    case kMiddleRight:  return "middle-right";
    case kBottomLeft:   return "bottom-left";
    case kBottomCenter: return "bottom-center";
    case kBottomRight:  return "bottom-right";
    default:            return "unknown";
  }
}

}  // namespace

CameraCoverageSummary compute_camera_coverage(
    const CameraTargetObservations& obs,
    std::size_t total_frames,
    int image_width,
    int image_height) {
  CameraCoverageSummary s;

  if (image_width <= 0 || image_height <= 0) {
    s.status_message =
        "Image size unavailable. Load a camera data source first.";
    return s;
  }

  s.image_width  = image_width;
  s.image_height = image_height;
  s.frame_count  = total_frames > 0 ? total_frames : obs.frame_count;
  s.detected_frame_count = obs.frames.size();

  if (s.frame_count > 0) {
    s.detected_frame_ratio =
        static_cast<double>(s.detected_frame_count) /
        static_cast<double>(s.frame_count);
  }

  // Accumulate corner observation counts into 3x3 cells.
  for (const auto& frame : obs.frames) {
    for (const auto& corner : frame.corners) {
      if (!std::isfinite(corner.image_x) || !std::isfinite(corner.image_y)) {
        continue;
      }
      if (corner.image_x < 0.0 || corner.image_x >= static_cast<double>(image_width) ||
          corner.image_y < 0.0 || corner.image_y >= static_cast<double>(image_height)) {
        continue;
      }
      const int col = static_cast<int>(corner.image_x * 3.0 /
                                       static_cast<double>(image_width));
      const int row = static_cast<int>(corner.image_y * 3.0 /
                                       static_cast<double>(image_height));
      const int ci  = std::clamp(row, 0, 2) * 3 + std::clamp(col, 0, 2);
      s.grid_3x3[static_cast<std::size_t>(ci)].observation_count++;
      s.total_observation_count++;
    }
  }

  for (auto& cell : s.grid_3x3) {
    cell.covered = (cell.observation_count > 0);
  }
  fill_cell_flags(s);

  const std::size_t covered = count_covered_cells(s);
  s.image_area_coverage_ratio = static_cast<double>(covered) / 9.0;

  // --- Generate guidance messages ---
  if (s.detected_frame_count == 0) {
    s.status_message = "Insufficient";
    s.guidance_messages.push_back(
        "No detected frames. Load a target_observations.yaml with successful "
        "detections before calibrating.");
    s.valid = true;
    return s;
  }

  if (s.detected_frame_count < kGoodFramesThreshold) {
    char buf[128];
    std::snprintf(buf, sizeof(buf),
                  "Few frames have detections (%zu). Add more successful "
                  "target observations before calibration.",
                  s.detected_frame_count);
    s.guidance_messages.push_back(buf);
  }

  // Report each uncovered cell.
  for (int ci = 0; ci < 9; ++ci) {
    if (!s.grid_3x3[static_cast<std::size_t>(ci)].covered) {
      char buf[96];
      std::snprintf(buf, sizeof(buf),
                    "The %s image area is under-covered. Add views with the "
                    "target near that region.",
                    cell_name(ci));
      s.guidance_messages.push_back(buf);
    }
  }

  // High-level status based on covered cells.
  const std::size_t covered_corners = count_covered_corners(s);
  if (covered >= kGoodCellsThreshold &&
      s.center_covered &&
      covered_corners >= kCornerCellsRequired &&
      s.detected_frame_count >= kGoodFramesThreshold) {
    s.status_message = "Good";
    if (s.guidance_messages.empty()) {
      s.guidance_messages.push_back(
          "Coverage looks broad enough for an initial calibration run.");
    }
  } else if (covered >= kPartialCellsThreshold) {
    s.status_message = "Partial";
    if (!s.center_covered) {
      s.guidance_messages.push_back(
          "Coverage is concentrated near the image edges. Add center views.");
    } else if (covered_corners < 2) {
      s.guidance_messages.push_back(
          "Coverage is concentrated near the center. Add views with the "
          "target near image corners.");
    }
  } else {
    s.status_message = "Poor";
    if (s.center_covered && covered_corners == 0) {
      s.guidance_messages.push_back(
          "Coverage is concentrated near the center. Add views with the "
          "target near image corners.");
    }
  }

  s.valid = true;
  return s;
}

void draw_camera_coverage_section(const CameraTargetObservations* observations,
                                  std::size_t total_frames,
                                  int image_width, int image_height) {
  ImGui::SeparatorText("Coverage Guidance");

  if (observations == nullptr || observations->frames.empty()) {
    ImGui::TextDisabled(
        "Load target_observations.yaml to compute coverage guidance.");
    return;
  }

  if (image_width <= 0 || image_height <= 0) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                       "Image size unavailable. Load a camera data source "
                       "first to see coverage grid.");
    // Still show basic frame stats without grid.
    ImGui::Text("Detected frames:   %zu", observations->frames.size());
    if (total_frames > 0) {
      ImGui::Text("Total frames:      %zu", total_frames);
    }
    return;
  }

  const CameraCoverageSummary s =
      compute_camera_coverage(*observations, total_frames, image_width, image_height);

  if (!s.valid) {
    ImGui::TextDisabled("%s", s.status_message.c_str());
    return;
  }

  // --- Summary row ---
  ImGui::Text("Detected frames:   %zu / %zu", s.detected_frame_count,
              s.frame_count);
  if (s.frame_count > 0) {
    ImGui::Text("Detection rate:    %.0f%%",
                s.detected_frame_ratio * 100.0);
  }
  ImGui::Text("Total observations:%zu", s.total_observation_count);

  const std::size_t covered = static_cast<std::size_t>(
      std::round(s.image_area_coverage_ratio * 9.0));
  ImGui::Text("Covered cells:     %zu / 9", covered);
  ImGui::Text("Area coverage:     %.0f%%",
              s.image_area_coverage_ratio * 100.0);

  // Status with color hint.
  ImVec4 status_color{0.8f, 0.8f, 0.8f, 1.0f};
  if (s.status_message == "Good") {
    status_color = ImVec4(0.4f, 1.0f, 0.4f, 1.0f);
  } else if (s.status_message == "Partial") {
    status_color = ImVec4(1.0f, 0.85f, 0.2f, 1.0f);
  } else if (s.status_message == "Poor" ||
             s.status_message == "Insufficient") {
    status_color = ImVec4(1.0f, 0.45f, 0.45f, 1.0f);
  }
  ImGui::TextColored(status_color, "Status: %s", s.status_message.c_str());

  // --- 3x3 grid table ---
  ImGui::Spacing();
  ImGui::TextUnformatted("Image coverage grid (3x3):");
  if (ImGui::BeginTable("coverage_grid", 3,
                        ImGuiTableFlags_Borders |
                        ImGuiTableFlags_SizingStretchSame)) {
    for (int row = 0; row < 3; ++row) {
      ImGui::TableNextRow();
      for (int col = 0; col < 3; ++col) {
        ImGui::TableSetColumnIndex(col);
        const auto& cell =
            s.grid_3x3[static_cast<std::size_t>(row * 3 + col)];
        if (cell.covered) {
          ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                             "covered n=%zu", cell.observation_count);
        } else {
          ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "missing");
        }
      }
    }
    ImGui::EndTable();
  }

  // --- Guidance messages ---
  if (!s.guidance_messages.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted("Guidance:");
    for (const auto& msg : s.guidance_messages) {
      ImGui::TextWrapped("  * %s", msg.c_str());
    }
  }
}

void draw_coverage_grid_overlay(ImDrawList*         draw_list,
                                OverlayDisplayPoint image_top_left,
                                OverlayDisplaySize  image_display_size,
                                const CameraCoverageSummary& summary) {
  if (!summary.valid || draw_list == nullptr) return;
  if (image_display_size.width <= 0.0f || image_display_size.height <= 0.0f) {
    return;
  }

  constexpr ImU32 kGridLineColor = IM_COL32(200, 200, 200, 80);
  const float w = image_display_size.width;
  const float h = image_display_size.height;
  const float x0 = image_top_left.x;
  const float y0 = image_top_left.y;

  // Two vertical lines dividing image into thirds.
  draw_list->AddLine(ImVec2(x0 + w / 3.0f, y0),
                     ImVec2(x0 + w / 3.0f, y0 + h),
                     kGridLineColor, 1.0f);
  draw_list->AddLine(ImVec2(x0 + 2.0f * w / 3.0f, y0),
                     ImVec2(x0 + 2.0f * w / 3.0f, y0 + h),
                     kGridLineColor, 1.0f);

  // Two horizontal lines dividing image into thirds.
  draw_list->AddLine(ImVec2(x0, y0 + h / 3.0f),
                     ImVec2(x0 + w, y0 + h / 3.0f),
                     kGridLineColor, 1.0f);
  draw_list->AddLine(ImVec2(x0, y0 + 2.0f * h / 3.0f),
                     ImVec2(x0 + w, y0 + 2.0f * h / 3.0f),
                     kGridLineColor, 1.0f);
}

CoverageSmokeScanResult smoke_compute_coverage(const char* obs_path,
                                               int image_width,
                                               int image_height) {
  CoverageSmokeScanResult out;
  if (obs_path == nullptr || obs_path[0] == '\0') {
    out.error = "obs_path is empty";
    return out;
  }

  const CameraTargetObservations doc = load_camera_target_observations(obs_path);
  if (!doc.errors.empty()) {
    out.error = doc.errors[0];
    return out;
  }

  const CameraCoverageSummary s =
      compute_camera_coverage(doc, doc.frame_count, image_width, image_height);

  if (image_width <= 0 || image_height <= 0) {
    // No image dims — still a valid smoke (tests the no-dims path).
    out.ok     = true;
    out.status = "image_size_unavailable";
    return out;
  }

  out.ok = s.valid;
  if (!s.valid) {
    out.error = s.status_message;
    return out;
  }

  out.covered_cells  = 0;
  for (const auto& c : s.grid_3x3) {
    if (c.covered) ++out.covered_cells;
  }
  out.coverage_ratio = s.image_area_coverage_ratio;
  out.status         = s.status_message;
  return out;
}

}  // namespace mscal::gui::workbench
