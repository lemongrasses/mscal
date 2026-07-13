// camera_preflight_panel.cpp — M7b dataset preflight quality section.

#include "workbench/camera_preflight_panel.hpp"

#include <cstdio>
#include <utility>
#include <vector>

#include <imgui.h>

#include "mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp"
#include "workbench/camera_target_observations_loader.hpp"
#include "workbench/ui_util.hpp"

namespace mscal::gui::workbench {
namespace {

namespace ci = mscal::calibration::camera_intrinsics;

ci::CameraPreflightInput make_input_from_gui_observations(
    const CameraTargetObservations& obs,
    std::size_t total_frames,
    int image_width,
    int image_height) {
  ci::CameraPreflightInput input;
  input.sensor_id     = obs.sensor_id;
  input.detector_name = obs.detector_name;
  input.target_type   = obs.target_type;
  input.image_width   = image_width;
  input.image_height  = image_height;
  // Documented fallback order for the dataset size: observations-file header
  // frame_count, then the loaded dataset preview size, then the view count.
  if (obs.frame_count > 0) {
    input.total_input_frame_count = obs.frame_count;
  } else if (total_frames > 0) {
    input.total_input_frame_count = total_frames;
  } else {
    input.total_input_frame_count = obs.frames.size();
  }

  input.views.reserve(obs.frames.size());
  for (const auto& frame : obs.frames) {
    ci::CameraPreflightViewInput v;
    v.view_index   = frame.frame_index;
    v.frame_path   = frame.frame_path;
    v.timestamp_ns = frame.timestamp_ns;
    v.detected     = frame.has_success ? frame.success : !frame.corners.empty();
    v.image_points_px.reserve(frame.corners.size());
    for (const auto& c : frame.corners) {
      v.image_points_px.emplace_back(c.image_x, c.image_y);
    }
    input.views.push_back(std::move(v));
  }
  return input;
}

ImVec4 readiness_color(const std::string& readiness) {
  if (readiness == "ready") {
    return ImVec4(0.25f, 0.82f, 0.38f, 1.0f);
  }
  if (readiness == "caution") {
    return ImVec4(0.92f, 0.78f, 0.22f, 1.0f);
  }
  if (readiness == "insufficient") {
    return ImVec4(0.92f, 0.32f, 0.32f, 1.0f);
  }
  return ImGui::GetStyle().Colors[ImGuiCol_Text];
}

// Cache: recompute only when the loaded observations or image size change.
struct PreflightUiCache {
  std::string source_path;
  std::size_t frame_count{0};
  std::size_t total_frames{0};
  int         image_width{0};
  int         image_height{0};
  bool        valid{false};
  ci::CameraDatasetPreflight preflight;
};

PreflightUiCache& preflight_cache() {
  static PreflightUiCache cache;
  return cache;
}

}  // namespace

void draw_camera_dataset_preflight_section(
    const CameraTargetObservations* observations,
    std::size_t total_frames,
    int image_width,
    int image_height) {
  ImGui::Spacing();
  ImGui::SeparatorText("Dataset Preflight");

  if (observations == nullptr || observations->frames.empty()) {
    ImGui::TextDisabled(
        "Dataset diagnostics unavailable (no target observations loaded).");
    return;
  }

  auto& cache = preflight_cache();
  const std::string src = observations->source_path.string();
  if (!cache.valid || cache.source_path != src ||
      cache.frame_count != observations->frames.size() ||
      cache.total_frames != total_frames ||
      cache.image_width != image_width ||
      cache.image_height != image_height) {
    cache.preflight = ci::compute_camera_dataset_preflight(
        make_input_from_gui_observations(*observations, total_frames,
                                         image_width, image_height));
    cache.source_path  = src;
    cache.frame_count  = observations->frames.size();
    cache.total_frames = total_frames;
    cache.image_width  = image_width;
    cache.image_height = image_height;
    cache.valid        = true;
  }
  const auto& pre = cache.preflight;

  ImGui::TextUnformatted("readiness");
  ImGui::SameLine();
  draw_badge(pre.readiness.c_str(), readiness_color(pre.readiness));
  ImGui::SameLine();
  ImGui::TextDisabled("(advisory only)");
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip(
        "Advisory dataset assessment before calibration.\n"
        "It never removes or deselects frames and does not\n"
        "replace the post-calibration quality gate.");
  }

  char buf[64];
  std::snprintf(buf, sizeof(buf), "%zu / %zu (ratio %.2f)",
                pre.detected_view_count, pre.total_input_frame_count,
                pre.detection_ratio);
  draw_key_value("detected", buf);
  std::snprintf(buf, sizeof(buf), "%zu", pre.total_observation_count);
  draw_key_value("points", buf);
  if (pre.geometry_available) {
    std::snprintf(buf, sizeof(buf), "%zu/9 cells", pre.covered_cell_count);
    draw_key_value("coverage", buf);
    std::snprintf(buf, sizeof(buf), "%zu scale / %zu orientation bins",
                  pre.scale_bin_count, pre.orientation_bin_count);
    draw_key_value("diversity", buf);
    std::snprintf(buf, sizeof(buf), "%zu similar views",
                  pre.redundancy_candidate_count);
    draw_key_value("redundant", buf);
  } else {
    draw_key_value("coverage", "n/a (image size unknown)");
  }
  if (pre.sharpness_available) {
    std::snprintf(buf, sizeof(buf), "min %.1f / median %.1f",
                  pre.min_sharpness, pre.median_sharpness);
    draw_key_value("sharpness", buf);
  }

  ImGui::Spacing();
  if (pre.findings.empty()) {
    ImGui::TextDisabled("No dataset findings.");
  } else {
    ImGui::TextUnformatted("Recommendations (advisory):");
    for (const auto& f : pre.findings) {
      ImGui::Bullet();
      ImGui::SameLine();
      ImGui::TextWrapped("%s", f.c_str());
    }
  }
  ImGui::PushStyleColor(ImGuiCol_Text,
                        ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
  ImGui::TextWrapped(
      "Orientation/scale metrics are image-space proxies; no 3D pose is "
      "computed.");
  ImGui::PopStyleColor();
}

PreflightSmokeResult smoke_compute_dataset_preflight(const char* obs_path,
                                                     int image_width,
                                                     int image_height) {
  PreflightSmokeResult result;
  if (obs_path == nullptr || obs_path[0] == '\0') {
    result.error = "observations path is empty";
    return result;
  }
  const auto obs = load_camera_target_observations(obs_path);
  if (!target_observations_load_ok(obs)) {
    result.error = "failed to load observations: " + std::string(obs_path);
    return result;
  }
  const auto pre = ci::compute_camera_dataset_preflight(
      make_input_from_gui_observations(obs, 0, image_width, image_height));
  result.ok                  = true;
  result.readiness           = pre.readiness;
  result.detected_view_count = pre.detected_view_count;
  result.finding_count       = pre.findings.size();
  return result;
}

}  // namespace mscal::gui::workbench
