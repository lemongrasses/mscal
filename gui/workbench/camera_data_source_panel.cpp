// camera_data_source_panel.cpp — M6h2 camera data source selector and image preview.
// M6h3: added target observation overlay and section.
// M6h4: added coverage guidance section and optional coverage grid overlay.
// M6h4a: added detector execution section and get_camera_data_source_info().
// M6h5: added calibration run section (select-target-observations + camera-calibrate).

#include "workbench/camera_data_source_panel.hpp"

#include "workbench/camera_calibration_run.hpp"
#include "workbench/camera_coverage_guidance.hpp"
#include "workbench/camera_detector_execution.hpp"
#include "workbench/camera_preflight_panel.hpp"
#include "workbench/camera_image_loader.hpp"
#include "workbench/camera_target_observation_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/camera_live_capture.hpp"
#include "workbench/camera_opencv_live_capture.hpp"
#include "workbench/camera_basler_pylon_live_capture.hpp"
#include "workbench/ui_util.hpp"

#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/adapters/common/camera_diagnostics.hpp"
#include "mscal/adapters/common/camera_diagnostics_builder.hpp"
#include "mscal/adapters/euroc_camera/euroc_camera_reader.hpp"
#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

struct CameraDataSourcePanelState {
  // User inputs
  int  source_type_index{0};   // 0=Image Folder, 1=EuRoC Camera
  char path_input[512]{};

  // Loaded dataset frames
  CameraDatasetPreviewState preview;

  // Diagnostics
  adapters::common::CameraDatasetDiagnostics diag;
  bool has_diag{false};

  // Image preview (OpenGL texture)
  LoadedCameraImage current_image;
  int loaded_image_index{-1};

  // Coverage grid overlay toggle (M6h4)
  bool show_coverage_grid{false};
};

CameraDataSourcePanelState& panel_state() {
  static CameraDataSourcePanelState s;
  return s;
}

// timestamp_source/timestamp_file are non-empty only for the M8e live-
// Camera finalization handoff (sidecar_csv from the recording); the normal
// button-triggered scan (no args) preserves prior behavior exactly.
void scan_camera_dataset(const std::string& timestamp_source = {},
                         const std::string& timestamp_file = {}) {
  auto& ps = panel_state();

  // Release any previous texture
  release_camera_image_texture(ps.current_image);
  ps.loaded_image_index = -1;
  ps.preview             = CameraDatasetPreviewState{};
  ps.has_diag            = false;

  if (ps.path_input[0] == '\0') {
    ps.preview.error_message = "Path is empty - enter a directory path.";
    return;
  }

  // Expand "~" and normalize before handing the path to the adapter.
  std::string norm_error;
  const std::string norm = normalized_picker_path(ps.path_input, &norm_error);
  if (!norm_error.empty()) {
    ps.preview.error_message = "Path error: " + norm_error;
    return;
  }
  if (auto* guided = get_guided_camera_workflow()) {
    guided->raw_dataset_path = norm;
    guided->data_source_type =
        ps.source_type_index == 1 ? "euroc_camera" : "image_folder";
  }

  adapters::common::CameraDataSourceConfig cfg;
  cfg.input_path  = norm;
  const auto* guided = get_guided_camera_workflow();
  cfg.sensor_id = guided != nullptr && !guided->camera.sensor_id.empty()
                      ? guided->camera.sensor_id
                      : "cam0";

  switch (ps.source_type_index) {
    case 1:  cfg.requested_format = "euroc_camera"; break;
    default: cfg.requested_format = "image_folder"; break;
  }
  if (!timestamp_source.empty()) {
    cfg.timestamp_source = timestamp_source;
    if (!timestamp_file.empty()) cfg.timestamp_file = timestamp_file;
  }

  adapters::common::CameraAdapterRegistry registry;
  adapters::euroc_camera::register_euroc_camera_adapter(registry);
  adapters::camera_image_folder::register_camera_image_folder_adapter(registry);

  auto result = adapters::common::load_camera_dataset(registry, cfg);
  if (!result) {
    ps.preview.error_message = result.error().message();
    return;
  }

  const auto& dataset = result.value();
  const bool has_ts =
      !dataset.frames.empty() && dataset.frames[0].t.nanoseconds() != 0;

  ps.preview.frames.reserve(dataset.frames.size());
  for (std::size_t i = 0; i < dataset.frames.size(); ++i) {
    const auto& f = dataset.frames[i];
    CameraFramePreview fp;
    fp.index         = i;
    fp.path          = f.image.path;
    fp.has_timestamp = has_ts;
    fp.timestamp_s   = f.t.seconds();
    ps.preview.frames.push_back(fp);
  }
  ps.preview.selected_index = 0;
  ps.preview.loaded         = true;

  if (dataset.frames.empty()) {
    ps.preview.error_message = "No image frames found at that path.";
    ps.preview.loaded        = false;
    return;
  }

  char buf[256];
  std::snprintf(buf, sizeof(buf), "%zu frame(s) loaded via %s",
                dataset.frames.size(), dataset.metadata.adapter_name.c_str());
  ps.preview.status_message = buf;

  ps.diag     = adapters::common::build_camera_diagnostics(dataset, dataset.metadata);
  ps.has_diag = true;

  std::vector<std::string> image_paths;
  image_paths.reserve(ps.preview.frames.size());
  for (const auto& frame : ps.preview.frames) {
    image_paths.push_back(frame.path);
  }
  int width = 0;
  int height = 0;
  if (discover_first_image_dimensions(image_paths, &width, &height)) {
    set_guided_camera_image_dimensions(width, height);
  }

  // Refresh config candidates (sensor.yaml, target-config YAMLs) from the
  // new data source path (M6h4b).
  refresh_config_candidates();
}

void maybe_reload_image() {
  auto& ps  = panel_state();
  int   idx = static_cast<int>(ps.preview.selected_index);

  if (idx == ps.loaded_image_index) {
    return;
  }

  release_camera_image_texture(ps.current_image);
  ps.current_image       = {};
  ps.loaded_image_index  = -1;

  if (!ps.preview.loaded || ps.preview.frames.empty()) {
    return;
  }
  if (idx < 0 || idx >= static_cast<int>(ps.preview.frames.size())) {
    return;
  }

  // frame_path is an absolute path from the adapter; pass "" as image_dir
  const std::string& fp = ps.preview.frames[static_cast<std::size_t>(idx)].path;
  ps.current_image      = load_camera_image_to_texture("", fp);
  ps.loaded_image_index = idx;
}

void draw_data_source_section() {
  auto& ps = panel_state();
  auto* guided = get_guided_camera_workflow();

  ImGui::SeparatorText("1. Source");

  if (guided != nullptr) {
    char session_name[128]{};
    std::snprintf(session_name, sizeof(session_name), "%s",
                  guided->session_name.c_str());
    if (ImGui::InputText("Session name", session_name,
                         sizeof(session_name))) {
      guided->session_name = session_name;
    }
  }

  const char* types[] = {"Image Folder", "EuRoC Camera", "Live Camera (fake)",
                        "OpenCV Live Camera", "Basler/pylon Live Camera"};
  ImGui::SetNextItemWidth(160.0f);
  if (ImGui::Combo("Source type", &ps.source_type_index, types, 5) &&
      guided != nullptr) {
    guided->data_source_type = ps.source_type_index == 1   ? "euroc_camera"
                               : ps.source_type_index == 2 ? "live_camera"
                               : ps.source_type_index == 3
                                   ? "live_camera_opencv"
                               : ps.source_type_index == 4
                                   ? "live_camera_basler_pylon"
                                   : "image_folder";
  }

  if (ps.source_type_index == 2 || ps.source_type_index == 3 ||
      ps.source_type_index == 4) {
    const std::string session_name =
        guided != nullptr ? guided->session_name : "camera-calibration";
    const bool available = ps.source_type_index == 2
                                ? camera_live_capture_available()
                           : ps.source_type_index == 3
                                ? opencv_live_capture_available()
                                : basler_pylon_live_capture_available();
    if (!available) {
      ImGui::TextDisabled(
          "Live capture requires a camera backend; not included in this "
          "build.");
      return;
    }
    const bool finalized =
        ps.source_type_index == 2
            ? draw_camera_live_capture_section(session_name)
        : ps.source_type_index == 3
            ? draw_camera_opencv_live_capture_section(session_name)
            : draw_camera_basler_pylon_live_capture_section(session_name);
    if (finalized) {
      // Finalized (complete) this frame: hand off to the existing
      // image-folder guided workflow, exactly as if the operator had
      // pointed Guided mode at this folder directly.
      const ManagedCameraWorkspace ws = managed_camera_workspace(session_name);
      const std::string images_dir    = (ws.recording / "images").string();
      const std::string sidecar       = (ws.recording / "timestamps.csv").string();
      ps.source_type_index            = 0;
      std::snprintf(ps.path_input, sizeof(ps.path_input), "%s",
                   images_dir.c_str());
      scan_camera_dataset("sidecar_csv", sidecar);
    }
    return;
  }

  {
    PathPickerOptions opt;
    opt.mode             = PathPickerMode::SelectFolder;
    opt.require_existing = true;
    if (draw_path_picker_row("Raw dataset path", ps.path_input,
                             sizeof(ps.path_input), opt) &&
        guided != nullptr) {
      guided->raw_dataset_path = ps.path_input;
    }
  }

  ImGui::Spacing();
  if (draw_action_button("Scan / Load Dataset", ps.path_input[0] != '\0',
                         "Enter or browse a dataset folder first.")) {
    scan_camera_dataset();
  }

  if (!ps.preview.error_message.empty()) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f), "Error:");
    ImGui::TextWrapped("%s", ps.preview.error_message.c_str());
  } else if (!ps.preview.status_message.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted(ps.preview.status_message.c_str());
  }
}

void draw_dataset_summary_section() {
  auto& ps = panel_state();
  if (!ps.preview.loaded || !ps.has_diag) {
    ImGui::SeparatorText("Dataset Summary");
    ImGui::TextDisabled("Load a dataset to see diagnostics.");
    return;
  }

  const auto& d = ps.diag;

  ImGui::SeparatorText("Dataset Summary");

  ImGui::Text("Adapter:     %s", d.adapter_name.c_str());
  ImGui::Text("Format:      %s", d.detected_format.c_str());
  ImGui::Text("Frame count: %" PRId64, d.frame_count);

  // Long frame paths are clipped with a full-value hover tooltip so they
  // cannot stretch the status column (M6j7).
  if (!d.first_frame_path.empty()) {
    ImGui::TextDisabled("First frame:");
    draw_value_ellipsized(d.first_frame_path.c_str());
  }
  if (!d.last_frame_path.empty()) {
    ImGui::TextDisabled("Last frame:");
    draw_value_ellipsized(d.last_frame_path.c_str());
  }

  if (d.timestamps_provided && !d.timestamps_placeholder) {
    ImGui::Text("Timestamp source: %s", d.timestamp_source.c_str());
    ImGui::Text("Duration:    %.3f s", d.duration_s);
    if (d.sample_rate_hz > 0.0) {
      ImGui::Text("Rate:        %.1f Hz", d.sample_rate_hz);
    }
    if (!d.timestamp_monotonic) {
      ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                         "Warning: non-monotonic timestamps");
    }
    if (d.gap_count > 0) {
      ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f),
                         "Warning: %" PRId64 " gap(s) > %.2f s",
                         d.gap_count, d.gap_threshold_s);
    }
  } else {
    ImGui::TextDisabled("Timestamps: not provided (filenames used as order)");
  }

  for (const auto& w : d.warnings) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "Warning: %s", w.c_str());
  }
}

void draw_image_preview_section() {
  auto& ps = panel_state();

  ImGui::SeparatorText("Image Preview");

  if (!ps.preview.loaded || ps.preview.frames.empty()) {
    ImGui::TextDisabled("No dataset loaded.");
    return;
  }

  int idx = static_cast<int>(ps.preview.selected_index);
  const int n = static_cast<int>(ps.preview.frames.size());

  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::SliderInt("##frame_idx", &idx, 0, n - 1, "Frame %d")) {
    ps.preview.selected_index = static_cast<std::size_t>(idx);
  }

  if (idx >= 0 && idx < n) {
    const auto& fp = ps.preview.frames[static_cast<std::size_t>(idx)];
    ImGui::TextWrapped("File: %s", fp.path.c_str());
    if (fp.has_timestamp) {
      ImGui::Text("Timestamp: %.6f s", fp.timestamp_s);
    } else {
      ImGui::TextDisabled("Timestamp: n/a");
    }
  }

  maybe_reload_image();

  ImGui::Spacing();
  const auto& img = ps.current_image;
  if (!img.error.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                       "Image load error: %s", img.error.c_str());
  } else if (img.texture_valid && img.width > 0 && img.height > 0) {
    const float avail_w = ImGui::GetContentRegionAvail().x;
    const float max_w   = std::min(avail_w, 640.0f);
    const float aspect  = static_cast<float>(img.height) /
                          static_cast<float>(img.width);
    const float disp_w = max_w;
    const float disp_h = max_w * aspect;
    ImGui::Image(
        static_cast<ImTextureID>(static_cast<std::uintptr_t>(img.texture_id)),
        ImVec2(disp_w, disp_h));
    // Draw overlays on top of the image.
    {
      const ImVec2 img_tl = ImGui::GetItemRectMin();
      const ImVec2 img_br = ImGui::GetItemRectMax();
      const OverlayDisplayPoint tl{img_tl.x, img_tl.y};
      const OverlayDisplaySize  ds{img_br.x - img_tl.x, img_br.y - img_tl.y};
      ImDrawList* dl = ImGui::GetWindowDrawList();

      // Detected corner/tag overlay (M6h3).
      const std::string& fp =
          ps.preview.frames[static_cast<std::size_t>(idx)].path;
      draw_target_obs_frame_overlay(dl, tl, ds, img.width, img.height, fp);

      // Coverage grid overlay (M6h4, optional).
      if (ps.show_coverage_grid) {
        const auto* obs = get_loaded_camera_observations();
        if (obs != nullptr) {
          const CameraCoverageSummary cov = compute_camera_coverage(
              *obs, ps.preview.frames.size(), img.width, img.height);
          draw_coverage_grid_overlay(dl, tl, ds, cov);
        }
      }
    }
    ImGui::SameLine();
    ImGui::Checkbox("Show coverage grid", &ps.show_coverage_grid);
    ImGui::Text("%d x %d px", img.width, img.height);
  } else {
    ImGui::TextDisabled("Loading image...");
  }
}

void draw_next_steps_section() {
  ImGui::SeparatorText("Camera Calibration Workflow");

  const auto& state = panel_state();
  const ImVec4 green {0.4f, 1.0f, 0.5f, 1.0f};
  const ImVec4 amber {1.0f, 0.8f, 0.4f, 1.0f};

  // M6j7: step lines wrap inside the status column instead of clipping.
  auto step_line = [](const ImVec4& color, const char* text) {
    ImGui::PushStyleColor(ImGuiCol_Text, color);
    ImGui::TextWrapped("%s", text);
    ImGui::PopStyleColor();
  };

  // Step 1 — data source.
  if (state.preview.loaded) {
    char buf[96];
    std::snprintf(buf, sizeof(buf),
                  "1 Camera data source loaded (%zu frame(s)).",
                  state.preview.frames.size());
    step_line(green, buf);
  } else {
    step_line(amber, "1 Load a camera data source above.");
  }

  // Step 2 — sensor.yaml + target-config.
  const auto* wfg        = get_camera_workflow_config();
  const bool  has_sensor = wfg && !wfg->camera_config_path.empty();
  const bool  has_target = wfg && !wfg->target_config_path.empty();
  if (has_sensor && has_target) {
    step_line(green, "2 Target and Camera configuration ready.");
  } else {
    step_line(amber,
        "2 Configure Target and Camera settings.");
  }

  // Step 3 — target observations.
  const std::string obs_path = get_loaded_observations_path();
  if (!obs_path.empty()) {
    step_line(green, "3 Target observations loaded.");
  } else {
    step_line(amber,
        "3 Click Detect, or import existing observations in Advanced.");
  }

  // Step 4 — calibration run.
  const auto* cal      = get_calibration_run_state();
  const bool  cal_done = cal &&
      cal->status == CameraCalibrationRunStatus::Succeeded;
  if (cal_done) {
    step_line(green,
        "4 Calibration complete. Review results in Artifact Review.");
  } else {
    step_line(amber,
        "4 Review Dataset Quality, then click Calibrate.");
  }
}

}  // namespace

CameraDataSourceInfo get_camera_data_source_info() {
  const auto& ps = panel_state();
  CameraDataSourceInfo info;
  info.loaded       = ps.preview.loaded;
  info.images_path  = ps.path_input;
  const auto* guided = get_guided_camera_workflow();
  info.sensor_id = guided != nullptr && !guided->camera.sensor_id.empty()
                       ? guided->camera.sensor_id
                       : "cam0";
  switch (ps.source_type_index) {
    case 1:  info.image_format = "euroc_camera"; break;
    default: info.image_format = "image_folder"; break;
  }
  return info;
}

void apply_guided_camera_data_source(const std::string& source_type,
                                     const std::string& path) {
  auto& ps = panel_state();
  ps.source_type_index = source_type == "euroc_camera" ? 1 : 0;
  const std::size_t n = std::min(path.size(), sizeof(ps.path_input) - 1);
  std::memcpy(ps.path_input, path.c_str(), n);
  ps.path_input[n] = '\0';
}

bool preload_guided_camera_data_source(const std::string& source_type,
                                       const std::string& path) {
  apply_guided_camera_data_source(source_type, path);
  scan_camera_dataset();
  return panel_state().preview.loaded;
}

void apply_guided_camera_source_type(const std::string& source_type) {
  auto& ps = panel_state();
  ps.source_type_index = source_type == "euroc_camera" ? 1
                         : source_type == "live_camera" ? 2
                         : source_type == "live_camera_opencv" ? 3
                         : source_type == "live_camera_basler_pylon" ? 4
                                                        : 0;
  if (auto* guided = get_guided_camera_workflow()) {
    guided->data_source_type = source_type;
  }
}

CameraDatasetScanResult smoke_scan_camera_dataset(const char* path,
                                                  const char* format) {
  CameraDatasetScanResult out;
  if (path == nullptr || path[0] == '\0') {
    out.error = "path is empty";
    return out;
  }

  adapters::common::CameraDataSourceConfig cfg;
  cfg.input_path       = path;
  cfg.requested_format = (format != nullptr && format[0] != '\0') ? format : "auto";

  adapters::common::CameraAdapterRegistry registry;
  adapters::euroc_camera::register_euroc_camera_adapter(registry);
  adapters::camera_image_folder::register_camera_image_folder_adapter(registry);

  auto result = adapters::common::load_camera_dataset(registry, cfg);
  if (!result) {
    out.error = result.error().message();
    return out;
  }

  out.ok           = true;
  out.frame_count  = result.value().frames.size();
  out.adapter_name = result.value().metadata.adapter_name;
  return out;
}

// M6j5 mockup-driven layout: three-zone page — left Workflow Controls,
// center Image Preview / Coverage, right Dataset Status.
void draw_camera_data_source_panel() {
  const auto& state = panel_state();

  draw_page_title(
      "Camera Calibration",
      "Calibrate camera intrinsics from checkerboard / AprilGrid images.");

  // Workflow stepper.
  {
    const auto* wfg        = get_camera_workflow_config();
    const bool  has_config = wfg && !wfg->camera_config_path.empty() &&
                             !wfg->target_config_path.empty();
    const bool  has_obs    = !get_loaded_observations_path().empty();
    const auto* cal        = get_calibration_run_state();
    const bool  cal_done   = cal &&
        cal->status == CameraCalibrationRunStatus::Succeeded;
    const char* const step_labels[] = {
        "Source", "Target", "Camera", "Detect", "Dataset Quality",
        "Calibrate", "Results / Export"};
    const bool step_done[] = {
        state.preview.loaded, has_config, has_config, has_obs, has_obs,
        cal_done, cal_done};
    draw_stepper(step_labels, step_done, 7);
  }

  // M6j7: deterministic narrow fallback — below the threshold the three
  // zones stack vertically (controls, preview, status) at full width.
  const bool  narrow    = use_narrow_layout(880.0f);
  const float spacing_x = ImGui::GetStyle().ItemSpacing.x;
  const float left_w    = narrow ? 0.0f : 340.0f;
  const float right_w   = 280.0f;
  const float avail_w   = ImGui::GetContentRegionAvail().x;
  const float center_w  = narrow
      ? 0.0f
      : std::max(avail_w - left_w - right_w - 2.0f * spacing_x, 200.0f);
  const ImGuiChildFlags column_flags =
      ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding |
      (narrow ? ImGuiChildFlags_AutoResizeY : ImGuiChildFlags_None);

  // Left column: workflow controls.
  if (ImGui::BeginChild("##cam_controls", ImVec2(left_w, 0.0f),
                        column_flags)) {
    ImGui::SeparatorText("Workflow Controls");
    draw_data_source_section();
    ImGui::Spacing();
    draw_guided_camera_config_section(state.preview.loaded);
    ImGui::Spacing();
    // Detector execution section (M6h4a): run detect-targets-debug from GUI.
    draw_camera_detector_section(state.preview.loaded);
    ImGui::Spacing();
    // Target observation loading, overlay controls, per-frame status (M6h3).
    {
      const std::string cur_path =
          (state.preview.loaded && !state.preview.frames.empty())
              ? state.preview.frames[state.preview.selected_index].path
              : "";
      draw_camera_target_observation_section(cur_path, state.preview.loaded);
    }
    ImGui::Spacing();
    // Calibration run section (M6h5): selection + camera-calibrate.
    draw_camera_calibration_run_section();
  }
  ImGui::EndChild();

  if (!narrow) {
    ImGui::SameLine();
  }

  // Center column: image preview, overlays, and coverage guidance.
  if (ImGui::BeginChild("##cam_preview", ImVec2(center_w, 0.0f),
                        column_flags)) {
    draw_image_preview_section();
    ImGui::Spacing();
    // Coverage guidance section (M6h4).
    {
      const auto*       obs   = get_loaded_camera_observations();
      const int         img_w = state.current_image.width;
      const int         img_h = state.current_image.height;
      const std::size_t total_frames = state.preview.frames.size();
      draw_camera_coverage_section(obs, total_frames, img_w, img_h);
      // Dataset preflight section (M7b, advisory only).
      draw_camera_dataset_preflight_section(obs, total_frames, img_w, img_h);
    }
  }
  ImGui::EndChild();

  if (!narrow) {
    ImGui::SameLine();
  }

  // Right column: dataset status and workflow progress.
  if (ImGui::BeginChild("##cam_status", ImVec2(0.0f, 0.0f),
                        column_flags)) {
    ImGui::SeparatorText("Dataset Status");
    draw_dataset_summary_section();
    ImGui::Spacing();
    draw_next_steps_section();
  }
  ImGui::EndChild();
}

}  // namespace mscal::gui::workbench
