// camera_workflow_config.cpp — M6h4b camera-config / target-config picker.
//
// Infers sensor.yaml and nearby target-config YAML candidates from the loaded
// data source path. Shared state is read by the detector execution panel (M6h4a)
// and the future calibration run panel (M6h5).

#include "workbench/camera_workflow_config.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/ui_util.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <set>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

struct ConfigPanelState {
  CameraWorkflowConfigState config;
  GuidedCameraWorkflowState guided;

  // ImGui InputText buffers
  char target_config_input[512]{};
  char camera_config_input[512]{};

  // Resolution parsed from camera config (display-only)
  std::string camera_resolution;

  // Which candidate is selected in each listbox
  int selected_target_idx{-1};
  int selected_camera_idx{-1};
};

ConfigPanelState& panel_state() {
  static ConfigPanelState s;
  return s;
}

// -------------------------------------------------------------------------
// Helpers
// -------------------------------------------------------------------------

static std::string to_lower(const std::string& s) {
  std::string out = s;
  for (char& c : out) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return out;
}

static bool has_target_keyword(const std::string& path) {
  const std::string lower = to_lower(path);
  for (const char* kw : {"april", "grid", "checker", "chess", "target"}) {
    if (lower.find(kw) != std::string::npos) return true;
  }
  return false;
}

// Try to parse width × height from sensor.yaml resolution field.
// Returns empty string on failure.
static std::string parse_sensor_yaml_resolution(const std::string& sensor_path) {
  try {
    YAML::Node root = YAML::LoadFile(sensor_path);
    if (root["resolution"] && root["resolution"].IsSequence() &&
        root["resolution"].size() == 2) {
      const int w = root["resolution"][0].as<int>();
      const int h = root["resolution"][1].as<int>();
      return std::to_string(w) + " \xc3\x97 " + std::to_string(h);  // UTF-8 ×
    }
  } catch (...) {}
  return "";
}

static void set_target_config(ConfigPanelState& ps, const std::string& path) {
  ps.config.target_config_path = path;
  std::filesystem::path fp(path);
  ps.config.target_config_exists = std::filesystem::is_regular_file(fp);
  ps.config.target_config_status = ps.config.target_config_exists
      ? "exists"
      : (path.empty() ? "not set" : "file not found");
  const std::size_t n =
      std::min(path.size(), sizeof(ps.target_config_input) - 1);
  std::memcpy(ps.target_config_input, path.c_str(), n);
  ps.target_config_input[n] = '\0';
}

static void set_camera_config(ConfigPanelState& ps, const std::string& path) {
  ps.config.camera_config_path = path;
  std::filesystem::path fp(path);
  ps.config.camera_config_exists = std::filesystem::is_regular_file(fp);
  ps.config.camera_config_status = ps.config.camera_config_exists
      ? "exists"
      : (path.empty() ? "not set" : "file not found");
  const std::size_t n =
      std::min(path.size(), sizeof(ps.camera_config_input) - 1);
  std::memcpy(ps.camera_config_input, path.c_str(), n);
  ps.camera_config_input[n] = '\0';

  ps.camera_resolution.clear();
  if (ps.config.camera_config_exists) {
    ps.camera_resolution = parse_sensor_yaml_resolution(path);
  }
}

static void do_refresh_candidates(const CameraDataSourceInfo& src) {
  auto& ps = panel_state();
  namespace fs = std::filesystem;

  ps.config.candidate_target_configs.clear();
  ps.config.candidate_camera_configs.clear();
  ps.selected_target_idx = -1;
  ps.selected_camera_idx = -1;

  if (src.images_path.empty()) return;

  const fs::path root = src.images_path;

  // Collect directories to search: root + up to 3 ancestor levels.
  std::vector<fs::path> search_dirs;
  {
    fs::path dir = root;
    for (int i = 0; i < 4; ++i) {
      std::error_code ec;
      if (fs::is_directory(dir, ec) && !ec) {
        search_dirs.push_back(dir);
      }
      const fs::path parent = dir.parent_path();
      if (parent == dir) break;
      dir = parent;
    }
  }

  // Collect unique YAML files from all search dirs (excluding sensor.yaml).
  std::set<std::string> seen;
  std::vector<std::string> target_candidates;

  for (const auto& sd : search_dirs) {
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(sd, ec)) {
      if (ec || !entry.is_regular_file()) continue;
      const auto& p = entry.path();
      if (p.extension() != ".yaml") continue;
      const std::string fname = p.filename().string();
      if (fname == "sensor.yaml") continue;
      const std::string abs = fs::absolute(p).string();
      if (!seen.insert(abs).second) continue;
      target_candidates.push_back(abs);
    }
  }

  // Sort: keyword-bearing names first, then alphabetically.
  std::sort(target_candidates.begin(), target_candidates.end(),
            [](const std::string& a, const std::string& b) {
              const bool ak = has_target_keyword(a);
              const bool bk = has_target_keyword(b);
              if (ak != bk) return ak > bk;
              return a < b;
            });
  ps.config.candidate_target_configs = target_candidates;

  // Camera config: look for sensor.yaml in data source root.
  const fs::path sensor_yaml = root / "sensor.yaml";
  if (fs::is_regular_file(sensor_yaml)) {
    ps.config.candidate_camera_configs.push_back(sensor_yaml.string());
    // Auto-select for EuRoC camera (unambiguous sensor.yaml).
    if (src.image_format == "euroc_camera") {
      set_camera_config(ps, sensor_yaml.string());
    }
  }

  // Auto-select target-config if exactly one keyword-matching candidate.
  std::vector<std::string> kw_candidates;
  for (const auto& c : target_candidates) {
    if (has_target_keyword(c)) kw_candidates.push_back(c);
  }
  if (kw_candidates.size() == 1) {
    set_target_config(ps, kw_candidates[0]);
  }
}

// -------------------------------------------------------------------------
// UI helpers
// -------------------------------------------------------------------------

static void draw_target_config_field(ConfigPanelState& ps) {
  PathPickerOptions opt;
  opt.mode             = PathPickerMode::OpenFile;
  opt.filters          = {{"YAML", "yaml,yml"}};
  opt.require_existing = true;
  if (draw_path_picker_row("Target-config YAML", ps.target_config_input,
                           sizeof(ps.target_config_input), opt)) {
    set_target_config(ps, ps.target_config_input);
  }
}

static void draw_camera_config_field(ConfigPanelState& ps) {
  PathPickerOptions opt;
  opt.mode             = PathPickerMode::OpenFile;
  opt.filters          = {{"YAML", "yaml,yml"}};
  opt.require_existing = true;
  if (draw_path_picker_row("Camera-config sensor.yaml", ps.camera_config_input,
                           sizeof(ps.camera_config_input), opt)) {
    set_camera_config(ps, ps.camera_config_input);
  }
  if (ps.config.camera_config_exists && !ps.camera_resolution.empty()) {
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.5f, 1.0f),
                       "resolution %s px", ps.camera_resolution.c_str());
  }
}

static void draw_candidate_lists(ConfigPanelState& ps) {
  ImGui::Spacing();

  // Target-config candidates
  {
    const auto& cands = ps.config.candidate_target_configs;
    if (cands.empty()) {
      ImGui::TextDisabled("No target-config candidates found.");
    } else {
      ImGui::TextDisabled("Target-config candidates (%zu):", cands.size());
      ImGui::SetNextItemWidth(-1.0f);
      const float list_h = std::min(static_cast<float>(cands.size()), 4.0f) * 18.0f + 8.0f;
      if (ImGui::BeginListBox("##tgt_cands", ImVec2(-1.0f, list_h))) {
        for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
          const bool sel = (ps.selected_target_idx == i);
          if (ImGui::Selectable(cands[static_cast<std::size_t>(i)].c_str(), sel)) {
            ps.selected_target_idx = i;
          }
          if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", cands[static_cast<std::size_t>(i)].c_str());
          }
        }
        ImGui::EndListBox();
      }
      ImGui::BeginDisabled(ps.selected_target_idx < 0);
      if (ImGui::Button("Use selected target config")) {
        if (ps.selected_target_idx >= 0 &&
            ps.selected_target_idx < static_cast<int>(cands.size())) {
          set_target_config(ps, cands[static_cast<std::size_t>(ps.selected_target_idx)]);
        }
      }
      ImGui::EndDisabled();
    }
  }

  ImGui::Spacing();

  // Camera-config candidates
  {
    const auto& cands = ps.config.candidate_camera_configs;
    if (cands.empty()) {
      ImGui::TextDisabled("No sensor.yaml candidates found.");
    } else {
      ImGui::TextDisabled("Camera-config candidates (%zu):", cands.size());
      ImGui::SetNextItemWidth(-1.0f);
      const float list_h = std::min(static_cast<float>(cands.size()), 3.0f) * 18.0f + 8.0f;
      if (ImGui::BeginListBox("##cam_cands", ImVec2(-1.0f, list_h))) {
        for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
          const bool sel = (ps.selected_camera_idx == i);
          if (ImGui::Selectable(cands[static_cast<std::size_t>(i)].c_str(), sel)) {
            ps.selected_camera_idx = i;
          }
          if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("%s", cands[static_cast<std::size_t>(i)].c_str());
          }
        }
        ImGui::EndListBox();
      }
      if (ImGui::Button("Use selected camera config")) {
        if (ps.selected_camera_idx >= 0 &&
            ps.selected_camera_idx < static_cast<int>(cands.size())) {
          set_camera_config(ps, cands[static_cast<std::size_t>(ps.selected_camera_idx)]);
        }
      }
      if (!cands.empty()) {
        ImGui::SameLine();
        if (ImGui::Button("Use inferred sensor.yaml")) {
          set_camera_config(ps, cands[0]);
        }
      }
    }
  }
}

}  // namespace

// -------------------------------------------------------------------------
// Public API
// -------------------------------------------------------------------------

void draw_camera_workflow_config_section(bool dataset_loaded) {
  if (panel_state().guided.show_advanced) {
    ImGui::SetNextItemOpen(true, ImGuiCond_Once);
  }
  if (!ImGui::CollapsingHeader("Advanced / Import Existing")) {
    return;
  }
  ImGui::TextWrapped(
      "Imported mode uses both YAML files below. Generated and imported "
      "configurations are never mixed.");

  auto& ps = panel_state();

  const bool imported =
      ps.guided.configuration_source == GuidedConfigurationSource::Imported;
  if (ImGui::RadioButton("Use generated GUI settings", !imported)) {
    ps.guided.configuration_source = GuidedConfigurationSource::Generated;
  }
  ImGui::SameLine();
  if (ImGui::RadioButton("Use imported YAML pair", imported)) {
    ps.guided.configuration_source = GuidedConfigurationSource::Imported;
  }

  if (!dataset_loaded) {
    ImGui::TextDisabled("Load a camera data source to enable config inference.");
    ImGui::Spacing();
  }

  if (ImGui::Button("Refresh candidates")) {
    const CameraDataSourceInfo src = get_camera_data_source_info();
    do_refresh_candidates(src);
  }

  ImGui::Spacing();
  draw_target_config_field(ps);
  ps.guided.imported_target_config = ps.config.target_config_path;
  ImGui::Spacing();
  draw_camera_config_field(ps);
  ps.guided.imported_camera_config = ps.config.camera_config_path;
  draw_candidate_lists(ps);
  ImGui::Spacing();
  ImGui::TextDisabled(
      "target-config: required for detect-targets-debug\n"
      "camera-config: required for camera-calibrate (M6h5)");
}

void draw_guided_camera_config_section(bool dataset_loaded) {
  auto& guided = panel_state().guided;

  ImGui::SeparatorText("2. Target");
  int target_type =
      guided.target.type == GuidedTargetType::Checkerboard ? 0 : 1;
  const char* target_types[] = {"Checkerboard", "AprilGrid"};
  ImGui::SetNextItemWidth(160.0f);
  if (ImGui::Combo("Target type", &target_type, target_types, 2)) {
    guided.target.type = target_type == 0 ? GuidedTargetType::Checkerboard
                                          : GuidedTargetType::AprilGrid;
  }
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputInt("Rows", &guided.target.rows);
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputInt("Columns", &guided.target.columns);
  if (guided.target.type == GuidedTargetType::Checkerboard) {
    ImGui::SetNextItemWidth(130.0f);
    ImGui::InputDouble("Square size (m)", &guided.target.square_size_m,
                       0.001, 0.01, "%.6f");
  } else {
    char family[64]{};
    std::snprintf(family, sizeof(family), "%s",
                  guided.target.tag_family.c_str());
    ImGui::SetNextItemWidth(150.0f);
    if (ImGui::InputText("Tag family", family, sizeof(family))) {
      guided.target.tag_family = family;
    }
    ImGui::SetNextItemWidth(130.0f);
    ImGui::InputDouble("Tag size (m)", &guided.target.tag_size_m,
                       0.001, 0.01, "%.6f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::InputDouble("Tag spacing", &guided.target.tag_spacing,
                       0.01, 0.1, "%.4f");
  }
  const auto target_validation = validate_guided_target(guided.target);
  for (const auto& error : target_validation.errors) {
    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.25f, 1.0f), "%s",
                       error.c_str());
  }

  ImGui::SeparatorText("3. Camera");
  char sensor[64]{};
  std::snprintf(sensor, sizeof(sensor), "%s", guided.camera.sensor_id.c_str());
  ImGui::SetNextItemWidth(150.0f);
  if (ImGui::InputText("Sensor identifier", sensor, sizeof(sensor))) {
    guided.camera.sensor_id = sensor;
  }
  const char* camera_models[] = {"pinhole"};
  int camera_model = 0;
  ImGui::SetNextItemWidth(150.0f);
  ImGui::Combo("Camera model", &camera_model, camera_models, 1);
  const char* distortion_models[] = {"radtan"};
  int distortion_model = 0;
  ImGui::SetNextItemWidth(150.0f);
  ImGui::Combo("Distortion model", &distortion_model, distortion_models, 1);
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputInt("Image width", &guided.camera.image_width);
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputInt("Image height", &guided.camera.image_height);
  if (dataset_loaded && guided.camera.image_width > 0 &&
      guided.camera.image_height > 0) {
    ImGui::TextDisabled("Dimensions discovered from the first readable image.");
  }
  const auto camera_validation = validate_guided_camera(guided.camera);
  for (const auto& error : camera_validation.errors) {
    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.25f, 1.0f), "%s",
                       error.c_str());
  }

  const auto workspace = managed_camera_workspace(guided.session_name);
  ImGui::SeparatorText("Workspace");
  ImGui::TextDisabled("Managed session workspace");
  draw_value_ellipsized(workspace.root.string().c_str());
  if (ImGui::IsItemHovered()) {
    ImGui::SetTooltip(
        "Generated configs, detector output, selected observations, "
        "calibration artifacts, and reports are managed under this folder.");
  }

  ImGui::Spacing();
  draw_camera_workflow_config_section(dataset_loaded);
}

void refresh_config_candidates() {
  const CameraDataSourceInfo src = get_camera_data_source_info();
  do_refresh_candidates(src);
}

const CameraWorkflowConfigState* get_camera_workflow_config() {
  return &panel_state().config;
}

GuidedCameraWorkflowState* get_guided_camera_workflow() {
  return &panel_state().guided;
}

void set_guided_camera_image_dimensions(int width, int height) {
  if (width > 0 && height > 0) {
    panel_state().guided.camera.image_width = width;
    panel_state().guided.camera.image_height = height;
  }
}

GuidedPreparationResult prepare_camera_workflow_configuration() {
  auto& ps = panel_state();
  GuidedPreparationResult result = prepare_guided_workspace(ps.guided);
  if (!result.ok) {
    return result;
  }
  set_target_config(ps, result.target_config_path);
  set_camera_config(ps, result.camera_config_path);
  return result;
}

ConfigCandidateSmokeResult smoke_refresh_config_candidates(
    const char* path, const char* format) {
  ConfigCandidateSmokeResult out;
  if (path == nullptr || path[0] == '\0') {
    out.error = "path is empty";
    return out;
  }

  CameraDataSourceInfo src;
  src.images_path  = path;
  src.image_format = (format != nullptr && format[0] != '\0') ? format : "auto";
  src.loaded       = true;

  auto& ps = panel_state();
  do_refresh_candidates(src);

  out.ok                        = true;
  out.sensor_yaml_found         = !ps.config.candidate_camera_configs.empty();
  out.target_config_count       = ps.config.candidate_target_configs.size();
  out.camera_config_auto_selected =
      !ps.config.camera_config_path.empty() && ps.config.camera_config_exists;

  if (out.sensor_yaml_found) {
    out.status = "sensor.yaml found";
    if (!ps.camera_resolution.empty()) {
      out.status += " resolution=" + ps.camera_resolution;
    }
  } else {
    out.status = "sensor.yaml not found";
  }
  return out;
}

}  // namespace mscal::gui::workbench
