#include "workbench/camera_guided_workflow.hpp"

#include "workbench/ui_util.hpp"

#include <cmath>
#include <fstream>

#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

bool write_text_file(const std::filesystem::path& path,
                     const std::string& text, std::string* error) {
  std::ofstream out(path);
  if (!out) {
    *error = "cannot open generated configuration: " + path.string();
    return false;
  }
  out << text;
  if (!out.good()) {
    *error = "cannot write generated configuration: " + path.string();
    return false;
  }
  return true;
}

}  // namespace

std::filesystem::path managed_session_root(const std::string& session_name) {
  return std::filesystem::path("/tmp/mscal") /
         sanitize_session_component(session_name);
}

ManagedCameraWorkspace managed_camera_workspace(
    const std::string& session_name) {
  ManagedCameraWorkspace out;
  out.root = managed_session_root(session_name);
  out.generated    = out.root / "generated";
  out.target_config = out.generated / "target_config.yaml";
  out.camera_config = out.generated / "camera_config.yaml";
  out.detect       = out.root / "camera" / "detect";
  out.selected     = out.root / "camera" / "selected";
  out.calibration  = out.root / "camera" / "calibration";
  out.reports      = out.root / "reports";
  out.recording    = out.root / "camera" / "recording";
  return out;
}

GuidedValidationResult validate_guided_target(
    const GuidedTargetConfiguration& config) {
  GuidedValidationResult out;
  if (config.rows < 2) {
    out.errors.emplace_back("Target rows must be at least 2.");
  }
  if (config.columns < 2) {
    out.errors.emplace_back("Target columns must be at least 2.");
  }
  if (config.type == GuidedTargetType::Checkerboard) {
    if (!std::isfinite(config.square_size_m) || config.square_size_m <= 0.0) {
      out.errors.emplace_back("Checkerboard square size must be positive.");
    }
  } else {
    if (config.tag_family.empty()) {
      out.errors.emplace_back("AprilGrid tag family is required.");
    }
    if (!std::isfinite(config.tag_size_m) || config.tag_size_m <= 0.0) {
      out.errors.emplace_back("AprilGrid tag size must be positive.");
    }
    if (!std::isfinite(config.tag_spacing) || config.tag_spacing < 0.0) {
      out.errors.emplace_back("AprilGrid tag spacing must be non-negative.");
    }
  }
  out.ok = out.errors.empty();
  return out;
}

GuidedValidationResult validate_guided_camera(
    const GuidedCameraConfiguration& config) {
  GuidedValidationResult out;
  if (config.sensor_id.empty()) {
    out.errors.emplace_back("Sensor identifier is required.");
  }
  if (config.camera_model != "pinhole") {
    out.errors.emplace_back("Only the pinhole camera model is supported.");
  }
  if (config.distortion_model != "radtan") {
    out.errors.emplace_back("Only the radtan distortion model is supported.");
  }
  if (config.image_width <= 0 || config.image_height <= 0) {
    out.errors.emplace_back("Positive image width and height are required.");
  }
  out.ok = out.errors.empty();
  return out;
}

GuidedValidationResult validate_guided_configuration_choice(
    const GuidedCameraWorkflowState& state) {
  if (state.configuration_source == GuidedConfigurationSource::Generated) {
    GuidedValidationResult out = validate_guided_target(state.target);
    const auto camera = validate_guided_camera(state.camera);
    out.errors.insert(out.errors.end(), camera.errors.begin(), camera.errors.end());
    out.ok = out.errors.empty();
    return out;
  }
  GuidedValidationResult out;
  if (state.imported_target_config.empty() ||
      !std::filesystem::is_regular_file(state.imported_target_config)) {
    out.errors.emplace_back("Imported target YAML must be an existing file.");
  }
  if (state.imported_camera_config.empty() ||
      !std::filesystem::is_regular_file(state.imported_camera_config)) {
    out.errors.emplace_back("Imported camera YAML must be an existing file.");
  }
  out.ok = out.errors.empty();
  return out;
}

std::string serialize_guided_target_yaml(
    const GuidedTargetConfiguration& config) {
  YAML::Emitter out;
  out << YAML::BeginMap;
  if (config.type == GuidedTargetType::Checkerboard) {
    out << YAML::Key << "target_type" << YAML::Value << "checkerboard";
    out << YAML::Key << "targetRows" << YAML::Value << config.rows;
    out << YAML::Key << "targetCols" << YAML::Value << config.columns;
    out << YAML::Key << "squareSizeMeters" << YAML::Value
        << config.square_size_m;
  } else {
    out << YAML::Key << "target_type" << YAML::Value << "aprilgrid";
    out << YAML::Key << "tagFamily" << YAML::Value << config.tag_family;
    out << YAML::Key << "tagRows" << YAML::Value << config.rows;
    out << YAML::Key << "tagCols" << YAML::Value << config.columns;
    out << YAML::Key << "tagSize" << YAML::Value << config.tag_size_m;
    out << YAML::Key << "tagSpacing" << YAML::Value << config.tag_spacing;
  }
  out << YAML::EndMap;
  return out.c_str();
}

std::string serialize_guided_camera_yaml(
    const GuidedCameraConfiguration& config) {
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "sensor_type" << YAML::Value << "camera";
  out << YAML::Key << "sensor_id" << YAML::Value << config.sensor_id;
  out << YAML::Key << "camera_model" << YAML::Value << config.camera_model;
  out << YAML::Key << "distortion_model" << YAML::Value
      << config.distortion_model;
  out << YAML::Key << "resolution" << YAML::Value << YAML::Flow
      << YAML::BeginSeq << config.image_width << config.image_height
      << YAML::EndSeq;
  out << YAML::EndMap;
  return out.c_str();
}

GuidedPreparationResult prepare_guided_workspace(
    const GuidedCameraWorkflowState& state) {
  GuidedPreparationResult out;
  out.workspace = managed_camera_workspace(state.session_name);
  const auto validation = validate_guided_configuration_choice(state);
  if (!validation.ok) {
    out.error = validation.errors.empty() ? "guided configuration is invalid"
                                          : validation.errors.front();
    return out;
  }
  std::error_code ec;
  for (const auto& dir : {out.workspace.generated, out.workspace.detect,
                          out.workspace.selected, out.workspace.calibration,
                          out.workspace.reports}) {
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      out.error = "cannot create managed workspace: " + ec.message();
      return out;
    }
  }
  if (state.configuration_source == GuidedConfigurationSource::Imported) {
    out.target_config_path = state.imported_target_config;
    out.camera_config_path = state.imported_camera_config;
  } else {
    if (!write_text_file(out.workspace.target_config,
                         serialize_guided_target_yaml(state.target), &out.error) ||
        !write_text_file(out.workspace.camera_config,
                         serialize_guided_camera_yaml(state.camera), &out.error)) {
      return out;
    }
    out.target_config_path = out.workspace.target_config.string();
    out.camera_config_path = out.workspace.camera_config.string();
  }
  out.ok = true;
  return out;
}

bool discover_first_image_dimensions(const std::vector<std::string>& image_paths,
                                     int* width, int* height,
                                     std::string* error) {
  if (width == nullptr || height == nullptr) {
    if (error != nullptr) *error = "dimension output is null";
    return false;
  }
  for (const auto& path : image_paths) {
    const cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (!image.empty() && image.cols > 0 && image.rows > 0) {
      *width = image.cols;
      *height = image.rows;
      if (error != nullptr) error->clear();
      return true;
    }
  }
  if (error != nullptr) *error = "no readable dataset image found";
  return false;
}

}  // namespace mscal::gui::workbench
