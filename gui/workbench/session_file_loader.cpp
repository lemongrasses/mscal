// session_file_loader.cpp — read-only mscal.gui_session.v1 loader (M5af).

#include "workbench/session_file_loader.hpp"

#include <cmath>
#include <filesystem>

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

constexpr const char* kExpectedSchema = kGuiSessionSchemaV1;

std::string yaml_string(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return {};
  }
  return v.as<std::string>();
}

std::optional<bool> yaml_bool(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<bool>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<double> yaml_double(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    const double d = v.as<double>();
    if (!std::isfinite(d)) {
      return std::nullopt;
    }
    return d;
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<std::size_t> yaml_size(const YAML::Node& n, const char* key) {
  const auto d = yaml_double(n, key);
  if (!d || *d < 0.0) {
    return std::nullopt;
  }
  return static_cast<std::size_t>(*d);
}

std::optional<int64_t> yaml_int64(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<int64_t>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<GuidedCameraWorkflowState> parse_guided_camera(
    const YAML::Node& node, std::vector<std::string>* warnings) {
  if (!node) {
    return std::nullopt;
  }
  if (!node.IsMap()) {
    warnings->push_back("camera.guided is not a mapping; ignored");
    return std::nullopt;
  }
  GuidedCameraWorkflowState guided;
  if (const auto value = yaml_bool(node, "enabled")) {
    guided.guided_mode = *value;
  }
  if (const auto value = yaml_string(node, "session_name"); !value.empty()) {
    guided.session_name = value;
  }
  if (const auto value = yaml_string(node, "data_source_type"); !value.empty()) {
    guided.data_source_type = value;
  }
  guided.raw_dataset_path = yaml_string(node, "raw_dataset_path");
  const std::string source = yaml_string(node, "configuration_source");
  guided.configuration_source =
      source == "imported" ? GuidedConfigurationSource::Imported
                           : GuidedConfigurationSource::Generated;
  guided.imported_target_config = yaml_string(node, "imported_target_config");
  guided.imported_camera_config = yaml_string(node, "imported_camera_config");
  if (const auto value = yaml_string(node, "live_camera_fake_profile");
      !value.empty()) {
    guided.live_camera_fake_profile = value;
  }
  if (const auto value = yaml_string(node, "opencv_live_camera_device");
      !value.empty()) {
    guided.opencv_live_camera_device = value;
  }
  if (const auto value = yaml_string(node, "basler_live_camera_device");
      !value.empty()) {
    guided.basler_live_camera_device = value;
  }

  const YAML::Node target = node["target"];
  if (target && target.IsMap()) {
    guided.target.type = yaml_string(target, "type") == "aprilgrid"
                             ? GuidedTargetType::AprilGrid
                             : GuidedTargetType::Checkerboard;
    if (const auto value = yaml_int64(target, "rows")) {
      guided.target.rows = static_cast<int>(*value);
    }
    if (const auto value = yaml_int64(target, "columns")) {
      guided.target.columns = static_cast<int>(*value);
    }
    if (const auto value = yaml_double(target, "square_size_m")) {
      guided.target.square_size_m = *value;
    }
    if (const auto value = yaml_string(target, "tag_family"); !value.empty()) {
      guided.target.tag_family = value;
    }
    if (const auto value = yaml_double(target, "tag_size_m")) {
      guided.target.tag_size_m = *value;
    }
    if (const auto value = yaml_double(target, "tag_spacing")) {
      guided.target.tag_spacing = *value;
    }
  }
  const YAML::Node camera = node["camera"];
  if (camera && camera.IsMap()) {
    if (const auto value = yaml_string(camera, "sensor_id"); !value.empty()) {
      guided.camera.sensor_id = value;
    }
    if (const auto value = yaml_string(camera, "camera_model"); !value.empty()) {
      guided.camera.camera_model = value;
    }
    if (const auto value = yaml_string(camera, "distortion_model");
        !value.empty()) {
      guided.camera.distortion_model = value;
    }
    if (const auto value = yaml_int64(camera, "image_width")) {
      guided.camera.image_width = static_cast<int>(*value);
    }
    if (const auto value = yaml_int64(camera, "image_height")) {
      guided.camera.image_height = static_cast<int>(*value);
    }
  }
  return guided;
}

std::optional<GuidedImuWorkflowState> parse_guided_imu(
    const YAML::Node& node, std::vector<std::string>* warnings) {
  if (!node) return std::nullopt;
  if (!node.IsMap()) {
    warnings->push_back("imu.guided is not a mapping; ignored");
    return std::nullopt;
  }
  GuidedImuWorkflowState guided;
  if (const auto value = yaml_bool(node, "enabled")) {
    guided.guided_mode = *value;
  }
  if (const auto value = yaml_string(node, "session_name"); !value.empty()) {
    guided.session_name = value;
  }
  guided.raw_csv_path = yaml_string(node, "raw_csv_path");
  if (const auto value = yaml_string(node, "sensor_id"); !value.empty()) {
    guided.sensor_id = value;
  }
  const YAML::Node columns = node["columns"];
  if (columns && columns.IsMap()) {
    guided.columns.timestamp = yaml_string(columns, "timestamp");
    guided.columns.gyro_x = yaml_string(columns, "gyro_x");
    guided.columns.gyro_y = yaml_string(columns, "gyro_y");
    guided.columns.gyro_z = yaml_string(columns, "gyro_z");
    guided.columns.accel_x = yaml_string(columns, "accel_x");
    guided.columns.accel_y = yaml_string(columns, "accel_y");
    guided.columns.accel_z = yaml_string(columns, "accel_z");
  }
  if (const auto value = yaml_string(node, "timestamp_unit"); !value.empty()) {
    guided.timestamp_unit = value;
  }
  if (const auto value = yaml_string(node, "gyro_unit"); !value.empty()) {
    guided.gyro_unit = value;
  }
  if (const auto value = yaml_string(node, "accel_unit"); !value.empty()) {
    guided.accel_unit = value;
  }
  if (const auto value = yaml_bool(node, "manual_sample_rate")) {
    guided.manual_sample_rate = *value;
  }
  if (const auto value = yaml_double(node, "sample_rate_hz")) {
    guided.sample_rate_hz = *value;
  }
  if (const auto value = yaml_bool(node, "use_calibration_output_override")) {
    guided.use_calibration_output_override = *value;
  }
  guided.calibration_output_override =
      yaml_string(node, "calibration_output_override");
  guided.imported_artifact_dir = yaml_string(node, "imported_artifact_dir");
  if (const auto value = yaml_string(node, "format"); !value.empty()) {
    guided.format = value;
  }
  if (const auto value = yaml_string(node, "profile"); !value.empty()) {
    guided.profile = value;
  }
  if (const auto value = yaml_string(node, "run_id"); !value.empty()) {
    guided.run_id = value;
  }
  if (const auto value = yaml_string(node, "data_source_type");
      !value.empty()) {
    guided.data_source_type = value;
  }
  if (const auto value = yaml_string(node, "live_imu_fake_profile");
      !value.empty()) {
    guided.live_imu_fake_profile = value;
  }
  if (const auto value = yaml_string(node, "serial_live_imu_device");
      !value.empty()) {
    guided.serial_live_imu_device = value;
  }
  return guided;
}

std::filesystem::path resolve_session_path(const std::filesystem::path& base,
                                           const std::string&           path_str) {
  if (path_str.empty()) {
    return {};
  }
  std::filesystem::path p(path_str);
  if (p.is_absolute()) {
    std::error_code ec;
    auto resolved = std::filesystem::weakly_canonical(p, ec);
    return ec ? std::filesystem::absolute(p, ec) : resolved;
  }
  std::error_code ec;
  const auto combined = base / p;
  auto resolved = std::filesystem::weakly_canonical(combined, ec);
  return ec ? combined.lexically_normal() : resolved;
}

void warn_if_path_missing(const std::filesystem::path& path,
                          const char*                  label,
                          bool                         expect_directory,
                          std::vector<std::string>*    warnings) {
  if (path.empty()) {
    return;
  }
  std::error_code ec;
  const bool ok = expect_directory ? std::filesystem::is_directory(path, ec)
                                   : std::filesystem::is_regular_file(path, ec);
  if (!ok) {
    warnings->push_back(std::string(label) + " path not found: " + path.string());
  }
}

std::optional<GuiSessionPathRef> parse_path_ref(const YAML::Node& n,
                                                const char*       key) {
  const std::string s = yaml_string(n, key);
  if (s.empty()) {
    return std::nullopt;
  }
  return GuiSessionPathRef{s};
}

bool parse_overlay(const YAML::Node&           node,
                   CameraGuiSessionOverlay*    overlay,
                   std::vector<std::string>*     warnings) {
  bool any = false;

  if (const auto v = yaml_bool(node, "show_detected_corners")) {
    overlay->show_detected_corners = *v;
    any = true;
  }
  if (const auto v = yaml_bool(node, "show_corner_ids")) {
    overlay->show_corner_ids = *v;
    any = true;
  }
  if (const auto v = yaml_bool(node, "show_residual_overlay")) {
    overlay->show_residual_overlay = *v;
    any = true;
  }
  if (const auto v = yaml_bool(node, "show_projected_points")) {
    overlay->show_projected_points = *v;
    any = true;
  }
  if (const auto v = yaml_bool(node, "show_residual_vectors")) {
    overlay->show_residual_vectors = *v;
    any = true;
  }
  if (const auto v = yaml_bool(node, "color_by_residual_norm")) {
    overlay->color_by_residual_norm = *v;
    any = true;
  }

  auto apply_float = [&](const char* key, float& field) {
    if (const auto v = yaml_double(node, key)) {
      field = static_cast<float>(*v);
      any   = true;
    } else if (node[key]) {
      warnings->push_back(std::string("overlay: invalid numeric value for ") +
                           key + "; using default");
    }
  };

  apply_float("marker_radius", overlay->marker_radius);
  apply_float("vector_scale", overlay->vector_scale);
  apply_float("warning_threshold_px", overlay->warning_threshold_px);
  apply_float("severe_threshold_px", overlay->severe_threshold_px);
  apply_float("residual_observed_radius", overlay->residual_observed_radius);
  apply_float("residual_projected_radius", overlay->residual_projected_radius);
  apply_float("residual_vector_thickness", overlay->residual_vector_thickness);

  return any;
}

bool parse_camera_block(const YAML::Node&              camera_node,
                        LoadedGuiSessionDocument*      out) {
  const auto bundle_ref = parse_path_ref(camera_node, "artifact_bundle_dir");
  if (!bundle_ref || bundle_ref->path.empty()) {
    out->errors.push_back("camera.artifact_bundle_dir is required");
    return false;
  }

  CameraGuiSession camera;
  camera.artifact_bundle_dir = *bundle_ref;
  out->resolved_artifact_bundle_dir =
      resolve_session_path(out->base_directory, bundle_ref->path);
  warn_if_path_missing(out->resolved_artifact_bundle_dir, "artifact_bundle_dir",
                       true, &out->warnings);

  if (const auto ref = parse_path_ref(camera_node, "target_observations")) {
    camera.target_observations = *ref;
    out->resolved_target_observations =
        resolve_session_path(out->base_directory, ref->path);
    warn_if_path_missing(*out->resolved_target_observations,
                         "target_observations", false, &out->warnings);
  }

  if (const auto ref = parse_path_ref(camera_node, "image_dir")) {
    camera.image_dir = *ref;
    out->resolved_image_dir = resolve_session_path(out->base_directory, ref->path);
    warn_if_path_missing(*out->resolved_image_dir, "image_dir", true,
                         &out->warnings);
  }

  if (const auto ref = parse_path_ref(camera_node, "residual_artifact")) {
    camera.residual_artifact = *ref;
    out->resolved_residual_artifact =
        resolve_session_path(out->base_directory, ref->path);
    warn_if_path_missing(*out->resolved_residual_artifact, "residual_artifact",
                         false, &out->warnings);
  }

  if (const auto ref = parse_path_ref(camera_node, "calibration_report")) {
    camera.calibration_report = *ref;
    out->resolved_calibration_report =
        resolve_session_path(out->base_directory, ref->path);
    warn_if_path_missing(*out->resolved_calibration_report, "calibration_report",
                         false, &out->warnings);
  }

  const YAML::Node sel = camera_node["selected_reprojection"];
  if (sel && sel.IsMap()) {
    camera.selected_reprojection.frame_path = yaml_string(sel, "frame_path");
    camera.selected_reprojection.view_index  = yaml_size(sel, "view_index");
    camera.selected_reprojection.timestamp_ns = yaml_int64(sel, "timestamp_ns");
  }

  const YAML::Node overlay_node = camera_node["overlay"];
  if (overlay_node && overlay_node.IsMap()) {
    out->overlay_block_present = parse_overlay(overlay_node, &out->overlay,
                                               &out->warnings);
    camera.overlay = out->overlay;
  }
  camera.guided = parse_guided_camera(camera_node["guided"], &out->warnings);

  out->document.camera = camera;
  return true;
}

bool parse_imu_block(const YAML::Node& imu_node,
                     LoadedGuiSessionDocument* out,
                     bool require_bundle) {
  ImuGuiSession imu;
  if (const auto ref = parse_path_ref(imu_node, "artifact_bundle_dir")) {
    imu.artifact_bundle_dir = *ref;
    if (require_bundle) {
      out->resolved_artifact_bundle_dir =
          resolve_session_path(out->base_directory, ref->path);
      warn_if_path_missing(out->resolved_artifact_bundle_dir,
                           "imu.artifact_bundle_dir", true, &out->warnings);
    }
  } else if (require_bundle) {
    out->errors.push_back("imu.artifact_bundle_dir is required");
    return false;
  }
  imu.selected_adev_column = yaml_string(imu_node, "selected_adev_column");
  if (const auto value = yaml_bool(imu_node, "allan_plot_log_scale")) {
    imu.allan_plot_log_scale = *value;
  }
  imu.guided = parse_guided_imu(imu_node["guided"], &out->warnings);
  out->document.imu = imu;
  return true;
}

}  // namespace

bool gui_session_load_ok(const LoadedGuiSessionDocument& loaded) {
  return loaded.errors.empty() && loaded.document.schema == kExpectedSchema &&
         !loaded.resolved_artifact_bundle_dir.empty();
}

LoadedGuiSessionDocument load_gui_session_file(
    const std::filesystem::path& session_path) {
  LoadedGuiSessionDocument out;
  out.session_path = session_path;

  if (!std::filesystem::is_regular_file(session_path)) {
    out.errors.push_back("session file not found: " + session_path.string());
    return out;
  }

  out.base_directory = session_path.parent_path();
  if (out.base_directory.empty()) {
    out.base_directory = std::filesystem::current_path();
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(session_path.string());
  } catch (const YAML::Exception& ex) {
    out.errors.push_back(std::string("YAML parse error: ") + ex.what());
    return out;
  }

  out.document.schema = yaml_string(root, "schema");
  if (out.document.schema != kExpectedSchema) {
    out.errors.push_back("unexpected schema: " +
                         (out.document.schema.empty() ? "(missing)"
                                                      : out.document.schema) +
                         "; expected " + kExpectedSchema);
    return out;
  }

  out.document.session_type = yaml_string(root, "session_type");
  if (out.document.session_type.empty()) {
    out.errors.push_back("session_type is required");
    return out;
  }

  out.document.name = yaml_string(root, "name");

  if (out.document.session_type != kGuiSessionTypeCameraCalibrationReview &&
      out.document.session_type != kGuiSessionTypeImuAllanReview) {
    out.errors.push_back("unsupported session_type: " + out.document.session_type +
                         " (supported: camera_calibration_review, "
                         "imu_allan_review)");
    return out;
  }

  if (out.document.session_type == kGuiSessionTypeImuAllanReview) {
    const YAML::Node imu_node = root["imu"];
    if (!imu_node || !imu_node.IsMap()) {
      out.errors.push_back("imu block is required for imu_allan_review");
      return out;
    }
    parse_imu_block(imu_node, &out, true);
    return out;
  }

  const YAML::Node camera_node = root["camera"];
  if (!camera_node || !camera_node.IsMap()) {
    out.errors.push_back("camera block is required for camera_calibration_review");
    return out;
  }

  if (!parse_camera_block(camera_node, &out)) {
    return out;
  }
  const YAML::Node imu_node = root["imu"];
  if (imu_node) {
    if (!imu_node.IsMap()) {
      out.warnings.push_back("imu block is not a mapping; ignored");
    } else {
      parse_imu_block(imu_node, &out, false);
    }
  }

  return out;
}

}  // namespace mscal::gui::workbench
