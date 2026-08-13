// session_file_writer.cpp — write mscal.gui_session.v1 sessions (M5ag).

#include "workbench/session_file_writer.hpp"

#include <fstream>

#include <yaml-cpp/yaml.h>

#include "workbench/camera_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/imu_allan_curve_preview.hpp"
#include "workbench/imu_raw_preview.hpp"
#include "workbench/session_file_loader.hpp"

namespace mscal::gui::workbench {
namespace {

std::string path_to_posix_string(const std::filesystem::path& p) {
  return p.generic_string();
}

void emit_path_scalar(YAML::Emitter& out, const std::string& path_str) {
  if (path_str.find(' ') != std::string::npos || path_str.find(':') != std::string::npos) {
    out << YAML::DoubleQuoted << path_str;
  } else {
    out << path_str;
  }
}

void emit_overlay(YAML::Emitter& out, const CameraGuiSessionOverlay& overlay) {
  out << YAML::Key << "overlay" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "show_detected_corners" << YAML::Value
      << overlay.show_detected_corners;
  out << YAML::Key << "show_corner_ids" << YAML::Value << overlay.show_corner_ids;
  out << YAML::Key << "marker_radius" << YAML::Value << overlay.marker_radius;
  out << YAML::Key << "show_residual_overlay" << YAML::Value
      << overlay.show_residual_overlay;
  out << YAML::Key << "show_projected_points" << YAML::Value
      << overlay.show_projected_points;
  out << YAML::Key << "show_residual_vectors" << YAML::Value
      << overlay.show_residual_vectors;
  out << YAML::Key << "color_by_residual_norm" << YAML::Value
      << overlay.color_by_residual_norm;
  out << YAML::Key << "vector_scale" << YAML::Value << overlay.vector_scale;
  out << YAML::Key << "warning_threshold_px" << YAML::Value
      << overlay.warning_threshold_px;
  out << YAML::Key << "severe_threshold_px" << YAML::Value
      << overlay.severe_threshold_px;
  out << YAML::Key << "residual_observed_radius" << YAML::Value
      << overlay.residual_observed_radius;
  out << YAML::Key << "residual_projected_radius" << YAML::Value
      << overlay.residual_projected_radius;
  out << YAML::Key << "residual_vector_thickness" << YAML::Value
      << overlay.residual_vector_thickness;
  out << YAML::EndMap;
}

void emit_guided(YAML::Emitter& out,
                 const GuidedCameraWorkflowState& guided) {
  out << YAML::Key << "guided" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "enabled" << YAML::Value << guided.guided_mode;
  out << YAML::Key << "session_name" << YAML::Value << guided.session_name;
  out << YAML::Key << "data_source_type" << YAML::Value
      << guided.data_source_type;
  out << YAML::Key << "raw_dataset_path" << YAML::Value
      << guided.raw_dataset_path;
  out << YAML::Key << "configuration_source" << YAML::Value
      << (guided.configuration_source == GuidedConfigurationSource::Imported
              ? "imported"
              : "generated");
  if (!guided.imported_target_config.empty()) {
    out << YAML::Key << "imported_target_config" << YAML::Value
        << guided.imported_target_config;
  }
  if (!guided.imported_camera_config.empty()) {
    out << YAML::Key << "imported_camera_config" << YAML::Value
        << guided.imported_camera_config;
  }
  out << YAML::Key << "live_camera_fake_profile" << YAML::Value
      << guided.live_camera_fake_profile;
  out << YAML::Key << "opencv_live_camera_device" << YAML::Value
      << guided.opencv_live_camera_device;
  out << YAML::Key << "basler_live_camera_device" << YAML::Value
      << guided.basler_live_camera_device;
  out << YAML::Key << "target" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value
      << (guided.target.type == GuidedTargetType::AprilGrid ? "aprilgrid"
                                                            : "checkerboard");
  out << YAML::Key << "rows" << YAML::Value << guided.target.rows;
  out << YAML::Key << "columns" << YAML::Value << guided.target.columns;
  out << YAML::Key << "square_size_m" << YAML::Value
      << guided.target.square_size_m;
  out << YAML::Key << "tag_family" << YAML::Value << guided.target.tag_family;
  out << YAML::Key << "tag_size_m" << YAML::Value
      << guided.target.tag_size_m;
  out << YAML::Key << "tag_spacing" << YAML::Value
      << guided.target.tag_spacing;
  out << YAML::EndMap;
  out << YAML::Key << "camera" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "sensor_id" << YAML::Value << guided.camera.sensor_id;
  out << YAML::Key << "camera_model" << YAML::Value
      << guided.camera.camera_model;
  out << YAML::Key << "distortion_model" << YAML::Value
      << guided.camera.distortion_model;
  out << YAML::Key << "image_width" << YAML::Value
      << guided.camera.image_width;
  out << YAML::Key << "image_height" << YAML::Value
      << guided.camera.image_height;
  out << YAML::EndMap;
  out << YAML::EndMap;
}

void emit_guided_imu(YAML::Emitter& out,
                     const GuidedImuWorkflowState& guided) {
  out << YAML::Key << "guided" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "enabled" << YAML::Value << guided.guided_mode;
  out << YAML::Key << "session_name" << YAML::Value << guided.session_name;
  out << YAML::Key << "raw_csv_path" << YAML::Value << guided.raw_csv_path;
  out << YAML::Key << "sensor_id" << YAML::Value << guided.sensor_id;
  out << YAML::Key << "columns" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "timestamp" << YAML::Value << guided.columns.timestamp;
  out << YAML::Key << "gyro_x" << YAML::Value << guided.columns.gyro_x;
  out << YAML::Key << "gyro_y" << YAML::Value << guided.columns.gyro_y;
  out << YAML::Key << "gyro_z" << YAML::Value << guided.columns.gyro_z;
  out << YAML::Key << "accel_x" << YAML::Value << guided.columns.accel_x;
  out << YAML::Key << "accel_y" << YAML::Value << guided.columns.accel_y;
  out << YAML::Key << "accel_z" << YAML::Value << guided.columns.accel_z;
  out << YAML::EndMap;
  out << YAML::Key << "timestamp_unit" << YAML::Value
      << guided.timestamp_unit;
  out << YAML::Key << "gyro_unit" << YAML::Value << guided.gyro_unit;
  out << YAML::Key << "accel_unit" << YAML::Value << guided.accel_unit;
  out << YAML::Key << "manual_sample_rate" << YAML::Value
      << guided.manual_sample_rate;
  out << YAML::Key << "sample_rate_hz" << YAML::Value
      << guided.sample_rate_hz;
  out << YAML::Key << "use_calibration_output_override" << YAML::Value
      << guided.use_calibration_output_override;
  if (!guided.calibration_output_override.empty()) {
    out << YAML::Key << "calibration_output_override" << YAML::Value
        << guided.calibration_output_override;
  }
  if (!guided.imported_artifact_dir.empty()) {
    out << YAML::Key << "imported_artifact_dir" << YAML::Value
        << guided.imported_artifact_dir;
  }
  out << YAML::Key << "format" << YAML::Value << guided.format;
  out << YAML::Key << "profile" << YAML::Value << guided.profile;
  out << YAML::Key << "run_id" << YAML::Value << guided.run_id;
  out << YAML::Key << "data_source_type" << YAML::Value
      << guided.data_source_type;
  out << YAML::Key << "live_imu_fake_profile" << YAML::Value
      << guided.live_imu_fake_profile;
  out << YAML::Key << "serial_live_imu_device" << YAML::Value
      << guided.serial_live_imu_device;
  out << YAML::EndMap;
}

}  // namespace

std::string serialize_session_path(const std::filesystem::path& target,
                                   const std::filesystem::path& session_file_parent,
                                   bool                         prefer_relative) {
  if (target.empty()) {
    return {};
  }

  std::error_code ec;
  std::filesystem::path normalized = target;
  const auto canonical = std::filesystem::weakly_canonical(target, ec);
  if (!ec) {
    normalized = canonical;
  } else {
    normalized = std::filesystem::absolute(target, ec);
  }

  if (!prefer_relative) {
    return path_to_posix_string(normalized);
  }

  std::filesystem::path parent = session_file_parent;
  if (parent.empty()) {
    parent = std::filesystem::current_path();
  }
  const auto parent_canon = std::filesystem::weakly_canonical(parent, ec);
  if (!ec) {
    parent = parent_canon;
  }

  const auto rel = std::filesystem::relative(normalized, parent, ec);
  if (!ec && !rel.empty()) {
    const auto rel_str = path_to_posix_string(rel);
    if (rel_str.empty() || rel_str.rfind("..", 0) != 0) {
      return rel_str;
    }
  }

  return path_to_posix_string(normalized);
}

SaveGuiSessionResult build_camera_gui_session_document(
    GuiSessionDocument*                              out,
    const std::filesystem::path&                     artifact_bundle_dir,
    const std::string&                               session_name,
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  SaveGuiSessionResult result;
  if (out == nullptr) {
    result.errors.push_back("output document is null");
    return result;
  }
  if (artifact_bundle_dir.empty()) {
    result.errors.push_back("camera artifact bundle directory is required to save");
    return result;
  }

  out->schema       = kGuiSessionSchemaV1;
  out->session_type = kGuiSessionTypeCameraCalibrationReview;
  out->name         = session_name;

  CameraGuiSession camera;
  camera.artifact_bundle_dir.path = artifact_bundle_dir.string();

  populate_camera_gui_session_state(&camera, reproj_views);
  if (const auto* guided = get_guided_camera_workflow()) {
    camera.guided = *guided;
  }
  out->camera = camera;
  ImuGuiSession imu;
  if (const auto* allan = get_imu_allan_curve_preview_state();
      allan != nullptr && allan->artifact_dir_input[0] != '\0') {
    imu.artifact_bundle_dir.path = allan->artifact_dir_input;
  }
  if (const auto* guided = get_guided_imu_workflow()) {
    imu.guided = *guided;
  }
  out->imu = imu;

  result.ok = true;
  return result;
}

SaveGuiSessionResult build_imu_gui_session_document(
    GuiSessionDocument* out,
    const std::filesystem::path& artifact_bundle_dir,
    const std::string& session_name) {
  SaveGuiSessionResult result;
  if (out == nullptr) {
    result.errors.push_back("output document is null");
    return result;
  }
  if (artifact_bundle_dir.empty()) {
    result.errors.push_back("IMU artifact bundle directory is required to save");
    return result;
  }
  out->schema = kGuiSessionSchemaV1;
  out->session_type = kGuiSessionTypeImuAllanReview;
  out->name = session_name;
  ImuGuiSession imu;
  imu.artifact_bundle_dir.path = artifact_bundle_dir.string();
  if (const auto* guided = get_guided_imu_workflow()) {
    imu.guided = *guided;
  }
  out->imu = imu;
  result.ok = true;
  return result;
}

SaveGuiSessionResult save_gui_session_file(const GuiSessionDocument&    document,
                                           const std::filesystem::path& output_path,
                                           bool prefer_relative_paths) {
  SaveGuiSessionResult result;

  if (document.schema != kGuiSessionSchemaV1) {
    result.errors.push_back("unsupported schema for save: " + document.schema);
    return result;
  }
  const bool camera_session =
      document.session_type == kGuiSessionTypeCameraCalibrationReview;
  const bool imu_session =
      document.session_type == kGuiSessionTypeImuAllanReview;
  if (!camera_session && !imu_session) {
    result.errors.push_back("unsupported session_type for save: " +
                            document.session_type);
    return result;
  }
  if (camera_session && !document.camera) {
    result.errors.push_back("camera block is required");
    return result;
  }
  if (camera_session && document.camera->artifact_bundle_dir.path.empty()) {
    result.errors.push_back("camera.artifact_bundle_dir is required");
    return result;
  }
  if (imu_session &&
      (!document.imu || document.imu->artifact_bundle_dir.path.empty())) {
    result.errors.push_back("imu.artifact_bundle_dir is required");
    return result;
  }

  if (output_path.empty()) {
    result.errors.push_back("output path is empty");
    return result;
  }

  const auto parent = output_path.parent_path();
  if (!parent.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    if (ec) {
      result.errors.push_back("cannot create output directory: " + ec.message());
      return result;
    }
  }

  try {
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    emitter << YAML::Key << "schema" << YAML::Value << kGuiSessionSchemaV1;
    emitter << YAML::Key << "session_type" << YAML::Value
            << document.session_type;
    if (!document.name.empty()) {
      emitter << YAML::Key << "name" << YAML::Value << document.name;
    }

    if (document.camera) {
      const auto& cam = *document.camera;
      emitter << YAML::Key << "camera" << YAML::Value << YAML::BeginMap;

    emitter << YAML::Key << "artifact_bundle_dir" << YAML::Value;
    emit_path_scalar(
        emitter,
        serialize_session_path(std::filesystem::path(cam.artifact_bundle_dir.path),
                               parent, prefer_relative_paths));

    if (!cam.target_observations.path.empty()) {
      emitter << YAML::Key << "target_observations" << YAML::Value;
      emit_path_scalar(
          emitter,
          serialize_session_path(
              std::filesystem::path(cam.target_observations.path), parent,
              prefer_relative_paths));
    }

    if (!cam.image_dir.path.empty()) {
      emitter << YAML::Key << "image_dir" << YAML::Value;
      emit_path_scalar(emitter,
                       serialize_session_path(std::filesystem::path(cam.image_dir.path),
                                                parent, prefer_relative_paths));
    }

    if (cam.residual_artifact && !cam.residual_artifact->path.empty()) {
      emitter << YAML::Key << "residual_artifact" << YAML::Value;
      emit_path_scalar(emitter,
                       serialize_session_path(
                           std::filesystem::path(cam.residual_artifact->path), parent,
                           prefer_relative_paths));
    }

    if (cam.calibration_report && !cam.calibration_report->path.empty()) {
      emitter << YAML::Key << "calibration_report" << YAML::Value;
      emit_path_scalar(emitter,
                       serialize_session_path(
                           std::filesystem::path(cam.calibration_report->path), parent,
                           prefer_relative_paths));
    }

    const auto& sel = cam.selected_reprojection;
    if (sel.view_index || !sel.frame_path.empty() || sel.timestamp_ns) {
      emitter << YAML::Key << "selected_reprojection" << YAML::Value << YAML::BeginMap;
      if (sel.view_index) {
        emitter << YAML::Key << "view_index" << YAML::Value << *sel.view_index;
      }
      if (!sel.frame_path.empty()) {
        emitter << YAML::Key << "frame_path" << YAML::Value;
        emit_path_scalar(emitter, sel.frame_path);
      }
      if (sel.timestamp_ns) {
        emitter << YAML::Key << "timestamp_ns" << YAML::Value << *sel.timestamp_ns;
      }
      emitter << YAML::EndMap;
    }

    emit_overlay(emitter, cam.overlay);
    if (cam.guided) {
      emit_guided(emitter, *cam.guided);
    }
      emitter << YAML::EndMap;
    }
    if (document.imu) {
      const auto& imu = *document.imu;
      emitter << YAML::Key << "imu" << YAML::Value << YAML::BeginMap;
      if (!imu.artifact_bundle_dir.path.empty()) {
        emitter << YAML::Key << "artifact_bundle_dir" << YAML::Value;
        emit_path_scalar(
            emitter,
            serialize_session_path(
                std::filesystem::path(imu.artifact_bundle_dir.path), parent,
                prefer_relative_paths));
      }
      if (!imu.selected_adev_column.empty()) {
        emitter << YAML::Key << "selected_adev_column" << YAML::Value
                << imu.selected_adev_column;
      }
      emitter << YAML::Key << "allan_plot_log_scale" << YAML::Value
              << imu.allan_plot_log_scale;
      if (imu.guided) emit_guided_imu(emitter, *imu.guided);
      emitter << YAML::EndMap;
    }
    emitter << YAML::EndMap;

    std::ofstream file(output_path);
    if (!file) {
      result.errors.push_back("cannot open file for write: " + output_path.string());
      return result;
    }
    file << emitter.c_str();
    if (!file.good()) {
      result.errors.push_back("write failed: " + output_path.string());
      return result;
    }
  } catch (const YAML::Exception& ex) {
    result.errors.push_back(std::string("YAML emit error: ") + ex.what());
    return result;
  }

  result.ok = true;
  return result;
}

}  // namespace mscal::gui::workbench
