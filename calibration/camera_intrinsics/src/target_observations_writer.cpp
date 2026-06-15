#include "mscal/calibration/camera_intrinsics/target_observations_writer.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;
using ::mscal::TargetObservation;
using ::mscal::target_type_name;

Expected<std::string> emit(const YAML::Node& root) {
  try {
    std::ostringstream ss;
    ss << root;
    return ss.str();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError,
                        std::string{"YAML emit failed: "} + e.what());
  }
}

Status write_file(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  out << contents;
  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError,
                                   "write failed: " + path.string());
}

YAML::Node corner_to_yaml(int id, bool is_aprilgrid, int checkerboard_cols,
                          const TargetObservation& obs, std::size_t idx) {
  YAML::Node c;
  c["id"] = id;
  // Checkerboard exposes row/col (row-major) for residual reporting; AprilGrid
  // corner geometry is fully determined by the global id + target_config.
  if (!is_aprilgrid && checkerboard_cols > 0) {
    c["row"] = id / checkerboard_cols;
    c["col"] = id % checkerboard_cols;
  }
  c["image_x"] = obs.image_points_px[idx].x();
  c["image_y"] = obs.image_points_px[idx].y();
  if (idx < obs.object_points_target.size()) {
    c["object_x"] = obs.object_points_target[idx].x();
    c["object_y"] = obs.object_points_target[idx].y();
    c["object_z"] = obs.object_points_target[idx].z();
  } else {
    c["object_x"] = 0.0;
    c["object_y"] = 0.0;
    c["object_z"] = 0.0;
  }
  return c;
}

YAML::Node observation_to_yaml(int frame_index, const std::string& frame_path,
                               const TargetObservation& obs, bool is_aprilgrid,
                               int checkerboard_cols) {
  YAML::Node entry;
  entry["frame_index"]  = frame_index;
  entry["frame_path"]   = frame_path;
  entry["timestamp_ns"] = obs.t.nanoseconds();
  entry["target_type"]  = std::string{target_type_name(obs.target_type)};
  entry["success"]      = true;
  entry["corner_count"] = static_cast<int>(obs.point_count());

  YAML::Node corners{YAML::NodeType::Sequence};
  for (std::size_t i = 0; i < obs.point_count(); ++i) {
    const int id =
        i < obs.target_point_ids.size() ? obs.target_point_ids[i] : static_cast<int>(i);
    corners.push_back(corner_to_yaml(id, is_aprilgrid, checkerboard_cols, obs, i));
  }
  entry["corners"] = corners;
  return entry;
}

}  // namespace

Status save_target_observations_yaml(const TargetObservationsYamlDocument& document,
                                     const std::filesystem::path& path) {
  if (document.observations.size() != document.observation_frame_indices.size() ||
      document.observations.size() != document.observation_frame_paths.size()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "target_observations document metadata size mismatch");
  }

  YAML::Node root;
  root["schema"]        = document.schema.empty() ? "mscal.target_observations.v1"
                                                    : document.schema;
  root["sensor_id"]     = document.sensor_id.to_string();
  root["detector_name"] = document.detector_name;
  root["target_type"]   = document.target_type;

  const bool is_aprilgrid = document.target_type == "aprilgrid";

  YAML::Node target_cfg;
  if (is_aprilgrid) {
    target_cfg["aprilgrid_tag_family"]  = document.aprilgrid_tag_family.empty()
                                              ? std::string{"tag36h11"}
                                              : document.aprilgrid_tag_family;
    target_cfg["aprilgrid_tag_rows"]    = document.aprilgrid_tag_rows;
    target_cfg["aprilgrid_tag_cols"]    = document.aprilgrid_tag_cols;
    target_cfg["aprilgrid_tag_size_m"]  = document.aprilgrid_tag_size_m;
    target_cfg["aprilgrid_tag_spacing"] = document.aprilgrid_tag_spacing;
  } else {
    target_cfg["checkerboard_rows"] = document.checkerboard_rows;
    target_cfg["checkerboard_cols"] = document.checkerboard_cols;
    target_cfg["square_size"]       = document.square_size;
  }
  root["target_config"] = target_cfg;

  root["frame_count"]            = document.frame_count;
  root["successful_frame_count"] = document.successful_frame_count;
  root["failed_frame_count"]     = document.failed_frame_count;

  YAML::Node observations{YAML::NodeType::Sequence};
  for (std::size_t i = 0; i < document.observations.size(); ++i) {
    observations.push_back(observation_to_yaml(
        document.observation_frame_indices[i], document.observation_frame_paths[i],
        document.observations[i], is_aprilgrid, document.checkerboard_cols));
  }
  root["observations"] = observations;

  auto txt = emit(root);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
