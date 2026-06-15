#include "mscal/backend/target_detection/target_observation_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal::backend::target_detection {
namespace {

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

Status write_file(const std::string& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path);
  }
  out << contents;
  return out.good()
             ? Status{}
             : Status::fail(ErrorCode::IoError, "write failed: " + path);
}

bool frame_failed(const std::string&              path,
                  const std::vector<std::string>& failed_frames) {
  if (path.empty()) {
    for (const auto& e : failed_frames) {
      if (e.find("empty image path") != std::string::npos) return true;
    }
    return false;
  }
  const std::string prefix = path + ":";
  for (const auto& e : failed_frames) {
    if (e.rfind(prefix, 0) == 0) return true;
  }
  return false;
}

YAML::Node corner_to_yaml(int id, int checkerboard_cols,
                          const TargetObservation& obs, std::size_t idx) {
  YAML::Node c;
  const int row = id / checkerboard_cols;
  const int col = id % checkerboard_cols;
  c["id"]      = id;
  c["row"]     = row;
  c["col"]     = col;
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

YAML::Node observation_entry_to_yaml(std::size_t frame_index,
                                     const std::string& frame_path,
                                     const CameraFrame& frame,
                                     const TargetObservation& obs,
                                     int checkerboard_cols) {
  YAML::Node entry;
  entry["frame_index"]  = frame_index;
  entry["frame_path"]   = frame_path;
  entry["timestamp_ns"] = frame.t.nanoseconds();
  entry["target_type"]  = std::string{target_type_name(obs.target_type)};
  entry["success"]      = true;
  entry["corner_count"] = static_cast<int>(obs.point_count());

  YAML::Node corners{YAML::NodeType::Sequence};
  for (std::size_t i = 0; i < obs.point_count(); ++i) {
    const int id =
        i < obs.target_point_ids.size() ? obs.target_point_ids[i] : static_cast<int>(i);
    corners.push_back(corner_to_yaml(id, checkerboard_cols, obs, i));
  }
  entry["corners"] = corners;
  return entry;
}

// AprilGrid corner: only id + image coordinates. The calibration reader
// rebuilds object points from the global corner id (M5as), so no row/col or
// object_* fields are emitted.
YAML::Node aprilgrid_corner_to_yaml(int id, const TargetObservation& obs,
                                    std::size_t idx) {
  YAML::Node c;
  c["id"]      = id;
  c["image_x"] = obs.image_points_px[idx].x();
  c["image_y"] = obs.image_points_px[idx].y();
  return c;
}

YAML::Node aprilgrid_entry_to_yaml(std::size_t frame_index,
                                   const std::string& frame_path,
                                   const CameraFrame& frame,
                                   const TargetObservation& obs) {
  YAML::Node entry;
  entry["frame_index"]  = frame_index;
  entry["frame_path"]   = frame_path;
  entry["timestamp_ns"] = frame.t.nanoseconds();
  entry["target_type"]  = std::string{target_type_name(obs.target_type)};
  entry["success"]      = true;
  entry["corner_count"] = static_cast<int>(obs.point_count());

  YAML::Node corners{YAML::NodeType::Sequence};
  for (std::size_t i = 0; i < obs.point_count(); ++i) {
    const int id =
        i < obs.target_point_ids.size() ? obs.target_point_ids[i] : static_cast<int>(i);
    corners.push_back(aprilgrid_corner_to_yaml(id, obs, i));
  }
  entry["corners"] = corners;
  return entry;
}

}  // namespace

Status save_target_observations_to_file(
    const TargetDetectionResult&    result,
    const std::vector<CameraFrame>& frames,
    const CheckerboardConfig&         checkerboard,
    const std::string&                path) {
  YAML::Node root;
  root["schema"]        = "mscal.target_observations.v1";
  root["sensor_id"]     = result.sensor_id.to_string();
  root["detector_name"] = result.detector_name;
  root["target_type"]   = std::string{target_type_name(result.target_type)};

  YAML::Node target_cfg;
  target_cfg["checkerboard_rows"] = checkerboard.rows;
  target_cfg["checkerboard_cols"] = checkerboard.cols;
  target_cfg["square_size"]       = checkerboard.square_size_m;
  root["target_config"]           = target_cfg;

  root["frame_count"]             = result.frame_count;
  root["successful_frame_count"]  = result.successful_frame_count;
  root["failed_frame_count"]      = result.failed_frame_count;

  YAML::Node observations{YAML::NodeType::Sequence};
  std::size_t obs_idx = 0;
  for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
    const auto& frame = frames[frame_index];
    const std::string& frame_path = frame.image.path;
    if (frame_failed(frame_path, result.failed_frames)) continue;
    if (obs_idx >= result.observations.size()) break;
    const auto& obs = result.observations[obs_idx++];
    if (obs.empty()) continue;
    observations.push_back(observation_entry_to_yaml(
        frame_index, frame_path, frame, obs, checkerboard.cols));
  }
  root["observations"] = observations;

  auto txt = emit(root);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

Status save_target_observations_to_file(
    const TargetDetectionResult&    result,
    const std::vector<CameraFrame>& frames,
    const AprilGridConfig&          aprilgrid,
    const std::string&              path) {
  YAML::Node root;
  root["schema"]        = "mscal.target_observations.v1";
  root["sensor_id"]     = result.sensor_id.to_string();
  root["detector_name"] = result.detector_name;
  root["target_type"]   = std::string{target_type_name(result.target_type)};

  YAML::Node target_cfg;
  target_cfg["aprilgrid_tag_family"]  = aprilgrid.tag_family;
  target_cfg["aprilgrid_tag_rows"]    = aprilgrid.tag_rows;
  target_cfg["aprilgrid_tag_cols"]    = aprilgrid.tag_cols;
  target_cfg["aprilgrid_tag_size_m"]  = aprilgrid.tag_size_m;
  target_cfg["aprilgrid_tag_spacing"] = aprilgrid.tag_spacing;
  root["target_config"]               = target_cfg;

  root["frame_count"]            = result.frame_count;
  root["successful_frame_count"] = result.successful_frame_count;
  root["failed_frame_count"]     = result.failed_frame_count;

  YAML::Node observations{YAML::NodeType::Sequence};
  std::size_t obs_idx = 0;
  for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
    const auto& frame = frames[frame_index];
    const std::string& frame_path = frame.image.path;
    if (frame_failed(frame_path, result.failed_frames)) continue;
    if (obs_idx >= result.observations.size()) break;
    const auto& obs = result.observations[obs_idx++];
    if (obs.empty()) continue;
    observations.push_back(
        aprilgrid_entry_to_yaml(frame_index, frame_path, frame, obs));
  }
  root["observations"] = observations;

  auto txt = emit(root);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::backend::target_detection
