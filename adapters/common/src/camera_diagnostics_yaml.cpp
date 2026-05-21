#include "mscal/adapters/common/camera_diagnostics_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal::adapters::common {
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

YAML::Node camera_dataset_diagnostics_to_yaml(
    const CameraDatasetDiagnostics& d) {
  YAML::Node n;
  n["input_path"]       = d.input_path;
  YAML::Node sensor;
  sensor["kind"] = std::string{sensor_kind_name(d.sensor_id.kind())};
  sensor["id"]   = d.sensor_id.id();
  n["sensor"]          = sensor;
  n["adapter_name"]    = d.adapter_name;
  n["detected_format"] = d.detected_format;

  n["frame_count"]          = d.frame_count;
  n["accepted_frame_count"] = d.accepted_frame_count;
  YAML::Node ext;
  for (const auto& [k, v] : d.image_extension_counts) ext[k] = v;
  n["image_extension_counts"] = ext;
  n["first_frame_path"]     = d.first_frame_path;
  n["last_frame_path"]      = d.last_frame_path;

  n["timestamp_source"]         = d.timestamp_source;
  if (!d.timestamp_file.empty()) n["timestamp_file"] = d.timestamp_file;
  if (!d.timestamp_unit_inferred.empty()) {
    n["timestamp_unit_inferred"] = d.timestamp_unit_inferred;
  }
  n["timestamps_provided"]    = d.timestamps_provided;
  n["timestamps_placeholder"] = d.timestamps_placeholder;

  n["timestamp_monotonic"]       = d.timestamp_monotonic;
  n["duplicate_timestamp_count"] = d.duplicate_timestamp_count;
  n["non_monotonic_count"]     = d.non_monotonic_count;
  n["first_timestamp_ns"]      = d.first_timestamp_ns;
  n["last_timestamp_ns"]       = d.last_timestamp_ns;
  n["duration_s"]              = d.duration_s;
  n["median_dt_s"]             = d.median_dt_s;
  n["mean_dt_s"]               = d.mean_dt_s;
  n["sample_rate_hz"]          = d.sample_rate_hz;
  n["max_gap_s"]               = d.max_gap_s;
  n["gap_count"]               = d.gap_count;
  n["gap_threshold_s"]         = d.gap_threshold_s;

  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : d.warnings) warns.push_back(w);
  n["warnings"] = warns;

  YAML::Node rej{YAML::NodeType::Sequence};
  for (const auto& r : d.rejection_reasons) rej.push_back(r);
  n["rejection_reasons"] = rej;
  return n;
}

}  // namespace

Expected<std::string> save_camera_inspect_diagnostics_to_string(
    const CameraDatasetDiagnostics& diagnostics,
    const std::string&              run_id) {
  YAML::Node root;
  root["schema"]              = "mscal.diagnostics.v1";
  root["run_id"]              = run_id;
  root["has_imu"]             = false;
  root["has_camera"]          = false;
  root["has_camera_dataset"]  = true;
  root["camera_dataset"]      = camera_dataset_diagnostics_to_yaml(diagnostics);
  root["notes"]               = YAML::Node(YAML::NodeType::Sequence);
  return emit(root);
}

Status save_camera_inspect_diagnostics_to_file(
    const CameraDatasetDiagnostics& diagnostics,
    const std::string&              path,
    const std::string&              run_id) {
  auto txt = save_camera_inspect_diagnostics_to_string(diagnostics, run_id);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::adapters::common
