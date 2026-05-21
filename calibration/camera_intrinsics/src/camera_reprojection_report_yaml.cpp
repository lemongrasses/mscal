#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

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

YAML::Node report_to_yaml(const CameraReprojectionReport& report) {
  YAML::Node root;
  root["schema"]             = report.schema;
  root["sensor_id"]          = report.sensor_id;
  root["solver_name"]        = report.solver_name;
  root["camera_model"]       = report.camera_model;
  root["image_width"]        = report.image_width;
  root["image_height"]       = report.image_height;
  root["view_count"]         = static_cast<int>(report.view_count);
  root["observation_count"]  = static_cast<int>(report.observation_count);
  root["total_point_count"]  = static_cast<int>(report.total_point_count);

  root["rmse_px"]        = report.rmse_px;
  root["mean_error_px"]  = report.mean_error_px;
  root["median_error_px"] = report.median_error_px;
  root["max_error_px"]   = report.max_error_px;
  root["min_error_px"]   = report.min_error_px;

  YAML::Node views{YAML::NodeType::Sequence};
  for (const auto& v : report.views) {
    YAML::Node entry;
    entry["view_index"]    = static_cast<int>(v.view_index);
    if (!v.frame_path.empty()) {
      entry["frame_path"] = v.frame_path;
    }
    entry["timestamp_ns"]  = v.timestamp_ns;
    entry["pose_ok"]       = v.pose_ok;
    entry["point_count"]   = static_cast<int>(v.point_count);
    entry["rmse_px"]       = v.rmse_px;
    entry["mean_error_px"] = v.mean_error_px;
    entry["max_error_px"]  = v.max_error_px;

    YAML::Node vw{YAML::NodeType::Sequence};
    for (const auto& w : v.warnings) {
      vw.push_back(w);
    }
    entry["warnings"] = vw;
    views.push_back(entry);
  }
  root["views"] = views;

  YAML::Node warns{YAML::NodeType::Sequence};
  for (const auto& w : report.warnings) {
    warns.push_back(w);
  }
  root["warnings"] = warns;

  YAML::Node rejections{YAML::NodeType::Sequence};
  for (const auto& r : report.rejection_reasons) {
    rejections.push_back(r);
  }
  root["rejection_reasons"] = rejections;

  return root;
}

}  // namespace

Expected<std::string> save_camera_reprojection_report_to_string(
    const CameraReprojectionReport& report) {
  return emit(report_to_yaml(report));
}

Status save_camera_reprojection_report_to_file(
    const CameraReprojectionReport& report,
    const std::filesystem::path&    path) {
  auto txt = save_camera_reprojection_report_to_string(report);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
