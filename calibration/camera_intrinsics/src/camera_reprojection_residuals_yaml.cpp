#include "mscal/calibration/camera_intrinsics/camera_reprojection_residuals_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

constexpr const char* kSchemaV1 = "mscal.camera_reprojection_residuals.v1";

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

bool is_finite(double v) {
  return std::isfinite(v);
}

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

YAML::Node corner_to_yaml(const CameraCornerResidual& c) {
  YAML::Node node;
  node["id"]              = c.id;
  node["row"]             = c.row;
  node["col"]             = c.col;
  node["observed_x"]      = c.observed_x;
  node["observed_y"]      = c.observed_y;
  node["projected_x"]     = c.projected_x;
  node["projected_y"]     = c.projected_y;
  node["residual_x"]      = c.residual_x;
  node["residual_y"]      = c.residual_y;
  node["residual_norm_px"] = c.residual_norm_px;
  return node;
}

YAML::Node report_to_yaml(const CameraReprojectionResidualReport& report) {
  YAML::Node root;
  root["schema"]       = report.schema;
  root["sensor_id"]    = report.sensor_id;
  root["solver_name"]  = report.solver_name;
  root["camera_model"] = report.camera_model;

  YAML::Node image_size;
  image_size["width"]  = report.image_width;
  image_size["height"] = report.image_height;
  root["image_size"]   = image_size;

  YAML::Node convention;
  convention["residual_x"] = "projected_x_minus_observed_x";
  convention["residual_y"] = "projected_y_minus_observed_y";
  convention["units"]      = "px";
  root["residual_convention"] = convention;

  root["view_count"]        = static_cast<int>(report.view_count);
  root["observation_count"] = static_cast<int>(report.observation_count);
  root["total_point_count"] = static_cast<int>(report.total_point_count);

  root["rmse_px"]        = report.rmse_px;
  root["mean_error_px"]  = report.mean_error_px;
  root["median_error_px"] = report.median_error_px;
  root["max_error_px"]   = report.max_error_px;

  YAML::Node views{YAML::NodeType::Sequence};
  for (const auto& v : report.views) {
    YAML::Node entry;
    entry["view_index"] = static_cast<int>(v.view_index);
    if (!v.frame_path.empty()) {
      entry["frame_path"] = v.frame_path;
    }
    if (v.timestamp_ns) {
      entry["timestamp_ns"] = *v.timestamp_ns;
    }
    entry["pose_ok"]       = v.pose_ok;
    entry["point_count"]   = static_cast<int>(v.point_count);
    entry["rmse_px"]       = v.rmse_px;
    entry["mean_error_px"] = v.mean_error_px;
    entry["max_error_px"]  = v.max_error_px;

    YAML::Node corners{YAML::NodeType::Sequence};
    for (const auto& c : v.corners) {
      corners.push_back(corner_to_yaml(c));
    }
    entry["corners"] = corners;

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

Status validate_corner(const CameraCornerResidual& c, std::size_t view_index,
                       std::size_t corner_index) {
  if (!is_finite(c.observed_x) || !is_finite(c.observed_y) ||
      !is_finite(c.projected_x) || !is_finite(c.projected_y) ||
      !is_finite(c.residual_x) || !is_finite(c.residual_y) ||
      !is_finite(c.residual_norm_px)) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "residual report view " + std::to_string(view_index) + " corner " +
            std::to_string(corner_index) + " requires finite residual values");
  }
  if (c.residual_norm_px < 0.0) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "residual report view " + std::to_string(view_index) + " corner " +
            std::to_string(corner_index) +
            " requires residual_norm_px >= 0");
  }
  return Status{};
}

Status validate_view(const CameraViewResiduals& v) {
  if (!is_finite(v.rmse_px) || !is_finite(v.mean_error_px) ||
      !is_finite(v.max_error_px)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report view " +
                            std::to_string(v.view_index) +
                            " requires finite view metrics");
  }
  if (v.point_count != v.corners.size()) {
    return Status::fail(
        ErrorCode::InvalidArgument,
        "residual report view " + std::to_string(v.view_index) +
            " point_count must match corners size");
  }
  for (std::size_t i = 0; i < v.corners.size(); ++i) {
    if (auto s = validate_corner(v.corners[i], v.view_index, i); !s.ok()) {
      return s;
    }
  }
  return Status{};
}

}  // namespace

Status validate_camera_reprojection_residual_report_for_yaml(
    const CameraReprojectionResidualReport& report) {
  if (report.schema != kSchemaV1) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report schema must be " +
                            std::string{kSchemaV1});
  }
  if (report.sensor_id.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report requires sensor_id");
  }
  if (report.solver_name.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report requires solver_name");
  }
  if (report.camera_model.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report requires camera_model");
  }
  if (report.image_width <= 0 || report.image_height <= 0) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report requires image_width and "
                        "image_height > 0");
  }
  if (!is_finite(report.rmse_px) || !is_finite(report.mean_error_px) ||
      !is_finite(report.median_error_px) || !is_finite(report.max_error_px)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "residual report requires finite global metrics");
  }
  for (const auto& v : report.views) {
    if (auto s = validate_view(v); !s.ok()) {
      return s;
    }
  }
  return Status{};
}

Expected<std::string> save_camera_reprojection_residual_report_to_string(
    const CameraReprojectionResidualReport& report) {
  if (auto validated = validate_camera_reprojection_residual_report_for_yaml(report);
      !validated.ok()) {
    return validated;
  }
  return emit(report_to_yaml(report));
}

Status save_camera_reprojection_residual_report_to_file(
    const CameraReprojectionResidualReport& report,
    const std::filesystem::path&            path) {
  auto txt = save_camera_reprojection_residual_report_to_string(report);
  if (!txt.ok()) {
    return txt.error();
  }
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
