#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result_yaml.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

constexpr const char* kSchemaV1 = "mscal.camera_intrinsics.v1";

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::SensorKind;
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

std::string schema_model_name(const CameraIntrinsicsCalibrationResult& result) {
  if (result.camera_model == "pinhole") {
    return "pinhole_radtan";
  }
  return result.camera_model;
}

std::string distortion_type_name(const CameraIntrinsicsCalibrationResult& result) {
  if (result.camera_model == "pinhole") {
    return "radtan";
  }
  return result.camera_model;
}

YAML::Node result_to_yaml(const CameraIntrinsicsCalibrationResult& result) {
  YAML::Node root;
  root["schema"]      = kSchemaV1;
  root["sensor_id"]   = result.sensor_id.to_string();
  root["solver_name"] = result.solver_name;
  root["camera_model"] = result.camera_model;
  root["success"]     = result.success;

  YAML::Node camera;
  camera["kind"] = std::string{sensor_kind_name(result.sensor_id.kind())};
  camera["id"]   = result.sensor_id.id();
  root["camera"] = camera;

  root["model"] = schema_model_name(result);

  YAML::Node image_size;
  image_size["width"]  = result.image_width;
  image_size["height"] = result.image_height;
  root["image_size"]   = image_size;

  YAML::Node intrinsics;
  intrinsics["fx"] = result.fx;
  intrinsics["fy"] = result.fy;
  intrinsics["cx"] = result.cx;
  intrinsics["cy"] = result.cy;
  root["intrinsics"] = intrinsics;

  YAML::Node distortion;
  distortion["type"] = distortion_type_name(result);
  YAML::Node coeffs{YAML::NodeType::Sequence};
  for (double c : result.distortion_coefficients) {
    coeffs.push_back(c);
  }
  distortion["coefficients"] = coeffs;
  root["distortion"] = distortion;

  YAML::Node quality;
  quality["reprojection_rmse_px"] = result.rms_reprojection_error;
  quality["frames_used"]          = static_cast<int>(result.view_count);
  root["quality"]                 = quality;

  root["rms_reprojection_error"] = result.rms_reprojection_error;
  root["observation_count"]      = static_cast<int>(result.observation_count);
  root["view_count"]             = static_cast<int>(result.view_count);

  YAML::Node warnings{YAML::NodeType::Sequence};
  for (const auto& w : result.warnings) {
    warnings.push_back(w);
  }
  root["warnings"] = warnings;

  YAML::Node rejections{YAML::NodeType::Sequence};
  for (const auto& r : result.rejection_reasons) {
    rejections.push_back(r);
  }
  root["rejection_reasons"] = rejections;

  return root;
}

}  // namespace

Status validate_camera_intrinsics_result_for_yaml(
    const CameraIntrinsicsCalibrationResult& result) {
  if (result.sensor_id.kind() != SensorKind::Camera) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires a camera sensor_id");
  }
  if (result.sensor_id.id().empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires a non-empty sensor id");
  }
  if (result.solver_name.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires solver_name");
  }
  if (result.camera_model.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires camera_model");
  }
  if (result.image_width <= 0 || result.image_height <= 0) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires image_width and "
                        "image_height > 0");
  }
  if (!is_finite(result.fx) || !is_finite(result.fy) || !is_finite(result.cx) ||
      !is_finite(result.cy)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires finite intrinsics");
  }
  for (double c : result.distortion_coefficients) {
    if (!is_finite(c)) {
      return Status::fail(ErrorCode::InvalidArgument,
                          "camera intrinsics result requires finite distortion "
                          "coefficients");
    }
  }
  if (!is_finite(result.rms_reprojection_error)) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result requires finite "
                        "rms_reprojection_error");
  }
  if (!result.success && result.rejection_reasons.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics result with success=false requires "
                        "rejection_reasons");
  }
  return Status{};
}

Expected<std::string> save_camera_intrinsics_result_to_string(
    const CameraIntrinsicsCalibrationResult& result) {
  if (auto validated = validate_camera_intrinsics_result_for_yaml(result);
      !validated.ok()) {
    return validated;
  }
  return emit(result_to_yaml(result));
}

Status save_camera_intrinsics_result_to_file(
    const CameraIntrinsicsCalibrationResult& result,
    const std::filesystem::path& path) {
  auto txt = save_camera_intrinsics_result_to_string(result);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics
