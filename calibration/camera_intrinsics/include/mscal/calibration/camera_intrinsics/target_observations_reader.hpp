// target_observations_reader — load mscal.target_observations.v1 for calibration (M4c).
//
// yaml-cpp is confined to target_observations_reader.cpp.

#pragma once

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_observation.hpp"

namespace mscal::calibration::camera_intrinsics {

struct TargetObservationsYamlDocument {
  std::string schema;
  SensorId    sensor_id{SensorKind::Camera, ""};
  std::string detector_name;
  std::string target_type;
  // Checkerboard target_config (target_type == "checkerboard").
  int         checkerboard_rows{0};
  int         checkerboard_cols{0};
  double      square_size{0.0};
  // AprilGrid target_config (target_type == "aprilgrid").
  std::string aprilgrid_tag_family;
  int         aprilgrid_tag_rows{0};
  int         aprilgrid_tag_cols{0};
  double      aprilgrid_tag_size_m{0.0};
  double      aprilgrid_tag_spacing{0.0};
  int         frame_count{0};
  int         successful_frame_count{0};
  int         failed_frame_count{0};
  std::vector<TargetObservation> observations;
  // Parallel to observations (same length); used for YAML round-trip.
  std::vector<int>         observation_frame_indices;
  std::vector<std::string> observation_frame_paths;
};

::mscal::Expected<TargetObservationsYamlDocument> read_target_observations_yaml_from_string(
    const std::string& yaml_text);

::mscal::Expected<TargetObservationsYamlDocument> read_target_observations_yaml(
    const std::filesystem::path& path);

::mscal::Expected<CameraIntrinsicsCalibrationRequest> make_camera_intrinsics_request(
    const TargetObservationsYamlDocument& document,
    int image_width,
    int image_height,
    std::string_view camera_model = "pinhole");

::mscal::Expected<CameraIntrinsicsCalibrationRequest>
read_camera_intrinsics_request_from_target_observations_yaml(
    const std::filesystem::path& path,
    int image_width,
    int image_height,
    std::string_view camera_model = "pinhole");

}  // namespace mscal::calibration::camera_intrinsics
