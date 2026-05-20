// CalibrationRequest — variant over the Phase 1 request types.
//
// Each concrete request carries everything a pipeline needs to run end to
// end: input paths, sensor identity, target/model config, quality profile,
// and the output directory. The request is the artifact that goes into
// mscal.calibration_request.v1.yaml.

#pragma once

#include <string>
#include <variant>

#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal {

struct AllanConfig {
  double min_tau_s         = 0.01;
  double max_tau_s         = 1000.0;
  int    tau_points_per_decade = 50;
  bool   use_overlapping   = true;
};

struct ImuNoiseRequest {
  std::string schema{"mscal.calibration_request.v1"};
  std::string calibration_type{"imu_noise"};
  std::string mode{"offline"};

  SensorId   sensor_id{SensorKind::Imu, "imu0"};
  std::string csv_path;
  AllanConfig allan;
  std::string quality_profile{"relaxed_sample_validation"};
  std::string out_dir;
};

enum class CameraModel {
  Unknown,
  PinholeRadTan,        // OpenCV calibrateCamera
  PinholeEquidistant,   // OpenCV fisheye::calibrate
};

constexpr const char* camera_model_name(CameraModel m) noexcept {
  switch (m) {
    case CameraModel::Unknown:            return "unknown";
    case CameraModel::PinholeRadTan:      return "pinhole_radtan";
    case CameraModel::PinholeEquidistant: return "pinhole_equidistant";
  }
  return "unknown";
}

struct CameraIntrinsicsRequest {
  std::string schema{"mscal.calibration_request.v1"};
  std::string calibration_type{"camera_intrinsics"};
  std::string mode{"offline"};

  SensorId     camera_id{SensorKind::Camera, "cam0"};
  std::string  image_dir;
  std::string  image_timestamps_csv;   // optional
  CameraModel  model{CameraModel::PinholeRadTan};
  TargetConfig target;
  std::string  quality_profile{"relaxed_sample_validation"};
  std::string  out_dir;
};

using CalibrationRequest =
    std::variant<ImuNoiseRequest, CameraIntrinsicsRequest>;

}  // namespace mscal
