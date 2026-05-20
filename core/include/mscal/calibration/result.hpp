// CalibrationResult — variant over the Phase 1 result types.
//
// Result structs are deliberately flat. They serialize to YAML 1:1; the
// YAML I/O layer never needs to walk variant alternatives in the writer
// because each result type has its own free function.

#pragma once

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "mscal/calibration/request.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal {

struct ImuNoiseAxisFit {
  double noise_density{0.0};
  double random_walk{0.0};
  double bias_instability{0.0};
  double fit_residual{0.0};
};

struct ImuNoiseResult {
  std::string  schema{"mscal.imu_noise.v1"};
  SensorId     sensor_id{SensorKind::Imu, "imu0"};
  double       sample_rate_hz{0.0};

  ImuNoiseAxisFit gyro_x{};
  ImuNoiseAxisFit gyro_y{};
  ImuNoiseAxisFit gyro_z{};
  ImuNoiseAxisFit accel_x{};
  ImuNoiseAxisFit accel_y{};
  ImuNoiseAxisFit accel_z{};

  std::vector<std::string> warnings;
};

struct CameraIntrinsicsResult {
  std::string  schema{"mscal.camera_intrinsics.v1"};
  SensorId     camera_id{SensorKind::Camera, "cam0"};

  CameraModel  model{CameraModel::Unknown};
  int          image_width{0};
  int          image_height{0};

  // Pinhole intrinsics.
  double       fx{0.0};
  double       fy{0.0};
  double       cx{0.0};
  double       cy{0.0};

  // Distortion. For PinholeRadTan: [k1 k2 p1 p2 (k3 ...)]. For
  // PinholeEquidistant: [k1 k2 k3 k4]. The distortion_type field carries
  // the canonical name so older readers can pick the right interpretation.
  std::string         distortion_type;
  std::vector<double> distortion_coefficients;

  double       reprojection_rmse_px{0.0};
  std::int64_t frames_used{0};

  std::vector<std::string> warnings;
};

using CalibrationResult =
    std::variant<ImuNoiseResult, CameraIntrinsicsResult>;

}  // namespace mscal
