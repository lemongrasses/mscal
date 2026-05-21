// CalibrationResult — variant over the Phase 1 result types.
//
// Result structs are deliberately flat. They serialize to YAML 1:1; the
// YAML I/O layer never needs to walk variant alternatives in the writer
// because each result type has its own free function.

#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <variant>
#include <vector>

#include "mscal/calibration/request.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal {

struct ImuNoiseAxisFit {
  // Raw Allan coefficients in canonical SI units (see docs/imu_allan_algorithm.md).
  // noise_density     = N (ARW / VRW)
  // random_walk       = K (ARRW / ACRW)
  // bias_instability  = B
  double noise_density{0.0};
  double random_walk{0.0};
  double bias_instability{0.0};
  double bias_instability_tau_s{0.0};
  double fit_residual{0.0};

  // ErrorModel.m table conversions (deg/sqrt(h), deg/h, mGal, ...).
  double noise_density_converted{0.0};
  double random_walk_converted{0.0};
  double bias_instability_converted{0.0};

  std::size_t random_walk_fit_index{
      std::numeric_limits<std::size_t>::max()};
  std::size_t rate_random_walk_fit_index{
      std::numeric_limits<std::size_t>::max()};
  std::size_t bias_fit_index{std::numeric_limits<std::size_t>::max()};

  bool random_walk_ok{false};
  bool rate_random_walk_ok{false};
  bool bias_instability_ok{false};
};

struct ImuNoiseResult {
  std::string  schema{"mscal.imu_noise.v1"};
  std::string  run_id;
  SensorId     sensor_id{SensorKind::Imu, "imu0"};
  std::string  input_path;
  std::int64_t sample_count{0};
  double       sample_rate_hz{0.0};
  double       duration_s{0.0};

  // Allan computation provenance (M2b production path).
  std::string  allan_method{"matlab_compatible_overlapping"};
  bool         allan_integrated_signal{true};
  bool         allan_mean_dt_t0{true};
  std::size_t  allan_max_num_m{100};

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
