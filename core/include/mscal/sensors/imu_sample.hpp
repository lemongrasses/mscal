// ImuSample / ImuMetadata / ImuDataset — canonical IMU data model.
//
// gyro_rad_s and accel_m_s2 are in their canonical SI units (rad/s and
// m/s^2) regardless of what units the source CSV used; the adapter is
// responsible for the conversion and records the inferred unit in
// ImuMetadata.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mscal/geometry/vec.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal {

struct ImuSample {
  Timestamp t{};
  Vec3      gyro_rad_s{Vec3::Zero()};
  Vec3      accel_m_s2{Vec3::Zero()};
};

struct ImuMetadata {
  std::string  source_path;
  TimeUnit     inferred_time_unit{TimeUnit::Seconds};
  double       inferred_sample_rate_hz{0.0};
  std::int64_t row_count{0};
  std::string  notes;
};

struct ImuDataset {
  SensorId               sensor_id{SensorKind::Imu, ""};
  std::vector<ImuSample> samples;
  ImuMetadata            metadata;

  bool empty() const noexcept { return samples.empty(); }
};

}  // namespace mscal
