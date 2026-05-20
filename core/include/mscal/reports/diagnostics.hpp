// Diagnostics — pipeline-stage diagnostic record written to diagnostics.yaml.
//
// The shape is intentionally flat and explicit: every metric is a named
// field with explicit type. Optional fields use sentinel values (e.g.
// rate_hz == 0 when not yet computed) to keep YAML serialization simple.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"

namespace mscal {

struct ImuDiagnostics {
  // Run context.
  std::string  input_path;
  SensorId     sensor_id{SensorKind::Imu, ""};

  // Counts and timing.
  std::int64_t sample_count{0};
  double       duration_s{0.0};
  double       sample_rate_hz{0.0};
  double       median_dt_s{0.0};
  double       max_gap_s{0.0};
  std::int64_t gap_count{0};
  double       gap_threshold_s{0.0};

  // Timestamp integrity.
  bool         timestamp_monotonic{true};
  std::int64_t non_monotonic_count{0};
  std::int64_t duplicate_timestamp_count{0};
  TimeUnit     inferred_time_unit{TimeUnit::Seconds};

  // Gyro / accel norm statistics in canonical SI units.
  double gyro_norm_min{0.0};
  double gyro_norm_mean{0.0};
  double gyro_norm_max{0.0};
  double gyro_norm_std{0.0};
  double accel_norm_min{0.0};
  double accel_norm_mean{0.0};
  double accel_norm_max{0.0};
  double accel_norm_std{0.0};

  // Static-segment hint count (filled by later milestones).
  int static_segment_count{0};

  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
};

struct CameraDiagnostics {
  std::int64_t frames_total{0};
  std::int64_t frames_detected{0};
  std::int64_t frames_rejected{0};
  std::int64_t observations_total{0};

  std::string  target_type;
  std::string  detector_name;

  std::vector<std::string> warnings;
};

struct Diagnostics {
  std::string                schema{"mscal.diagnostics.v1"};
  std::string                run_id;
  std::vector<std::string>   notes;
  bool                       has_imu{false};
  bool                       has_camera{false};
  ImuDiagnostics             imu{};
  CameraDiagnostics          camera{};
};

}  // namespace mscal
