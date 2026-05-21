// ImuDataSourceConfig — adapter-neutral request describing *which* IMU
// dataset to load and *how* to interpret format-neutral options.
//
// Format-specific options (e.g. a custom delimiter for a hypothetical
// delimited-text adapter, or a ROS topic selector for a rosbag adapter)
// must NOT appear here. Adapters can read additional configuration from a
// sidecar struct of their own; the shared config only carries fields the
// registry needs to dispatch and the format-neutral loader pipeline needs
// to run.
//
// Public dependencies: standard library only.

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

namespace mscal::adapters::common {

struct ImuDataSourceConfig {
  // Path to the dataset on disk. Adapters that read multi-file datasets
  // (e.g. a rosbag directory) use this as the entry point.
  std::filesystem::path input_path;

  // String form of the SensorId::id() field that downstream code attaches
  // to every sample. Adapters MUST NOT mint a sensor id of their own; the
  // user always names the sensor.
  std::string sensor_id{"imu0"};

  // Format hint:
  //   "auto" — registry chooses the adapter via extension / sniffing.
  //   "<n>"  — registry uses the named adapter explicitly.
  // For M1b only "auto" and "csv" are supported. Unknown formats fail
  // cleanly through the registry.
  std::string requested_format{"auto"};

  // If set, format-neutral hint that overrides any adapter-side time-unit
  // inference. Adapters that do not infer time units may ignore this.
  // Today only the CSV adapter consumes it.
  std::optional<std::string> timestamp_unit_override;

  // Cap on rows to read. 0 means unlimited. Used by tests / smoke runs.
  std::int64_t max_rows{0};

  // A "gap" is reported when dt > gap_threshold_factor * median_dt. The
  // diagnostics builder uses this value; adapters may also use it if they
  // need to flag gaps during parsing.
  double gap_threshold_factor{5.0};
};

}  // namespace mscal::adapters::common
