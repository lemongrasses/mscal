// CameraDatasetDiagnostics — format-neutral camera dataset summary (M3d).
//
// Distinct from mscal::CameraDiagnostics in reports/diagnostics.hpp, which
// describes target-detection statistics. This struct summarizes a loaded
// CameraDataset (frame locators + timestamps) for inspect-dataset and reports.

#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "mscal/sensors/sensor_id.hpp"

namespace mscal::adapters::common {

struct CameraDatasetDiagnostics {
  // Dataset identity.
  std::string input_path;
  SensorId    sensor_id{SensorKind::Camera, ""};
  std::string adapter_name;
  std::string detected_format;

  // Frame statistics.
  std::int64_t frame_count{0};
  std::int64_t accepted_frame_count{0};
  std::map<std::string, std::int64_t> image_extension_counts;
  std::string first_frame_path;
  std::string last_frame_path;

  // Timestamp provenance.
  std::string timestamp_source{"none"};
  std::string timestamp_file;
  std::string timestamp_unit_inferred;
  bool        timestamps_provided{false};
  bool        timestamps_placeholder{true};

  // Timestamp quality (meaningful only when timestamps_provided).
  bool         timestamp_monotonic{true};
  std::int64_t duplicate_timestamp_count{0};
  std::int64_t non_monotonic_count{0};
  std::int64_t first_timestamp_ns{0};
  std::int64_t last_timestamp_ns{0};
  double       duration_s{0.0};
  double       median_dt_s{0.0};
  double       mean_dt_s{0.0};
  double       sample_rate_hz{0.0};
  double       max_gap_s{0.0};
  std::int64_t gap_count{0};
  double       gap_threshold_s{0.0};

  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
};

}  // namespace mscal::adapters::common
