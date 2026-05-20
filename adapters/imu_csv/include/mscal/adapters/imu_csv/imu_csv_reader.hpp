// IMU CSV adapter — load an IMU CSV file into an ImuDataset and compute
// dataset diagnostics.
//
// The CSV layout supported in M1 is intentionally narrow:
//   - one header row identifying columns
//   - one sample per non-empty, non-comment row
//   - required columns: a single timestamp and (wx,wy,wz)+(ax,ay,az)
//
// Recognised header aliases (case-insensitive after trim):
//
//   timestamp : "t" | "timestamp" | "time" | "time_s" | "timestamp_ns"
//   gyro x    : "wx" | "gyro_x"
//   gyro y    : "wy" | "gyro_y"
//   gyro z    : "wz" | "gyro_z"
//   accel x   : "ax" | "accel_x"
//   accel y   : "ay" | "accel_y"
//   accel z   : "az" | "accel_z"
//
// Anything outside this set is rejected with a clear ParseError. Wave 1
// intentionally does not over-expand the alias set.
//
// Time-unit inference uses the header first ("timestamp_ns" -> ns,
// "time_s" -> s) and otherwise the magnitude of the median timestamp.
// Once chosen the unit is recorded in ImuDiagnostics::inferred_time_unit
// and all timestamps are converted to canonical int64 nanoseconds.
//
// The adapter depends only on mscal_core + the C++ standard library. No
// Eigen-heavy logic happens here beyond core Vec3 construction.

#pragma once

#include <optional>
#include <string>

#include "mscal/core/expected.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/sensors/imu_sample.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"

namespace mscal::adapters::imu_csv {

struct ImuCsvOptions {
  // If set, skip inference and treat the timestamp column as this unit.
  std::optional<TimeUnit> force_time_unit;

  // A "gap" is reported when dt > gap_threshold_factor * median_dt.
  double gap_threshold_factor{5.0};

  // Hard cap on rows to read. 0 means unlimited. Useful for tests / smoke.
  std::int64_t max_rows{0};
};

struct ImuCsvLoadResult {
  ImuDataset     dataset;
  ImuDiagnostics diagnostics;
};

// Parse an IMU CSV file from disk. Returns the loaded dataset and
// diagnostics on success or a Status with one of the IMU CSV error codes
// (ImuCsvHeaderInvalid, ImuCsvRowInvalid, etc.).
Expected<ImuCsvLoadResult> load_imu_csv(const std::string&  path,
                                        const SensorId&     sensor_id,
                                        const ImuCsvOptions& opts = {});

// Parse from an in-memory string (used by tests). Same contract as
// load_imu_csv. The path argument is for diagnostic messages only.
Expected<ImuCsvLoadResult> load_imu_csv_from_string(
    const std::string&  csv_text,
    const std::string&  diagnostic_path,
    const SensorId&     sensor_id,
    const ImuCsvOptions& opts = {});

}  // namespace mscal::adapters::imu_csv
