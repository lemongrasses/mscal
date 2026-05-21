// IMU CSV adapter — concrete implementation of IImuDatasetReader that
// loads an IMU CSV file into a canonical ImuDataset and reports adapter
// provenance via ImuAdapterMetadata.
//
// As of Phase 1 M1b this is the *first* IMU adapter, not the underlying
// dataset model. CLI / GUI consumers go through the format-neutral
// loader (load_imu_dataset() in adapters/common) and never call into
// this header directly. Adapter registration is performed by
// register_imu_csv_adapter() — the CLI calls it during startup.
//
// The CSV layout supported here is intentionally narrow:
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
// Anything outside this set is tolerated (extra columns are ignored).
// Time-unit inference uses the header first ("timestamp_ns" -> ns,
// "time_s" -> s) and otherwise the magnitude of the median timestamp.
// Once chosen the unit is recorded in metadata.timestamp_unit_inferred
// and all timestamps are converted to canonical int64 nanoseconds.

#pragma once

#include <memory>
#include <optional>
#include <string>

#include "mscal/adapters/common/imu_adapter_registry.hpp"
#include "mscal/adapters/common/imu_dataset.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/sensors/imu_sample.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"

namespace mscal::adapters::imu_csv {

struct ImuCsvOptions {
  // If set, skip inference and treat the timestamp column as this unit.
  std::optional<::mscal::TimeUnit> force_time_unit;

  // A "gap" is reported when dt > gap_threshold_factor * median_dt.
  double gap_threshold_factor{5.0};

  // Hard cap on rows to read. 0 means unlimited. Useful for tests / smoke.
  std::int64_t max_rows{0};
};

// Legacy convenience result: dataset + ImuDiagnostics. Preserved for the
// unit tests and any internal call sites that still want it. New code
// should use ImuCsvReader::read() or load_imu_dataset() instead.
struct ImuCsvLoadResult {
  ::mscal::ImuDataset     dataset;
  ::mscal::ImuDiagnostics diagnostics;
};

// Parse an IMU CSV file from disk. Returns the loaded dataset and the
// dataset-level diagnostics on success or a Status with one of the IMU
// CSV error codes (ImuCsvHeaderInvalid, ImuCsvRowInvalid, …).
::mscal::Expected<ImuCsvLoadResult> load_imu_csv(
    const std::string&           path,
    const ::mscal::SensorId&     sensor_id,
    const ImuCsvOptions&         opts = {});

// Parse from an in-memory string (used by tests). Same contract as
// load_imu_csv. The path argument is for diagnostic messages only.
::mscal::Expected<ImuCsvLoadResult> load_imu_csv_from_string(
    const std::string&           csv_text,
    const std::string&           diagnostic_path,
    const ::mscal::SensorId&     sensor_id,
    const ImuCsvOptions&         opts = {});

// Lower-level entry point used by the IImuDatasetReader implementation
// and the diagnostics-builder unit tests: returns the canonical dataset
// + format-neutral metadata directly, without recomputing diagnostics.
::mscal::Expected<::mscal::adapters::common::ImuDatasetLoad>
load_imu_csv_dataset_from_string(
    const std::string&           csv_text,
    const std::string&           diagnostic_path,
    const ::mscal::SensorId&     sensor_id,
    const ImuCsvOptions&         opts = {});

// Concrete adapter that bridges the legacy CSV parser into the new
// IImuDatasetReader interface. Stateless and cheap to construct.
class ImuCsvReader : public ::mscal::adapters::common::IImuDatasetReader {
 public:
  ImuCsvReader() = default;
  explicit ImuCsvReader(ImuCsvOptions opts) : opts_{std::move(opts)} {}

  ::mscal::Expected<::mscal::adapters::common::ImuDatasetLoad> read(
      const ::mscal::adapters::common::ImuDataSourceConfig& config) override;

 private:
  ImuCsvOptions opts_{};
};

// Sniffer for the IMU CSV adapter. Returns true when the file is
// plausibly an IMU CSV (extension .csv or a recognisable IMU header in
// the first non-comment line). Exposed for unit tests; the registration
// helper wires it into the registry automatically.
bool sniff_imu_csv(const std::filesystem::path& path) noexcept;

// Register the CSV adapter under the name "csv" in the given registry.
// Called by the CLI at startup. Idempotent: registering twice replaces
// the previous entry.
void register_imu_csv_adapter(
    ::mscal::adapters::common::ImuAdapterRegistry& registry);

}  // namespace mscal::adapters::imu_csv
