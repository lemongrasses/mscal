// IImuDatasetReader — minimal IMU dataset adapter interface.
//
// Every concrete adapter (CSV today, rosbag1 / rosbag2 / binary-packet-log
// tomorrow) implements this single virtual method. The contract:
//
//   * On success the adapter returns an ImuDatasetLoad whose samples are
//     in canonical SI units (gyro: rad/s, accel: m/s^2) and whose
//     timestamps are in canonical int64 nanoseconds (see Timestamp).
//   * On failure the adapter returns a Status whose ErrorCode places the
//     failure into the right bucket for CLI exit-code mapping
//     (ImuCsvHeaderInvalid, ImuCsvRowInvalid, DatasetError, IoError, …).
//   * Adapters MUST NOT throw across the public boundary.
//   * Adapters MUST NOT silently fall back to a different format. If the
//     caller asks for "csv" and the file is not CSV, the adapter must
//     fail.
//
// The format-neutral free function load_imu_dataset() at the bottom of
// this header is the CLI-facing entry point: it consults the registry,
// resolves the adapter for the given config, and dispatches to read().

#pragma once

#include <memory>

#include "mscal/adapters/common/imu_data_source_config.hpp"
#include "mscal/adapters/common/imu_dataset.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::common {

class ImuAdapterRegistry;

class IImuDatasetReader {
 public:
  virtual ~IImuDatasetReader() = default;

  // Adapters return both samples and provenance. Diagnostics are NOT
  // computed by adapters; they are derived from the dataset + metadata
  // by build_imu_diagnostics() in adapters/common.
  virtual ::mscal::Expected<ImuDatasetLoad> read(
      const ImuDataSourceConfig& config) = 0;
};

// CLI-facing entry point. Uses the supplied registry to pick the right
// concrete adapter, then calls read(). The registry is expected to have
// at least the default adapters registered (see imu_adapter_registry.hpp).
::mscal::Expected<ImuDatasetLoad> load_imu_dataset(
    const ImuAdapterRegistry&  registry,
    const ImuDataSourceConfig& config);

}  // namespace mscal::adapters::common
