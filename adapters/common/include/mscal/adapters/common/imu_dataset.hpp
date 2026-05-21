// ImuDatasetLoad — paired (canonical IMU dataset, adapter metadata).
//
// The canonical sample container lives in mscal_core (ImuDataset). The
// adapter metadata in this header carries the format-specific provenance
// the loader observed. Together they are the value returned by every
// IImuDatasetReader::read() implementation.
//
// adapters/common owns the *pairing* type so consumers (CLI, diagnostics
// builder, GUI) can depend on a single header without pulling in any
// concrete adapter.
//
// Public dependencies: mscal_core + adapters_common metadata header only.

#pragma once

#include "mscal/adapters/common/imu_adapter_metadata.hpp"
#include "mscal/sensors/imu_sample.hpp"

namespace mscal::adapters::common {

struct ImuDatasetLoad {
  ::mscal::ImuDataset  dataset{};
  ImuAdapterMetadata   metadata{};

  bool empty() const noexcept { return dataset.samples.empty(); }
};

}  // namespace mscal::adapters::common
