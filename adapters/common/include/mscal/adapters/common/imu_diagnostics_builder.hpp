// imu_diagnostics_builder.hpp — format-neutral diagnostics derivation.
//
// Given an ImuDataset (canonical samples) and an ImuAdapterMetadata
// (provenance), produce the dataset-level ImuDiagnostics record. The
// builder knows nothing about CSV / rosbag / binary packets; every
// concrete adapter funnels through the same code path.
//
// The math here is intentionally identical to what the legacy CSV reader
// computes inline so M1 behavior is preserved exactly.

#pragma once

#include "mscal/adapters/common/imu_adapter_metadata.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/sensors/imu_sample.hpp"

namespace mscal::adapters::common {

// Convert a textual timestamp-unit string ("s", "ms", "us", "ns",
// "seconds", "milliseconds", "microseconds", "nanoseconds") into the
// canonical TimeUnit enum. Returns Seconds when the string is empty or
// not recognised — this matches the previous CSV default and is safe
// because the unit is also recorded in metadata.timestamp_unit_inferred.
::mscal::TimeUnit parse_time_unit_label(const std::string& label) noexcept;

// Render a TimeUnit as its short textual form ("s", "ms", "us", "ns").
// Provided here so adapters can fill metadata.timestamp_unit_inferred
// without re-implementing the mapping.
std::string time_unit_label(::mscal::TimeUnit unit) noexcept;

// Compute the format-neutral diagnostics record for a canonical IMU
// dataset. `gap_threshold_factor` matches the value the legacy CSV
// reader used (5.0 by default).
::mscal::ImuDiagnostics build_imu_diagnostics(
    const ::mscal::ImuDataset&     dataset,
    const ImuAdapterMetadata&      metadata,
    double                         gap_threshold_factor = 5.0);

}  // namespace mscal::adapters::common
