// camera_diagnostics_builder.hpp — format-neutral camera dataset diagnostics.

#pragma once

#include "mscal/adapters/common/camera_adapter_metadata.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/adapters/common/camera_diagnostics.hpp"

namespace mscal::adapters::common {

// Gap policy: consecutive dt > gap_threshold_factor * median_dt counts as a
// gap. Default factor is 2.0 for camera datasets (see docs/camera_adapter_layer.md).
CameraDatasetDiagnostics build_camera_diagnostics(
    const CameraDataset&       dataset,
    const CameraAdapterMetadata& metadata,
    double                     gap_threshold_factor = 2.0);

}  // namespace mscal::adapters::common
