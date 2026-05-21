// camera_diagnostics_yaml.hpp — write CameraDatasetDiagnostics to YAML (M3e).
//
// Produces a mscal.diagnostics.v1 envelope with has_camera_dataset and a
// camera_dataset section. yaml-cpp is confined to adapters/common/src.

#pragma once

#include <string>

#include "mscal/adapters/common/camera_diagnostics.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::adapters::common {

Expected<std::string> save_camera_inspect_diagnostics_to_string(
    const CameraDatasetDiagnostics& diagnostics,
    const std::string&              run_id = "");

Status save_camera_inspect_diagnostics_to_file(
    const CameraDatasetDiagnostics& diagnostics,
    const std::string&              path,
    const std::string&              run_id = "");

}  // namespace mscal::adapters::common
