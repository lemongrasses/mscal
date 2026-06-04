// camera_target_observations_loader.hpp — GUI target_observations.yaml (M5n).
#pragma once

#include <filesystem>

#include "workbench/camera_overlay_model.hpp"

namespace mscal::gui::workbench {

CameraTargetObservations load_camera_target_observations(
    const std::filesystem::path& path);

}  // namespace mscal::gui::workbench
