// camera_residual_artifact_loader.hpp — GUI reprojection_residuals.yaml (M5v).
#pragma once

#include <filesystem>

#include "workbench/camera_residual_overlay_model.hpp"

namespace mscal::gui::workbench {

CameraReprojectionResiduals load_camera_reprojection_residuals(
    const std::filesystem::path& path);

}  // namespace mscal::gui::workbench
