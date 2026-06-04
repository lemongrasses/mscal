// camera_panel.hpp — read-only camera artifact UI (M5h).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

void draw_camera_artifact_panel(
    const CameraArtifactSummary& camera,
    const std::vector<CameraReprojectionViewSummary>* reprojection_views =
        nullptr);

}  // namespace mscal::gui::workbench
