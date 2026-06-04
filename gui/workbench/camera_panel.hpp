// camera_panel.hpp — read-only camera artifact UI (M5h).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

void draw_camera_artifact_panel(
    const CameraArtifactSummary& camera,
    const std::vector<CameraReprojectionViewSummary>* reprojection_views =
        nullptr);

/// After a camera-calibrate bundle loads, discover and load residuals when present.
void autoload_camera_residuals_for_bundle(const LoadedArtifactBundle& bundle);

/// After a camera-calibrate bundle loads, discover and load calibration_report.md.
void autoload_camera_calibration_report_for_bundle(
    const LoadedArtifactBundle& bundle);

}  // namespace mscal::gui::workbench
