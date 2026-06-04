// camera_panel.hpp — read-only camera artifact UI (M5h).
#pragma once

#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_overlay_session_status.hpp"
#include "workbench/session_file_loader.hpp"
#include "workbench/session_file_model.hpp"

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

/// Apply a parsed camera_calibration_review session (M5af). Does not auto-load images.
bool apply_camera_calibration_review_session(
    const LoadedGuiSessionDocument&                   session,
    const std::vector<CameraReprojectionViewSummary>* reproj_views);

CameraOverlaySessionInputs gather_overlay_session_inputs(
    const std::vector<CameraReprojectionViewSummary>* reproj_views);

/// Fill optional camera session fields from current GUI state (M5ag).
void populate_camera_gui_session_state(
    CameraGuiSession*                                 camera,
    const std::vector<CameraReprojectionViewSummary>* reproj_views);

}  // namespace mscal::gui::workbench
