// workbench_shell.hpp — native mscal workbench frame (M5f skeleton).
#pragma once

struct GLFWwindow;

#include "workbench/artifact_bundle_model.hpp"
#include "workbench/calibration_session.hpp"

namespace mscal::gui::workbench {

/// Draw one ImGui frame (menu, panels, status). Call between NewFrame and Render.
void render_frame();

/// Initialize workbench state once after ImGui context creation.
void initialize();

/// Load artifact directory (same as Sessions panel Load).
void workbench_load_artifact_directory(const char* path);

/// Switch top-level workflow mode (e.g. from --open-artifacts CLI argument).
void workbench_set_mode(CalibrationWorkflowMode mode);

/// True when a camera-calibrate bundle loaded successfully.
bool workbench_has_loaded_camera_bundle();

/// Reprojection view table from loaded camera bundle (null if unavailable).
const std::vector<CameraReprojectionViewSummary>*
workbench_camera_reprojection_views();

/// Current session name for default output paths (M6j6): the save-session
/// name when set, else the loaded session's name, else "".
const char* workbench_session_name();

}  // namespace mscal::gui::workbench
