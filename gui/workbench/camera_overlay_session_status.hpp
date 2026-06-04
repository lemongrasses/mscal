// camera_overlay_session_status.hpp — overlay workflow readiness (M5ab).
#pragma once

#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class CameraOverlaySessionReadiness {
  NotReady,
  PartiallyReady,
  ReadyForDetectedCornerOverlay,
  ReadyForResidualOverlay,
};

struct CameraOverlaySessionInputs {
  bool has_camera_bundle{false};
  bool target_observations_ok{false};
  bool has_image_directory{false};
  bool residual_artifact_ok{false};
  bool residual_load_failed{false};
  bool residual_optional_missing{false};
  bool has_selected_reprojection_view{false};
  bool has_selected_observation_frame{false};
  bool has_loaded_image{false};
  bool has_residual_view_match{false};
};

struct CameraOverlaySessionStatus {
  bool has_camera_bundle{false};
  bool has_target_observations{false};
  bool has_image_directory{false};
  bool has_residual_artifact{false};
  bool has_selected_reprojection_view{false};
  bool has_selected_observation_frame{false};
  bool has_loaded_image{false};

  CameraOverlaySessionReadiness readiness{
      CameraOverlaySessionReadiness::NotReady};
  std::vector<std::string> missing_inputs;
  std::vector<std::string> warnings;
};

const char* camera_overlay_session_readiness_label(
    CameraOverlaySessionReadiness readiness) noexcept;

CameraOverlaySessionStatus compute_camera_overlay_session_status(
    const CameraOverlaySessionInputs& inputs);

std::string camera_overlay_session_next_action(
    const CameraOverlaySessionStatus& status);

}  // namespace mscal::gui::workbench
