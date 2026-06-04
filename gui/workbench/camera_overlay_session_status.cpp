// camera_overlay_session_status.cpp — overlay workflow readiness (M5ab).

#include "workbench/camera_overlay_session_status.hpp"

namespace mscal::gui::workbench {
namespace {

bool detected_corner_overlay_ready(const CameraOverlaySessionInputs& in) {
  return in.has_camera_bundle && in.target_observations_ok &&
         in.has_image_directory && in.has_selected_observation_frame &&
         in.has_loaded_image;
}

bool any_overlay_related_input(const CameraOverlaySessionInputs& in) {
  return in.has_camera_bundle || in.target_observations_ok ||
         in.has_image_directory || in.residual_artifact_ok ||
         in.residual_load_failed || in.has_selected_reprojection_view;
}

}  // namespace

const char* camera_overlay_session_readiness_label(
    CameraOverlaySessionReadiness readiness) noexcept {
  switch (readiness) {
    case CameraOverlaySessionReadiness::NotReady:
      return "not ready";
    case CameraOverlaySessionReadiness::PartiallyReady:
      return "partially ready";
    case CameraOverlaySessionReadiness::ReadyForDetectedCornerOverlay:
      return "ready for detected-corner overlay";
    case CameraOverlaySessionReadiness::ReadyForResidualOverlay:
      return "ready for residual overlay";
  }
  return "not ready";
}

CameraOverlaySessionStatus compute_camera_overlay_session_status(
    const CameraOverlaySessionInputs& inputs) {
  CameraOverlaySessionStatus out;
  out.has_camera_bundle              = inputs.has_camera_bundle;
  out.has_target_observations        = inputs.target_observations_ok;
  out.has_image_directory            = inputs.has_image_directory;
  out.has_residual_artifact          = inputs.residual_artifact_ok;
  out.has_selected_reprojection_view = inputs.has_selected_reprojection_view;
  out.has_selected_observation_frame = inputs.has_selected_observation_frame;
  out.has_loaded_image               = inputs.has_loaded_image;

  if (!inputs.has_camera_bundle) {
    out.missing_inputs.push_back("camera-calibrate bundle");
  }
  if (!inputs.target_observations_ok) {
    out.missing_inputs.push_back("target_observations.yaml");
  }
  if (!inputs.has_image_directory) {
    out.missing_inputs.push_back("image directory");
  }
  if (!inputs.has_selected_reprojection_view) {
    out.missing_inputs.push_back("selected reprojection view");
  }
  if (!inputs.has_selected_observation_frame) {
    out.missing_inputs.push_back("selected observation frame");
  }
  if (!inputs.has_loaded_image) {
    out.missing_inputs.push_back("loaded image");
  }

  if (inputs.residual_load_failed) {
    out.warnings.push_back("residual artifact load failed");
  }
  if (inputs.residual_optional_missing) {
    out.warnings.push_back("residual artifact not in bundle (optional)");
  }
  if (inputs.has_selected_reprojection_view && inputs.residual_artifact_ok &&
      !inputs.has_residual_view_match) {
    out.warnings.push_back("no matching residual view for selected reprojection view");
  }

  if (detected_corner_overlay_ready(inputs) && inputs.residual_artifact_ok &&
      inputs.has_selected_reprojection_view && inputs.has_residual_view_match) {
    out.readiness = CameraOverlaySessionReadiness::ReadyForResidualOverlay;
  } else if (detected_corner_overlay_ready(inputs)) {
    out.readiness = CameraOverlaySessionReadiness::ReadyForDetectedCornerOverlay;
  } else if (any_overlay_related_input(inputs)) {
    out.readiness = CameraOverlaySessionReadiness::PartiallyReady;
  } else {
    out.readiness = CameraOverlaySessionReadiness::NotReady;
  }

  return out;
}

std::string camera_overlay_session_next_action(
    const CameraOverlaySessionStatus& status) {
  if (!status.has_camera_bundle) {
    return "Load camera-calibrate artifact bundle.";
  }
  if (!status.has_target_observations) {
    return "Load target_observations.yaml.";
  }
  if (!status.has_image_directory) {
    return "Set image directory.";
  }
  if (!status.has_selected_reprojection_view) {
    return "Select a reprojection view.";
  }
  if (!status.has_selected_observation_frame) {
    return "Use selected view for overlay to match an observation frame.";
  }
  if (!status.has_loaded_image) {
    return "Use selected view and load image.";
  }
  if (status.readiness == CameraOverlaySessionReadiness::ReadyForResidualOverlay) {
    return "Enable Show residual overlay.";
  }
  if (!status.has_residual_artifact) {
    return "Load residual artifact (optional) or enable detected-corner overlay.";
  }
  return "Enable Show detected corners or residual overlay.";
}

}  // namespace mscal::gui::workbench
