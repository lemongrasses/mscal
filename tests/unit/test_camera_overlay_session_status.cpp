// Unit test for camera overlay session status (M5ab).

#include <iostream>
#include <string>

#include "workbench/camera_overlay_session_status.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

using mscal::gui::workbench::CameraOverlaySessionInputs;
using mscal::gui::workbench::CameraOverlaySessionReadiness;
using mscal::gui::workbench::CameraOverlaySessionStatus;
using mscal::gui::workbench::compute_camera_overlay_session_status;

bool has_missing(const CameraOverlaySessionStatus& s, const char* item) {
  for (const auto& m : s.missing_inputs) {
    if (m == item) {
      return true;
    }
  }
  return false;
}

bool has_warning(const CameraOverlaySessionStatus& s, const char* sub) {
  for (const auto& w : s.warnings) {
    if (w.find(sub) != std::string::npos) {
      return true;
    }
  }
  return false;
}

CameraOverlaySessionInputs make_corner_ready_inputs() {
  CameraOverlaySessionInputs in;
  in.has_camera_bundle              = true;
  in.target_observations_ok         = true;
  in.has_image_directory            = true;
  in.has_selected_observation_frame = true;
  in.has_loaded_image               = true;
  in.has_selected_reprojection_view = true;
  return in;
}

}  // namespace

int main() {
  {
    const auto s = compute_camera_overlay_session_status({});
    if (s.readiness != CameraOverlaySessionReadiness::NotReady) {
      return fail("empty -> NotReady");
    }
  }

  {
    CameraOverlaySessionInputs in;
    in.has_camera_bundle = true;
    const auto s = compute_camera_overlay_session_status(in);
    if (s.readiness != CameraOverlaySessionReadiness::PartiallyReady) {
      return fail("bundle only -> PartiallyReady");
    }
    if (!has_missing(s, "target_observations.yaml")) {
      return fail("bundle only missing observations");
    }
  }

  {
    auto in = make_corner_ready_inputs();
    const auto s = compute_camera_overlay_session_status(in);
    if (s.readiness != CameraOverlaySessionReadiness::ReadyForDetectedCornerOverlay) {
      return fail("corner inputs -> ReadyForDetectedCornerOverlay");
    }
    if (has_missing(s, "loaded image")) {
      return fail("should not list loaded image as missing when loaded");
    }
  }

  {
    auto in = make_corner_ready_inputs();
    in.residual_artifact_ok        = true;
    in.has_residual_view_match     = true;
    const auto s = compute_camera_overlay_session_status(in);
    if (s.readiness != CameraOverlaySessionReadiness::ReadyForResidualOverlay) {
      return fail("residual ready");
    }
  }

  {
    auto in = make_corner_ready_inputs();
    in.residual_optional_missing = true;
    const auto s = compute_camera_overlay_session_status(in);
    if (s.readiness != CameraOverlaySessionReadiness::ReadyForDetectedCornerOverlay) {
      return fail("missing residual must not block corner readiness");
    }
    if (!has_warning(s, "not in bundle")) {
      return fail("optional residual warning");
    }
  }

  {
    CameraOverlaySessionInputs in;
    in.has_camera_bundle = true;
    in.residual_load_failed = true;
    const auto s = compute_camera_overlay_session_status(in);
    if (!has_warning(s, "load failed")) {
      return fail("residual load failed warning");
    }
  }

  {
    CameraOverlaySessionInputs in;
    in.has_camera_bundle = true;
    in.target_observations_ok = true;
    const auto s = compute_camera_overlay_session_status(in);
    if (s.missing_inputs.empty()) {
      return fail("expected missing inputs");
    }
  }

  std::cout << "[pass] unit_camera_overlay_session_status\n";
  return 0;
}
