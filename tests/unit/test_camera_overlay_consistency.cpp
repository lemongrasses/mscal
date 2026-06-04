// unit test for overlay consistency helpers (MSCAL_WITH_GUI).

#include <iostream>
#include <string>

#include "workbench/camera_image_loader.hpp"
#include "workbench/camera_overlay_association.hpp"
#include "workbench/camera_overlay_consistency.hpp"
#include "workbench/camera_target_observations_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main() {
  using mscal::gui::workbench::CameraOverlayAssociationKind;
  using mscal::gui::workbench::CameraReprojectionViewSummary;
  using mscal::gui::workbench::LoadedCameraImage;
  using mscal::gui::workbench::OverlayTriStateMatch;
  using mscal::gui::workbench::OverlayWorkflowState;
  using mscal::gui::workbench::compare_frame_path_basenames;
  using mscal::gui::workbench::compute_overlay_consistency;

  if (compare_frame_path_basenames("/data/sample/frame_a.png", "frame_a.png") !=
      OverlayTriStateMatch::Yes) {
    return fail("matching basenames should be yes");
  }
  if (compare_frame_path_basenames("frame_a.png", "frame_b.png") !=
      OverlayTriStateMatch::No) {
    return fail("different basenames should be no");
  }
  if (compare_frame_path_basenames("", "frame_a.png") != OverlayTriStateMatch::Na) {
    return fail("empty path should be n/a");
  }

  CameraReprojectionViewSummary reproj;
  reproj.frame_path = "/data/sample/frame_b_worst.png";

  mscal::gui::workbench::CameraTargetObservations obs;
  mscal::gui::workbench::CameraObservationFrame frame;
  frame.frame_path = "/data/sample/frame_b_worst.png";
  obs.frames.push_back(frame);

  LoadedCameraImage image;
  image.path          = "/tmp/frame_b_worst.png";
  image.texture_valid = true;

  const auto aligned = compute_overlay_consistency(
      &reproj, &obs, 0, &image, true, true,
      CameraOverlayAssociationKind::FramePath);
  if (aligned.reproj_obs_basename != OverlayTriStateMatch::Yes ||
      aligned.obs_image_basename != OverlayTriStateMatch::Yes ||
      aligned.reproj_image_basename != OverlayTriStateMatch::Yes) {
    return fail("aligned paths should report yes for basename checks");
  }
  if (aligned.state != OverlayWorkflowState::Ready) {
    return fail("aligned overlay should be ready");
  }

  image.path = "/tmp/other.png";
  const auto mismatch = compute_overlay_consistency(
      &reproj, &obs, 0, &image, true, true,
      CameraOverlayAssociationKind::FramePath);
  if (mismatch.obs_image_basename != OverlayTriStateMatch::No) {
    return fail("observation/image mismatch should be detected");
  }
  if (mismatch.state != OverlayWorkflowState::PathMismatch) {
    return fail("basename mismatch should set path_mismatch state");
  }
  if (mismatch.mismatch_notes.empty()) {
    return fail("mismatch notes should be populated");
  }

  const auto missing_obs = compute_overlay_consistency(
      &reproj, nullptr, -1, nullptr, true, false,
      CameraOverlayAssociationKind::None);
  if (missing_obs.state != OverlayWorkflowState::MissingObservations) {
    return fail("missing observations state expected");
  }

  std::cout << "[pass] unit_camera_overlay_consistency\n";
  return 0;
}
