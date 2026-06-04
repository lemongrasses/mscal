// camera_overlay_consistency.hpp — overlay path alignment diagnostics (M5r).
#pragma once

#include "workbench/camera_overlay_association.hpp"
#include "workbench/camera_image_loader.hpp"
#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_overlay_model.hpp"

#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class OverlayTriStateMatch { Na, Yes, No };

enum class OverlayWorkflowState {
  Ready,
  MissingObservations,
  MissingImageDirectory,
  ImageNotLoaded,
  PathMismatch,
  NoSelectedFrame,
};

struct OverlayConsistencyReport {
  std::string              reprojection_frame_path;
  std::string              observation_frame_path;
  std::string              loaded_image_path;
  std::string              match_kind;
  OverlayTriStateMatch     reproj_obs_basename{OverlayTriStateMatch::Na};
  OverlayTriStateMatch     obs_image_basename{OverlayTriStateMatch::Na};
  OverlayTriStateMatch     reproj_image_basename{OverlayTriStateMatch::Na};
  OverlayWorkflowState     state{OverlayWorkflowState::NoSelectedFrame};
  std::vector<std::string> mismatch_notes;
};

const char* overlay_tristate_match_label(OverlayTriStateMatch match);
const char* overlay_workflow_state_label(OverlayWorkflowState state);

std::string frame_path_basename_key(const std::string& path);

OverlayTriStateMatch compare_frame_path_basenames(const std::string& left,
                                                  const std::string& right);

OverlayConsistencyReport compute_overlay_consistency(
    const CameraReprojectionViewSummary*     reprojection_view,
    const CameraTargetObservations*          observations,
    int                                      selected_observation_frame,
    const LoadedCameraImage*                 loaded_image,
    bool                                     has_image_directory,
    bool                                     observations_load_ok,
    CameraOverlayAssociationKind             association_kind);

}  // namespace mscal::gui::workbench
