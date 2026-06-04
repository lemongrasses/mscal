// camera_overlay_association.hpp — reprojection view ↔ observation matching (M5q).
#pragma once

#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_overlay_model.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

/// Match kind for associating one reprojection view with one observation frame.
enum class CameraOverlayAssociationKind {
  None,
  FramePath,
  FrameIndex,
  Timestamp,
};

struct CameraOverlayAssociationResult {
  CameraOverlayAssociationKind kind{CameraOverlayAssociationKind::None};
  std::optional<std::size_t>   observation_index;
  std::vector<std::string>     warnings;
};

const char* camera_overlay_association_kind_label(
    CameraOverlayAssociationKind kind);

CameraOverlayAssociationResult match_reprojection_view_to_observation(
    const CameraReprojectionViewSummary& view,
    const CameraTargetObservations&     observations);

}  // namespace mscal::gui::workbench
