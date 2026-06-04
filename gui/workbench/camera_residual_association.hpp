// camera_residual_association.hpp — reprojection view ↔ residual view (M5v).
#pragma once

#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_residual_overlay_model.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class CameraResidualAssociationKind {
  None,
  FramePath,
  ViewIndex,
  Timestamp,
};

struct CameraResidualAssociationResult {
  CameraResidualAssociationKind kind{CameraResidualAssociationKind::None};
  std::optional<std::size_t>    residual_view_index;
  std::vector<std::string>      warnings;
};

const char* camera_residual_association_kind_label(
    CameraResidualAssociationKind kind);

CameraResidualAssociationResult match_reprojection_view_to_residual_view(
    const CameraReprojectionViewSummary& view,
    const CameraReprojectionResiduals&   residuals);

}  // namespace mscal::gui::workbench
