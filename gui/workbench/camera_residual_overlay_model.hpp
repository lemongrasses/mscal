// camera_residual_overlay_model.hpp — residual overlay model stub (M5s design).
//
// Design-only stub for the planned per-corner reprojection residual overlay.
// No parser, no schema, and no drawing are implemented in M5s. See
// docs/native_gui_residual_overlay_design.md for the recommended artifact path
// (optional mscal.camera_reprojection_residuals.v1). These GUI-side types are
// not wired into any loader yet and may change before M5v.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct CameraCornerResidual {
  int    id{0};
  int    row{0};
  int    col{0};
  double observed_x{0.0};
  double observed_y{0.0};
  double projected_x{0.0};
  double projected_y{0.0};
  double residual_x{0.0};
  double residual_y{0.0};
  double residual_norm_px{0.0};
};

struct CameraViewResiduals {
  std::string                       frame_path;
  std::size_t                       view_index{0};
  bool                              pose_ok{false};
  std::vector<CameraCornerResidual> corners;
};

struct CameraReprojectionResiduals {
  std::string                       schema;  // mscal.camera_reprojection_residuals.v1
  std::string                       sensor_id;
  std::vector<CameraViewResiduals>  views;
  bool                              available{false};
};

}  // namespace mscal::gui::workbench
