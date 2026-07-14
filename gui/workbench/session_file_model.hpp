// session_file_model.hpp — native GUI session file types (M5ae design stubs).
//
// Parser: session_file_loader.cpp (M5af read-only). Writer not implemented yet.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "workbench/camera_guided_workflow.hpp"
#include "workbench/imu_guided_workflow.hpp"

namespace mscal::gui::workbench {

/// Path reference as stored in a session file (relative or absolute string).
struct GuiSessionPathRef {
  std::string path;
};

struct CameraGuiSessionOverlay {
  bool  show_detected_corners{true};
  bool  show_corner_ids{false};
  float marker_radius{3.0f};

  bool  show_residual_overlay{false};
  bool  show_projected_points{true};
  bool  show_residual_vectors{true};
  bool  color_by_residual_norm{true};
  float vector_scale{1.0f};
  float warning_threshold_px{2.0f};
  float severe_threshold_px{5.0f};
  float residual_observed_radius{3.0f};
  float residual_projected_radius{3.0f};
  float residual_vector_thickness{1.5f};
};

struct CameraGuiSessionSelectedReprojection {
  std::optional<std::size_t> view_index;
  std::string                frame_path;
  std::optional<int64_t>     timestamp_ns;
};

/// Camera calibration review session block (mscal.gui_session.v1).
struct CameraGuiSession {
  GuiSessionPathRef artifact_bundle_dir;
  GuiSessionPathRef target_observations;
  GuiSessionPathRef image_dir;

  std::optional<GuiSessionPathRef> residual_artifact;
  std::optional<GuiSessionPathRef> calibration_report;

  CameraGuiSessionSelectedReprojection selected_reprojection;
  CameraGuiSessionOverlay              overlay;
  std::optional<GuidedCameraWorkflowState> guided;
};

/// IMU Allan review session block (reserved — no loader in M5ae).
struct ImuGuiSession {
  GuiSessionPathRef artifact_bundle_dir;
  std::string       selected_adev_column;
  bool              allan_plot_log_scale{true};
  std::optional<GuidedImuWorkflowState> guided;
};

/// Top-level session document (design-time model only).
struct GuiSessionDocument {
  std::string schema{"mscal.gui_session.v1"};
  std::string session_type;
  std::string name;

  std::optional<CameraGuiSession> camera;
  std::optional<ImuGuiSession>    imu;

  // workflow / multi_sensor blocks reserved for future schema versions.
};

}  // namespace mscal::gui::workbench
